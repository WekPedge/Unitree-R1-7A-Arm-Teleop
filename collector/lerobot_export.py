"""Offline conversion of finalized, aligned R1-7A episodes to LeRobotDataset v3."""
import argparse
import csv
import json
from contextlib import ExitStack
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import cv2
import numpy as np


CAMERAS = ("top", "wrist")
BASE = Path(__file__).resolve().parent
JOINTS = [f"J{i}" for i in range(1, 8)]
WIDTH, HEIGHT = 640, 360
FEATURES = {
    "observation.state": {"dtype": "float32", "shape": (8,), "names": JOINTS + ["gripper_stroke_m"]},
    "action": {"dtype": "float32", "shape": (8,), "names": JOINTS + ["gripper_intent"]},
    **{f"observation.images.{name}": {
        "dtype": "video", "shape": (HEIGHT, WIDTH, 3), "names": ["height", "width", "channels"]
    } for name in CAMERAS},
}


def episodes(sessions, clean_only=False):
    """Ignore unfinished work directories. Preserve the caller's session order."""
    seen = set()
    for session in sessions:
        if not session.is_dir():
            raise ValueError(f"找不到会话目录 {session}")
        for path in sorted(session.glob("episode_*")):
            if not path.is_dir() or path.resolve() in seen:
                continue
            seen.add(path.resolve())
            required = ["info.json", "aligned.npz"] + [
                f"raw/{name}.{ext}" for name in CAMERAS for ext in ("csv", "mjpeg")
            ]
            if not all((path / f).is_file() for f in required):
                print(f"跳过未完成的包 {path}", file=sys.stderr)
                continue
            info = json.loads((path / "info.json").read_text())
            with np.load(path / "aligned.npz", allow_pickle=False) as aligned:
                bad = int(np.count_nonzero(~aligned["valid"].astype(bool))) if "valid" in aligned else 0
            if bad:
                print(f"{path} 有 {bad} 帧对齐异常，{'跳过整包' if clean_only else '保留整包'}",
                      file=sys.stderr)
                if clean_only:
                    continue
            yield path, info


def read_rgb(stream, index, row):
    if row < 0 or row >= len(index):
        raise ValueError(f"{stream.name} 帧下标越界 {row}")
    offset, size = index[row]
    if offset < 0 or size <= 0:
        raise ValueError(f"{stream.name} 第 {row} 帧的字节索引无效")
    stream.seek(offset)
    jpeg = stream.read(size)
    if len(jpeg) != size:
        raise ValueError(f"{stream.name} 第 {row} 帧不完整")
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"{stream.name} 第 {row} 帧解码失败")
    # Preserve the full view if a future recording uses a different aspect ratio.
    h, w = image.shape[:2]
    scale = min(WIDTH / w, HEIGHT / h)
    fitted = cv2.resize(image, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_AREA)
    dy, dx = HEIGHT - fitted.shape[0], WIDTH - fitted.shape[1]
    if dx or dy:
        fitted = cv2.copyMakeBorder(fitted, dy//2, dy-dy//2, dx//2, dx-dx//2, cv2.BORDER_CONSTANT)
    return cv2.cvtColor(fitted, cv2.COLOR_BGR2RGB)


def frames(path, task, fps):
    """Use the exact paired source frames. Never resample by video frame number."""
    with ExitStack() as files:
        sources = {}
        for name in CAMERAS:
            with (path / "raw" / f"{name}.csv").open(newline="") as table:
                rows = [(int(r["offset"]), int(r["size"])) for r in csv.DictReader(table)]
            stream = files.enter_context((path / "raw" / f"{name}.mjpeg").open("rb"))
            sources[name] = stream, rows
        src = files.enter_context(np.load(path / "aligned.npz", allow_pickle=False))
        state, action, times = src["state"], src["action"], src["timestamp"]
        length = len(times)
        indices = {name: src[f"{name}_idx"] for name in CAMERAS}
        if (not length or state.shape != (length, 8) or action.shape != (length, 8)
                or not np.isfinite(state).all() or not np.isfinite(action).all()
                or times.shape != (length,) or not np.allclose(times, np.arange(length)/fps, rtol=0, atol=1e-5)
                or any(a.shape != (length,) or a.dtype.kind not in "iu" for a in indices.values())):
            raise ValueError(f"{path} 的对齐数组与 8 维、{fps} Hz 要求不符")
        for i in range(length):
            yield {
                "task": task, "observation.state": state[i].astype(np.float32),
                "action": action[i].astype(np.float32),
                **{f"observation.images.{name}": read_rgb(*sources[name], int(indices[name][i]))
                   for name in CAMERAS},
            }


def export(sessions, output, repo_id="local/pick_green_block", clean_only=False):
    if not output.resolve().is_relative_to(BASE) or not all(p.resolve().is_relative_to(BASE) for p in sessions):
        raise ValueError("输入会话和输出目录必须位于 collector/ 内")
    if output.exists() or output.is_symlink():
        raise ValueError(f"输出目录已存在，请指定新目录 {output}")
    selected = list(episodes(sessions, clean_only))
    if not selected:
        raise ValueError("没有可导出的完整示范")
    fps = int(selected[0][1]["fps"])
    if fps <= 0 or any(info["fps"] != fps for _, info in selected):
        raise ValueError("待合并的示范需要使用相同的训练帧率")

    import av
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    av.logging.set_libav_level(av.logging.WARNING)
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".export-", dir=output.parent) as temp:
        root = Path(temp) / "dataset"
        dataset = LeRobotDataset.create(
            repo_id=repo_id, root=root, fps=fps, robot_type="unitree_r1_7a",
            features=FEATURES, video_backend="pyav", encoder_threads=2,
            rgb_encoder=RGBEncoderConfig(vcodec="h264", crf=18, preset="fast"),
        )
        total = 0
        try:
            for i, (path, info) in enumerate(selected, 1):
                for frame in frames(path, info["task"], fps):
                    dataset.add_frame(frame)
                    total += 1
                dataset.save_episode(parallel_encoding=False)
                print(f"[{i}/{len(selected)}] {path}", flush=True)
        finally:
            dataset.finalize()
        # Open the finalized dataset, including both encoded views, before publishing it.
        check = LeRobotDataset(repo_id=repo_id, root=root, video_backend="pyav")
        if len(check) != total or check.num_episodes != len(selected):
            raise RuntimeError("回读的帧数或示范数量不匹配")
        for idx in (0, total - 1):
            sample = check[idx]
            for cam in CAMERAS:
                if tuple(sample[f"observation.images.{cam}"].shape) != (3, HEIGHT, WIDTH):
                    raise RuntimeError(f"{cam} 回读尺寸异常")
        root.rename(output)
    print(f"已导出并回读 {len(selected)} 条示范，共 {total} 帧，{fps} Hz。目录 {output}")


def main():
    parser = argparse.ArgumentParser(description="合并已保留的数采包，在本地生成 LeRobotDataset v3")
    parser.add_argument("session", type=Path, nargs="+", help="一个或多个包含 episode_* 的会话目录")
    parser.add_argument("--output", required=True, type=Path, help="新建的本地数据集目录")
    parser.add_argument("--repo-id", default="local/pick_green_block", help="本地标识，不上传数据")
    parser.add_argument("--clean-only", action="store_true", help="跳过含无效对齐帧的整条示范")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    try:
        export(args.session, args.output, args.repo_id, args.clean_only)
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        parser.exit(1, f"导出失败，原始包未修改。{error}\n")


if __name__ == "__main__":
    main()
