"""Read-only integrity check and two-view playback of exported episodes."""
import argparse
import json
import os
from pathlib import Path
import sys
import time
from zipfile import BadZipFile

import cv2
import numpy as np

from alignment import align
from lerobot_export import BASE, CAMERAS, frames


def check(path, play=False):
    info = json.loads((path / 'info.json').read_text(encoding='utf-8'))
    raw = path / 'raw'
    bags = list((raw / 'robot').glob('*.mcap'))
    if not bags:
        raise ValueError('缺少机械臂 MCAP')
    for bag in bags:
        magic = b'\x89MCAP0\r\n'
        with bag.open('rb') as stream:
            head = stream.read(8)
            stream.seek(-8, os.SEEK_END)
            if head != magic or stream.read(8) != magic:
                raise ValueError(f'{bag.name} 文件头或末尾不完整')

    # Recalculate from the raw timestamps. This catches a mismatched state,
    # action, index or sync report even when all array dimensions are correct.
    fps = info['fps']
    expected, stats = align(raw, info['start_ns'], info['stop_ns'], fps)
    for key in ('frames', 'raw_frames', 'valid_frames', 'sync_ms'):
        if info[key] != stats[key]:
            raise ValueError(f'info.json 的 {key} 与原始记录不一致')
    with np.load(path / 'aligned.npz', allow_pickle=False) as aligned:
        for key, data in expected.items():
            if not np.array_equal(aligned[key], data):
                raise ValueError(f'aligned.npz 的 {key} 与原始记录不一致')

    # Run exactly the image decoding and resizing path used by the exporter.
    start = time.monotonic()
    title = 'R1-7A   |   TOP + WRIST   |   Esc - exit'
    for i, row in enumerate(frames(path, info['task'], fps)):
        if play:
            rgb = np.hstack([row['observation.images.' + name] for name in CAMERAS])
            image = cv2.copyMakeBorder(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), 30, 0, 0, 0,
                                       cv2.BORDER_CONSTANT, value=(30, 30, 30))
            intent = {-1: 'close', 0: 'release', 1: 'open'}[int(row['action'][7])]
            text = f"{i+1}/{stats['frames']}   {i/fps:.2f}s   {intent}"
            if not expected['valid'][i]:
                text += '   CHECK TIMING'
            cv2.putText(image, text, (12, 22), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(title, image)
            delay = start + (i + 1) / fps - time.monotonic()
            key = cv2.waitKey(max(1, round(delay * 1000))) & 255
            if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                play = False  # finish checking the remaining images without display
                cv2.destroyAllWindows()
    n, good, sync = stats['frames'], stats['valid_frames'], stats['sync_ms']
    print(f"{path.parent.name}/{path.name}  {n} 帧 @ {fps} Hz  有效 {good}/{n} ({good/n:.1%})  "
          f"双摄时间差 P95 {sync['p95']:.2f} ms，最大 {sync['max']:.2f} ms")
    for warning in dict.fromkeys(stats['warnings'] + info['warnings']):
        print('  提示', warning)


def main():
    parser = argparse.ArgumentParser(description='只读检查示范包的时序、动作、双摄图像和 MCAP 文件')
    parser.add_argument('paths', type=Path, nargs='+', help='会话或 episode_* 目录，可指定多个')
    parser.add_argument('--play', action='store_true', help='同时回放单条示范，按 Esc 或 Q 关闭画面')
    args = parser.parse_args()
    paths = {}
    for directory in args.paths:
        if not directory.resolve().is_relative_to(BASE) or not directory.is_dir():
            parser.error(f'请输入 collector/ 下的目录：{directory}')
        if (directory / 'info.json').exists() or directory.name.startswith('episode_'):
            items = [directory]
        else:
            items = [p for p in sorted(directory.glob('episode_*')) if p.is_dir()]
        if not items:
            parser.error(f'没有已导出的示范包：{directory}')
        for p in items:
            if not p.resolve().is_relative_to(BASE):
                parser.error(f'示范包位于 collector/ 之外：{p}')
            paths[p.resolve()] = None
    if args.play and len(paths) != 1:
        parser.error('请为 --play 指定单条示范包')
    if args.play and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        parser.error('回放需要图形桌面，去掉 --play 可直接检查')
    cv2.setNumThreads(1)
    failed = 0
    for path in paths:
        try:
            check(path, args.play)
        except (OSError, ValueError, KeyError, IndexError, TypeError, EOFError, BadZipFile, cv2.error) as exc:
            failed += 1
            print(f'检查失败 {path}  {exc}', file=sys.stderr)
    if args.play:
        cv2.destroyAllWindows()
    return int(failed > 0)


if __name__ == '__main__':
    sys.exit(main())
