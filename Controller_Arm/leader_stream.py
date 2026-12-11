"""Shared CSV transport for the read-only C++ Feetech monitor."""

from contextlib import contextmanager
import subprocess


@contextmanager
def reader(monitor, port, order):
    command = [str(monitor), "--stream", "--port", str(port), "--ids", order]
    with subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          text=True, start_new_session=True) as proc:
        try:
            header = proc.stdout.readline().strip().split(",")
            if len(header) != 8 or header[0] != "monotonic_ns":
                raise RuntimeError("未收到七轴数据，请检查串口、权限和监视器版本")
            ids = tuple(int(item.removeprefix("ID")) for item in header[1:])
            if len(set(ids)) != 7 or ids != tuple(map(int, order.split(","))):
                raise RuntimeError("舵机 ID 重复或采集列顺序与指定的关节顺序不符")
            yield ids, frames(proc.stdout)
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()


def frames(stream):
    for line in stream:
        stamp, *values = line.rstrip("\n").split(",")
        if len(values) != 7:
            raise RuntimeError("采集数据列数异常")
        yield int(stamp), tuple(int(v) if v else None for v in values)
    raise RuntimeError("采集进程已停止，请检查 USB 连接和舵机供电")
