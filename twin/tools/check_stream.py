"""用模拟桥检查切档、镜像和多客户端同步。只连接本脚本启动的本机服务。"""

import json
import math
import socket
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path

from websockets.sync.client import connect

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "twin" / "server"))
import protocol  # noqa: E402


def require(ok, label):
    if not ok:
        raise AssertionError(label)


def ports():
    with ExitStack() as stack:
        sockets = [stack.enter_context(socket.socket()) for _ in range(3)]
        for sock in sockets:
            sock.bind(("127.0.0.1", 0))
        return [sock.getsockname()[1] for sock in sockets]


def stop(proc):
    proc.terminate()
    proc.wait(timeout=5)


def launch(stack, path, port, *args):
    proc = subprocess.Popen(
        [sys.executable, str(ROOT / path), "--ws-port", str(port), *args],
        cwd=ROOT, stdout=subprocess.DEVNULL,
    )
    stack.callback(stop, proc)
    url = f"ws://127.0.0.1:{port}/state"
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        require(proc.poll() is None, f"{path} 提前退出")
        try:
            with connect(url, proxy=None, open_timeout=1):
                return url
        except OSError:
            time.sleep(0.05)
    raise TimeoutError(path)


def read(ws, kind, match=lambda msg: True):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        data = ws.recv(timeout=max(0.01, deadline - time.monotonic()))
        msg = json.loads(data) if isinstance(data, str) else protocol.unpack_frame(data)
        if msg.get("type", "frame") == kind and match(msg):
            return msg
    raise TimeoutError(kind)


def switch(ws, mode):
    ws.send(json.dumps({"type": "drive", "mode": mode}))
    read(ws, "drive", lambda msg: msg["mode"] == mode)


def main():
    bridge_port, http_port, ws_port = ports()
    with ExitStack() as stack:
        bridge = launch(stack, "robot/robot_bridge.py", bridge_port,
                        "--fake", "--host", "127.0.0.1", "--drive", "hold")
        url = launch(stack, "twin/server/main.py", ws_port, "--http-port", str(http_port),
                     "--source", "remote", "--remote-url", bridge, "--no-record", "--quiet")
        control = stack.enter_context(connect(url, proxy=None))
        hello = read(control, "hello")
        require(hello["frameSize"] == 68 and hello["drive"]["mode"] == "hold", "初始状态")
        viewer = stack.enter_context(connect(url, proxy=None))
        read(viewer, "hello")
        theme = {"body": "solid", "fill": 82}
        control.send(json.dumps({"type": "appearance", "config": theme}))
        require(read(viewer, "appearance")["config"] == theme, "已连接的观众屏")
        viewer.close()
        with connect(url, proxy=None) as late:
            require(read(late, "hello")["appearance"] == theme, "后加入的观众屏")
        print("通过  外观广播和新客户端状态恢复")

        switch(control, "teleop")
        first = read(control, "frame")
        require(first["mode"] == 0 and first["actual"] == first["target"], "首次进入遥操")
        switch(control, "hold")
        switch(control, "teleop")
        a = read(control, "frame", lambda f: f["mode"] == 1 and f["blend"] == 255)
        b = read(control, "frame", lambda f: f["seq"] >= a["seq"] + 12)
        require(a["actual"] != b["actual"], "模拟读数应持续更新")
        for f in (a, b):
            require(f["mode"] == 1 and f["blend"] == 255, "保持镜像状态")
            for i, angle in enumerate(f["actual"]):
                expected = -angle if i in (0, 2, 3) else angle
                require(math.isclose(f["target"][i], expected, abs_tol=1e-4), f"关节 {i}")
        switch(control, "hold")
        end = read(control, "frame", lambda f: f["mode"] == 0 and f["blend"] == 0)
        require(end["actual"] == end["target"], "退出镜像后恢复跟随")
        print("通过  模拟桥、68 字节状态帧、三关节镜像和恢复跟随")


if __name__ == "__main__":
    main()
