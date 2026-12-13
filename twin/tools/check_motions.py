#!/usr/bin/env python
"""动作离地高度自检：不打开浏览器，直接按 URDF 算正运动学。

    python -m pip install numpy
    python twin/tools/check_motions.py
    python twin/tools/check_motions.py --dt 0.01

按模型网格复算，旧版鞠躬动作的夹爪最低点为 −56.3 mm，修改后为 +24.0 mm。
夹取动作的最低点为 +9.0 mm。结果只描述采样时刻的几何间隙。

算法：URDF 的 z 轴向上，页面把根节点绕 X 转 -90°（`robot.js`）换成 Y 向上，
再整体下移让包围盒最低点落在 y=0（`groundModel`）。所以

    世界 y = URDF z − min_z(全零姿态)

关节角走 `library.Action` 的采样，和实机播的是同一条曲线，不是只看关键帧 ——
两个关键帧之间的插值路径也可能比两端都低。
"""

import argparse
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TWIN = HERE.parent
sys.path.insert(0, str(TWIN / "server"))

import config  # noqa: E402
import library  # noqa: E402

URDF = TWIN / "web" / "models" / "so101" / "so101_new_calib.urdf"
# 夹爪那一组 link：从 gripper_link 往下都是"夹爪"，单独报一份
GRIPPER_LINKS = {"gripper_link", "moving_jaw_so101_v1_link"}


def load_stl(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[80:84])[0]
    dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    tris = np.frombuffer(raw[84 : 84 + n * 50], dtype=dtype)
    return tris["v"].reshape(-1, 3).astype(np.float64)


def rpy_matrix(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle(axis, q: float) -> np.ndarray:
    a = np.array(axis, dtype=float)
    n = np.linalg.norm(a)
    if n < 1e-12 or q == 0.0:
        return np.eye(3)
    a = a / n
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1.0 - math.cos(q)) * (K @ K)


def make_T(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.array(t, dtype=float)
    return T


def _xyz(el, key: str, default: str) -> list:
    if el is None:
        return [float(v) for v in default.split()]
    return [float(v) for v in el.attrib.get(key, default).split()]


class Model:
    def __init__(self, urdf: Path):
        root = ET.parse(urdf).getroot()
        cache: dict = {}
        self.visuals: dict = {}
        for link in root.findall("link"):
            items = []
            for vis in link.findall("visual"):
                origin = vis.find("origin")
                mesh = vis.find("geometry/mesh")
                if mesh is None:
                    continue
                fn = mesh.attrib["filename"]
                verts = cache.get(fn)
                if verts is None:
                    verts = load_stl(urdf.parent / fn)
                    cache[fn] = verts
                items.append((make_T(rpy_matrix(_xyz(origin, "rpy", "0 0 0")), _xyz(origin, "xyz", "0 0 0")), verts))
            self.visuals[link.attrib["name"]] = items

        self.joints: dict = {}
        self.children: dict = {}
        child_links = set()
        for j in root.findall("joint"):
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            origin = j.find("origin")
            axis = j.find("axis")
            self.joints[child] = {
                "name": j.attrib["name"],
                "parent": parent,
                "T": make_T(rpy_matrix(_xyz(origin, "rpy", "0 0 0")), _xyz(origin, "xyz", "0 0 0")),
                "axis": _xyz(axis, "xyz", "0 0 1"),
                "type": j.attrib["type"],
            }
            self.children.setdefault(parent, []).append(child)
            child_links.add(child)
        roots = [l for l in self.visuals if l not in child_links]
        self.root_link = roots[0]

    def link_transforms(self, q: dict) -> dict:
        out: dict = {}

        def walk(link: str, T: np.ndarray):
            out[link] = T
            for child in self.children.get(link, []):
                j = self.joints[child]
                if j["type"] in ("revolute", "continuous"):
                    R = axis_angle(j["axis"], q.get(j["name"], 0.0))
                else:
                    R = np.eye(3)
                walk(child, T @ j["T"] @ make_T(R, (0, 0, 0)))

        walk(self.root_link, np.eye(4))
        return out

    def extremes(self, Tmap: dict, links=None):
        """返回指定部件在 URDF 竖直轴上的最低点（米）。"""
        lo = np.inf
        for link, T in Tmap.items():
            if links is not None and link not in links:
                continue
            for Tv, verts in self.visuals.get(link, []):
                M = T @ Tv
                z = verts @ M[:3, :3].T[:, 2] + M[2, 3]
                lo = min(lo, float(z.min()))
        return lo

    def bounds(self, Tmap: dict):
        pts = []
        for link, T in Tmap.items():
            for Tv, verts in self.visuals.get(link, []):
                M = T @ Tv
                pts.append(verts @ M[:3, :3].T + M[:3, 3])
        allp = np.vstack(pts)
        return allp.min(axis=0), allp.max(axis=0)


def samples(model, action, dt):
    """对整个循环采样，包含最后一个不足 dt 的时间段。"""
    for i in range(math.ceil(action.total / dt)):
        t = i * dt
        joints = action.sample(t)
        q = {name: math.radians(v) for name, v in zip(config.JOINT_ORDER, joints)}
        yield t, joints, model.link_transforms(q)


def main() -> int:
    ap = argparse.ArgumentParser(description="预设动作的离地高度自检")
    ap.add_argument("--dt", type=float, default=0.02, help="采样步长（秒），默认 0.02")
    ap.add_argument("--min-clearance", type=float, default=0.0, help="要求的最低点（米），默认 0（不许穿到桌面以下）")
    ap.add_argument("--compare-bow", action="store_true", help="对比历史鞠躬动作和当前动作的夹爪最低高度（只做离线计算）")
    ap.add_argument("--quiet", action="store_true", help="只打结论")
    args = ap.parse_args()

    if not math.isfinite(args.dt) or args.dt <= 0:
        ap.error("--dt 需要正的有限秒数")
    if not math.isfinite(args.min_clearance):
        ap.error("--min-clearance 需要有限数值（米）")
    if not URDF.is_file():
        ap.error("找不到模型，请先运行 python twin/tools/fetch_assets.py")
    model = Model(URDF)

    # 全零姿态：既是地面基准，也是 FK 正确性的自检
    zero_q = {name: 0.0 for name in config.JOINT_ORDER}
    T0 = model.link_transforms(zero_q)
    lo0 = model.extremes(T0)
    offset = -lo0
    bmin, bmax = model.bounds(T0)
    size = bmax - bmin
    # 页面上量到的是 x=0.4296, y(高)=0.2681, z=0.1109（Y-up），这里 URDF 是 (x, y, z)→(x, 高, 深)
    if not args.quiet:
        print(f"URDF {URDF.name}")
        print(f"  全零姿态包围盒  x={size[0]:.4f}  高={size[2]:.4f}  深={size[1]:.4f}")
        print("  页面量到的是  x=0.4296  高=0.2681  深=0.1109  ← 对得上才说明正运动学没错")
        print(f"  地面基准 offset = {-offset:+.4f} m\n")

    if args.compare_bow:
        # 历史输入仅在内存中重建，不把越过桌面的动作放进可播放的动作库。
        path = config.MOTIONS_DIR / "bow.json"
        current = json.loads(path.read_text(encoding="utf-8"))
        # b1325a3 的父提交 12452f1 中的三组关键帧和对应时长。
        previous = {
            "name": "bow", "title": "鞠躬（旧）",
            "poses": [
                {"move": 0.8, "hold": 0.1, "joints": [0, 0, 0, 0, -90, 0]},
                {"move": 1.1, "hold": 0.55, "joints": [0, 20, 45, 0, -90, 0]},
                {"move": 1.1, "hold": 0.1, "joints": [0, 0, 0, 0, -90, 0]},
            ],
        }
        for label, data in (("12452f1", previous), ("当前动作", current)):
            action = library.Action(data, path)
            lowest = min(model.extremes(transforms, GRIPPER_LINKS) + offset
                         for _, _, transforms in samples(model, action, args.dt))
            print(f"{label}  鞠躬时夹爪最低点 {lowest * 1000:+.1f} mm")
        return 0

    bad = []
    files = sorted(p for p in config.MOTIONS_DIR.glob("*.json") if not p.name.startswith("_"))
    if not files:
        ap.error(f"动作目录为空：{config.MOTIONS_DIR}")
    for path in files:
        act = library.Action(json.loads(path.read_text(encoding="utf-8")), path)
        n = max(1, math.ceil(act.total / args.dt))
        worst = (np.inf, 0.0, None)          # (世界 y, t, joints)
        worst_grip = (np.inf, 0.0)
        low = 0
        for t, joints, Tmap in samples(model, act, args.dt):
            y = model.extremes(Tmap) + offset
            yg = model.extremes(Tmap, GRIPPER_LINKS) + offset
            if y < args.min_clearance:
                low += 1
            if y < worst[0]:
                worst = (y, t, joints)
            if yg < worst_grip[0]:
                worst_grip = (yg, t)
        pct = low / n * 100
        flag = "" if not low else f"  ← {pct:.0f}% 的帧低于 {args.min_clearance * 1000:.0f}mm"
        if low:
            bad.append(act.name)
        if not args.quiet:
            print(
                f"{act.name:16} {act.total:5.1f}s  夹爪最低 {worst_grip[0] * 1000:7.1f}mm"
                f" @ t={worst_grip[1]:5.2f}s   整机最低 {worst[0] * 1000:7.1f}mm{flag}"
            )
            if low:
                print(f"{'':16} 那一帧 joints = {[round(v, 1) for v in worst[2]]}")

    print()
    if bad:
        print(f"有 {len(bad)} 个动作低于设定的整机间隙阈值：{', '.join(bad)}")
        return 1
    print("所有动作的采样点均满足模型间隙要求")
    return 0


if __name__ == "__main__":
    sys.exit(main())
