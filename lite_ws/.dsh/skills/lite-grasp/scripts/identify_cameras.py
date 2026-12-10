#!/usr/bin/python3
"""腕相机自主识别：把“哪台相机在左/右”交给 dsh 现场判定，不在代码里写死。

流程（dsh 自己驱动，脚本只做“列设备 / 抓帧 / 比差异 / 写映射”）：

    identify_cameras.py list
    identify_cameras.py snap before
    #   动一条臂（建议只转腕，0.2~0.3 rad），等 2~3 s
    identify_cameras.py snap after
    identify_cameras.py diff before after          # 变化最大的那台 = 该臂上的相机
    #   换另一条臂重复 snap/diff
    identify_cameras.py write --left <dev> --right <dev>

判据：相机装在夹爪上 ⇒ 只动一条臂时，装在该臂上的相机整幅画面都在变，另一台
只会因为“看到这条臂”而小幅变化。用“变暗/位移像素占比”比较，不猜端口、不看序号。

默认输出到 <LITE_GRASP_OUT>/camera_id/<tag>/；映射写到
LITE_CAMERA_JSON（默认 ~/.calib/cameras.json）的 {"wrist": {"left": ..., "right": ...}}。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from lite_grasp_agent import paths  # noqa: E402

BY_PATH = Path(os.environ.get("LITE_V4L_BY_PATH", "/dev/v4l/by-path"))
CAMERA_JSON = Path(os.environ.get("LITE_CAMERA_JSON",
                                  os.path.expanduser("~/.calib/cameras.json")))


def _node_name(dev: Path) -> str:
    node = os.path.basename(os.path.realpath(dev))
    try:
        return Path(f"/sys/class/video4linux/{node}/name").read_text().strip()
    except OSError:
        return ""


def candidates() -> list:
    """所有可抓帧的 by-path 节点（video-index0），带设备名。"""
    out = []
    for d in sorted(BY_PATH.glob("*video-index0")):
        node = os.path.basename(os.path.realpath(d))
        out.append({"index": len(out), "dev": str(d), "node": node,
                    "name": _node_name(d)})
    return out


def _open(dev: str, width: int, height: int):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    for fourcc in ("MJPG", "YUYV"):
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        ok, frame = cap.read()
        if ok and frame is not None:
            return cap
    cap.release()
    return None


def grab(dev: str, width: int = 1280, height: int = 720, warm: int = 10):
    """抓一帧；MJPG 取不到就退 YUYV。不依赖任何标定。"""
    cap = _open(dev, width, height)
    if cap is None:
        return None
    frame = None
    for _ in range(warm):
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    return frame


def cmd_list(args):
    cs = candidates()
    print(json.dumps({"ok": True, "by_path": str(BY_PATH), "count": len(cs),
                      "cameras": cs}, ensure_ascii=False, indent=2))
    return 0


def cmd_snap(args):
    d = (Path(args.out) if args.out else paths.out_dir() / "camera_id") / args.tag
    d.mkdir(parents=True, exist_ok=True)
    rec = {"tag": args.tag, "at": time.strftime("%F %T"), "cameras": []}
    for c in candidates():
        img = grab(c["dev"], args.width, args.height)
        name = f"{c['index']}_{c['node']}.jpg"
        if img is None:
            rec["cameras"].append({**c, "ok": False, "error": "开流/取帧失败"})
            continue
        path = d / name
        cv2.imwrite(str(path), img)
        rec["cameras"].append({**c, "ok": True, "image": str(path),
                               "size": [int(img.shape[1]), int(img.shape[0])]})
    (d / "index.json").write_text(json.dumps(rec, ensure_ascii=False, indent=2))
    print(json.dumps({"ok": True, "dir": str(d), "cameras": rec["cameras"]},
                     ensure_ascii=False))
    return 0


def _changed_frac(a: np.ndarray, b: np.ndarray, thresh: int = 12) -> float:
    if a.shape != b.shape:
        b = cv2.resize(b, (a.shape[1], a.shape[0]))
    ga, gb = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)
    ga, gb = cv2.GaussianBlur(ga, (5, 5), 0), cv2.GaussianBlur(gb, (5, 5), 0)
    return float(np.mean(cv2.absdiff(ga, gb) > thresh))


def cmd_diff(args):
    base = Path(args.out) if args.out else paths.out_dir() / "camera_id"
    da, db = base / args.before, base / args.after
    rows = []
    for img_a in sorted(da.glob("*.jpg")):
        img_b = db / img_a.name
        if not img_b.exists():
            continue
        a = cv2.imread(str(img_a))
        b = cv2.imread(str(img_b))
        if a is None or b is None:
            continue
        rows.append({"image": img_a.name,
                     "changed_frac": round(_changed_frac(a, b), 4)})
    rows.sort(key=lambda r: -r["changed_frac"])
    print(json.dumps({"ok": bool(rows), "before": str(da), "after": str(db),
                      "ranked": rows,
                      "note": "变化最大的那台就是本次动过的那条臂上的相机"},
                     ensure_ascii=False, indent=2))
    return 0 if rows else 1


def cmd_write(args):
    cfg = {}
    if CAMERA_JSON.exists():
        try:
            cfg = json.loads(CAMERA_JSON.read_text())
        except Exception:  # noqa: BLE001
            cfg = {}
    wrist = cfg.setdefault("wrist", {})
    if args.left:
        wrist["left"] = args.left
    if args.right:
        wrist["right"] = args.right
    CAMERA_JSON.parent.mkdir(parents=True, exist_ok=True)
    CAMERA_JSON.write_text(json.dumps(cfg, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({"ok": True, "file": str(CAMERA_JSON), "wrist": wrist,
                      "note": "已写入；下次 grab_wrist() 直接生效"},
                     ensure_ascii=False, indent=2))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="腕相机自主识别（给 dsh 驱动）")
    ap.add_argument("--out", help="抓帧/比对的输出目录（默认 <out>/camera_id）")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="列出 by-path 候选 + 设备名")

    s = sub.add_parser("snap", help="给每个候选抓一帧")
    s.add_argument("tag")
    s.add_argument("--width", type=int, default=1280)
    s.add_argument("--height", type=int, default=720)

    d = sub.add_parser("diff", help="比对两个 tag，输出变化占比排名")
    d.add_argument("before")
    d.add_argument("after")

    w = sub.add_parser("write", help="写入 ~/.calib/cameras.json")
    w.add_argument("--left", required=True)
    w.add_argument("--right", required=True)

    args = ap.parse_args(argv)
    return {"list": cmd_list, "snap": cmd_snap,
            "diff": cmd_diff, "write": cmd_write}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
