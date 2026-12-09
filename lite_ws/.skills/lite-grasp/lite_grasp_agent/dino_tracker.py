"""DINOv3 板端跟踪客户端（/userdata/x5_demo/x5_dino_rtsp）。

为什么需要它：腕相机上做像素级模板匹配时，目标一移动就容易误匹配到均匀背景或夹爪自身
（实测 y- 方向给出 −220 px 的假位移）。DINO 用语义特征跟踪，score 稳定在 0.8+，
不会漂；代价是网格分辨率粗（20x20，每格 64x36 px），所以用它做**粗定位**。

板端实测（RK3588 BPU）：
  * 推理 ~105 ms，整链路 7.9 fps
  * 锁定 query 后，臂移动 120 mm，argmax 始终跟着目标
  * 亚网格抛物线插值后定位精度 ~8~16 px

⚠️ 它**独占**腕相机设备，所以运行期间不能再 `wrist_freeze` 拍图。
"""
from __future__ import annotations

import os
import socket
import subprocess
import time
from pathlib import Path

# DINO 资产**已收进 agent 包**（dino/ 子目录），换平台只需拷整个包。
# 仍允许用环境变量指到别处（例如板端另有共享目录时）。
DEMO_DIR = Path(os.environ.get("LITE_DINO_DIR", str(Path(__file__).resolve().parent / "dino")))
BIN = Path(os.environ.get("LITE_DINO_BIN", str(DEMO_DIR / "x5_dino_rtsp")))
CFG = Path(os.environ.get("LITE_DINO_CFG", str(DEMO_DIR / "x5_realtime.yaml")))
UDP_PORT = 5598


class DinoTracker:
    def __init__(self, cfg=CFG, bin_path=BIN, udp_port=UDP_PORT, log_path="/tmp/dino_track.log"):
        self.cfg = str(cfg)
        self.bin = str(bin_path)
        self.port = int(udp_port)
        self.log_path = log_path
        self.proc = None
        self.sock = None

    # ---------- 生命周期 ----------
    def start(self, timeout=12.0):
        if self.proc is not None and self.proc.poll() is None:
            return {"ok": True, "already": True}
        if not Path(self.bin).exists():
            return {"ok": False, "reason": f"缺少 {self.bin}（先 bash build.sh）"}
        env = dict(os.environ)
        env["LD_LIBRARY_PATH"] = f"{DEMO_DIR}/runtime:/usr/hobot/lib:" + env.get("LD_LIBRARY_PATH", "")
        logf = open(self.log_path, "w")
        self.proc = subprocess.Popen([self.bin, self.cfg], cwd=str(DEMO_DIR), env=env,
                                     stdout=logf, stderr=subprocess.STDOUT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.bind(("127.0.0.1", self.port))
        except OSError as exc:
            self.stop()
            return {"ok": False, "reason": f"UDP {self.port} 绑定失败: {exc}"}
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.latest(timeout=0.5) is not None:
                return {"ok": True, "pid": self.proc.pid, "startup_s": round(time.time() - t0, 1)}
            if self.proc.poll() is not None:
                return {"ok": False, "reason": "进程退出", "log_tail": self._tail()}
        return {"ok": False, "reason": "启动超时（没有 UDP 输出）", "log_tail": self._tail()}

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=3)
            except Exception:  # noqa: BLE001
                try:
                    self.proc.kill()
                except Exception:  # noqa: BLE001
                    pass
        self.proc = None
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:  # noqa: BLE001
                pass
            self.sock = None

    def _tail(self, n=6):
        try:
            return Path(self.log_path).read_text(errors="ignore").strip().split("\n")[-n:]
        except Exception:  # noqa: BLE001
            return []

    # ---------- 数据 ----------
    def latest(self, timeout=1.0):
        """取最新一帧的跟踪结果（会丢弃积压的旧帧）。"""
        if self.sock is None:
            return None
        self.sock.settimeout(timeout)
        last = None
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                d, _ = self.sock.recvfrom(512)
            except socket.timeout:
                break
            parts = d.decode(errors="ignore").split()
            if len(parts) < 6:
                continue
            try:
                last = {"frame": int(parts[0]), "score": float(parts[1]),
                        "gx": int(parts[2]), "gy": int(parts[3]),
                        "px": float(parts[4]), "py": float(parts[5])}
                if len(parts) >= 8:
                    last["fx"] = float(parts[6])
                    last["fy"] = float(parts[7])
            except ValueError:
                continue
        return last

    def relock(self, gx, gy, settle=0.6):
        """运行时把 query 重新锁定到指定网格（不用重启进程）。"""
        if self.sock is None:
            return {"ok": False, "reason": "未启动"}
        cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            cmd.sendto(f"Q {int(gx)} {int(gy)}".encode(), ("127.0.0.1", self.port + 1))
        finally:
            cmd.close()
        time.sleep(settle)
        return {"ok": True, "gx": int(gx), "gy": int(gy)}

    def uv_to_grid(self, u, v, width=1280, height=720, grid=20):
        gx = max(0, min(grid - 1, int(u / width * grid)))
        gy = max(0, min(grid - 1, int(v / height * grid)))
        return gx, gy
