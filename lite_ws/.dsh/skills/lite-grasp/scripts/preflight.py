#!/usr/bin/python3
"""开工闸门（lite-grasp SKILL §0.-1 / lite-camera-calibration §0.5）。

**本文件不设任何默认 domain。** 域只来自：
  ① 环境变量 ROS_DOMAIN_ID（用户显式 export 的值）；
  ② 若 ① 为空：把 LITE_ROS_DOMAIN_ID 仅当**候选值**预填进弹窗，仍必须由用户点确认；
  ③ 无 GUI / 无 zenity：只打印提示并退出，**不得默认继续**。

子命令：
  domain [--no-gui] [--domain N] [--fresh]  解析并确认 domain（打印到 stdout）
         --domain 只给自动化用，必须同时设 LITE_PREFLIGHT_AUTOMATION=1；
         dsh 会话必须由用户确认（export ROS_DOMAIN_ID 或 zenity 弹窗）。
  calib  [--no-gui] [--keep-existing]
                                   跑 §0.5 八项检查（只读），不通过时弹窗三选一
  can    [--no-bring]              ③ CAN 总线检查（can0/can1 存在+UP+1M），没 UP 就拉起
  ensure [--no-gui] [--domain N] [--fresh]  以上都做，写 $LITE_GRASP_OUT/preflight.json，打印 domain
  check  [--phase down]            校验 preflight.json 是否可用于本次启动
  status                           打印 preflight.json

退出码：
  0 ok / 2 标定不通过（或用户选择结束） / 3 domain 不通过 / 4 没有有效的 preflight
  6 CAN 总线拉不起来（can0/can1 不存在或 UP 不了）
"""
import json
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

def _find_ws(start):
    """从 start 往上找含 `src/`+`install/` 的目录（与 lite_grasp_agent/paths.py 同一判据）。"""
    d = os.path.abspath(start)
    while True:
        if os.path.isdir(os.path.join(d, "src")) and os.path.isdir(os.path.join(d, "install")):
            return d
        nd = os.path.dirname(d)
        if nd == d:
            return None
        d = nd


# 路径推导（**新会话没有任何 LITE_* 环境变量时也必须自洽**）：
#   · 本文件在 `<skill>/scripts/` 下，上一级就是 skill 根；
#   · 工作区根靠"向上找 src/+install/"推导，不能拿 skill 根当工作区
#     （否则 PKG 会拼成 `<skill>/.dsh/skills/lite-grasp`，手眼 JSON 必然找不到 ——
#      这正是"新对话一开就说没有标定数据"的原因）。
_HERE = os.path.dirname(os.path.abspath(__file__))
_SKILL = os.path.dirname(_HERE)
if not (os.path.isdir(os.path.join(_SKILL, "config"))
        or os.path.isfile(os.path.join(_SKILL, "SKILL.md"))):
    _SKILL = None
WS = (os.environ.get("LITE_WS")
      or _find_ws(_SKILL or _HERE)
      or _SKILL
      or os.path.dirname(_HERE))
PKG = (os.environ.get("LITE_GRASP_PKG")
       or _SKILL
       or os.path.join(WS, ".dsh/skills/lite-grasp"))
OUT = os.environ.get("LITE_GRASP_OUT", os.path.join(WS, "grasp_runs"))
HANDEYE = os.environ.get("LITE_HANDEYE_JSON",
                         os.path.join(PKG, "config/wrist_camera_handeye.json"))


def _pick_urdf():
    """URDF 路径：`LITE_URDF` 显式优先；否则按候选挑第一个存在的。

    候选表只在 `lite_grasp_agent/paths.py` 维护一处；URDF 的交付位置会变，
    写死一条会让 §0.5 的 #5/#6 误判失败（INC-33）。包不可导入时按文件名兜底。
    """
    v = os.environ.get("LITE_URDF")
    if v:
        return v
    rels = ()
    try:
        if PKG not in sys.path:
            sys.path.insert(0, PKG)
        from lite_grasp_agent.paths import URDF_REL_CANDIDATES
        rels = tuple(URDF_REL_CANDIDATES)
    except Exception:  # noqa: BLE001  包不可导入：仍要能给检查一个路径
        pass
    for rel in rels:
        cand = os.path.join(WS, rel)
        if os.path.exists(cand):
            return cand
    import glob
    hits = sorted(glob.glob(os.path.join(WS, "src", "**", "lite_000_asm.urdf"),
                            recursive=True))
    if hits:
        return hits[0]
    return os.path.join(WS, rels[0] if rels else
                        "src/Lite_IK_node/config/model/lite_000_asm.urdf")


URDF = _pick_urdf()
ARCHIVE = os.environ.get("LITE_CALIB_ARCHIVE", "")
CALIB_ROOT = os.environ.get("LITE_CALIB_ROOT", os.path.expanduser("~/.calib"))
INDEX = os.environ.get("LITE_CALIB_INDEX", os.path.join(CALIB_ROOT, "INDEX.md"))
PF = os.environ.get("LITE_PREFLIGHT_FILE") or os.path.join(OUT, "preflight.json")
CAN_IFACES = [s for s in os.environ.get("LITE_CAN_IFACES", "can0 can1").split() if s]
CAN_BITRATE = os.environ.get("LITE_CAN_BITRATE", "1000000")


def boot_id():
    try:
        return open("/proc/sys/kernel/random/boot_id").read().strip()
    except Exception:  # noqa: BLE001
        return "unknown"


def jprint(obj):
    print(json.dumps(obj, ensure_ascii=False))


def running_node_domains():
    """在跑 lite 节点的 domain（与 run_grab_flow.sh 原闸门同一套判定）。"""
    pat = ("ros2_control_node|lite_move_controller|bridge_node|"
           "realsense2_camera_node|lite_bringup|motion_service|motion_server")
    doms = set()
    try:
        out = subprocess.run(["ps", "-eo", "pid=,args="], capture_output=True,
                             text=True, timeout=10).stdout
    except Exception:  # noqa: BLE001
        return doms
    for line in out.splitlines():
        if "grep" in line or not any(p in line for p in pat.split("|")):
            continue
        pid = line.split(None, 1)[0]
        d = None
        try:
            env = open(f"/proc/{pid}/environ", "rb").read().split(b"\0")
            for kv in env:
                if kv.startswith(b"ROS_DOMAIN_ID="):
                    d = kv.split(b"=", 1)[1].decode().strip()
                    break
        except Exception:  # noqa: BLE001
            pass
        doms.add(d if d else "0")     # 读到节点却读不到域：按 ROS 默认 0 处理，不能漏检
    return doms


def has_gui():
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        return False
    return subprocess.run(["which", "zenity"], capture_output=True).returncode == 0


# ---------------------------------------------------------------- ③ CAN 总线
# can0/can1 变成 DOWN（适配器重新枚举后 link 状态归零），桥拿不到电机，
# 表现为 stack.up() -> joints_ready=false、/joint_states 无数据。README 里的标准做法是
# `sudo ip link set canN up type can bitrate 1000000`。这里把它做成闸门的一部分：
#   1) 先读 sysfs/`ip -details` 判存在/UP/bitrate（只读、每次几条命令，快）；
#   2) 没 UP 就**自动拉起**：先 `sudo -n`（有 NOPASSWD 时静默），否则 `pkexec`
#      （GUI 会话下的 polkit 授权框，需要用户点一次）；
#   3) 拉不起来 -> exit 6，不启动（§0.-1 的同一套哲学：不默认继续）。
#   `down` 不走这条闸门：收工永远允许。


def _ip_bin():
    for p in ("/usr/sbin/ip", "/sbin/ip", "/usr/bin/ip"):
        if os.path.exists(p):
            return p
    return "ip"


def can_iface_state(iface):
    """只读探测单个 CAN 接口：{iface, exists, up, state, bitrate}。"""
    st = {"iface": iface, "exists": False, "up": False, "state": None, "bitrate": None}
    base = f"/sys/class/net/{iface}"
    if not os.path.isdir(base):
        return st
    st["exists"] = True
    try:
        flags = int(open(os.path.join(base, "flags")).read().strip(), 16)
        st["up"] = bool(flags & 0x1)                       # IFF_UP
    except Exception:  # noqa: BLE001
        pass
    try:
        out = subprocess.run([_ip_bin(), "-details", "link", "show", iface],
                             capture_output=True, text=True, timeout=8).stdout
        for ln in out.splitlines():
            if "can state" in ln:
                st["state"] = ln.split("can state", 1)[1].strip().split()[0]
            if "bitrate" in ln:
                for tok in ln.replace("(", " ").replace(")", " ").split():
                    if tok.isdigit() and len(tok) >= 4:
                        st["bitrate"] = tok
                        break
    except Exception:  # noqa: BLE001
        pass
    return st


def _can_bring_up(iface):
    """尽力拉起一个 CAN 接口；返回 (ok, how, err)。"""
    cmd = [_ip_bin(), "link", "set", iface, "up", "type", "can",
           "bitrate", str(CAN_BITRATE)]
    err1 = None
    try:
        if subprocess.run(["sudo", "-n", "true"], capture_output=True,
                          timeout=8).returncode == 0:
            r = subprocess.run(["sudo", "-n"] + cmd, capture_output=True,
                               text=True, timeout=40)
            if r.returncode == 0:
                return True, "sudo -n", None
            err1 = (r.stderr or r.stdout).strip()
        else:
            err1 = "sudo 需要密码（无 NOPASSWD）"
    except Exception as exc:  # noqa: BLE001
        err1 = f"{type(exc).__name__}: {exc}"
    if has_gui() and os.environ.get("LITE_PREFLIGHT_NO_GUI") != "1":
        try:
            r = subprocess.run(["pkexec"] + cmd, capture_output=True,
                               text=True, timeout=240)
            if r.returncode == 0:
                return True, "pkexec", None
            return False, "pkexec", (r.stderr or r.stdout).strip() or "授权被拒"
        except Exception as exc:  # noqa: BLE001
            return False, "pkexec", f"{type(exc).__name__}: {exc}"
    return False, None, err1


def can_ensure(bring_up=True):
    """③ CAN 闸门：can0/can1 存在 + UP + bitrate=1M；没 UP 就拉起。"""
    items = []
    for iface in CAN_IFACES:
        st = can_iface_state(iface)
        how, err = None, None
        if st["exists"] and not st["up"] and bring_up:
            good, how, err = _can_bring_up(iface)
            if not good:
                st["error"] = err
            st = can_iface_state(iface)
        ok = (bool(st["exists"]) and bool(st["up"])
              and (st["bitrate"] in (None, str(CAN_BITRATE)))
              and st["state"] != "STOPPED")
        st.update({"ok": ok, "brought_up_by": how})
        if err and not ok:
            st["error"] = err
        if not ok and not st["exists"]:
            st["hint"] = f"/sys/class/net/{iface} 不存在：USB-CAN 适配器没枚举（查 usb/接线）"
        elif not ok:
            st["hint"] = (f"sudo ip link set {iface} up type can bitrate {CAN_BITRATE}"
                          "（README 步骤；需要 root/密码）")
        items.append(st)
    return {"ok": all(it["ok"] for it in items), "items": items,
            "bitrate": str(CAN_BITRATE), "ifaces": list(CAN_IFACES)}



def ask_domain(cands, no_gui):
    """把候选值**回显**给用户，由用户确认；返回值语义=用户确认。"""
    text = "本机 ROS_DOMAIN_ID（留空=未设置，必须由你确认）："
    cand = ""
    for c in cands:
        if c and c.isdigit():
            cand = c
            break
    hint = f"候选值：{cand or '无'}（候选≠确认，可改）"
    if no_gui or not has_gui():
        print("[preflight] 无图形界面/--no-gui：必须显式给出 domain，不得默认继续。\n"
              f"  {text}\n  {hint}\n  有 GUI 时弹窗确认；自动化才允许 --domain <N> + LITE_PREFLIGHT_AUTOMATION=1。",
              file=sys.stderr)
        return None
    r = subprocess.run(["zenity", "--entry", "--title", "ROS domain（必须由你确认）",
                        "--text", f"{text}\n{hint}", "--entry-text", cand],
                       capture_output=True, text=True)
    if r.returncode != 0:
        return None
    val = (r.stdout or "").strip()
    return val if val.isdigit() else None


def reuse_ok(phase="normal"):
    """本次开机已确认过、且与当前环境不冲突 → 直接复用（不再重复弹窗）。"""
    pf = load_pf()
    if not pf or pf.get("boot_id") != boot_id():
        return None
    env = os.environ.get("ROS_DOMAIN_ID", "")
    if env and str(pf.get("domain")) != env:
        return None
    c = pf.get("calib") or {}
    if phase != "down" and not (c.get("ok") or c.get("override")):
        return None
    return pf


def resolve_domain(args, no_gui, cli_domain=None, phase="normal", fresh=False):
    pf = None if fresh else reuse_ok(phase)
    if pf is not None:
        return pf["domain"], "preflight(reuse)"
    cands = [os.environ.get("ROS_DOMAIN_ID", ""), os.environ.get("LITE_ROS_DOMAIN_ID", "")]
    dom = None
    src = None
    if cli_domain and cli_domain.isdigit():
        dom, src = cli_domain, "cli"            # 供自动化/测试；**不是**用户确认（SKILL §0.-1）
        print("[preflight] 警告：domain 由 --domain 自填（source=cli），不是用户确认；"
              "dsh 会话禁止这样用，记录会写 confirmed_by=automation。", file=sys.stderr)
    elif cands[0].isdigit():
        # 环境里已有显式值：按“用户已显式给出”使用（不弹窗，但会打印出来）
        dom, src = cands[0], "env:ROS_DOMAIN_ID"
    else:
        dom = ask_domain(cands, no_gui)
        src = "zenity" if dom else None
    if dom is None:
        print("[preflight] domain 未确认（§0.-1）：拒绝继续。", file=sys.stderr)
        return None, None
    run = running_node_domains()
    if len(run) > 1:
        print(f"[preflight] 拒绝：在跑节点分属多个 domain（{sorted(run)}）。", file=sys.stderr)
        return None, None
    if run and dom not in run:
        print(f"[preflight] 拒绝：在跑节点 domain={sorted(run)}，与确认值 {dom} 不一致。",
              file=sys.stderr)
        return None, None
    return dom, src


def _rot_rpy_deg(r):
    return [v * 180.0 / 3.141592653589793 for v in r]


def calib_check():
    """返回 (ok, items, reasons)。items 里每项含 name/ok/detail。"""
    items, reasons = [], []

    def add(name, ok, detail):
        items.append({"name": name, "ok": bool(ok), "detail": detail})
        if not ok:
            reasons.append(f"{name}: {detail}")

    # 1 文件存在且可解析
    data = None
    try:
        data = json.load(open(HANDEYE))
        add("1 手眼 JSON 可解析", True, HANDEYE)
    except Exception as exc:  # noqa: BLE001
        add("1 手眼 JSON 可解析", False, f"{HANDEYE}: {exc}")
        return False, items, reasons

    # 2/3/4 内参
    for arm in ("left", "right"):
        d = (data.get(arm) or {})
        intr = d.get("intrinsics") or {}
        fx, fy = float(intr.get("fx") or 0), float(intr.get("fy") or 0)
        cx, cy = float(intr.get("cx") or 0), float(intr.get("cy") or 0)
        wh = intr.get("resolution") or [0, 0]
        D = intr.get("D") or []
        ok2 = fx > 0 and fy > 0 and cx > 0 and cy > 0 and list(wh) == [1280, 720] and len(D) >= 5
        add(f"2 {arm} 内参/分辨率/D", ok2,
            f"fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} res={wh} D={len(D)}")
        placeholder = 515 <= fx <= 545 and abs(cx - 639.5) <= 2.0
        add(f"3 {arm} 非占位内参", not placeholder,
            "fx≈530/cx≈639.5 视为未标定" if placeholder else f"fx={fx:.1f}")
        rms = float(intr.get("rms_px") or 99)
        add(f"4 {arm} rms≤3px", rms <= 3.0, f"rms={rms:.2f}px")

    # 5 URDF 腕相机外参一致
    try:
        root = ET.parse(URDF).getroot()
        joints = {j.get("name"): j for j in root.findall("joint")}
        for arm in ("left", "right"):
            j = joints.get(f"{arm}_wrist_camera_joint")
            if j is None:
                add(f"5 {arm} URDF 腕相机 joint", False, "URDF 里没有该 joint")
                continue
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz") or "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()]
            tj = (data.get(arm) or {}).get("translation_m") or [9, 9, 9]
            rj = (data.get(arm) or {}).get("rpy_rad") or [9, 9, 9]
            dt = max(abs(a - b) for a, b in zip(xyz, tj)) * 1000
            dr = max(abs(a - b) for a, b in zip(_rot_rpy_deg(rpy), _rot_rpy_deg(rj)))
            add(f"5 {arm} URDF↔JSON 外参", dt <= 5 and dr <= 2,
                f"Δxyz={dt:.2f}mm Δrpy={dr:.2f}°")
    except Exception as exc:  # noqa: BLE001
        add("5 URDF 可解析", False, f"{URDF}: {exc}")

    # 6 头相机 joint + HEAD_OPTICAL_OFFSET
    try:
        root = ET.parse(URDF).getroot()
        names = {j.get("name") for j in root.findall("joint")}
        add("6 头相机 joint", "head_camera_joint" in names, "head_camera_joint 存在")
        perc = open(os.path.join(PKG, "lite_grasp_agent/perception.py")).read()
        off_set = "HEAD_OPTICAL_OFFSET = None" not in perc
        review = os.path.join(CALIB_ROOT, "head_calibration.json")
        reviewed, applied = False, None
        if os.path.exists(review):
            try:
                hd = json.load(open(review))
                reviewed = bool(hd.get("reviewed")) and bool(hd.get("rgb_optical_offset_m"))
                applied = hd.get("applied_in_pipeline")
            except Exception:  # noqa: BLE001
                reviewed = False
        # 裁定（抓取 skill reference §4 #8 / §5.1）：抓取管线用 None；若设成非 None，
        # 必须有 reviewed 记录且未被标记 applied_in_pipeline=false。
        if not off_set:
            ok6 = True
            detail6 = (f"offset=None（§4 #8 现场结论：头 z 以腕链三角化为准；"
                       f"head_calibration reviewed={reviewed}, applied_in_pipeline={applied}）")
        else:
            ok6 = bool(reviewed) and applied is not False
            detail6 = f"offset=set, reviewed={reviewed}, applied_in_pipeline={applied}"
        add("6 HEAD_OPTICAL_OFFSET", ok6, detail6)
    except Exception as exc:  # noqa: BLE001
        add("6 头相机 joint", False, f"{exc}")

    # 7 标定存档 + INDEX + 时间
    import glob
    arch = ARCHIVE or ""
    if not arch:
        # 权威位置：标定 skill 的 ~/.calib（LITE_CALIB_ROOT）；旧工作区位置仅作兼容
        pats = [os.path.join(CALIB_ROOT, "dsh_calib_*", "final_extrinsics.json"),
                os.path.join(WS, "dsh_calib_*", "final_extrinsics.json")]
        cands = []
        for pat in pats:
            cands += glob.glob(pat)
        cands.sort(key=os.path.getmtime)
        arch = cands[-1] if cands else ""
    add("7 标定存档", bool(arch),
        arch or (f"{CALIB_ROOT}/dsh_calib_*/final_extrinsics.json 不存在"
                 f"（兼容旧位置 {WS}/dsh_calib_*/ 也没有）"))
    idx = INDEX
    if not os.path.exists(idx):
        legacy = os.path.join(WS, "calib_results/INDEX.md")
        if os.path.exists(legacy):
            idx = legacy
    add("7 跨次索引 INDEX", os.path.exists(idx), idx)
    if arch and os.path.exists(URDF):
        newer = os.path.getmtime(arch) >= os.path.getmtime(URDF)
        add("7 存档晚于 URDF/相机改动", newer,
            f"archive={time.strftime('%F %T', time.localtime(os.path.getmtime(arch)))} "
            f"urdf={time.strftime('%F %T', time.localtime(os.path.getmtime(URDF)))}")

    # 8 交叉复核（推荐项，不阻断）
    items.append({"name": "8 头/腕交叉复核", "ok": None,
                  "detail": "推荐项，需人工/腕链三角化复核，未自动判定"})

    ok = all(it["ok"] for it in items if it["ok"] is not None)
    return ok, items, reasons


def ask_calib_choice(prompt):
    """§0.5 三选一：去标定 / 用现有内参继续 / 结束。

    用 `--list --radiolist`（exit 0 = 选中，1 = 取消/关闭），保证“用现有内参继续”
    在 GUI 上可选，而不是只能靠 CLI `--keep-existing`（INC-31）。
    """
    r = subprocess.run(
        ["zenity", "--list", "--radiolist", "--hide-header",
         "--title", "标定数据检查（§0.5）",
         "--text", prompt + "\n\n选一种处理方式：",
         "--column", "", "--column", "处理方式",
         "TRUE", "去标定（先跑 lite-camera-calibration）",
         "FALSE", "用现有内参继续（override）",
         "FALSE", "结束（不抓取）",
         "--print-column=2"],
        capture_output=True, text=True)
    if r.returncode != 0:
        return None
    out = (r.stdout or "").strip()
    if "去标定" in out:
        return "goto-calib"
    if "现有" in out:
        return "existing-forced"
    return None


def calib_handoff(reasons, items=None):
    """标定不通过时**唯一**的交接出口：打印“按标定 skill 执行”+ next 字段，返回 5。

    `calib` 与 `ensure` 两个子命令共用，退出码与 `next` 字段保持一致（INC-31）。
    """
    print("[preflight] 需要先标定：按 lite-camera-calibration skill 执行"
          "（calib_env_check → calib_capture → calib_solve/verify → calib_apply），"
          "完成后重跑 scripts/preflight.sh ensure。", file=sys.stderr)
    payload = {"ok": False, "stage": "calib", "reasons": reasons,
               "next": "lite-camera-calibration"}
    if items is not None:
        payload["items"] = items
    print(json.dumps(payload, ensure_ascii=False), file=sys.stderr)
    return 5


def calib_gate(no_gui, keep_existing=False):
    """§0.5 不通过时的唯一出路：让用户确认是否**先按标定 skill 标定**。

    返回 override：
      existing-ok      通过
      goto-calib       用户选择“先标定” → 调用方 calib_handoff() + exit 5
      existing-forced  用户选择“用现有内参继续”（弹窗第三项或 --keep-existing）
      ask-user         无 GUI：打印同样提示，等用户显式回复
      None             用户选择“否/结束”
    """
    ok, items, reasons = calib_check()
    if ok:
        return ok, items, reasons, "existing-ok"
    if keep_existing:
        return False, items, reasons, "existing-forced"
    reason = "；".join(reasons[:4])
    prompt = (f"本机没有可用的相机内外参（原因：{reason}）。\n"
              "是否现在运行标定 skill（lite-camera-calibration）先标定？")
    if no_gui or not has_gui():
        print(f"[preflight] 标定数据检查不通过（§0.5）:\n  " + "\n  ".join(reasons) +
              f"\n  {prompt}\n  无 GUI：请显式回复 yes/no（不默认继续；yes=按标定 skill 标定）。",
              file=sys.stderr)
        return False, items, reasons, "ask-user"
    return False, items, reasons, ask_calib_choice(prompt)


def write_pf(dom, src, calib_ok, items, override, can=None):
    os.makedirs(OUT, exist_ok=True)
    # confirmed_by 必须反映真实来源，不能无条件写 "user"。
    #   zenity（用户弹窗填的）    -> user
    #   env:ROS_DOMAIN_ID（用户 export）-> user-env
    #   cli（--domain 自填，给自动化） -> automation（SKILL §0.-1 视为违规，见文档）
    _by = {"zenity": "user", "env:ROS_DOMAIN_ID": "user-env"}.get(src, "automation")
    data = {
        "boot_id": boot_id(),
        "at": time.strftime("%F %T"),
        "domain": int(dom),
        "domain_source": src,
        "confirmed_by": _by,
        "confirmed_by_user": _by.startswith("user"),
        "calib": {"ok": bool(calib_ok), "items": items,
                  "override": override, "checked_at": time.strftime("%F %T")},
    }
    if can is not None:
        data["can"] = {"ok": bool(can.get("ok")), "bitrate": can.get("bitrate"),
                       "items": can.get("items"), "checked_at": time.strftime("%F %T")}
    with open(PF, "w") as f:
        json.dump(data, f, ensure_ascii=False, indent=1)
    return data


def load_pf():
    try:
        return json.load(open(PF))
    except Exception:  # noqa: BLE001
        return None


def cmd_check(phase):
    pf = load_pf()
    if not pf or pf.get("boot_id") != boot_id():
        print("[preflight] 没有本机本次开机的 preflight.json：先跑 scripts/preflight.sh ensure",
              file=sys.stderr)
        return 4
    dom = str(pf.get("domain"))
    env = os.environ.get("ROS_DOMAIN_ID", "")
    if env and env != dom:
        print(f"[preflight] preflight.json domain={dom} 与 ROS_DOMAIN_ID={env} 不一致："
              "重新跑 ensure 确认。", file=sys.stderr)
        return 4
    c = pf.get("calib") or {}
    if phase != "down" and not (c.get("ok") or c.get("override")):
        print("[preflight] 标定检查未通过且无用户 override：拒绝启动（§0.5）。", file=sys.stderr)
        return 4
    print(dom)
    return 0


def main(argv):
    if len(argv) < 2 or argv[1] in ("-h", "--help"):
        print(__doc__)
        return 0
    cmd = argv[1]
    args = argv[2:]
    no_gui = ("--no-gui" in args) or os.environ.get("LITE_PREFLIGHT_NO_GUI") == "1"
    if no_gui:
        os.environ["LITE_PREFLIGHT_NO_GUI"] = "1"      # 也让 CAN 拉起不弹 pkexec
    keep = "--keep-existing" in args
    cli_domain = None
    if "--domain" in args:
        i = args.index("--domain")
        cli_domain = args[i + 1] if i + 1 < len(args) else None
    # 用户要求：--domain 不得被 dsh 会话用来绕过用户确认。
    # 只允许自动化（显式 LITE_PREFLIGHT_AUTOMATION=1）使用；否则一律拒绝。
    if cli_domain is not None and os.environ.get("LITE_PREFLIGHT_AUTOMATION") != "1":
        print("[preflight] 拒绝：--domain 只允许自动化使用（必须同时设 "
              "LITE_PREFLIGHT_AUTOMATION=1）。\n"
              "  dsh 会话必须由用户确认 domain：让用户 export ROS_DOMAIN_ID，"
              "或走 zenity 弹窗（SKILL §0.-1 ①）。", file=sys.stderr)
        return 3
    fresh = "--fresh" in args
    phase = "normal"
    if "--phase" in args:
        i = args.index("--phase")
        phase = args[i + 1] if i + 1 < len(args) else "normal"

    if cmd == "check":
        return cmd_check(phase)
    if cmd == "status":
        jprint(load_pf())
        return 0
    if cmd in ("domain", "resolve-domain"):
        dom, src = resolve_domain(args, no_gui, cli_domain, phase, fresh)
        if dom is None:
            return 3
        print(dom)
        return 0
    if cmd == "calib":
        ok, items, reasons, override = calib_gate(no_gui, keep)
        if ok:
            jprint({"ok": True, "items": items, "reasons": reasons, "override": override})
            return 0
        if override in ("goto-calib", "ask-user"):
            # 用户选了“先标定”（或无人界面需显式回复）：与 ensure 同一条交接出口
            return calib_handoff(reasons, items)
        jprint({"ok": False, "stage": "calib", "items": items, "reasons": reasons,
                "override": override})
        if override == "existing-forced":
            print("[preflight] 标定检查未通过，但用户选择用现有内参继续"
                  "（override=existing-forced）。", file=sys.stderr)
        else:
            print("[preflight] 标定检查未通过且用户选择结束：拒绝继续（§0.5）。",
                  file=sys.stderr)
        return 4
    if cmd == "can":
        c = can_ensure(bring_up="--no-bring" not in args)
        jprint(c)
        if c["ok"]:
            return 0
        print("[preflight] CAN 总线未就绪（§0.-1③）：can0/can1 必须存在且 UP、bitrate="
              f"{CAN_BITRATE}。见 items[*].hint。", file=sys.stderr)
        return 6
    if cmd == "ensure":
        pf = reuse_ok(phase)
        if pf is not None:
            c = can_ensure(bring_up=True)
            if not c["ok"]:
                print(json.dumps({"ok": False, "stage": "can", "domain": pf["domain"],
                                  "items": c["items"]}, ensure_ascii=False), file=sys.stderr)
                print("[preflight] CAN 总线拉不起来，拒绝启动（§0.-1③）。", file=sys.stderr)
                return 6
            print(pf["domain"])
            return 0
        # 先查标定、再解析 domain：标定不通过时要立刻给出“先标定”的选项，
        # 而不是先被 domain 闸门（exit 3）挡住（新机器上 domain 往往也还没设）（INC-31）。
        ok, items, reasons, override = calib_gate(no_gui, keep)
        if override is None:
            print(json.dumps({"ok": False, "stage": "calib", "reasons": reasons},
                             ensure_ascii=False), file=sys.stderr)
            print("[preflight] 标定检查未通过且用户选择结束：拒绝启动（§0.5）。",
                  file=sys.stderr)
            return 4
        if override in ("goto-calib", "ask-user"):
            return calib_handoff(reasons)
        dom, src = resolve_domain(args, no_gui, cli_domain, phase, fresh)
        if dom is None:
            return 3
        c = can_ensure(bring_up=True)
        if not c["ok"]:
            print(json.dumps({"ok": False, "stage": "can", "domain": dom,
                              "items": c["items"]}, ensure_ascii=False), file=sys.stderr)
            print("[preflight] CAN 总线拉不起来，拒绝启动（§0.-1③）。", file=sys.stderr)
            return 6
        write_pf(dom, src, ok, items, override, can=c)
        if not ok:
            print(f"[preflight] 标定检查未通过，但用户选择 override={override}", file=sys.stderr)
        print(dom)
        return 0
    print(f"未知子命令 {cmd}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
