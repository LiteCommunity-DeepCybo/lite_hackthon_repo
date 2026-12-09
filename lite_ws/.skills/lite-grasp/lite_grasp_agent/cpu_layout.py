#!/usr/bin/python3
"""自适应 CPU 绑核布局（不写死核号）。

技能要跑在多种机器上：S100（6 核 ARM）、x86 混合核（P/E/LP）、开发机……
写死 2,3,4 / 0,1 会出三类问题：核号不存在、角色撞核、把重负载放到隔离核。

本模块**只读拓扑**，不启动/不移动任何东西。给出四类角色：
  control  桥 + 运控（bringup / lite_move_controller）
  motion   运动服务（唯一 50 Hz 发布者）
  camera   头相机（RealSense 1280x720 + 对齐深度）
  flow     流程/IK/识别（run_grab_flow、agent、诊断脚本）

分配原则：
  1. 核池 = cgroup 的 cpuset.cpus.effective ∩ os.sched_getaffinity(0)：
     既尊重 cgroup/isolcpus 隔离核，也尊重手动 taskset；cgroup 读不到就用 affinity；
  2. 快慢分类：topology/core_type（intel_core/intel_atom）> cpu_capacity >
     cpufreq/cpuinfo_max_freq；
  3. 四类角色互不重叠，核数不够才退化共享；
  4. control 避开 CPU 0（IRQ 多）；camera 优先慢核；flow 最多 4 核；
  5. `ros2-shield` 若是真隔离器（不是 `exec "$@"` 空壳），control 交给它，
     不叠加 taskset（避免 cpuset 冲突）；否则用 taskset 把 control 钉到快核。

环境变量（显式给出优先，程序不覆盖）：
  LITE_TASKSET          flow 核（taskset 格式，如 "7,8,9,10"）
  LITE_MOTION_TASKSET   motion 核
  LITE_CAM_CPU          camera 核（历史变量名，单个或多个）
  LITE_CTRL_TASKSET     control 核（空 = 交给 ros2-shield）
  LITE_CPU_RESERVED     额外保留核（如 "5-7"）

用法：
  python3 -m lite_grasp_agent.cpu_layout               # JSON
  python3 -m lite_grasp_agent.cpu_layout --export      # shell export（只填未设置的变量）
  python3 -m lite_grasp_agent.cpu_layout --get motion  # 只取某一角色的核列表
  python3 -m lite_grasp_agent.cpu_layout --summary     # 一行摘要（写日志用）
"""
from __future__ import annotations

import json
import os
import shutil
import sys

_SYS = "/sys/devices/system/cpu"
ROLES = ("control", "motion", "camera", "flow")
_ENV = {
    "control": "LITE_CTRL_TASKSET",
    "motion": "LITE_MOTION_TASKSET",
    "camera": "LITE_CAM_CPU",
    "flow": "LITE_TASKSET",
}


# ------------------------------------------------------------------ 基础读取
def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ""


def parse_cpus(spec):
    """'5-7,9' -> {5,6,7,9}；非法片段忽略。"""
    out = set()
    for part in str(spec or "").replace(" ", "").split(","):
        if not part:
            continue
        try:
            if "-" in part:
                a, b = part.split("-", 1)
                lo, hi = int(a), int(b)
                if hi >= lo:
                    out.update(range(lo, hi + 1))
            else:
                out.add(int(part))
        except ValueError:
            continue
    return out


def _fmt(cpus):
    return ",".join(str(c) for c in sorted(set(cpus)))


def _affinity():
    try:
        return set(os.sched_getaffinity(0))
    except OSError:
        return set(range(os.cpu_count() or 1))


def _cgroup_cpus():
    """cgroup 的 cpuset.cpus.effective（不受 taskset 掩码影响）。"""
    rel = ""
    try:
        with open("/proc/self/cgroup") as f:
            for line in f:
                if line.startswith("0::"):
                    rel = line.strip().split("::", 1)[1]
                    break
    except OSError:
        return set()
    paths = []
    if rel and rel != "/":
        paths.append("/sys/fs/cgroup" + rel + "/cpuset.cpus.effective")
    paths.append("/sys/fs/cgroup/cpuset.cpus.effective")
    for p in paths:
        v = _read(p)
        if v:
            return parse_cpus(v)
    return set()


def _freq(c):
    for p in (f"{_SYS}/cpu{c}/cpufreq/cpuinfo_max_freq",
              f"{_SYS}/cpu{c}/cpufreq/base_frequency"):
        v = _read(p)
        if v.isdigit():
            return int(v)
    return 0


def _cap(c):
    v = _read(f"{_SYS}/cpu{c}/cpu_capacity")
    return int(v) if v.isdigit() else 0


def _ctype(c):
    v = _read(f"{_SYS}/cpu{c}/topology/core_type")
    if v:
        return v
    # 部分内核只在 PMU 侧给混合核分组
    for d, name in (("cpu_core", "P"), ("cpu_atom", "E")):
        if c in parse_cpus(_read(f"/sys/devices/{d}/cpus")):
            return name
    return ""


def _classes(cpus):
    """按快慢分档，返回 [[最快...], [次快...], ...]。"""
    cpus = sorted(cpus)
    if not cpus:
        return []
    types = {c: _ctype(c) for c in cpus}
    if any(types.values()):
        rank = {"P": 0, "intel_core": 0, "E": 1, "intel_atom": 1}
        groups = {}
        for c in cpus:
            groups.setdefault(rank.get(types[c], 2), []).append(c)
        return [groups[k] for k in sorted(groups)]
    for getter in (_cap, _freq):
        vals = {c: getter(c) for c in cpus}
        if len(set(vals.values())) > 1:
            groups = {}
            for c in cpus:
                groups.setdefault(vals[c], []).append(c)
            return [groups[k] for k in sorted(groups, reverse=True)]
    return [cpus]


def shield_kind():
    """ros2-shield 是 'real' / 'stub'（exec "$@" 空壳）/ 'absent'。"""
    p = shutil.which("ros2-shield")
    if not p:
        for cand in (os.path.expanduser("~/.local/bin/ros2-shield"),
                     "/usr/local/bin/ros2-shield", "/usr/bin/ros2-shield"):
            if os.path.exists(cand):
                p = cand
                break
    if not p:
        return "absent"
    try:
        txt = open(p, errors="ignore").read()
    except OSError:
        return "real"
    body = []
    for line in txt.splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        body.append(s.replace(" ", ""))
    if body and all(b.startswith("exec") for b in body) and \
            any(b in ('exec"$@"', "exec'$@'") for b in body):
        return "stub"
    return "real"


# ------------------------------------------------------------------ 分配
def detect():
    """返回布局 dict（角色值是 taskset 字符串）。只读，不启动任何东西。"""
    env = os.environ
    affinity = _affinity()
    cg = _cgroup_cpus()
    pool_all = sorted((cg & affinity) if (cg and affinity) else (cg or affinity))
    if not pool_all:                       # 极端兜底
        pool_all = [0]

    shield = shield_kind()
    reserved = parse_cpus(env.get("LITE_CPU_RESERVED", ""))
    if shield == "real":
        # 真隔离器一般独占最高核（S100=CPU5）；保守留出来，避免被流程抢
        reserved.add(max(pool_all))
    reserved &= set(pool_all)
    pool = [c for c in pool_all if c not in reserved] or list(pool_all)

    classes = _classes(pool)
    pcls = list(classes[0]) if classes else list(pool)
    # 慢档里再分 E / LP：频率不到最快档 60% 的算 LP（2.5GHz 那类），
    # 否则算 E（x86 的 4.5GHz E 核、ARM 的 little 核）。
    fastest = max((_freq(c) for c in pcls), default=0)
    ecls, lpcls = [], []
    for grp in classes[1:]:
        gf = max((_freq(c) for c in grp), default=0)
        if fastest and gf and gf < 0.6 * fastest:
            lpcls += list(grp)
        else:
            ecls += list(grp)
    used = set()

    def take(cands):
        for c in cands:
            if c not in used:
                return c
        return None

    result = {}
    src = {}

    # control
    if env.get("LITE_CTRL_TASKSET") is not None:
        ctrl = parse_cpus(env["LITE_CTRL_TASKSET"])
        src["control"] = "env"
    elif shield == "real":
        ctrl = set()
        src["control"] = "ros2-shield"
    else:
        c = take([x for x in pcls if x != 0] + [x for x in pcls if x == 0] + pool)
        ctrl = {c} if c is not None else set()
        src["control"] = "taskset"
    used |= ctrl
    result["control"] = ctrl

    # motion
    if env.get("LITE_MOTION_TASKSET") is not None:
        mv = parse_cpus(env["LITE_MOTION_TASKSET"])
        src["motion"] = "env"
    else:
        c = (take([x for x in pcls if x != 0])
             or take(pcls) or take(ecls) or take(pool))
        mv = {c} if c is not None else set()
        src["motion"] = "taskset"
    used |= mv
    result["motion"] = mv

    # camera（优先慢核；同档优先大核号，避开 CPU 0）
    if env.get("LITE_CAM_CPU") is not None:
        cam = parse_cpus(env["LITE_CAM_CPU"])
        src["camera"] = "env"
    else:
        c = (take(ecls) or take(list(reversed(pcls))) or take(pool)
             or take(lpcls))
        cam = {c} if c is not None else set()
        src["camera"] = "taskset"
    used |= cam
    result["camera"] = cam

    # flow（最多 4 核；慢核优先，其次剩余快核）
    if env.get("LITE_TASKSET") is not None:
        fl = parse_cpus(env["LITE_TASKSET"])
        src["flow"] = "env"
    else:
        fl = set()
        for c in ecls + pcls + lpcls + pool:
            if c not in used:
                fl.add(c)
            if len(fl) >= 4:
                break
        if not fl:                          # 只有 1 个核：共享
            fl = set(mv or ctrl or {pool[0]})
        src["flow"] = "taskset"
    used |= fl
    result["flow"] = fl

    if not result["motion"]:                # 核太少的退化：与 control 共享
        result["motion"] = set(result["control"]) or {pool[0]}
    fallback = next(iter(result["motion"] or result["control"] or {pool[0]}), pool[0])
    if not result["camera"]:
        result["camera"] = set(result["motion"] or result["control"] or {fallback})
    if not result["flow"]:
        result["flow"] = set(result["motion"] or result["control"] or {fallback})

    out = {
        "cpus_total": len(pool_all),
        "affinity": _fmt(affinity),
        "cgroup": _fmt(cg),
        "reserved": _fmt(reserved),
        "shield": shield,
        "classes": [[int(c) for c in grp] for grp in classes],
        "policy": "hybrid" if len(classes) > 1 else "homogeneous",
        "source": src,
    }
    for r in ROLES:
        out[r] = _fmt(result[r])
    return out


def exports():
    """只导出**尚未显式设置**的变量，保证用户覆盖优先。"""
    L = detect()
    lines = []
    for role in ROLES:
        key = _ENV[role]
        if os.environ.get(key) is None and L.get(role):
            lines.append(f"export {key}={L[role]}")
    return "\n".join(lines)


def summary():
    L = detect()
    return ("绑核[%s %dc] control=%s(%s) motion=%s camera=%s flow=%s"
            % (L["policy"], L["cpus_total"], L["control"] or "-", L["source"]["control"],
               L["motion"] or "-", L["camera"] or "-", L["flow"] or "-"))


def main(argv):
    args = argv[1:]
    if "--export" in args:
        print(exports())
        return 0
    if "--get" in args:
        i = args.index("--get")
        role = args[i + 1] if i + 1 < len(args) else ""
        if role not in ROLES:
            print("用法: --get control|motion|camera|flow", file=sys.stderr)
            return 2
        print(detect().get(role, ""))
        return 0
    if "--summary" in args:
        print(summary())
        return 0
    print(json.dumps(detect(), ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
