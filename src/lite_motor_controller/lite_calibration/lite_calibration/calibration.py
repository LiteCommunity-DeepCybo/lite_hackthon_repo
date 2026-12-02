# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""标定的纯逻辑层：解析、校验、求解、原子写盘。

这一层**不碰 ROS、不碰 CAN**，因此可以完全脱离硬件做单测。
从旧版 lite_calibration/calibration.py 移植 —— 那部分的算法与
"失败即拒绝"的严格校验是可用的，只有通信层需要重写。
"""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, Optional

import yaml


class CalibrationError(RuntimeError):
    """标定无法安全完成时抛出。"""


class GripperSaturated(CalibrationError):
    """夹爪开度被驱动 clamp 到端点，原始位置已不可反推。

    出现它几乎只有一个原因：**bringup 没有用探针标定文件**
    （即 `calibration_file` 还是空的恒等标定 → 驱动用 closed=0/open=1，
    原始位置一旦不在 [0,1] 就被 clamp，信息永久丢失）。
    见 `GRIPPER_PROBE_CLOSED/_OPEN`。
    """


# ===========================================================================
# 夹爪标定的"探针端点"
# ===========================================================================
#
# ⚠️ 为什么夹爪标定需要一个**很宽的异物端点**，而不能用恒等标定：
#
# 驱动对 interface_type=gripper_opening 的关节发布的是**开度**，不是原始位置：
#
#     signed_raw = direction × raw
#     opening    = clamp((signed_raw − closed) / (open − closed), 0, 1)
#     joint      = lower + opening × (upper − lower)          # 单位：米
#
# 恒等标定下驱动用 closed=0 / open=1（见 LiteDriverSystem::load_calibration）。
# 于是只要 |signed_raw| > 1 就被 **clamp** —— 反推不出 `signed_raw`，
# `closed_position/open_position` 也就无从标定。
#
# 所以标定夹爪时必须让 bringup 改用一对**远宽于真实行程**的端点作为"探针"：
# 这样 `clamp` 永远不生效，上式可以精确反解：
#
#     opening    = (joint − lower) / (upper − lower)
#     signed_raw = probe_closed + opening × (probe_open − probe_closed)
#
# 反解出来的极值就是真正的 closed_position / open_position。
#
# 📌 `calibrate.launch.py` 会用**同一组常量**生成探针标定文件，
#    所以两侧不可能配岔（见该 launch 的 `_write_gripper_probe`）。
GRIPPER_PROBE_CLOSED = -100.0
GRIPPER_PROBE_OPEN = 100.0

# 判定"被 clamp 了"的容差。探针窗口是 ±100 rad（≈ ±16 圈），
# 真实原始位置不可能到达端点，所以开度贴着 0 或 1 就只能是 clamp。
_OPENING_EPS = 1e-9

# ===========================================================================
# 夹爪端点：**只测闭合端**，全开端按“闭合 + 330°”推出（2026-11 需求）
# ===========================================================================
#
# 标定时**不再**把夹爪扳到两端取极值：手扳全开端既费力、又容易扫不满/扫过头，
# 而夹爪的传动比是确定的。改为：
#
#     closed = 采样区间的最小值（signed_raw；--gripper-reverse 时取最大值）
#     open   = closed + 330°（--gripper-reverse 时 closed − 330°）
#
# 前提：**闭合端必须真的扳到机械限位**（只测这一端，另一端由假设给出）。
# 这样跨度恒为 330° < 360°，raw 空间整圈折算天然唯一；标定也不再会因为
# “上端没扫满”而拒绝。
GRIPPER_OPEN_SPAN_DEG = 330.0
GRIPPER_OPEN_SPAN_MAX_DEG = 360.0


@dataclass(frozen=True)
class JointSpec:
    """一个关节的静态信息（来自 URDF）。"""

    name: str
    can_id: int
    direction: int
    lower: float
    upper: float
    interface_type: str = 'joint_position'
    # 该关节所属硬件块的 SocketCAN 接口（硬件级参数，同一块内所有关节相同）。
    # 归零时必须按接口分组：can0 与 can1 是**两条独立总线**，把 14 个 ID
    # 全发给 can0 会让 can1 上的 7 台静默失败。
    can_interface: str = ''

    @property
    def is_gripper_opening(self) -> bool:
        """夹爪用开合端点标定，与旋转关节算法不同。"""
        return self.interface_type == 'gripper_opening'


@dataclass
class JointSamples:
    """某个关节在标定期间观测到的电机原始位置极值。"""

    minimum: float = math.inf
    maximum: float = -math.inf
    latest: Optional[float] = None
    count: int = 0

    def update(self, value: float) -> None:
        """记录一次采样；非有限值直接拒绝（会污染极值）。"""
        if not math.isfinite(value):
            raise CalibrationError('非有限的关节采样值')
        self.minimum = min(self.minimum, value)
        self.maximum = max(self.maximum, value)
        self.latest = value
        self.count += 1

    @property
    def valid(self) -> bool:
        """是否有至少两个有限采样（否则极值无意义）。"""
        return (self.count >= 2 and math.isfinite(self.minimum)
                and math.isfinite(self.maximum))

    @property
    def sweep(self) -> float:
        """采样到的行程跨度；无有效采样时返回 0。"""
        if not self.valid:
            return 0.0
        return max(0.0, self.maximum - self.minimum)


def parse_robot_description(xml_text: str) -> Dict[str, JointSpec]:
    """从 /robot_description 解析带 can_id 的关节。

    只看 <ros2_control type="system"> 下的 <joint>；没有 can_id 的关节
    属于 sim/mock 路径，跳过（它们不需要标定）。

    lower_limit / upper_limit 缺失时退化为 ±inf —— 此时无法算 homing_offset，
    调用方会在 build_calibration 阶段明确失败，而不是悄悄写个错误值。
    """
    import xml.etree.ElementTree as ET

    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise CalibrationError(f'/robot_description XML 解析失败: {exc}') from exc

    specs: Dict[str, JointSpec] = {}
    for r2c in root.iter('ros2_control'):
        if r2c.get('type') != 'system':
            continue
        # can_interface 是**硬件段**参数（<hardware> 下），不是关节级。
        # 同一 <ros2_control> 块内所有关节共用一条总线。
        hw = r2c.find('hardware')
        can_interface = ''
        if hw is not None:
            for p in hw.findall('param'):
                if p.get('name') == 'can_interface':
                    can_interface = (p.text or '').strip()
        for joint_node in r2c.findall('joint'):
            name = joint_node.get('name')
            if not name:
                continue
            params = {
                p.get('name'): (p.text or '').strip()
                for p in joint_node.findall('param')
            }
            if 'can_id' not in params:
                continue
            try:
                can_id = int(params['can_id'])
                direction = int(float(params.get('direction', '1')))
                lower = float(params.get('lower_limit', '-inf'))
                upper = float(params.get('upper_limit', 'inf'))
            except (TypeError, ValueError) as exc:
                raise CalibrationError(
                    f"关节 '{name}' 的参数无法解析: {exc}") from exc
            if direction not in (-1, 1):
                raise CalibrationError(
                    f"关节 '{name}' direction={direction} 必须为 ±1")
            specs[name] = JointSpec(
                name=name, can_id=can_id, direction=direction,
                lower=lower, upper=upper,
                interface_type=params.get(
                    'interface_type', 'joint_position'),
                can_interface=can_interface)
    if not specs:
        raise CalibrationError(
            "在 /robot_description 中没找到任何带 can_id 的关节"
            "（<ros2_control type='system'><joint> 且含 <param name='can_id'>）")
    return specs


def raw_from_joint(spec: JointSpec, joint_position: float) -> float:
    """关节坐标系 → 电机原始坐标系（**普通旋转关节**）。

    标定期驱动跑恒等标定（homing_offset=0），故
        关节角 q = direction × raw   ⇒   raw = direction × q
    （direction 为 ±1，乘除等价。）

    ⚠️ 夹爪**不能**用这个 —— 它发布的是开度（米），走
       `gripper_raw_from_joint()`。
    """
    return spec.direction * joint_position


def gripper_raw_from_joint(
        spec: JointSpec,
        joint_position: float,
        probe_closed: float = GRIPPER_PROBE_CLOSED,
        probe_open: float = GRIPPER_PROBE_OPEN) -> float:
    """开度（米）→ 电机原始坐标系（**direction 已应用**，即 signed_raw）。

    这是 `LiteDriverSystem::joint_position_from_raw` 里夹爪分支的精确反函数：

        驱动：opening = clamp((signed_raw − c) / (o − c), 0, 1)
              joint   = lower + opening × (upper − lower)
        反解：opening    = (joint − lower) / (upper − lower)
              signed_raw = c + opening × (o − c)

    ⚠️ `clamp` 一旦生效，反解就**不成立**（信息已丢），此时抛
       `GripperSaturated` —— 宁可报错也不给一个静默错误的原始位置。
    """
    span = spec.upper - spec.lower
    if not (math.isfinite(spec.lower) and math.isfinite(spec.upper)):
        raise CalibrationError(
            f'{spec.name}: 夹爪缺少 lower_limit/upper_limit（米），无法反解开度')
    if not math.isfinite(span) or span <= 0.0:
        raise CalibrationError(
            f'{spec.name}: 夹爪 upper_limit({spec.upper}) 必须大于 '
            f'lower_limit({spec.lower})')
    if not math.isfinite(joint_position):
        raise CalibrationError(f'{spec.name}: 开度非有限值')

    opening = (joint_position - spec.lower) / span
    if opening <= _OPENING_EPS or opening >= 1.0 - _OPENING_EPS:
        raise GripperSaturated(
            f'{spec.name}: 开度 {opening:.6f} 已贴到端点（joint={joint_position}）'
            '—— 说明驱动把原始位置 clamp 了，通常意味着 bringup 没使用'
            '探针标定文件（calibration_file 仍是空的恒等标定）')
    return probe_closed + opening * (probe_open - probe_closed)


def sample_value_from_joint(
        spec: JointSpec,
        joint_position: float,
        probe_closed: float = GRIPPER_PROBE_CLOSED,
        probe_open: float = GRIPPER_PROBE_OPEN) -> float:
    """把 /joint_states 的读数换算成"取极值用"的量。

    · 普通关节 → 电机原始位置（rad）
    · 夹爪     → direction 已应用的原始位置（rad，见 gripper_raw_from_joint）
    """
    if spec.is_gripper_opening:
        return gripper_raw_from_joint(
            spec, joint_position, probe_closed, probe_open)
    return raw_from_joint(spec, joint_position)


def solve_homing_offset(spec: JointSpec, sample: JointSamples) -> float:
    """由行程极值求 homing_offset（**电机坐标系**，单位 rad）。

    原理：扫过全行程后，采样极值应当对应 URDF 的 lower / upper。
    两端各自解出一个 offset 再取平均，可抵消方向/装配的对称误差：

        offset_from_lower = raw_min − lower / direction
        offset_from_upper = raw_max − upper / direction
        homing_offset     = ½ (offset_from_lower + offset_from_upper)

    对 direction=+1：raw_min 对应 lower、raw_max 对应 upper；
    对 direction=−1：关系反转，故先把极值映射回"关节侧"再配对。

    等价地，因为 joint = direction × raw 且 1/direction = direction：
        homing_offset = ½ × direction × [(joint_lo − lower) + (joint_hi − upper)]

    ⚠️ 标定期间驱动必须跑恒等标定（`calibration_file:=''` / 探针）且
       `enable_on_activate=false`（整圈折算关闭），否则极值会被 ±2πk 污染。
    """
    if not sample.valid:
        raise CalibrationError(f'{spec.name}: 无有效采样，无法求解 homing_offset')
    if not (math.isfinite(spec.lower) and math.isfinite(spec.upper)):
        raise CalibrationError(
            f'{spec.name}: URDF 缺少 lower_limit/upper_limit，无法求 homing_offset')

    # 把原始极值按 direction 映射到关节侧，保证"小的一端对 lower"
    joint_lo = spec.direction * sample.minimum
    joint_hi = spec.direction * sample.maximum
    if joint_lo > joint_hi:
        joint_lo, joint_hi = joint_hi, joint_lo

    homing_offset = 0.5 * spec.direction * (
        (joint_lo - spec.lower) + (joint_hi - spec.upper))

    if not math.isfinite(homing_offset):
        raise CalibrationError(f'{spec.name}: homing_offset 非有限值')
    return float(homing_offset)


def solve_gripper_endpoints(
        spec: JointSpec, sample: JointSamples, reverse: bool = False,
        open_span_deg: float = GRIPPER_OPEN_SPAN_DEG) -> dict:
    """求夹爪开合端点（**direction 已应用的原始位置**，rad）。

    **2026-11 起：只测闭合端，全开端按“闭合 + 330°”推出**（不再取两端极值）：

        closed = sample.minimum（默认极性；reverse 时取 sample.maximum）
        open   = closed + open_span（reverse 时 closed − open_span）

    为什么：手扳夹爪到全开端费力且易扫不满/扫过头，而传动比是确定的；
    只要求**闭合端真的到机械限位**。跨度恒为 330° < 360°，raw 空间整圈折算
    天然唯一，也顺带消除了旧标定“跨度 >360° 导致折算失效”的问题。

    极性约定：默认 **开度随 signed_raw 增大而增大**，即 closed = min；
    若实际机构相反（夹爪读数反了），用 `reverse=True` 让 closed = max、
    open = closed − span —— 比改 URDF 的 direction 更小侵入（direction
    还会影响力矩符号）。

    ⚠️ `sample.maximum` 不参与解算（只用于 UI 的“行程”显示）。
    """
    if not sample.valid:
        raise CalibrationError(
            f'{spec.name}: 无有效采样，无法求夹爪开合端点')
    if not math.isfinite(open_span_deg) or not (0.0 < open_span_deg < 360.0):
        raise CalibrationError(
            f'{spec.name}: 夹爪开合跨度 {open_span_deg!r}° 非法（必须 0 < span < 360）')
    span_rad = math.radians(open_span_deg)
    lo = sample.minimum
    hi = sample.maximum
    if not (math.isfinite(lo) and math.isfinite(hi)):
        raise CalibrationError(f'{spec.name}: 夹爪极值非有限值')
    if reverse:
        closed, opened = hi, hi - span_rad
    else:
        closed, opened = lo, lo + span_rad
    return {
        'closed_position': float(closed),
        'open_position': float(opened),
        'span': float(span_rad),
    }


@dataclass(frozen=True)
class SweepFit:
    """一次采样与 URDF 机械区间的吻合度。

    存在的理由：`solve_homing_offset` 是把**采样区间居中**到 URDF 限位上，
    所以两端最终落在哪里，完全取决于两个跨度的差：

        端点外溢 = (采样跨度 − URDF跨度) / 2

    这个量此前**从来没被算出来过** —— 极值表只有 `行程` 一列，没有任何东西
    把它和 URDF 区间并排比。于是"标定后停在机械限位上、关节角却越出 URDF
    限位、控制器 clamp 后电机一直顶住（堵转）"这条链只能靠猜。
    """

    name: str
    sampled_span: float
    urdf_span: float

    @property
    def gap(self) -> float:
        """采样跨度 − URDF 跨度。"""
        return self.sampled_span - self.urdf_span

    @property
    def overhang(self) -> float:
        """端点外溢 = gap/2，即标定后**两端各落在限位外多少 rad**。

        · > 0：真实机械限位在 URDF 限位**之外**（URDF 偏保守）。
          标定后停在机械限位上时，关节角读数会越出限位 → 控制器把命令 clamp
          到限位 → 电机持续顶住限位（堵转）→ 电机报 fault_bits →
          安全等级 FAULT → 桥降级。驱动那条「上电初值就在 URDF 区间外」的
          告警就是从这里来的。
        · < 0：**没扫到两端**，居中会被拉偏，零点误差约 |overhang|。
        · ≈ 0：这次 solve 没有系统性偏差，往别处查。
        """
        return 0.5 * self.gap


def analyze_sweep_fit(
        specs: Dict[str, JointSpec],
        samples: Dict[str, JointSamples]) -> list:
    """对每个**关节值以弧度表达**的关节，对比采样跨度与 URDF 跨度。

    夹爪跳过：它的关节值是米制开度，与 URDF 的米制限位之间还夹着一层齿轮比，
    跨度对比没有意义（夹爪的口径是 raw 端点，见 solve_gripper_endpoints）。
    """
    out = []
    for name, spec in specs.items():
        if spec.is_gripper_opening:
            continue
        sample = samples.get(name)
        if sample is None or not sample.valid:
            continue
        urdf_span = spec.upper - spec.lower
        if not (math.isfinite(urdf_span) and urdf_span > 0.0):
            continue
        out.append(SweepFit(name, sample.sweep, urdf_span))
    return out


# ===========================================================================
# 旧标定文件里的夹爪条目：防止"整份重写"静默删掉它们
# ===========================================================================
#
# `build_calibration()` 的输出是"本次知道的全部关节"的完整集合，本身不做
# 与旧文件的合并。于是用 `mode:=arms` 重标会**静默删除**旧文件里的
# left_gripper / right_gripper —— 下次带夹爪启动时驱动退回恒等端点
# （症状：电机在转、RViz 里夹爪不跟手），而这次标定看起来是成功的。
#
# 下面两个纯函数把"旧文件里有没有夹爪条目"与"本次会不会保留"做成可单测的
# 判据；node 在**写盘之前**调用它们，不通过就整体拒绝。


def gripper_entry_names(calibration: dict) -> set:
    """从标定 dict 里找出**夹爪条目**的名字集合。

    判定与驱动一致（`lite_driver_system.cpp` 的 `wants_gripper_opening`
    三来源之二）：
      · 显式写了 `interface_type: gripper_opening`，或
      · 同时给了 `closed_position` + `open_position` 两个端点。

    其它条目（只有 homing_offset / 端点不全）都按普通关节处理。
    """
    names = set()
    if not isinstance(calibration, dict):
        return names
    for name, entry in calibration.items():
        if not isinstance(entry, dict):
            continue
        if (entry.get('interface_type') == 'gripper_opening'
                or ('closed_position' in entry and 'open_position' in entry)):
            names.add(str(name))
    return names


def check_gripper_entries_preserved(
        old_names, new_names, allow_drop: bool = False):
    """旧标定里的夹爪条目是否会被本次结果保留。

    返回 `(ok, missing)`：

      · `ok`      —— True 表示可以继续写盘（没有丢失，或 allow_drop=True）；
      · `missing` —— 旧有、但本次结果里没有的夹爪条目名（**始终**返回，
                     便于调用方在 allow_drop 时也把删掉的名字打出来）。
    """
    missing = sorted(set(old_names) - set(new_names))
    if not missing or allow_drop:
        return True, missing
    return False, missing


def build_calibration(
        specs: Dict[str, JointSpec],
        samples: Dict[str, JointSamples],
        min_sweep: float,
        gripper_min_sweep: float = 0.005,
        gripper_reverse: bool = False,
        gripper_open_span_deg: float = GRIPPER_OPEN_SPAN_DEG) -> dict:
    """构造完整标定；任一关节行程不足或夹爪无有效采样即整体拒绝（fail-closed）。

    拒绝而非"跳过该关节"是刻意的：部分写入会让操作员以为全标好了，
    遗漏的关节会带着错误的零点运行 —— 那比直接失败危险得多。

    ⚠️ 两类关节的**产出 schema 与判据都不同**：

    | 类型 | 产出 | 判据 | 单位 |
    |---|---|---|---|
    | joint_position | `homing_offset` | `min_sweep`（默认 0.5 rad） | rad |
    | gripper_opening | `closed_position` / `open_position` | `gripper_min_sweep`（默认 0.005 rad） | rad（原始） |

    **2026-11 起夹爪只测闭合端**：`closed = min(采样)`，`open = closed + 330°`
    （`--gripper-reverse` 时 `closed = max(采样)`、`open = closed − 330°`）。
    因此不再有“raw 跨度必须落在 330°±5°”的窗口判据 —— 跨度是**推导量**，
    恒为 330°(<360°)，整圈折算天然唯一。代价：**闭合端必须真的到机械限位**。

    为什么 `gripper_opening` 仍用**独立且小得多**的行程下限：该通路的关节值是
    **米制开度**，判行程要看的却是**电机原始转角**，跨度取决于传动比。用
    0.5 rad 一刀切会把小跨度机型**必然拒绝**，而调小全局 min_sweep 又会放松
    14 个臂关节的校验。所以按类型分开判。
    """
    if not (math.isfinite(gripper_open_span_deg)
            and 0.0 < gripper_open_span_deg < GRIPPER_OPEN_SPAN_MAX_DEG):
        raise CalibrationError(
            'gripper_open_span_deg 必须满足 0 < span < 360，'
            f'得到 {gripper_open_span_deg!r}')

    failures = []
    for name, spec in specs.items():
        sample = samples.get(name)
        sweep_req = gripper_min_sweep if spec.is_gripper_opening else min_sweep
        if sample is None or not sample.valid:
            failures.append(f'{name}: 无有效采样')
        elif sample.sweep < sweep_req:
            kind = '夹爪行程' if spec.is_gripper_opening else '行程'
            failures.append(
                f'{name}: {kind} {sample.sweep:.6f} rad < 要求 {sweep_req:.6f} rad')
    if failures:
        raise CalibrationError('标定被拒绝: ' + '; '.join(failures))

    out = {}
    for name, spec in specs.items():
        sample = samples[name]
        entry = {
            'id': spec.can_id,
            'direction': spec.direction,
        }
        if spec.is_gripper_opening:
            endpoints = solve_gripper_endpoints(
                spec, sample, gripper_reverse,
                open_span_deg=gripper_open_span_deg)
            # ⚠️ 显式写出 interface_type：驱动判定"这是夹爪"有三个来源
            #    （URDF 的 interface_type / YAML 的 interface_type /
            #      是否给了 closed+open 端点）。三处任一成立即可，
            #    写出来让 YAML 自解释，也便于人工审查。
            entry['interface_type'] = 'gripper_opening'
            entry['closed_position'] = endpoints['closed_position']
            entry['open_position'] = endpoints['open_position']
        else:
            entry['homing_offset'] = solve_homing_offset(spec, sample)
        out[name] = entry
    return out


def write_calibration_atomic(path: str, calibration: dict) -> None:
    """原子写盘：先写临时文件再 rename，避免中途 Ctrl+C 截断原文件。"""
    destination = Path(path).expanduser().resolve()
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix(destination.suffix + '.tmp')
    try:
        temporary.write_text(
            yaml.safe_dump(calibration, sort_keys=False, allow_unicode=True),
            encoding='utf-8')
        temporary.replace(destination)
    finally:
        if temporary.exists():
            temporary.unlink()


def validate_written_calibration(path: str, calibration: dict) -> bool:
    """回读校验：确认写下去的值能原样读回来。"""
    try:
        data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    except (OSError, yaml.YAMLError):
        return False
    if not isinstance(data, dict):
        return False
    for name, expected in calibration.items():
        actual = data.get(name)
        if not isinstance(actual, dict):
            return False
        for key, value in expected.items():
            if key not in actual:
                return False
            if isinstance(value, float):
                try:
                    actual_value = float(actual[key])
                except (TypeError, ValueError):
                    return False
                if not math.isclose(
                        actual_value, value, rel_tol=1e-9, abs_tol=1e-12):
                    return False
            elif actual[key] != value:
                return False
    return True


def restore_file_atomic(path: str, previous: Optional[bytes]) -> None:
    """恢复先前内容；原先不存在则删除。"""
    destination = Path(path).expanduser().resolve()
    if previous is None:
        destination.unlink(missing_ok=True)
        return
    temporary = destination.with_suffix(destination.suffix + '.rollback')
    try:
        temporary.write_bytes(previous)
        temporary.replace(destination)
    finally:
        if temporary.exists():
            temporary.unlink()
