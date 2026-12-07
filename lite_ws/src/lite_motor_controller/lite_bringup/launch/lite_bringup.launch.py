"""Lite 机器人启动（本项目私有协议驱动）。

启动内容：
  ros2_control_node       硬件接口（lite_driver/LiteDriverSystem）+ controller_manager
  robot_state_publisher   发布 /robot_description 与 TF
  joint_state_broadcaster 发布 /joint_states
  lite_bridge             数据源仲裁 + 模式编排（signal 入口 /set_mode，
                          MIT 组 0-2 / CSP 组 5-7，跨协议拒绝）
  lite_bridge             决策层：多源仲裁 + 协议选择 + 安全降级
  joint_state_completer   lite_bridge 包内节点：补全无电机关节（夹爪被动指），
                          消除 TF 警告；仅 start_rviz:=true 且 mode!=arms_grippers 时启动
  rviz2                   实时可视化（可选，默认关）

⚠️ 本工程有**两套**叫"模式"的东西，含义完全不同，别混：

  ① 控制器集合 —— launch 参数 `controller:=`，**留空=自动**：
       留空时跟随 control_mode：control_mode:=csp → csp，其它 → modes。
       所以 `control_mode:=csp` 一条参数就够，不必再写 controller:=csp。
       显式指定也支持，但必须与 control_mode 一致，否则报错（静默错配比
       起不来可怕得多：CSP 控制器只写 position、驱动仍按 MIT 编帧，
       增益被清零后 τ=0，表现为"指令没生效"）。

       modes       MIT 组三态互斥：zero_torque(启动默认激活) / hold / tracking
                   之后用 `/lite_bridge/set_mode` 切换（模式 0/1/2）
       csp         CSP 组：加载 csp_monitor / csp_hold / csp_tracking 三个控制器，
                   激活 csp_monitor（模式 5 = 不使能、只读、安全默认）
                   ⚠️ 必须**同时**传 control_mode:=csp（驱动写 loc_ref），
                      少给会静默失效 —— launch 会校验。
                   之后用 ~/set_mode 在 5/6/7 之间切（跨组一律拒绝）
       trajectory  ROS 2 标准 joint_trajectory_controller，只收 Action 轨迹

  ② 桥的协议开关 —— launch 参数 `initial_control_mode`（默认 **auto**）：
       只决定桥**填哪些字段**、**发到哪个话题**。见 README「两根轴」。
       auto = 跟随 `controller:=`：modes → mit，csp / trajectory → csp。
       ⚠️ 为什么必须显式对齐：modes 下**只有** mit 话题有订阅者
          （/tracking_controller/command）。桥若停在 csp，指令会发到
          /csp_controller/command —— 无人订阅，症状是
          "桥运行正常、日志正常，电机就是不动"（原已知问题 #9）。

  ③ 数据源仲裁 —— launch 参数 `source_names` 等四个（默认**全空**）：
       空 = 桥不认任何源，**所有**上层命令被丢弃并打
       `丢弃未知数据源 'xxx' 的命令`。要接 MoveIt 就必须显式授权：
         source_names:=moveit
       只想给名字时，其余三个数组按保守默认派生（见 _build 注释）。

⚠️ 驱动有**两条运控通路**，由 URDF 的 `control_mode` 参数选（运行期不可切）：
   · mit（默认）：编码类型 1 运控帧（τ = Kp·Δp + Kd·Δv + τ_ff）
   · csp        ：写 run_mode=5，之后每拍写 loc_ref(0x7016)，
                  电机内部位置环闭环（CSP 下**没有"松劲"**）
   两条**互不切换**：换通路 = 停 bringup、改 control_mode 重启。
   完整操作见 README 的「CSP 模式操作」。

与上游 lite_canopen_bringup 的区别：
  上游启动 lite_canopen_transport / lite_can_monitor / lite_canopen_bringup
  三个 CANopen 节点；本 launch 改为启动本项目已真机验证的私有协议驱动。
  因此**没有** config_file 参数（驱动的配置在 URDF 里）。

用法：
  # 硬件 + 三态控制器（默认）
  ros2 launch lite_bringup lite_bringup.launch.py

  # 同时打开 RViz 实时可视化
  ros2 launch lite_bringup lite_bringup.launch.py start_rviz:=true

  关节补全器（lite_bridge 的 joint_state_completer_node）**只在 start_rviz:=true 且
  mode != arms_grippers 时启动**。原因：robot_state_publisher 自带 <mimic>
  解析（实测给 16 关节能发出 18 个变换），arms_grippers 下补全器纯属多余。
  只有 mode:=arms（夹爪电机也没挂）时才需要它把主动夹爪填成默认值。
  robot_state_publisher 的订阅话题会自动跟随，不会出现收不到关节值的情况。

  # Action 轨迹控制
  ros2 launch lite_bringup lite_bringup.launch.py controller:=trajectory

  # 只加载硬件，不加载控制器（隔离测试 read()/write()）
  ros2 launch lite_bringup lite_bringup.launch.py start_controllers:=false

  # 用 mock 硬件空跑（不碰 CAN，安全验证链路）
  ros2 launch lite_bringup lite_bringup.launch.py use_fake_hardware:=true

  # 单臂调试：只用 can0
  ros2 launch lite_bringup lite_bringup.launch.py \
      can_interface_left:=can0 can_interface_right:=can0

  # 授权 MoveIt 数据源（lite_moveit 的桥接节点用 source_name:=moveit）
  ros2 launch lite_bringup lite_bringup.launch.py source_names:=moveit

⚠️ 真实硬件模式下会让电机进入 CSP 使能状态（锁在当前位置）。
   首次上机请先确认：机械固定、行程内无人无遮挡、急停可用。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _needs_completion():
    """是否需要关节补全器。

    ⚠️ 关键事实（实测确认，别再用直觉判断）：
      robot_state_publisher **内置 <mimic> 解析**。给它 16 个关节
      （14 臂 + 2 主动夹爪），它会自己算出 2 个被动夹爪关节，
      发出完整的 18 个动态变换 —— 两根手指对称张开，实测
      left_gripper=0.03 时 finger_left x=+0.124、finger_right x=+0.038。

    所以：
      mode:=arms_grippers（16 电机）→ rsp 直连 /joint_states 即可，**不需要补全器**
      mode:=arms        （14 电机）→ 主动夹爪也没有数据，mimic 无从推导
                                    → 4 个夹爪指 link 全部没有变换
                                    → **需要补全器**把主动夹爪填成默认值

    再叠加"只为显示服务"，最终条件 = start_rviz 且 mode 不是 arms_grippers。
    """
    return PythonExpression([
        "'", LaunchConfiguration('start_rviz'), "' == 'true' and '",
        LaunchConfiguration('mode'), "' != 'arms_grippers'",
    ])


def _resolve_controller(control_mode: str, controller_arg: str) -> str:
    """controller 留空时按 control_mode 自动派生。

    · control_mode 决定"驱动把命令编成哪种帧"（MIT 型 1 / CSP 写 loc_ref）
    · controller    决定"加载哪组控制器"（MIT 组 / CSP 组）

    两者必须一致，错配是**静默失效**：CSP 控制器只写 position，驱动却仍按
    MIT 编帧 —— 增益在 on_activate 时被清零，τ=0，表现是"指令没生效"。

    所以留空（''）时跟随 control_mode：csp → csp，其它 → modes。
    显式赋值时原样返回，交给下面的校验去报错 —— 宁可起不来，不要静默错配。
    """
    raw = (controller_arg or '').strip().lower()
    if raw:
        return raw
    return 'csp' if (control_mode or '').strip().lower() == 'csp' else 'modes'


def _joint_states_source():
    """robot_state_publisher 该订阅哪个关节话题。

    与 _needs_completion() 保持一致：补全器不启动时，rsp 必须直连
    /joint_states —— 否则它会一个关节值都收不到，TF 整棵树缺失，
    比"少两个手指"严重得多。

    优先级：显式给了 joint_states_in 就用它；否则跟随补全器的启停。
    """
    return PythonExpression([
        "'", LaunchConfiguration('joint_states_in'), "' or ("
        "'/lite_js/joint_states' if (",
        "'", LaunchConfiguration('start_rviz'), "' == 'true' and '",
        LaunchConfiguration('mode'), "' != 'arms_grippers') "
        "else '/joint_states')",
    ])


def _as_list(value: str):
    """把逗号分隔字符串解析成列表（供 arm_names 使用）。"""
    return [v.strip() for v in value.split(',') if v.strip()]


def _build(context):
    use_fake = _as_bool(LaunchConfiguration('use_fake_hardware').perform(context))
    # 外部 URDF（仿真用）：非空时**直接**读该文件作为 robot_description，
    # 不再跑 xacro。默认空 = 现有真机/mock 行为完全不变。
    # 典型用法：lite_gazebo 生成带仿真 <ros2_control> 的 URDF，再把它交给本
    # launch 启动 controller_manager/控制器/桥，从而复用整套启动链。
    robot_description_file = LaunchConfiguration(
        'robot_description_file').perform(context).strip()
    start_controllers = _as_bool(
        LaunchConfiguration('start_controllers').perform(context))
    mode = LaunchConfiguration('mode').perform(context)
    can_left = LaunchConfiguration('can_interface_left').perform(context)
    can_right = LaunchConfiguration('can_interface_right').perform(context)
    collision = LaunchConfiguration('collision_enabled').perform(context)
    limit_spd = LaunchConfiguration('limit_spd').perform(context)
    acc_rad = LaunchConfiguration('acc_rad').perform(context)
    calibration_file = LaunchConfiguration('calibration_file').perform(context)
    enable_on_activate = LaunchConfiguration('enable_on_activate').perform(context)
    # 固件限幅写入总开关：透传给 xacro 的硬件段参数（默认 false = 旧行为）。
    # 逐关节另有 write_limits_on_activate（夹爪内置 true），二者 OR。
    write_firmware_limits = (
        'true' if _as_bool(
            LaunchConfiguration('write_firmware_limits').perform(context)) else 'false')
    # 轴 1 协议：mit（默认）/ csp。经 URDF 的 <param name="control_mode"> 传给驱动。
    control_mode = LaunchConfiguration('control_mode').perform(context).strip().lower()
    arm_names = _as_list(LaunchConfiguration('arm_names').perform(context))
    arm_joints_spec = LaunchConfiguration('arm_joints').perform(context)
    # CSP 组的运行期使能/失能服务：驱动每块硬件提供一个 /<arm>/set_enabled
    # （见 lite_driver 的 setupEnableService）。lite_bridge 进 mode5 时失能、
    # 进 mode6/7 时使能。MIT 组不使用它。
    enable_services = [f'/{a}/set_enabled' for a in arm_names]

    # --- 桥的两个"必须显式对齐"的开关 ---------------------------------------
    # ① 协议开关：auto 时跟随 controller:=（见下方 primary/mit topic 段）
    initial_control_mode = LaunchConfiguration(
        'initial_control_mode').perform(context).strip().lower()
    # ② 数据源仲裁：四个等长数组，用逗号分隔字符串传参。
    #    ⚠️ 与关节列表无关，放在这里只是因为它也要在 Node(...) 之前算好。
    _raw_names = LaunchConfiguration('source_names').perform(context).strip()
    _raw_prios = LaunchConfiguration('source_priorities').perform(context).strip()
    _raw_excl = LaunchConfiguration('source_exclusive').perform(context).strip()
    _raw_touts = LaunchConfiguration('source_timeouts_ms').perform(context).strip()

    _src_names = _as_list(_raw_names)

    def _derive(raw, default_fn, what, conv):
        """留空 → 按 default_fn 派生；填了但个数不符 → **报错退出**。

        ⚠️ 为什么数量不符要报错而不是"回退到默认值"：
           回退是**静默**的 —— 用户明明传了优先级，却被换掉，
           症状是"我配的源优先级没生效"，极难查。宁可起不来。
        """
        if not raw:
            return [default_fn(i) for i in range(len(_src_names))]
        vals = [conv(v) for v in _as_list(raw)]
        if len(vals) != len(_src_names):
            raise RuntimeError(
                f"source_* 四个数组长度必须一致：source_names 有 "
                f"{len(_src_names)} 个（{_src_names}），而 {what} 有 "
                f"{len(vals)} 个。留空则自动派生，填了就必须一一对应。")
        return vals

    _src_prios = _derive(_raw_prios, lambda i: 10 * (i + 1),
                         'source_priorities', lambda v: int(float(v)))
    _src_excl = _derive(_raw_excl, lambda i: False,
                        'source_exclusive', _as_bool)
    _src_touts = _derive(_raw_touts, lambda i: 500,
                         'source_timeouts_ms', lambda v: int(float(v)))

    # ★★★ 只在非空时才把数据源参数传给桥 ★★★
    #
    # ⚠️⚠️ **空列表会让整个 launch 起不来** —— 这是实测踩过的坑，务必保留判断：
    #
    #     launch_ros 的 `normalize_parameters` 把**空列表** `[]` 归一化成
    #     **空元组** `()`，随后 `evaluate_parameter_dict` 用
    #     `ensure_argument_type(value, (float, int, str, bool, bytes))` 校验，
    #     直接抛：
    #
    #         TypeError: Expected 'value' to be one of [<class 'float'>,
    #         <class 'int'>, <class 'str'>, <class 'bool'>, <class 'bytes'>],
    #         but got '()' of type '<class 'tuple'>'
    #
    #     launch 捕到这个异常就 Shutdown —— 症状是"一条参数都没打印、
    #     进程直接退出"，看不出跟空列表有关。
    #
    #     桥侧的这四个参数本来就**默认是空 vector**（见 bridge_node.cpp 的
    #     declare_parameter），所以"不传"与"传空"语义完全等价 —— 不传即可。
    bridge_source_params = {}
    if _src_names:
        bridge_source_params = {
            'source_names': _src_names,
            'source_priorities': _src_prios,
            'source_exclusive': _src_excl,
            'source_timeouts_ms': _src_touts,
        }

    # 从 arm_joints 派生 canonical_joints（关节顺序）。
    #
    # ⚠️ 为什么派生而不是再配一份：两份列表一旦漂移，状态机与转发用的
    #    关节集合就会不一致，而症状是"某些关节不响应"这类难查的问题。
    #    arm_joints 已是"每臂有哪些关节"的唯一事实来源，顺序即臂序 + 臂内序。
    def _canonical_from_arm_joints(spec):
        out = []
        for arm_spec in spec.split(';'):
            if ':' not in arm_spec:
                continue
            _, joints = arm_spec.split(':', 1)
            out.extend(j.strip() for j in joints.split(',') if j.strip())
        return out

    # ⚠️ canonical_joints 必须与**命令接收控制器**的 `joints` 参数**逐个一致**
    #    （顺序也要一致），否则控制器整帧拒绝：
    #        "命令被拒绝（整帧丢弃）：关节列表不符 —— ..."
    #
    #    而 arm_joints 的默认值**包含夹爪**（left_gripper/right_gripper），
    #    因为那份列表同时用于"关节→臂"的直控转发映射（那里多几个关节无害）。
    #    但 `mode:=arms`（14 关节）下驱动只有 14 个臂关节 ——
    #    直接拿 arm_joints 当 canonical_joints 会得到 16 个，
    #    于是**桥的每一条命令都被拒绝**，症状是"桥运行正常但电机不动"。
    #
    #    ★ 裁剪由**桥自己**按 `use_grippers` 参数完成（见 bridge_node.cpp），
    #      这里只负责把完整的 arm_joints 列表 + 开关传过去。
    #      把决策放在桥里，是为了让它与驱动侧的关节集合只在一处对齐 ——
    #      桥启动时会打印最终的关节列表，便于核对。
    #
    #    mode 与驱动侧关节数的对应（实测 xacro 展开）：
    #        arms          → 14（7 左臂 + 7 右臂，无夹爪）
    #        arms_grippers → 16（+ left_gripper / right_gripper）
    #    ⚠️ `*_gripper_passive_joint`（夹爪从动指）**没有电机**、
    #       不在 ros2_control 段里，永远不参与命令。
    #
    # ★★★ 关节集合的**唯一事实来源** ★★★
    #
    # 同一份关节列表有三个消费者，任何一处漂移都会**静默出错**：
    #   · 驱动      —— URDF 的 <ros2_control> 段（随 mode 变）
    #   · 控制器    —— cm_params 注入的 `joints`（**不在 yaml 里写**）
    #   · 桥        —— `canonical_joints`（+ `use_grippers` 兜底裁剪）
    #
    # 故在这里**只算一次**：arm_joints（每臂有哪些关节）× mode（装不装夹爪）。
    # 下面把它同时注入控制器与桥；yaml 里刻意**不写 joints** ——
    # 写了会覆盖注入值，而且必然与这里漂移（这正是之前 16 vs 14 故障的根因）。
    #
    # ⚠️ 为什么注入控制器走 cm_params 而不是 spawner 的 --param-file：
    #    见下面 ros2_control_node 的注释 —— 给 CM 传 --params-file 会被记成
    #    `<controller>.params_file` 并**二次施加**，导致 load_controller
    #    静默失败（ok=false 且无日志）。cm_params 是内联字典，不触发该问题。
    def _joints_for_mode(joints, mode_name):
        """按 mode 裁剪关节列表，使其与驱动侧一致。

        arms_grippers 保留 `*_gripper`；其余模式（arms / arms_neck）去掉。
        ⚠️ 只匹配严格以 `_gripper` 结尾的名字，因此
           `*_gripper_passive_joint` / `*_gripper_tip_middle_joint`
           **不会**被误伤（它们本来也不该出现在命令里）。
        """
        if mode_name == 'arms_grippers':
            return list(joints)
        return [j for j in joints if not j.endswith('_gripper')]

    canonical_joints = _joints_for_mode(
        _canonical_from_arm_joints(arm_joints_spec), mode)
    if not canonical_joints:
        raise RuntimeError(
            "arm_joints 解析后没有任何关节；检查 arm_joints 参数")
    bridge_use_grippers = (mode == 'arms_grippers')

    description_pkg = FindPackageShare('lite_description')
    xacro_file = PathJoinSubstitution(
        [description_pkg, 'urdf', 'lite.urdf.xacro'])

    # mock 硬件：完全不碰 CAN，用于在没有机器人的情况下验证
    # controller_manager 链路与控制器配置。
    #
    # ★ 外部描述文件优先 ★
    #   仿真包（lite_gazebo）会生成一份带仿真 <ros2_control> 的 URDF，并通过
    #   robot_description_file:= 传进来。此时**不要**再跑 xacro —— 否则
    #   Gazebo 硬件插件根本不会被 controller_manager 看到。
    #   默认空字符串，真机/mock 路径不受影响。
    if robot_description_file:
        try:
            with open(robot_description_file, encoding='utf-8') as f:
                description_xml = f.read()
        except OSError as exc:
            raise RuntimeError(
                f'无法读取 robot_description_file="{robot_description_file}"：{exc}')
        if '<robot' not in description_xml:
            raise RuntimeError(
                f'robot_description_file="{robot_description_file}" 不是有效的 URDF'
                '（缺少 <robot> 根元素）')
        print(
            f'[lite_bringup] robot_description 来自外部文件：'
            f'{robot_description_file}（跳过 xacro）')
        robot_description = {
            'robot_description': ParameterValue(description_xml, value_type=str),
        }
    else:
        robot_description = {
            'robot_description': ParameterValue(
                Command([
                    FindExecutable(name='xacro'), ' ', xacro_file,
                    ' emit_ros2_control:=true',
                    ' use_fake_hardware:=', 'true' if use_fake else 'false',
                    ' use_sim:=false',
                    ' mode:=', mode,
                    ' can_interface_left:=', can_left,
                    ' can_interface_right:=', can_right,
                    ' collision_enabled:=', collision,
                    ' limit_spd:=', limit_spd,
                    ' acc_rad:=', acc_rad,
                    ' calibration_file:=', calibration_file,
                    ' enable_on_activate:=', enable_on_activate,
                    ' write_firmware_limits:=', write_firmware_limits,
                    ' control_mode:=', control_mode,
                ]),
                value_type=str,
            ),
        }

    # 按 mode 自动选择控制器配置：关节列表必须与 URDF 实际导出的接口一致，
    # 否则控制器会因"命令接口 xxx/position 不可用"激活失败。
    #
    # =========================================================================
    # 控制器集合由 `controller:=` 选择（**默认 modes**）
    # =========================================================================
    #
    #   modes（默认）—— 三态互斥：zero_torque / hold / tracking
    #       · 三个**全部加载**，只激活 zero_torque；另两个 --inactive
    #       · 由 /lite_bridge/set_mode 在运行期切换
    #       · 指令通路：数据源 → 桥 → /tracking_controller/command
    #                   → 5 个接口 → 驱动 encode_mit
    #
    #   csp —— CSP 组（5 CSP_MONITOR / 6 CSP_HOLD / 7 CSP_TRACKING）
    #       · 三个控制器都加载，只激活 csp_monitor（模式 5：**不使能、只读**）
    #       · 由 /lite_bridge/set_mode 在 CSP 组内切换；**跨协议一律拒绝**
    #       · 必须同时传 control_mode:=csp（驱动改为写 loc_ref）
    #       · 指令通路：桥 → /csp_tracking_controller/command → 驱动写 loc_ref
    #
    #   trajectory —— ROS 2 标准 joint_trajectory_controller
    #       · 只接受 Action 轨迹（FollowJointTrajectory），不做流式控制
    #       · 供 MoveIt / 手动发轨迹用
    #       · ⚠️ 桥的 JointCommand 通路**到不了**它（消息类型不同）
    #
    #   ⚠️ 历史坑（实测）：早期曾用桥自己的控制器插件承接轨迹，但
    #      **控制器插件收不到订阅回调** —— controller_manager 只调度
    #      update()，不 spin 控制器自己创建的 subscription。
    #      现在的分工不是"插件收话题"，而是：
    #        · bridge = 独立节点，自己的 executor，负责收/仲裁/归一化
    #        · 控制器 = 纯执行器，只把 JointCommand 写进 command 接口
    #      控制器自己**不订阅**任何数据源话题，故不受该限制。
    # =========================================================================
    controller = _resolve_controller(
        control_mode, LaunchConfiguration('controller').perform(context))
    if controller not in ('modes', 'csp', 'trajectory'):
        raise RuntimeError(
            f"controller 必须是 'modes' / 'csp' 或 'trajectory'，得到 '{controller}'")

    # ⚠️ 两个参数必须一致，否则是**静默失效**而不是报错：
    #    · controller 决定"加载哪组控制器"（MIT 组 0-2 / CSP 组 5-7）
    #    · control_mode 决定"驱动把命令编成哪种帧"（类型 1 MIT / 写 loc_ref）
    #    错配的后果：CSP 控制器只写 position，而驱动仍按 MIT 编帧 ——
    #    在 on_activate 清零后的增益下 τ=0，看起来"指令没生效"。
    if controller == 'csp' and control_mode != 'csp':
        raise RuntimeError(
            "controller:=csp 需要同时传 control_mode:=csp（驱动侧协议）。"
            "否则加载的是 CSP 控制器、驱动的 run_mode 却仍是 MIT。")
    if control_mode == 'csp' and controller != 'csp':
        raise RuntimeError(
            "control_mode:=csp 需要同时传 controller:=csp（控制器集合）。"
            "否则驱动会写 loc_ref，而加载的是 MIT 控制器。")

    if controller == 'modes':
        # ⚠️ **本项目默认**：三态模式（三个控制器）。
        ctrl_file = 'controllers_mit.yaml'
    elif controller == 'csp':
        # CSP（1 接口/关节）。保留但当前不用 —— 与 mit 互斥（都占 position）。
        ctrl_file = 'controllers_csp.yaml'
    else:
        ctrl_file = ('controllers.yaml' if mode == 'arms_grippers'
                     else 'controllers_arms_only.yaml')
    controllers_yaml = PathJoinSubstitution(
        [FindPackageShare('lite_bringup'), 'config', ctrl_file])

    # controller_manager **自身**需要的参数（update_rate + 各控制器的 type）。
    #
    # ⚠️ 为什么不直接把 controllers_yaml 当 --params-file 传下去：
    #    见下面 ros2_control_node 处的长注释 —— 那样会让 controller_manager
    #    把文件记成 <controller>.params_file 并二次施加，导致 spawner 报
    #    "Failed loading controller"（且日志无任何错误）。
    #    这里以**参数字典**形式内联，不落成 params_file，从而规避该问题。
    #
    # 注意：控制器的 type 必须在这里声明，否则 controller_manager 不知道
    #       如何实例化；而 joints/interfaces 等**控制器自身**参数由 spawner
    #       的 --param-file 提供。
    cm_params = {
        'update_rate': LaunchConfiguration('update_rate'),
        'joint_state_broadcaster': {
            'type': 'joint_state_broadcaster/JointStateBroadcaster',
        },
    }
    if controller == 'modes':
        # ⚠️ **本项目默认**：三态模式（三个控制器，互斥激活）。
        #
        # 三个控制器**全部加载**（后两个用 --inactive 不激活），
        # 只激活 zero_torque_controller 作为启动默认（松劲 = 最安全）。
        # 之后由 /lite_bridge/set_mode 服务在三个之间切换（桥吸收了 mode_manager）。
        #
        # 为什么三个都预加载：switch_controller 只能切**已加载**的控制器。
        # load 是慢操作（实例化插件 + 配置），模式切换应当快速可预测。
        # ⚠️ `joints` **不在这里**注入。
        #    实测：把 joints 放进 cm_params 后控制器仍报"参数 'joints' 为空" ——
        #    controller_manager 只从自己的参数里读 `<controller>.type` 用来
        #    实例化插件，**不会**把其余键转交给控制器节点。
        #    joints 走 spawner 的 `--controller-ros-args`（见下方 spawner 调用），
        #    那是把参数施加到控制器节点的正规入口。
        cm_params['zero_torque_controller'] = {
            'type': 'lite_controller/ZeroTorqueController',
        }
        cm_params['hold_controller'] = {
            'type': 'lite_controller/HoldController',
        }
        cm_params['tracking_controller'] = {
            'type': 'lite_controller/TrackingController',
        }
    elif controller == 'csp':
        # CSP 组：三个控制器**全部加载**，只激活 csp_monitor（模式 5 = 安全默认：
        # 不使能、只读位置）。csp_hold / csp_tracking 用 --inactive 预加载，
        # 之后由 /lite_bridge/set_mode {protocol: 1, mode: 6|7} 在组内切换。
        cm_params['csp_monitor_controller'] = {
            'type': 'lite_controller/CspMonitorController',
        }
        cm_params['csp_hold_controller'] = {
            'type': 'lite_controller/CspHoldController',
        }
        cm_params['csp_tracking_controller'] = {
            'type': 'lite_controller/CspTrackingController',
        }
    else:
        cm_params['arm_controller'] = {
            'type': 'joint_trajectory_controller/JointTrajectoryController',
        }

    # 要 spawner **激活**的控制器（其余控制器用 --inactive 只加载）
    if controller == 'modes':
        primary_controller = 'zero_torque_controller'
    elif controller == 'csp':
        # ⚠️ 激活 csp_monitor（模式 5）：不使能、只读 —— CSP 组最安全的一档。
        primary_controller = 'csp_monitor_controller'
    else:
        primary_controller = 'arm_controller'

    # 三态模式下额外要**加载但不激活**的控制器。
    # 它们由 lite_bridge 在运行期按需激活（switch_controller）。
    if controller == 'modes':
        inactive_controllers = ['hold_controller', 'tracking_controller']
    elif controller == 'csp':
        inactive_controllers = ['csp_hold_controller', 'csp_tracking_controller']
    else:
        inactive_controllers = []

    # -------------------------------------------------------------------------
    # 命令下发话题：随 `controller:=` 而变。
    #
    # ⚠️ 为什么必须显式传而不是靠桥的默认值：
    #    接收方是**哪个控制器**由本 launch 决定，桥无从推断。
    #    传错的表现是"桥运行正常、日志正常，但电机不动" —— 指令发到了
    #    无人订阅的话题。这正是原已知问题 #2。
    #
    #   modes（默认）→ /tracking_controller/command（三态 MIT 组里唯一读命令的控制器）
    #   csp          → /csp_tracking_controller/command
    #   trajectory   → /arm_controller/command
    #                  ⚠️ JointTrajectoryController **不订阅** `/command` 话题，
    #                     它走 `~/joint_trajectory` **action**（MoveIt 直接调用）。
    #                     所以 trajectory 模式下桥的这条通路实际是空的 ——
    #                     该模式的指令入口是 action，不是桥。
    #                     保留话题名只为诊断时"看得到桥在发什么"。
    # -------------------------------------------------------------------------
    if controller == 'modes':
        bridge_mit_topic = '/tracking_controller/command'
        # modes 只加载 MIT 组；没有 CSP 控制器，这条话题无人订阅。
        # 桥在 init 里若协议=csp 会发到这里 → 静默失效。
        # ⚠️ 所以 modes 必须配 initial_control_mode=mit（launch 默认 auto 已保证）。
        bridge_csp_topic = '/csp_controller/command'
    elif controller == 'csp':
        # CSP 下桥走 csp_command_topic；mit 通路不会被用到（跨组禁止切换）。
        bridge_mit_topic = '/tracking_controller/command'
        bridge_csp_topic = '/csp_tracking_controller/command'
    else:
        bridge_mit_topic = '/arm_controller/command'
        bridge_csp_topic = '/csp_controller/command'

    # -------------------------------------------------------------------------
    # 桥的协议开关：把 launch 参数解析成桥真正要的值。
    #
    # `auto`（默认）跟随 `controller:=`，而不是沿用桥的 `csp` 默认值 ——
    # 否则 modes 下桥会把指令发到**无人订阅**的 /csp_controller/command，
    # 症状是"桥运行正常、日志正常，电机就是不动"（原已知问题 #9）。
    #
    # 显式传 mit/csp 时以用户为准（覆盖 auto），便于诊断"到底哪一条通路活"。
    # -------------------------------------------------------------------------
    if initial_control_mode == 'auto':
        bridge_control_mode = 'mit' if controller == 'modes' else 'csp'
    else:
        bridge_control_mode = initial_control_mode

    # 交给 spawner 的 --param-file：控制器自身参数
    # （各控制器自己的算法参数：增益 / 陈旧策略 / 斜坡；**不含 joints**）。
    # spawner 会在 load_controller 之前把它施加到控制器节点上。
    launch_param_file_args = ['--param-file', controllers_yaml]

    # ★★★ `joints` 的唯一注入点 ★★★
    #
    # 用 spawner 的 `--controller-ros-args` 把关节列表施加到控制器节点 ——
    # 这是官方提供的"给控制器传参数"入口（等价于 ros2 run 的 --ros-args -p）。
    #
    # ⚠️ 为什么不用 CM 的 cm_params：实测把 joints 放进 cm_params 后控制器
    #    仍报"参数 'joints' 为空"。controller_manager 只从自己的参数里取
    #    `<controller>.type` 用于实例化插件，**不会**把其余键转交给控制器节点。
    #
    # ⚠️ 为什么不用 --param-file：需要为每个 mode 各写一份 yaml（复制 ~200 行），
    #    两份必然漂移 —— 那正是本次要消灭的根因。
    #
    # ⚠️ spawner 会把该字符串按**空白**切分（spawner.py: `args.split()`），
    #    所以整串里**绝不能有空格** —— 逗号后若加空格，数组会被切碎成
    #    多个参数，控制器收到的是残缺的 joints。故用 `','.join` 而非 `', '.join`。
    # ⚠️ 写法必须是 `--controller-ros-args=<值>`（带等号），且**每个 token 一次**：
    #    · `--controller-ros-args -p`（空格分隔）会被 argparse 拒绝 ——
    #      "expected one argument"，因为值以 `-` 开头被当成选项；
    #    · spawner 会把每个值再按空白切分（spawner.py: `args.split()`），
    #      所以带等号的写法正好拼出 `['-p', 'joints:=[...]']`。
    launch_joints_args = [
        '--controller-ros-args=-p',
        '--controller-ros-args=joints:=[' + ','.join(canonical_joints) + ']',
    ]

    # =========================================================================
    # ★★★ 逐关节 Kd 的唯一注入点 ★★★
    # =========================================================================
    #
    # ⚠️ 为什么 `damping` 必须和 `joints` 一样由 launch 注入，不能在 yaml 里写：
    #
    #    `damping` 是**逐关节数组**，长度必须精确等于关节数。写在静态 yaml 里
    #    → mode 一变就长度不符 → 控制器 configure 直接失败（fail-closed，见
    #    hold_controller 的 resolvePerJoint）：
    #
    #        [ERROR] [hold_controller]: 参数 'damping' 长度与 joints(16) 不符
    #        [ERROR] [spawner_hold_controller]: Failed to configure controller
    #
    #    后果不只是"少一个控制器"：hold_controller 停在 unconfigured，
    #    之后 `set_mode → HOLD` 必然失败（STRICT switch 整次中止），
    #    而日志只说"控制器不在可激活状态"，很难追到根因。
    #
    #    这与 `joints` 当初的 16 vs 14 故障是**同一个根因**：
    #    凡是"长度随 mode 变"的东西，都不能在静态 yaml 里写死一份。
    #    故用同一套办法消灭 —— 由 launch 按 mode 注入。
    #
    # ⚠️ 两套取值各自保留实测手感，**不是笔误**：
    #    arms / arms_grippers 的 shoulder_pitch、shoulder_yaw 确实不同。
    #    顺序与 canonical_joints 逐个对应：
    #      arms（14）          [L臂7, R臂7]
    #      arms_grippers（16） [L臂7, L夹爪, R臂7, R夹爪]（夹爪夹在各自臂中间）
    #
    # ⚠️ 只对 hold_controller 生效 —— 另外两个控制器**没有** declare
    #    `damping`，多余的 -p 覆盖对它们是无害的空操作。
    # ---- 逐关节 Kd（只在"单个臂"上配一次，自动铺到两条臂）-------------
    #
    # 关节顺序（每臂，与 URDF <ros2_control> 一致）：
    #   shoulder_pitch, shoulder_roll, shoulder_yaw, elbow_pitch,
    #   wrist_yaw, wrist_roll, wrist_pitch, gripper
    #   对应 CAN id 11..18（右臂 21..28 同构）。
    #
    # ⚠️ `mode:=arms` / `arms_neck` 没有夹爪电机，每臂只有前 7 个 → 自动截断。
    #    所以这里配 8 个值即可覆盖所有 mode，不需要维护多张表。
    _kd_per_arm = [float(v) for v in _as_list(
        LaunchConfiguration('kd_per_arm').perform(context))]
    if len(canonical_joints) % 2 != 0:
        raise RuntimeError(
            'canonical_joints 有 {} 项（奇数）—— 无法按"双臂对称"拆分。'
            '检查 arm_joints / mode 配置。'.format(len(canonical_joints)))
    _n_per_arm = len(canonical_joints) // 2
    if _n_per_arm > len(_kd_per_arm):
        raise RuntimeError(
            'kd_per_arm 只有 {} 项，但每个臂有 {} 个关节 —— 数组太短。'
            '请在 kd_per_arm 里补齐（顺序：肩p,肩r,肩y,肘p,腕y,腕r,腕p,夹爪）。'
            .format(len(_kd_per_arm), _n_per_arm))
    # ⚠️ MIT 协议 Kd 量程：rs-00/rs-02/rs-05 均为 **5.0**
    #    （见 lite_driver/include/lite_driver/protocol.hpp 的 kRs*Limits）。
    #    超量程不会报错 —— `scale_unsigned_u16` 会**静默饱和**到 kd_max，
    #    于是控制器日志显示 Kd=6、电机实际收到 5，表现为"调了没效果"。
    #    fail-fast：宁可 launch 起不来，也不要在现场对着一个假的增益调参。
    _KD_MIT_MAX = 5.0
    for _i, _v in enumerate(_kd_per_arm):
        if _v < 0.0:
            raise RuntimeError(
                'kd_per_arm 第 {} 项为负（{}）—— 阻尼不能为负'.format(_i + 1, _v))
        if _v > _KD_MIT_MAX:
            raise RuntimeError(
                'kd_per_arm 第 {} 项 = {}，超过 MIT 协议量程 {}（rs-00/02/05 手册）。'
                '超量程会被驱动**静默饱和**成 {}，等于白调。请改用 <= {} 的值。'
                .format(_i + 1, _v, _KD_MIT_MAX, _KD_MIT_MAX, _KD_MIT_MAX))

    _kd = _kd_per_arm[:_n_per_arm] * 2
    if len(_kd) != len(canonical_joints):
        raise RuntimeError(
            'mode:={} 派生出 {} 个 Kd，但 canonical_joints 有 {} 项'.format(
                mode, len(_kd), len(canonical_joints)))

    # ⚠️ 值必须带小数点：`0` 会被 YAML 解析成 **int** 序列，与
    #    declare_parameter<std::vector<double>> 类型不符而失败。
    #    repr(float(v)) 保证整数值也带 `.0`（打出 0.0 而非 0）。
    # ⚠️ 同 joints：整串不能有空格（spawner 会按空白再切分）。
    #
    # ⚠️⚠️ `-p` 必须**每个参数各来一次**，不能写成
    #     `-p joints:=[...] damping:=[...]` —— `-p` 只吃一个值，
    #     第二个会被当成**位置参数**，于是报
    #         UnknownROSArgsError: found unknown ROS arguments: 'damping:=[...]'
    #     且**三个控制器全部加载失败**（含原本正常的 zero_torque）。
    #     实测踩过。spawner 只是把每个 `--controller-ros-args=` 的值
    #     按空白切分后依次追加，所以这里给两组 `-p` 即可。
    launch_joints_args.append('--controller-ros-args=-p')
    launch_joints_args.append(
        '--controller-ros-args=damping:=['
        + ','.join(repr(float(v)) for v in _kd) + ']')

    actions = [
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            # ⚠️ 这里**不要**把 controllers_yaml 当作 --params-file 传给本节点。
            #
            #    症状（`mode:=arms` 必现）：
            #      [spawner_joint_state_broadcaster] [FATAL]
            #        Failed loading controller joint_state_broadcaster
            #      [spawner_arm_controller] [FATAL]
            #        Failed loading controller arm_controller
            #      两个 spawner 都 exit code 1，最终 list_controllers 显示
            #      controller=[]（**确实没加载上**）。
            #    但 controller_manager 的日志看起来一切正常：
            #      Loading controller : 'arm_controller' of type ...
            #      Loading controller 'arm_controller'
            #      Controller 'arm_controller' node arguments: --ros-args ...
            #    → 极易误判成驱动/URDF 问题。日志里**没有任何错误行**。
            #
            #    根因（controller_manager 4.48.0）：
            #      传给 ros2_control_node 的**每个 --params-file** 都会被
            #      controller_manager 记成对应控制器的
            #        "<controller>.params_file"        （如
            #        arm_controller.params_file = .../controllers_arms_only.yaml）
            #      随后加载控制器时，它又把这个文件**二次施加**到控制器节点，
            #      参数重复施加导致 load_controller 内部失败并返回 ok=false，
            #      而该分支**不打印任何日志**。
            #
            #    实证（与 /opt/ros/jazzy 对拍，同一份 yaml）：
            #      · 用 --params-file controllers_arms_only.yaml 起 CM
            #          → arm_controller.params_file 已设置 → load → ok=False ❌
            #      · 不用 --params-file 起 CM
            #          → 该参数未设置                   → load → ok=True  ✅
            #
            #    正确分工：
            #      · controller_manager 自己的参数（update_rate、各控制器 type）
            #        在这里用 parameters=[...] 直接给（**不落成 .params_file**）；
            #      · 控制器各自的参数（joints/interfaces/constraints）由 spawner
            #        的 --param-file 施加 —— 这才是该参数的设计用途，
            #        不会再触发上面的二次施加。
            #      · robot_description 由下面的 robot_state_publisher 发布到
            #        /robot_description 话题，CM 自己订阅
            #        （启动日志会打 "Subscribing to '/robot_description' topic"）。
            parameters=[cm_params],
            output='both',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description],
            output='both',
            # 订阅哪个关节话题由 _joint_states_source() 决定（与补全器启停同步）：
            #   mode:=arms_grippers → /joint_states（rsp 自己算 mimic，已是 18 变换）
            #   其它开始补全的情形   → /lite_js/joint_states
            # 这样补全器不启动时 TF 仍然完整，不会出现"一个关节值都收不到"。
            remappings=[('joint_states', _joint_states_source())],
        ),
        # spawner：加载并激活两个控制器。
        #
        # ⚠️ 这里**必须**用 --param-file 把 controllers_yaml 交给控制器
        #    （joints / command_interfaces / state_interfaces / constraints）。
        #
        #    这与"不要在 ros2_control_node 上传该文件"是一体两面：
        #      · CM 节点传该文件 → 变成 <controller>.params_file → 二次施加 → 加载失败；
        #      · spawner 传该文件 → 正是该参数的设计用途 → 控制器拿到自己的参数。
        #    参数若两边都不给，控制器会因 joints 为空而加载/激活失败。
        #
        # ⚠️ spawner 延迟启动（spawner_delay）：等 controller_manager 的服务
        #    真正就绪。虽然本例的根因是上面的 params_file 问题，但真机上
        #    CM 要先收 URDF、打开 CAN、配置电机，服务出现得较晚；过早调用
        #    会打出极具误导性的
        #      "waiting for service /controller_manager/list_controllers ..."
        #    然后失败。留一点余量更稳。硬件初始化特别慢时可加大该值。
        TimerAction(
            period=LaunchConfiguration('spawner_delay'),
            actions=[
                # ==============================================================
                # ⚠️ 三个 spawner **必须串行**，不能并行
                # ==============================================================
                #
                # 实测踩过的坑（parallel 启动时）：
                #
                #   spawner-6（激活 zero_torque）与 spawner-7（加载 hold/tracking）
                #   同时抢 /controller_manager/list_controllers。若 spawner-7
                #   卡住（30s 超时），它会**重试并试图激活** zero_torque ——
                #   而此时用户可能已手动切到 HOLD，于是：
                #
                #     Unable to activate controller 'zero_torque_controller'
                #     since the command interface 'left_shoulder_pitch/position'
                #     is currently claimed by another controller.
                #
                #   表现为：spawner exit 1、控制器状态异常、手动切换行为诡异。
                #
                # 串行化后每个 spawner 都能拿到独占的 CM 服务窗口。
                # ==============================================================

                # --- 第 1 步：joint_state_broadcaster（发布 /joint_states）---
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=[
                        'joint_state_broadcaster',
                        '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '30.0',
                        '--service-call-timeout', '30.0',
                    ] + launch_param_file_args,
                    output='screen',
                    condition=IfCondition(
                        LaunchConfiguration('start_joint_state_broadcaster')),
                ),
                # --- 第 2 步：加载但**不激活** hold / tracking ---
                #
                # ⚠️ `--inactive` 正是为这种"按需切换"设计的：控制器被
                #    load + configure 但不 activate，不占命令接口。
                #    等 lite_bridge 调 switch_controller 时才激活。
                #
                #    放在**激活主控制器之前**：先全部加载好，最后一步激活，
                #    这样启动完成后状态就已经是"一 active + 两 inactive"。
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=[
                        # ⚠️ 必须用 `*` 展开 —— 直接把列表放进 arguments 会被
                        #    launch 当成**单个**参数拼成一个字符串，变成
                        #    "hold_controllertracking_controller" 这样的名字，
                        #    spawner 报 Failed loading controller。
                        *inactive_controllers,
                        '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '30.0',
                        '--service-call-timeout', '30.0',
                        '--inactive',
                    ] + launch_param_file_args + launch_joints_args,
                    output='screen',
                    condition=IfCondition(
                        LaunchConfiguration('start_controllers')),
                ),
                # --- 第 3 步：激活主控制器（默认 zero_torque）---
                #
                # ⚠️ 必须**最后**做：它是唯一占用命令接口的一步。
                #    若与第 2 步并行，两个 spawner 会抢接口（见上方说明）。
                Node(
                    package='controller_manager',
                    executable='spawner',
                    arguments=[
                        # 由 controller 参数决定：zero_torque_controller /
                        # csp_controller / arm_controller。三者互斥
                        # （都占 position 接口），故只激活一个。
                        primary_controller,
                        '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '30.0',
                        '--service-call-timeout', '30.0',
                    ] + launch_param_file_args + launch_joints_args,
                    output='screen',
                    condition=IfCondition(
                        LaunchConfiguration('start_controllers')),
                ),
                # --- 第 4 步：模式编排 -------------------------------------------
                #
                # ⚠️ 此前这里起 `mode_manager` 节点提供 ~/set_mode / ~/get_mode。
                #    **已移除** —— 它被 lite_bridge **整体吸收**（见那个包的
                #    CMakeLists 说明）：模式入口必须只有一个，而现在散在三处
                #    （mode_manager/set_mode、lite_bridge/set_control_mode、
                #    lite_bridge/set_operating_mode），后两个还是死代码。
                #
                # 现在模式入口是 **lite_bridge 的 `/lite_bridge/set_mode`**：
                #     ros2 service call /lite_bridge/set_mode \
                #         robstride_msgs/srv/SetMode "{protocol: 1, mode: 7}"
                #   回读：/lite_bridge/get_status
                #   安全：/lite_bridge/standby
                #
                # `start_mode_manager` 启动参数保留为**兼容占位**（不再起作用）。
            ],
        ),
        # ------------------------------------------------------------------
        # 关节状态补全器（C++ 实现，替代 joint_state_publisher / rclpy 版）
        #
        # 背景：URDF 的运动学**始终包含夹爪连杆**（模型要完整），
        # 而 can 总线上只有主动夹爪电机，两个 `*_gripper_passive_joint`
        # 没有电机、永远不在 /joint_states 里。robot_state_publisher 拿不到值
        # 就不发对应 TF，RViz/RSP 随即报
        #   "No transform from [left_gripper_finger_right_link]"
        #
        # 本节点订阅驱动的 /joint_states（真实值），按 URDF 的 <mimic> 关系
        # 推导被动关节（passive = multiplier * active + offset），合并后以
        # `rate` Hz 发到 /lite_js/joint_states 供 rsp 使用。
        #
        # 为什么不再用 ros-jazzy-joint-state-publisher：
        #   Python(rclpy) 版的 CPU 几乎全部花在「把 100 Hz 的 JointState
        #   反序列化成 Python 对象」上（一个空回调也是这个量），
        #   实测 3.6~4.0% CPU / 67 MB / 44 线程；
        #   C++ 版同等工作量实测 0.75~0.87% CPU / 20 MB / 13 线程。
        #   边缘设备上这个差距有意义。
        #
        # ⚠️ 接线约定（改动前务必读）：
        #   · 输出用**相对名** 'joint_states' + namespace 'lite_js'
        #     → /lite_js/joint_states，与驱动的 /joint_states 天然不冲突。
        #   · 源话题用**绝对名** '/joint_states'，不受 namespace 影响。
        #   · 历史坑：曾用 remap `('/joint_states','/joint_states_merged')`，
        #     remap 按名字匹配会把**订阅**也改名，结果它去订阅自己发布的空
        #     话题 → 什么都不发 → RSP 收不到关节值 → RViz 模型不动。
        #     现在的做法不依赖 remap，绕开了这个坑。
        # ------------------------------------------------------------------
        Node(
            # 2026-11 从独立包并入 lite_bridge（只有一个可执行，不值得单开包）
            package='lite_bridge',
            executable='joint_state_completer_node',
            name='lite_joint_state_completer',
            namespace='lite_js',
            output='screen',
            parameters=[{
                'source_topic': '/joint_states',   # 驱动真实值（绝对名）
                'output_topic': 'joint_states',    # 相对名 → /lite_js/joint_states
                # 发布频率。注意 rsp 的 publish_frequency=20，实际 /tf 一律
                # 被节流到 15 Hz，所以发 30 Hz 只是抬高分辨率、不提高 TF 频率。
                'rate': 30.0,
                # **按 URDF 声明顺序**输出。源消息是字母序，rsp 按名字匹配
                # 本不关心顺序，但显式清单能让"缺哪个关节"一目了然。
                # ⚠️ 与 lite.urdf.xacro 的关节声明保持一致。
                'joints': [
                    'left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw',
                    'left_elbow_pitch', 'left_wrist_yaw', 'left_wrist_roll',
                    'left_wrist_pitch',
                    'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw',
                    'right_elbow_pitch', 'right_wrist_yaw', 'right_wrist_roll',
                    'right_wrist_pitch',
                    'left_gripper', 'right_gripper',
                    'left_gripper_passive_joint', 'right_gripper_passive_joint',
                ],
                # 被动关节：passive:active[:multiplier[:offset]]
                # 必须与 URDF 的 `<mimic joint=... multiplier=... offset=...>` 一致。
                'passive': [
                    'left_gripper_passive_joint:left_gripper:1.0:0.0',
                    'right_gripper_passive_joint:right_gripper:1.0:0.0',
                ],
                # 源里缺失且非被动的关节（如 mode:=arms 时的夹爪）填默认值
                'default_position': 0.0,
                # 反序列化采样率。源话题是 100 Hz，但显示只需要 15 Hz 的数据；
                # 用 GenericSubscription 拿原始字节，按此频率解码，其余直接丢弃。
                # 实测：0.70% → 0.55% CPU。设 0 = 每条都解码（旧行为）。
                'sample_rate': 30.0,
                # false = 用当前时钟打戳（与旧 joint_state_publisher 行为一致）；
                # true = 转发源消息 stamp，注意会改变 rsp 的节流结果。
                'use_source_stamp': False,
            }],
            # ★ 只有真需要时才启动（见 _needs_completion 的说明）：
            #   start_rviz:=true 且 mode != arms_grippers。
            #   arms_grippers 下 rsp 自己解析 mimic，补全器纯属多余；
            #   边缘部署（无 RViz）也不需要。
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('start_rviz'), "' == 'true' and '",
                LaunchConfiguration('mode'), "' != 'arms_grippers' and '",
                LaunchConfiguration('complete_joint_states'), "' == 'true'",
            ])),
        ),
        # ------------------------------------------------------------------
        # lite_bridge：状态机层（整机模式编排 + 多源仲裁 + 协议选择）
        #
        # 本节点**完全取代**了原 lite_bridge_orchestrator（该包已删除）：
        #   · 整机模式聚合（跨两条总线，一次切完并汇总结果）
        #   · 订阅 /safety_status，非 OK 时自动降级
        #   · 整机 CSP 直控分发（/lite_bridge/csp_command → /<arm>/csp_command）
        #   · 【新增】多数据源仲裁（遥操 / MoveIt / 大模型 / 回放）
        #   · 【新增】控制协议选择（CSP / MIT，经 ~/set_control_mode）
        #
        # ros2_control 为每个硬件组件（LiteLeftArm / LiteRightArm）创建
        # **独立的节点**，两个实例互不可见。因此"整机切模式"若逐个调用
        # 容易漏掉一侧，留下左右臂模式不一致的危险状态。
        #
        # 本节点是整机模式的**唯一**入口 —— 各臂自己的 service 仍可调用
        # （诊断用），但混用会让驱动内部状态机谎报（旧入口已标 DEPRECATED）。
        #
        # 放在上层而非驱动里：驱动实例本就不该互相耦合，
        # 且机械臂数量/命名属于部署配置（URDF 决定）。
        # ------------------------------------------------------------------
        Node(
            package='lite_bridge',
            executable='bridge_node',
            name='lite_bridge',
            output='screen',
            parameters=[{
                # 必须与 URDF 的 <ros2_control name="..."> 一致。
                # arm_names 已在 _build() 开头由逗号分隔字符串解析成列表
                # （节点侧声明的是 STRING_ARRAY，传字符串会类型不符）。
                'arm_names': arm_names,
                # --- 模式编排（桥已吸收 mode_manager）--------------------------
                # 桥用这两个去调 controller_manager/switch_controller，以及
                # 经 /<arm>/set_enabled 使能/失能 CSP 组的电机。
                # ⚠️ 这里的名字必须与 controllers_*.yaml 里的一致。
                'controller_manager': '/controller_manager',
                'mode_tick_hz': 5.0,          # 刷新控制器加载状态的频率
                'switch_timeout_ms': 10000,   # 等 switch_controller 应答
                # ⚠️ 驱动的使能序列是**同步**的，两臂 14 台累计约 2.1 秒
                #    （每台 sleep 150ms 避免撑爆 gs_usb TX FIFO），别调太小。
                'enable_timeout_ms': 15000,
                # 关节 → 臂 的映射，用于整机直控转发
                # （/lite_bridge/csp_command → /<arm>/csp_command）。
                #
                # ⚠️ 为什么显式配置而不是靠关节名前缀推断：
                #    关节名与"在哪条 CAN 总线"是**部署配置**，不该靠命名
                #    约定猜测 —— 命名一变就会静默发错总线。
                #
                # 格式："臂名:j1,j2,...;臂名2:j3,j4,..."
                'arm_joints': arm_joints_spec,
                # 关节顺序（从 arm_joints 派生，保证两者不会漂移）
                'canonical_joints': canonical_joints,
                # 是否装夹爪 → 决定桥保不保留 `*_gripper`。
                # 必须与驱动侧（mode）一致，否则命令的关节列表错位、整帧被拒。
                'use_grippers': bridge_use_grippers,
                # 安全上报自动降级（阈值 2=FAULT，不含 WARNING ——
                # WARNING 含"偶发丢帧"这类无害事件，一有就降级会无谓打断）
                'safety_degrade_enabled': LaunchConfiguration('auto_degrade'),
                # 命令下发话题：由 `controller:=` 决定（见上方 bridge_mit_topic）。
                # 默认 modes → /tracking_controller/command。
                'mit_command_topic': bridge_mit_topic,
                # CSP 通路：controller:=csp 时指向 csp_tracking_controller；
                # modes 下无接收方（保留默认名以便诊断）。
                'csp_command_topic': bridge_csp_topic,
                # 源未给增益时的兜底（tracking_controller 要求 Kp>0 才出力）。
                'default_stiffness': 20.0,
                'default_damping': 1.0,
                # --- 协议开关（原已知问题 #9 的修复点）------------------------
                # 默认 auto → modes 下为 'mit'，与 mit_command_topic 一致。
                # 桥用 `MotionCommand.mode` 与它比对，不一致整帧被拒。
                'initial_control_mode': bridge_control_mode,
                # --- 数据源仲裁 -----------------------------------------------
                # 默认全空 = 不认任何源，**所有**上层命令被丢弃并打
                # `丢弃未知数据源 'xxx' 的命令`。要接 MoveIt / 遥操就必须
                # 显式授权：`source_names:=moveit`（其余三个按需覆盖）。
                #
                # ⚠️⚠️ 空列表**绝不能**写进 parameters（见 bridge_source_params）。
                **bridge_source_params,
            }],
            condition=IfCondition(LaunchConfiguration('start_mode_mux')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            # ⚠️ 用 **本包** 的配置，不能用 lite_description 的 live_lite_urdf.rviz：
            #    那份配置的 Description Topic 是 /lite_description/robot_description
            #    （给独立可视化 RSP 用的），而本 launch 的 RSP 发标准
            #    /robot_description → RViz 会监听一个空话题、模型不显示。
            arguments=['-d', LaunchConfiguration('rviz_config')],
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_rviz')),
        ),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='arms_grippers',
            description='关节集合（**默认 arms_grippers**）。'
                        'arms_grippers = 双臂 + 夹爪 16 关节（本机默认）；'
                        'arms = 双臂 14 关节（**实机没装夹爪时必须显式用这个**）；'
                        'arms_neck = 加颈部（stub，未接线）。'
                        '⚠️ 实机没装夹爪却用默认的 arms_grippers —— 驱动会去'
                        '使能不存在的 id 18/28，导致整块硬件 activate 失败、'
                        '连两个臂一起起不来。这类机器请显式传 mode:=arms。'),
        DeclareLaunchArgument(
            'can_interface_left', default_value='can0',
            description='左臂 SocketCAN 接口。'),
        DeclareLaunchArgument(
            'can_interface_right', default_value='can1',
            description='右臂 SocketCAN 接口。'),
        DeclareLaunchArgument(
            'use_fake_hardware', default_value='false',
            description='用 mock_components/GenericSystem 空跑，不碰 CAN。'),
        DeclareLaunchArgument(
            'robot_description_file', default_value='',
            description='外部 URDF 文件路径（默认空 = 由 lite_description 的 '
                        'xacro 现场展开）。非空时直接读该文件作为 '
                        '/robot_description，**跳过 xacro 与真机硬件段**，'
                        '用于把仿真包（lite_gazebo）生成的描述接入本启动链。'
                        '⚠️ 文件里的 <ros2_control> 必须与 mode/控制器集合一致。'),
        DeclareLaunchArgument(
            'start_controllers', default_value='true',
            description='是否自动加载主控制器'
                        '（由 controller 参数决定；modes 时三个控制器都加载，'
                        '只激活 zero_torque_controller）。'),
        DeclareLaunchArgument(
            'start_mode_manager', default_value='true',
            description='【已废弃 · 兼容占位，不再起作用】'
                        'mode_manager 节点已被 lite_bridge 整体吸收，'
                        '不再单独启动。模式切换入口现在是 /lite_bridge/set_mode，'
                        '它随 start_mode_mux（桥）一起启停 —— '
                        '要关掉模式编排请用 start_mode_mux:=false。'),
        DeclareLaunchArgument(
            'controller', default_value='',
            description='主下发通路。**留空=自动**：control_mode:=csp 时用 csp，'
                        '否则用 modes。也可显式指定（必须与 control_mode 一致，'
                        '否则报错）。取值：'
                        'modes = 三态模式（zero_torque / hold / tracking '
                        '三个控制器互斥激活，由 /lite_bridge/set_mode 切换）—— '
                        '这是本项目的主用法；'
                        'csp = csp_controller（单控制器，写 loc_ref）；'
                        'trajectory = joint_trajectory_controller（Action 轨迹，'
                        '供 MoveIt/手动发轨迹）。'
                        '⚠️ 都占 position 接口，**互斥**，只能选一个。'),
        # ⚠️ 与 start_controllers **分开**的开关，因为标定只需要
        #    joint_state_broadcaster 来发布 /joint_states，**不需要**
        #    arm_controller（标定时电机不使能，且 JTC 会抢占命令接口）。
        #
        #    踩过的坑：标定 launch 原先把 start_controllers 设成 false，
        #    注释写着"标定不需要控制器" —— 结果 /joint_states **没有发布者**，
        #    标定器永远收不到关节角、所有关节停在"等待采样"。
        #    根因：/joint_states 正是由 joint_state_broadcaster 发布的，
        #    而它也是一个控制器。
        DeclareLaunchArgument(
            'kd_per_arm', default_value='5,4,4,4,2,2,2,0.5',
            description='hold_controller 的逐关节阻尼 Kd（**只配一个臂**，'
                        '自动复制到左右两臂）。顺序：'
                        '肩pitch,肩roll,肩yaw,肘pitch,腕yaw,腕roll,腕pitch,夹爪'
                        '（CAN 11..18）。mode:=arms 无夹爪时自动截断前 7 个。'
                        '⚠️ 当前 HOLD 为纯阻尼（Kp=0、无重力前馈）：机械臂会在'
                        '自重下按 Kd 限速缓慢下沉，重力补偿由上层运控提供。'
                        '⚠️ MIT 协议 Kd 量程上限 5.0（超了会被驱动静默饱和，'
                        '故 launch fail-fast），肩 pitch 已取满值 5。'),
        DeclareLaunchArgument(
            'start_joint_state_broadcaster', default_value='true',
            description='是否加载并激活 joint_state_broadcaster'
                        '（发布 /joint_states）。标定必须为 true。'),
        DeclareLaunchArgument(
            'update_rate', default_value='100',
            description='controller_manager 控制周期（Hz）。原由 '
                        'controllers*.yaml 提供；现改为 launch 参数，'
                        '以免把该 yaml 当 --params-file 传给 CM 节点'
                        '（那样会触发 <controller>.params_file 二次施加，'
                        '导致 "Failed loading controller"）。'),
        DeclareLaunchArgument(
            'spawner_delay', default_value='5.0',
            description='启动后延迟多少秒再拉起 controller spawner（秒）。'
                        '用于避开与 controller_manager 的 service 发现竞态 —— '
                        '太早调用会让 spawner 报 "Failed loading controller"，'
                        '但控制器其实已加载成功（假失败）。真机硬件初始化慢时'
                        '可加大该值。'),
        DeclareLaunchArgument(
            'joint_states_in', default_value='',
            description='robot_state_publisher 订阅的关节话题。留空=自动：'
                        'start_rviz:=true 时用 /lite_js/joint_states（补全后 18 关节），'
                        '否则用 /joint_states（16 关节）。显式赋值可覆盖。'),
        DeclareLaunchArgument(
            'complete_joint_states', default_value='true',
            description='用 lite_bridge 的 joint_state_completer_node 补全"运动学里有、但没有电机"'
                        '的关节（如夹爪被动指）。仅在 start_rviz:=true 时生效。'),
        DeclareLaunchArgument(
            'start_mode_mux', default_value='true',
            description='启动 lite_bridge（数据源仲裁 + **模式编排** + CSP 直控转发）。'
                        '模式入口是 /lite_bridge/set_mode —— 关掉它就没有模式切换入口了。'),
        DeclareLaunchArgument(
            'initial_control_mode', default_value='auto',
            description="桥的协议开关：'auto' | 'mit' | 'csp'（默认 auto）。"
                        'auto = 跟随 controller:=：modes → mit，'
                        'csp / trajectory → csp。'
                        '⚠️ 本工程只有 MIT 一条通路真正活着，'
                        'modes 下若停在 csp，指令会发到无人订阅的话题 —— '
                        '症状是"桥一切正常，电机就是不动"（已知问题 #9）。'),
        DeclareLaunchArgument(
            'source_names', default_value='',
            description='授权给桥的数据源名（逗号分隔，默认空 = 不认任何源）。'
                        '⚠️ 空列表下**所有**上层命令被丢弃并打 '
                        '"丢弃未知数据源 \'xxx\' 的命令"。'
                        '例：source_names:=moveit,teleop'),
        DeclareLaunchArgument(
            'source_priorities', default_value='',
            description='各源优先级（逗号分隔，数值**大者优先**）。'
                        '留空则按下标递增派生（10,20,30...）—— '
                        '即**列表越靠后越优先**，把"人工接管"类源写在最后。'
                        '⚠️ 填了就必须与 source_names 个数一致，'
                        '否则本 launch 直接报错退出（不静默回退）。'),
        DeclareLaunchArgument(
            'source_exclusive', default_value='',
            description='各源是否独占（逗号分隔）。留空则全为 false。'
                        '独家 true = 它一出现就抢占其他源。'),
        DeclareLaunchArgument(
            'source_timeouts_ms', default_value='',
            description='各源多久没收到命令算失活（毫秒，逗号分隔）。'
                        '留空则全为 500。⚠️ 太小会让正常抖动的源频繁失活，'
                        '太大则源崩溃后机器人会在旧目标上停更久。'),
        DeclareLaunchArgument(
            'auto_degrade', default_value='true',
            description='安全上报自动降级：收到 level>=FAULT 的 /safety_status 时'
                        '整机切到 COMMS_ONLY（失能）。设为 false 可关闭'
                        '（调试时避免被自动降级干扰）。'),
        DeclareLaunchArgument(
            'arm_joints',
            default_value=(
                'LiteLeftArm:'
                'left_shoulder_pitch,left_shoulder_roll,left_shoulder_yaw,'
                'left_elbow_pitch,left_wrist_yaw,left_wrist_roll,left_wrist_pitch,'
                'left_gripper'
                ';LiteRightArm:'
                'right_shoulder_pitch,right_shoulder_roll,right_shoulder_yaw,'
                'right_elbow_pitch,right_wrist_yaw,right_wrist_roll,right_wrist_pitch,'
                'right_gripper'),
            description='关节→臂 的映射，用于整机直控转发 '
                        '(/lite_bridge/csp_command → /<arm>/csp_command)。'
                        '格式 "臂名:j1,j2;臂名2:j3,j4"。'
                        '包含的关节即使实机没装（如夹爪）也无害 —— '
                        '驱动那边不存在就会被忽略。'),
        DeclareLaunchArgument(
            'arm_names', default_value='LiteLeftArm,LiteRightArm',
            description='要聚合的硬件组件名（逗号分隔），须与 URDF 的 '
                        '<ros2_control name="..."> 一致。'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('lite_bringup'), 'config', 'lite_bringup.rviz']),
            description='RViz 配置路径（默认本包自带，监听 /robot_description）。'),
        DeclareLaunchArgument(
            'start_rviz', default_value='false',
            description='是否同时启动 RViz 实时可视化。'),
        DeclareLaunchArgument(
            'collision_enabled', default_value='true',
            description='CSP 碰撞/堵转保护开关（**默认开**）。'
                        '开启后：目标与实际误差持续超阈、且实际位置纹丝不动 → '
                        '冻结目标（钉在触发瞬间的实测位置，电机仍带电顶住），'
                        '需 ~/collision_status {reset: true} 显式复位。'
                        '关闭时：堵转会一路加大电流直到电机固件 limit_cur 上限'
                        '（实测 16A，对应扭矩远高于额定）→ 有过温/烧机风险，'
                        '且驱动侧没有任何保护。仅在明确知道风险时才关闭。'),
        DeclareLaunchArgument(
            'calibration_file',
            # ⚠️ 默认值从**空串**改成实际标定文件路径。
            #
            #    空串 = 恒等标定（homing_offset 全 0），而电机上报的原始位置
            #    在断电/上电后并不对应关节角，于是驱动算出的"关节角"是
            #    ±0.1 rad 这类近零值。hold_controller 捕获这个近零值当目标，
            #    结果不是锁住当前姿态，而是**朝零位使劲** —— 实机感受就是
            #    "没上劲/软"。默认加载标定文件即可消除这个陷阱。
            #
            #    标定时仍须显式传 calibration_file:='' ，否则新采的行程
            #    会与旧偏置叠加。
            default_value=PathJoinSubstitution([
                FindPackageShare('lite_calibration'), 'config', 'calibration.yaml',
            ]),
            description='关节标定文件（homing_offset）路径。'
                        '默认 = lite_calibration/config/calibration.yaml。'
                        '标定时**必须**显式传空串 calibration_file:="" ，'
                        '否则会与旧偏置叠加。'),
        DeclareLaunchArgument(
            'enable_on_activate', default_value='true',
            description='⚠️ **标定专用调试开关**（默认 true）。'
                        '置 false 时驱动 on_activate **不发使能帧**，'
                        '电机保持自由、可用手扳动关节扫行程。'
                        '⚠️ 此时读不到姿态（不使能则无反馈帧），驱动会报 RX 超时，'
                        '属预期。正常运行时**不要**置 false。'
                        '标定请用 lite_calibration/calibrate.launch.py，它会自动置 false。'),
        DeclareLaunchArgument(
            'write_firmware_limits', default_value='false',
            description='固件限幅写入总开关（**默认 false = 与之前完全一致**）。'
                        'true 时 lite_driver 在每次 activate 后把每关节的 '
                        'torque_limit(0x700B) / current_limit(0x7018) 写进电机固件'
                        '（此前该硬件参数从未发射，固件值一直是出厂值）。'
                        '⚠️ 固件值**掉电保持**：写过一次后即使改回 false，电机里仍是'
                        '上次写入的值，只会"不再覆盖"。逐关节另有 '
                        'write_limits_on_activate（夹爪内置 true），二者 OR。'),
        DeclareLaunchArgument(
            'control_mode', default_value='mit',
            description='轴 1 协议：mit（默认）/ csp。⚠️ CSP 会写 run_mode=5 并每拍'
                        '写 loc_ref，且**没有"松劲"**（位置环始终出力），'
                        '**绝不能**配 zero_torque_controller（写 0 = 命令电机奔向'
                        '零点）；进入/退出需停机（力矩中断）。首次上机请保持 mit。'
                        '详见 docs/CSP_可行性与实施方案.md。'),
        DeclareLaunchArgument(
            'limit_spd', default_value='2.0',
            description='CSP 速度限制 rad/s（全局默认）。数值越大动作越猛，'
                        '首次上机保持较小值。'),
        DeclareLaunchArgument(
            'acc_rad', default_value='10.0',
            description='CSP 加速度 rad/s²。'),
        OpaqueFunction(function=_build),
    ])
