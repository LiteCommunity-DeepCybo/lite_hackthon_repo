"""DeepCybo 策略层抽象：**只有抽象**。

    schema  →  types  →  policy/source/sink/pipeline(ABC)  →  runtime

约定（评审定稿）：本包只提供抽象功能接口与它们必然共享的一般机制；
任何具体实现（Lite 运控、ROS2 出口、openpi 适配、参考策略、假设备）都在
``integrations/`` 或 ``dcpolicy/conformance`` 里，核心包**不 import** 它们。
"""

from .clock import Clock, FakeClock, MonotonicClock
from .errors import ContractError, PolicyLayerError, SchemaError, StaleActionError, WireError
from .hooks import NULL_SAFETY_HOOK, NullSafetyHook, SafetyHook
from .manifest import DeploymentManifest, validate_deployment
from .pipeline import DeltaToAbsoluteStep, IdentityStep, Pipeline, RelativeToAbsoluteStep, Step
from .policy import (
    ObservationBatch,
    Policy,
    PolicyCapabilities,
    PolicyConfig,
    ResetScope,
    available_policies,
    get_policy_class,
    register_policy,
    register_policy_config,
)
from .runtime import ControlLoop, ControlMode, MemoryRecorder, SourceArbiter, TickResult
from .schema import ActionSchema, ActionSpace, AxisKind, CameraSpec, Dim, ObservationSchema, Semantics
from .sink import CommandSink
from .source import (
    ActionSource,
    ArmTipPose,
    ModelSource,
    PoseProvider,
    PoseTeleopSource,
    SourceCapabilities,
    TeleopSource,
    pose_schema,
)
from .types import (
    ActionChunk,
    ActionPacket,
    AppliedAction,
    ChunkRef,
    Observation,
    SinkFeedback,
    SourceRef,
)

__version__ = "0.2.0"

__all__ = [
    "NULL_SAFETY_HOOK",
    "ActionChunk",
    "ActionPacket",
    "ActionSchema",
    "ActionSource",
    "ActionSpace",
    "ArmTipPose",
    "AppliedAction",
    "AxisKind",
    "CameraSpec",
    "ChunkRef",
    "Clock",
    "CommandSink",
    "ContractError",
    "ControlLoop",
    "ControlMode",
    "DeploymentManifest",
    "DeltaToAbsoluteStep",
    "Dim",
    "FakeClock",
    "IdentityStep",
    "MemoryRecorder",
    "ModelSource",
    "MonotonicClock",
    "NullSafetyHook",
    "Observation",
    "ObservationBatch",
    "ObservationSchema",
    "Pipeline",
    "Policy",
    "PolicyCapabilities",
    "PolicyConfig",
    "PolicyLayerError",
    "PoseProvider",
    "PoseTeleopSource",
    "RelativeToAbsoluteStep",
    "ResetScope",
    "SafetyHook",
    "SchemaError",
    "Semantics",
    "SinkFeedback",
    "SourceArbiter",
    "SourceCapabilities",
    "SourceRef",
    "StaleActionError",
    "Step",
    "TeleopSource",
    "TickResult",
    "WireError",
    "__version__",
    "available_policies",
    "pose_schema",
    "get_policy_class",
    "register_policy",
    "register_policy_config",
    "validate_deployment",
]
