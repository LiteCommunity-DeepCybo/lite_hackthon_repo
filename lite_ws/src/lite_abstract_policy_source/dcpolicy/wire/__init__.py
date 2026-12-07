"""跨进程协议（握手 / 观测 / 动作块）：传输无关的消息定义。"""

from .codec import (
    PROTOCOL_VERSION,
    ChunkEnvelope,
    Hello,
    MessageType,
    adopt_chunk,
    check_handshake,
    decode,
    decode_observation,
    encode,
    encode_observation,
    reject_if_obs_too_old,
)

__all__ = [
    "PROTOCOL_VERSION",
    "ChunkEnvelope",
    "Hello",
    "MessageType",
    "adopt_chunk",
    "check_handshake",
    "decode",
    "decode_observation",
    "encode",
    "encode_observation",
    "reject_if_obs_too_old",
]
