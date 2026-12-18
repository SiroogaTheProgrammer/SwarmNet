"""Wire format: contract messages <-> bytes.

Versioned, self-describing JSON with type tags. Only types defined in
``swarmnet.contracts`` can be decoded (no pickle, no arbitrary classes), and
frames are size-limited before parsing (the mesh limit by default; the
extension sandbox passes a larger one for on-board traffic such as camera
frames). JSON is not the most compact choice; it keeps the format inspectable
while the contracts are still moving. A binary codec (CBOR/protobuf) can
replace it behind the same two functions.
"""

from __future__ import annotations

import base64
import dataclasses
import json
from enum import Enum
from typing import Any

from swarmnet.contracts import ALL_TOPICS, Topic, Vec3
from swarmnet.contracts import messages as _messages

WIRE_VERSION = 1
MAX_FRAME_BYTES = 64 * 1024

_TOPICS = {t.name: t for t in ALL_TOPICS}
_TYPES: dict[str, type] = {
    name: obj
    for name, obj in vars(_messages).items()
    if isinstance(obj, type) and (dataclasses.is_dataclass(obj) or issubclass(obj, Enum))
} | {"Vec3": Vec3}


class CodecError(ValueError):
    pass


def _enc(x: Any) -> Any:
    if isinstance(x, Enum):
        return {"_e": type(x).__name__, "v": x.value}
    if dataclasses.is_dataclass(x) and not isinstance(x, type):
        fields = {f.name: _enc(getattr(x, f.name)) for f in dataclasses.fields(x)}
        return {"_t": type(x).__name__, "f": fields}
    if isinstance(x, tuple):
        return {"_tu": [_enc(v) for v in x]}
    if isinstance(x, (bytes, bytearray)):
        return {"_b": base64.b64encode(x).decode()}
    if isinstance(x, list):
        return [_enc(v) for v in x]
    if isinstance(x, dict):
        return {str(k): _enc(v) for k, v in x.items()}
    if x is None or isinstance(x, (bool, int, float, str)):
        return x
    raise CodecError(f"cannot encode {type(x).__name__}")


def _dec(x: Any) -> Any:
    if isinstance(x, list):
        return [_dec(v) for v in x]
    if not isinstance(x, dict):
        return x
    if "_e" in x:
        cls = _TYPES.get(x["_e"])
        if cls is None or not issubclass(cls, Enum):
            raise CodecError(f"unknown enum {x['_e']!r}")
        return cls(x["v"])
    if "_t" in x:
        cls = _TYPES.get(x["_t"])
        if cls is None or not dataclasses.is_dataclass(cls):
            raise CodecError(f"unknown type {x['_t']!r}")
        fields = {f.name for f in dataclasses.fields(cls)}
        data = x.get("f", {})
        if set(data) - fields:
            raise CodecError(f"{x['_t']}: unexpected fields {sorted(set(data) - fields)}")
        return cls(**{k: _dec(v) for k, v in data.items()})
    if "_tu" in x:
        return tuple(_dec(v) for v in x["_tu"])
    if "_b" in x:
        try:
            return base64.b64decode(x["_b"], validate=True)
        except (ValueError, TypeError) as exc:
            raise CodecError("bad bytes field") from exc
    return {k: _dec(v) for k, v in x.items()}


def encode(topic: Topic, msg: Any, max_bytes: int = MAX_FRAME_BYTES) -> bytes:
    if not isinstance(msg, topic.msg_type):
        raise CodecError(f"{topic.name} expects {topic.msg_type.__name__}")
    body = json.dumps({"v": WIRE_VERSION, "topic": topic.name, "msg": _enc(msg)}, separators=(",", ":"))
    data = body.encode()
    if len(data) > max_bytes:
        raise CodecError(f"message too large ({len(data)} bytes)")
    return data


def decode(data: bytes, max_bytes: int = MAX_FRAME_BYTES) -> tuple[Topic, Any]:
    if len(data) > max_bytes:
        raise CodecError("frame too large")
    try:
        obj = json.loads(data.decode())
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise CodecError("malformed frame") from exc
    if not isinstance(obj, dict) or obj.get("v") != WIRE_VERSION:
        raise CodecError("unsupported wire version")
    topic = _TOPICS.get(obj.get("topic"))
    if topic is None:
        raise CodecError(f"unknown topic {obj.get('topic')!r}")
    msg = _dec(obj.get("msg"))
    if not isinstance(msg, topic.msg_type):
        raise CodecError(f"{topic.name}: payload is not a {topic.msg_type.__name__}")
    return topic, msg
