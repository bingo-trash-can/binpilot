"""Communication Format v1 framing and reply validation."""
import json
import math

VERSION = 1
MAX_LINE = 4096


def unique_object(pairs):
    """Reject duplicate JSON members rather than silently accepting an ambiguous command."""
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate JSON member: {key}")
        result[key] = value
    return result


def reject_constant(value):
    """Reject JSON extensions such as NaN and Infinity."""
    raise ValueError("Nonfinite JSON number")


def decode(line):
    """Decode one bounded UTF-8 JSON object terminated by LF; reject malformed framing."""
    if not line.endswith(b"\n") or len(line) > MAX_LINE:
        raise ValueError("Protocol line must end with LF and fit within 4096 bytes")
    message = json.loads(line.decode("utf-8"), object_pairs_hook=unique_object,
                         parse_constant=reject_constant)
    if not isinstance(message, dict):
        raise ValueError("Protocol message must be an object")
    return message


def packet(kind, fields):
    """Construct a request with the implementation-selected protocol version."""
    if "version" in fields:
        raise ValueError("Protocol version is selected by the client")
    return dict(version=VERSION, type=kind, **fields)


def validate_reply(reply, allow_missing_feedback=False):
    """Validate version, acknowledgement and motion. Optional missing feedback becomes labeled local assumptions."""
    if type(reply.get("version")) is not int or reply["version"] != VERSION:
        raise ValueError(f"Protocol version mismatch: expected {VERSION}, received {reply.get('version')!r}")
    if type(reply.get("ok")) is not bool:
        raise ValueError("Brain reply requires boolean ok")
    if not reply["ok"]:
        raise ValueError(f"{reply.get('error_code', 'ERROR')}: {reply.get('error', 'Brain rejected command')}")
    reply = dict(reply)
    assumed = []
    for key, default in (("body_velocity", [0., 0.]), ("omega", 0.)):
        if allow_missing_feedback and reply.get(key) is None:
            reply[key] = default
            assumed.append(key)
    # Local metadata: never trust a peer to label measurements as assumptions.
    reply["assumed_feedback"] = assumed
    velocity = reply.get("body_velocity")
    if not isinstance(velocity, list) or len(velocity) != 2:
        raise ValueError("Reply requires two measured body_velocity components")
    for value in [*velocity, reply.get("omega")]:
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError("Reply requires finite numeric velocity and omega")
    return reply
