"""Shared schemas and file formats for Ward Sim and ward-agent.

Everything both sides must agree on lives here: the log segment format,
the wire protocol envelope, the robot manifest and the command registry.
"""

from .segment import FORMAT, FORMAT_VERSION, AssetEntry, Event, SegmentManifest
from .messages import Message, decode_frame, encode_frame
from .robot_manifest import RobotManifest

__all__ = [
    "FORMAT",
    "FORMAT_VERSION",
    "AssetEntry",
    "Event",
    "SegmentManifest",
    "Message",
    "encode_frame",
    "decode_frame",
    "RobotManifest",
]
