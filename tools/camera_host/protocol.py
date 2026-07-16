from __future__ import annotations

import binascii
import dataclasses
import struct
import time
from typing import Dict, Optional, Tuple

MAGIC = 0x324D4143
VERSION = 2
# First camera-v2 revision used the 34-byte header. The current revision adds
# same-frame valid/state/dv at the tail (38 bytes). Accept both so image
# reception remains available during firmware/host update transitions.
HEADER_PREFIX = struct.Struct("<IBBH")
HEADER_LEGACY = struct.Struct("<IBBHIIIHHHHHI")
HEADER = struct.Struct("<IBBHIIIHHHHHIBBh")


@dataclasses.dataclass
class FrameMeta:
    frame_id: int
    timestamp_ms: int
    view_mode: int
    width: int
    height: int
    valid: bool
    path_state: int
    final_delta_mmps: int
    received_at: float


@dataclasses.dataclass
class _Assembly:
    meta: FrameMeta
    total_size: int
    fragment_count: int
    checksum: int
    fragments: Dict[int, bytes] = dataclasses.field(default_factory=dict)


class FrameAssembler:
    """Reassembles only the newest two CAM2 JPEG frames."""

    def __init__(self, timeout_s: float = 0.1) -> None:
        self.timeout_s = timeout_s
        self.frames: Dict[int, _Assembly] = {}
        self.completed = 0
        self.dropped = 0
        self.crc_errors = 0
        self.packet_errors = 0

    def push(self, packet: bytes) -> Optional[Tuple[bytes, FrameMeta]]:
        now = time.monotonic()
        self._expire(now)
        if len(packet) < HEADER_PREFIX.size:
            self.packet_errors += 1
            return None
        magic, version, view_mode, header_size = HEADER_PREFIX.unpack_from(packet)
        if header_size == HEADER.size and len(packet) >= HEADER.size:
            values = HEADER.unpack_from(packet)
            (_, _, _, _, frame_id, timestamp_ms, total_size, fragment_index,
             fragment_count, payload_size, width, height, checksum, valid,
             path_state, final_delta_mmps) = values
        elif header_size == HEADER_LEGACY.size and len(packet) >= HEADER_LEGACY.size:
            values = HEADER_LEGACY.unpack_from(packet)
            (_, _, _, _, frame_id, timestamp_ms, total_size, fragment_index,
             fragment_count, payload_size, width, height, checksum) = values
            valid, path_state, final_delta_mmps = 0, 3, 0
        else:
            self.packet_errors += 1
            return None
        if (magic != MAGIC or version != VERSION or
                fragment_count == 0 or fragment_index >= fragment_count or
                payload_size != len(packet) - header_size or total_size == 0 or
                valid not in (0, 1) or path_state > 3):
            self.packet_errors += 1
            return None
        if self.frames and frame_id > max(self.frames):
            for old_id in list(self.frames):
                if old_id < frame_id - 1:
                    self.frames.pop(old_id, None)
                    self.dropped += 1
        if frame_id not in self.frames:
            if len(self.frames) >= 2:
                oldest = min(self.frames)
                self.frames.pop(oldest, None)
                self.dropped += 1
            self.frames[frame_id] = _Assembly(
                FrameMeta(frame_id, timestamp_ms, view_mode, width, height,
                          bool(valid), path_state, final_delta_mmps, now),
                total_size, fragment_count, checksum)
        assembly = self.frames[frame_id]
        if (assembly.total_size != total_size or assembly.fragment_count != fragment_count or
                assembly.checksum != checksum):
            self.frames.pop(frame_id, None)
            self.packet_errors += 1
            return None
        assembly.fragments[fragment_index] = packet[header_size:]
        if len(assembly.fragments) != assembly.fragment_count:
            return None
        try:
            jpeg = b"".join(assembly.fragments[index]
                            for index in range(assembly.fragment_count))
        except KeyError:
            return None
        self.frames.pop(frame_id, None)
        if len(jpeg) != assembly.total_size:
            self.packet_errors += 1
            return None
        if (binascii.crc32(jpeg) & 0xFFFFFFFF) != assembly.checksum:
            self.crc_errors += 1
            return None
        self.completed += 1
        return jpeg, assembly.meta

    def _expire(self, now: float) -> None:
        for frame_id, assembly in list(self.frames.items()):
            if now - assembly.meta.received_at > self.timeout_s:
                self.frames.pop(frame_id, None)
                self.dropped += 1
