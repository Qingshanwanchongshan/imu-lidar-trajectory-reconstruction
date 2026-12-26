"""Tiny binary packet protocol for IMU / XYZI frames (stdlib only)."""

import math
import struct
from dataclasses import dataclass

MAGIC = b'IIR1'
VERSION = 1
HEADER = struct.Struct('!4sBBHQQI')
HEADER_SIZE = HEADER.size
KIND_IMU = 1
KIND_XYZI = 2
IMU_SIZE = 6 * 8
POINT_SIZE = 4 * 4
MAX_PAYLOAD = 2 * 1024 * 1024


@dataclass(frozen=True)
class Packet:
    kind: int
    seq: int
    stamp_ns: int
    payload: bytes


def _check_uint(name, value, maximum=2**64 - 1):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f'{name} must be an integer')
    if not 0 <= value <= maximum:
        raise ValueError(f'{name} out of range')


def _check_payload(kind, payload):
    if not isinstance(payload, (bytes, bytearray, memoryview)):
        raise ValueError('payload must be bytes-like')
    payload = bytes(payload)
    size = len(payload)
    if size > MAX_PAYLOAD:
        raise ValueError('payload too large')
    if kind == KIND_IMU:
        if size != IMU_SIZE:
            raise ValueError('IMU payload must be exactly 48 bytes')
        values = struct.unpack('<6d', payload)
        label = 'IMU'
    elif kind == KIND_XYZI:
        if size == 0 or size % POINT_SIZE:
            raise ValueError('point payload must be a nonempty multiple of 16')
        values = struct.unpack('<%df' % (size // 4), payload)
        label = 'point'
    else:
        raise ValueError('invalid kind')
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f'{label} values must be finite')
    return payload


def encode_packet(kind, seq, stamp_ns, payload):
    _check_uint('kind', kind, KIND_XYZI)
    _check_uint('seq', seq)
    _check_uint('stamp_ns', stamp_ns)
    payload = _check_payload(kind, payload)
    return HEADER.pack(MAGIC, VERSION, kind, 0, seq, stamp_ns, len(payload)) + payload


def _recv_exact(sock, size, partial_ok):
    chunks = []
    total = 0
    while total < size:
        chunk = sock.recv(size - total)
        if not chunk:
            if total == 0 and partial_ok:
                return None
            raise EOFError('connection closed mid-message')
        chunks.append(chunk)
        total += len(chunk)
    return b''.join(chunks)


def read_packet(sock):
    header = _recv_exact(sock, HEADER_SIZE, partial_ok=True)
    if header is None:
        return None
    magic, version, kind, flags, seq, stamp_ns, length = HEADER.unpack(header)
    if magic != MAGIC:
        raise ValueError('bad magic')
    if version != VERSION:
        raise ValueError('unsupported version')
    if flags != 0:
        raise ValueError('unsupported flags')
    if kind not in (KIND_IMU, KIND_XYZI):
        raise ValueError('invalid kind')
    if length > MAX_PAYLOAD:
        raise ValueError('payload too large')
    if kind == KIND_IMU:
        if length != IMU_SIZE:
            raise ValueError('IMU payload must be exactly 48 bytes')
    elif length == 0 or length % POINT_SIZE:
        raise ValueError('point payload must be a nonempty multiple of 16')
    body = _recv_exact(sock, length, partial_ok=False)
    return Packet(kind, seq, stamp_ns, _check_payload(kind, body))
