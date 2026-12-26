"""XT-M60 adapter for the original XinTan Python 3.12 Windows SDK.

The host timestamp is taken at the Python frame callback entry. It includes
network reassembly, SDK processing, and scheduling latency; it is not the UDP
receive timestamp or a hardware synchronization measurement. Device times are
kept separately and never silently shifted to the host clock.
"""
from __future__ import annotations

import ctypes
import importlib
import json
import os
from pathlib import Path
import struct
import sys
import time

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SDK_DIR = ROOT / "vendor" / "xtsdk_py" / "lib" / "win32"
DEFAULT_CLOUD_COORD_MODE = "car"
_DLL_HANDLES = []


def car_connector_down_to_rig(points: np.ndarray) -> np.ndarray:
    """Convert raw XT-M60 Car point cloud (connector down) into rig right-handed frame.

    Measured axes (2026-11-27/28):
      - Raw XT-M60 Car (connector down): +X forward, +Y left, -Z up (left-handed)
      - Rig / H30 frame:                 +X forward, +Y left, +Z up (right-handed)

    Returns a contiguous float32 copy with only Z negated once: (x, y, -z[, intensity]).
    Raw on-disk files are kept untouched; apply this transform exactly once at fusion input.
    """
    converted = np.array(points, dtype="<f4", copy=True, order="C")
    if converted.ndim != 2 or converted.shape[1] < 3:
        raise ValueError("Expected point cloud with shape (N, >=3)")
    converted[:, 2] = -converted[:, 2]
    return converted


def load_sdk(sdk_dir: Path | str = DEFAULT_SDK_DIR):
    """Load pinned vendor binaries, without opening or configuring a device."""
    if os.name != "nt" or sys.version_info[:2] != (3, 12) or struct.calcsize("P") != 8:
        raise RuntimeError("XT-M60 vendor binary requires 64-bit Windows Python 3.12")
    sdk_dir = Path(sdk_dir).resolve()
    for name in ("xintan_sdk.cp312-win_amd64.pyd", "xtsdk_shared.dll", "opencv_world460.dll"):
        if not (sdk_dir / name).is_file():
            raise FileNotFoundError(f"Missing XT SDK dependency: {sdk_dir / name}")
    _DLL_HANDLES.append(os.add_dll_directory(str(sdk_dir)))
    # The vendor calls plain LoadLibrary("xtsdk_shared.dll"). Preload the exact
    # bundled DLL so Windows resolves its module name without changing cwd/PATH.
    _DLL_HANDLES.append(ctypes.WinDLL(str(sdk_dir / "xtsdk_shared.dll")))
    sys.path.insert(0, str(sdk_dir))
    return importlib.import_module("xintan_sdk")


def _plain(value):
    """Convert the read-only pybind configuration snapshot to JSON values."""
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, bytes):
        return {'hex': value.hex(), 'bytes': list(value)}
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    try:
        return int(value)
    except (TypeError, ValueError):
        return str(value)


def _object_fields(obj):
    result = {}
    for key in dir(obj):
        if key.startswith("_"):
            continue
        value = getattr(obj, key)
        if not callable(value):
            result[key] = _plain(value)
    return result


def snapshot_frame(frame, t_host_ns: int) -> dict:
    """Own all buffers before returning from the SDK callback (no file I/O)."""
    width, height = int(frame.width), int(frame.height)
    if width <= 0 or height <= 0 or width * height > 1_000_000:
        raise ValueError("Invalid SDK frame dimensions")
    count = width * height
    if not frame.hasPointcloud:
        raise ValueError("SDK frame has no point cloud")
    source_points = frame.points
    if len(source_points) != count:
        raise ValueError("SDK point count does not match dimensions")
    points = np.asarray([(p.x, p.y, p.z, p.intensity) for p in source_points], dtype="<f4")
    ranges = np.asarray(frame.distData, dtype="<u4").copy()
    raw_ranges = np.asarray(frame.rawdistData, dtype="<u4").copy()
    amplitude = np.asarray(frame.amplData, dtype="<u2").copy()
    if any(array.size != count for array in (ranges, raw_ranges, amplitude)):
        raise ValueError("SDK distance/amplitude count does not match dimensions")
    raw = bytes(frame.frameData)
    version = int(frame.frame_version)
    if version != 3:
        raise ValueError(f"Only the validated M60 v3 frame format is supported; got {version}")
    if len(raw) < 12 or raw[:4] != b"\x7e\xff\xaa\x55" or raw[-4:] != b"\xff\x7e\x55\xaa":
        raise ValueError("SDK raw frame delimiters are invalid")
    # The original SDK reconstructs this framing after UDP reassembly. The raw
    # image payload is retained; this does not preserve original UDP datagrams.
    seconds, nanoseconds = int(frame.timeStampS), int(frame.timeStampNS)
    if seconds < 0 or not 0 <= nanoseconds < 1_000_000_000:
        raise ValueError("Invalid SDK device timestamp")
    valid = np.isfinite(points[:, :3]).all(axis=1) & np.any(points[:, :3] != 0, axis=1)
    return {
        "seq": int(frame.frame_id), "width": width, "height": height,
        "t_host_ns": int(t_host_ns), "t_device_ns": seconds * 1_000_000_000 + nanoseconds,
        "device_timestamp_seconds": seconds, "device_timestamp_nanoseconds": nanoseconds,
        "device_timestamp_type": int(frame.timeStampType),
        "device_timestamp_state": int(frame.timeStampState),
        "timestamp_reference": "SDK_frame_callback_entry",
        "frame_version": version, "raw_frame_bytes": raw,
        "points": points, "ranges_mm": ranges, "raw_ranges_mm": raw_ranges,
        "amplitude": amplitude, "valid_point_count": int(valid.sum()),
        "temperature_c": int(frame.temperature) / 100.0,
        "vcsel_temperature_c": int(frame.vcseltemperature) / 100.0,
        "frame_label": str(getattr(frame, "frame_label", "")),
    }


def write_frame(snapshot: dict, output_dir: Path | str, stem: str) -> dict:
    """Save a v3 Xbin, organized binary PCD in metres, and lossless ranges NPZ."""
    if not stem or Path(stem).name != stem or "/" in stem or "\\" in stem:
        raise ValueError("stem must be a plain filename stem")
    output_dir = Path(output_dir)
    paths = {
        "raw_path": output_dir / "raw" / "lidar" / f"{stem}.xbin",
        "pointcloud_path": output_dir / "pointclouds" / f"{stem}.pcd",
        "range_path": output_dir / "ranges" / f"{stem}.npz",
    }
    if any(path.exists() for path in paths.values()):
        raise FileExistsError(f"Frame output already exists: {stem}")
    for path in paths.values():
        path.parent.mkdir(parents=True, exist_ok=True)
    with paths["raw_path"].open("xb") as stream:
        stream.write(struct.pack("<I", 3))
        stream.write(snapshot["raw_frame_bytes"])
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
        "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {snapshot['width']}\nHEIGHT {snapshot['height']}\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {snapshot['width'] * snapshot['height']}\nDATA binary\n"
    )
    with paths["pointcloud_path"].open("xb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(np.asarray(snapshot["points"], dtype="<f4").tobytes(order="C"))
    # Sentinels remain unchanged. Valid distances follow SDK's < 964000 mm rule;
    # consumers must use the explicit masks rather than treating invalid codes
    # as long range returns. distData/rawdistData units are SDK-normalized mm.
    with paths["range_path"].open("xb") as stream:
        np.savez(stream, ranges_mm=snapshot["ranges_mm"].reshape(snapshot["height"], snapshot["width"]),
                 raw_ranges_mm=snapshot["raw_ranges_mm"].reshape(snapshot["height"], snapshot["width"]),
                 amplitude=snapshot["amplitude"].reshape(snapshot["height"], snapshot["width"]),
                 valid_range=(snapshot["ranges_mm"] > 0).reshape(snapshot["height"], snapshot["width"]) &
                             (snapshot["ranges_mm"] < 964000).reshape(snapshot["height"], snapshot["width"]))
    return {key: str(path.relative_to(output_dir)) for key, path in paths.items()}


class M60Adapter:
    """Original SDK connection, owned by a single acquisition process."""
    def __init__(self, ip, on_frame, clock_ns, on_event=None, sdk_module=None,
                 log_dir=None):
        self.module = sdk_module if sdk_module is not None else load_sdk()
        self.ip, self.on_frame, self.clock_ns, self.on_event = ip, on_frame, clock_ns, on_event
        self.error = None
        self._started = False
        self._closing = False
        self._accept_frames = False
        self._callbacks = 0
        self.metadata = {
            "adapter": "original_XinTan_python_SDK", "ip": ip,
            "host_timestamp_reference": "SDK_frame_callback_entry",
            "host_timestamp_limitations": "After UDP reassembly and SDK processing; includes processing, GIL and scheduler latency.",
            "device_timestamp_used_for_cross_sensor_alignment": False,
            "coordinate_system": "Car (connector down, raw SDK output): +X forward, +Y left, -Z up",
            "coordinate_mode": DEFAULT_CLOUD_COORD_MODE,
            "mount_pose": "connector_down",
            "axis_transform_applied_on_disk": False,
            "rig_axis_transform": "car_connector_down_to_rig: (x, y, -z) -> (+X forward, +Y left, +Z up)",
            "xyz_unit": "m", "distance_unit": "mm",
            "range_invalid_codes_preserved": True,
            "sdk_host_filters": "clearAllSdkFilter; no optional host filters enabled",
            "sdk_host_mirror": [False, False], "sdk_host_corner_cut": False,
            "device_persistent_configuration_commands_sent": False,
            "stream_commands": ["start IMG_POINTCLOUDAMP continuous", "stop at close"],
            "raw_format": "v3 Xbin: little-endian uint32 3 + SDK reassembled frame; UDP datagram headers not retained",
        }
        log_dir = Path(log_dir or ROOT / "tmp" / "xtsdk" / "runtime_log")
        log_dir.mkdir(parents=True, exist_ok=True)
        self.sdk = self.module.XtSdk(str(log_dir.resolve()) + os.sep, "step3")
        self.sdk.setCallback(self._event_callback, self._frame_callback)

    def _event_callback(self, event):
        if self._closing:
            return
        try:
            record = {"t_host_ns": int(self.clock_ns()), "event": str(event.eventstr),
                      "cmdid": int(event.cmdid), "cmdstate": int(event.cmdstate)}
            if hasattr(event, 'data'):
                record['data'] = _plain(event.data)
            if self.on_event:
                self.on_event(record)
        except Exception as error:
            self.error = f"M60 event callback: {type(error).__name__}: {error}"

    def _frame_callback(self, frame):
        if self._closing or not getattr(self, '_accept_frames', True):
            return
        t_host_ns = None
        try:
            t_host_ns = self.clock_ns()
            snapshot = snapshot_frame(frame, t_host_ns)
            self.on_frame(snapshot)
            self._callbacks += 1
        except Exception as error:
            self.error = f"M60 frame callback: {type(error).__name__}: {error}"
            if self.on_event:
                try:
                    self.on_event({"t_host_ns": int(t_host_ns), "level": "error", "error": self.error})
                except Exception:
                    pass

    def start(self, timeout_s=10):
        if self._started:
            raise RuntimeError("M60 adapter has already been started")
        if not self.sdk.setConnectIpaddress(self.ip):
            raise RuntimeError("M60 SDK rejected connection address")
        self.sdk.clearAllSdkFilter()
        self.sdk.setTransMirror(False, False)
        self.sdk.setPointsCornerCut(False)
        self.sdk.setSdkCloudCoordType(self.module.ClOUDCOORD_TYPE.ClOUDCOORD_CAR)
        self.sdk.startup()
        self._started = True
        deadline = time.monotonic() + timeout_s
        while not self.sdk.isconnect():
            if self.error:
                raise RuntimeError(self.error)
            if time.monotonic() >= deadline:
                raise TimeoutError(f"M60 SDK connection timed out: {self.ip}")
            time.sleep(0.02)
        # A previous interrupted controller can leave the sensor streaming.
        # Do not accept startup frames before lens/config initialization.
        self.sdk.stop()
        for method, key in (("getDevInfo", "device_info"), ("getDevConfig", "device_config"),
                            ("getLensCalidata", "lens_parameters")):
            okay, value = getattr(self.sdk, method)()
            self.metadata[key] = _object_fields(value) if okay else {"read_success": False}
            if not okay and key != "lens_parameters":
                raise RuntimeError(f"M60 {method} failed; capture configuration cannot be established")
        self._accept_frames = True
        if not self.sdk.start(self.module.ImageType.IMG_POINTCLOUDAMP, False):
            raise RuntimeError("M60 SDK failed to start continuous point cloud stream")

    def close(self):
        if self._closing:
            return
        self._closing = True
        if self._started:
            self.sdk.stop()
            # Disable callbacks before joining native threads. The vendor binding
            # does not release the GIL around shutdown; a pending Python callback
            # must finish before the join to avoid a GIL/join deadlock.
            self.sdk.setCallback(None, None)
            time.sleep(0.1)
            self.sdk.shutdown()
        self.metadata["frame_callbacks"] = self._callbacks

