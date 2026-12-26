"""Pure NumPy helpers for ROS PointCloud2 XYZ decoding and bounded voxel mapping.

No ROS imports, no disk IO: everything works on in-memory buffers and arrays.
"""

from collections import OrderedDict

import numpy as np

# ROS PointField datatype codes supported for XYZ decoding.
ROS_FLOAT32 = 7
ROS_FLOAT64 = 8
_FLOAT_CODES = {ROS_FLOAT32: "f4", ROS_FLOAT64: "f8"}
_XYZ_NAMES = ("x", "y", "z")


def _is_int(value):
    """True for a real integer (bool is rejected)."""
    return isinstance(value, (int, np.integer)) and not isinstance(value, bool)


def _parse_fields(fields, point_step, prefix):
    """Validate XYZ fields and build a per-point structured dtype."""
    table = {}
    for field in fields:
        try:
            name, offset, datatype, count = field[:4]
        except (TypeError, ValueError):
            raise ValueError("field must be a (name, offset, datatype, count) tuple")
        if name in _XYZ_NAMES and name not in table:
            if datatype not in _FLOAT_CODES:
                raise ValueError(f"unsupported datatype {datatype!r} for field {name!r}")
            if not _is_int(offset) or offset < 0:
                raise ValueError(f"invalid offset for field {name!r}")
            if not _is_int(count) or count < 1:
                raise ValueError(f"invalid count for field {name!r}")
            size = np.dtype(_FLOAT_CODES[datatype]).itemsize * int(count)
            if offset + size > point_step:
                raise ValueError(f"field {name!r} overruns point_step")
            table[name] = (int(offset), _FLOAT_CODES[datatype], int(count))

    missing = [name for name in _XYZ_NAMES if name not in table]
    if missing:
        raise ValueError(f"missing required field(s): {', '.join(missing)}")

    formats = []
    offsets = []
    for name in _XYZ_NAMES:
        offset, code, count = table[name]
        offsets.append(offset)
        if count == 1:
            formats.append(prefix + code)
        else:
            formats.append((prefix + code, (count,)))
    return np.dtype(
        {"names": list(_XYZ_NAMES), "formats": formats,
         "offsets": offsets, "itemsize": point_step}
    )


def decode_xyz(data, width, height, point_step, row_step, fields, is_bigendian):
    """Decode PointCloud2 XYZ fields into an ``(N, 3)`` float64 array.

    Honors arbitrary field offsets, row padding and buffer endianness. The input
    buffer is only read, never modified. Malformed layouts raise ``ValueError``
    before any buffer access. Empty clouds yield an empty ``(0, 3)`` array.
    """
    try:
        buffer = memoryview(data).cast('B')
    except (TypeError, ValueError):
        raise ValueError("data must be a contiguous byte buffer") from None
    if not _is_int(width) or width < 0:
        raise ValueError("width must be a non-negative integer")
    if not _is_int(height) or height < 0:
        raise ValueError("height must be a non-negative integer")
    if not _is_int(point_step) or point_step < 1:
        raise ValueError("point_step must be a positive integer")
    if not _is_int(row_step) or row_step < 0:
        raise ValueError("row_step must be a non-negative integer")

    if width == 0 or height == 0:
        return np.zeros((0, 3), dtype=np.float64)

    row_bytes = width * point_step
    if row_step < row_bytes:
        raise ValueError("row_step is too small for width * point_step")

    prefix = ">" if is_bigendian else "<"
    dtype = _parse_fields(fields, point_step, prefix)

    required = (height - 1) * row_step + row_bytes
    if buffer.nbytes < required:
        raise ValueError("buffer is smaller than the described cloud layout")

    points = np.empty((height, width, 3), dtype=np.float64)
    for row in range(height):
        records = np.frombuffer(
            buffer, dtype=dtype, count=width, offset=row * row_step
        )
        for column, name in enumerate(_XYZ_NAMES):
            values = records[name]
            if values.ndim > 1:
                values = values[:, 0]
            points[row, :, column] = values
    return points.reshape(-1, 3)


class VoxelMap:
    """Bounded world-coordinate voxel map plus the latest sensor frame."""

    def __init__(self, voxel_size=0.1, max_points=80000, max_frame_points=6000):
        """Create a map; configuration is validated eagerly.

        ``max_points`` is a rolling LRU cap, or ``None`` to retain all voxels.
        """
        size = float(voxel_size)
        if not np.isfinite(size) or size <= 0.0:
            raise ValueError("voxel_size must be finite and positive")
        # ``max_points=None`` means keep every voxel (no eviction).
        if max_points is not None and (not _is_int(max_points) or max_points < 1):
            raise ValueError("max_points must be a positive integer or None")
        if not _is_int(max_frame_points) or max_frame_points < 1:
            raise ValueError("max_frame_points must be a positive integer")

        self.voxel_size = size
        self.max_points = None if max_points is None else int(max_points)
        self.max_frame_points = int(max_frame_points)
        # Ordered oldest -> newest, so dropping from the front is LRU eviction.
        self._voxels = OrderedDict()
        self._frame = np.zeros((0, 3), dtype=np.float64)

    def add(self, points):
        """Add an ``(N, 3)`` batch, dropping non-finite rows; returns nothing."""
        array = np.asarray(points)
        if array.ndim != 2 or array.shape[1] != 3:
            raise ValueError("points must have shape (N, 3)")
        if array.dtype.kind not in "iuf":
            raise ValueError("points must be a real numeric array")

        finite = np.isfinite(array).all(axis=1)
        # Copy so the caller's array is never aliased or mutated.
        clean = np.array(array[finite], dtype=np.float64).reshape(-1, 3)
        self._frame = self._sample(clean)

        if clean.shape[0]:
            cells = np.floor(clean / self.voxel_size).astype(np.int64)
            for cell, point in zip(cells, clean):
                key = (int(cell[0]), int(cell[1]), int(cell[2]))
                # Most recent representative wins; refresh its recency.
                self._voxels[key] = (float(point[0]), float(point[1]), float(point[2]))
                self._voxels.move_to_end(key)

            if self.max_points is not None:
                while len(self._voxels) > self.max_points:
                    self._voxels.popitem(last=False)

    def _sample(self, frame):
        """Deterministically reduce a frame to at most ``max_frame_points``."""
        if frame.shape[0] <= self.max_frame_points:
            return frame
        index = np.linspace(
            0, frame.shape[0] - 1, self.max_frame_points
        ).round().astype(np.int64)
        return frame[np.unique(index)]

    def snapshot(self):
        """Return independent ``(map_points, current_points)`` float32 copies."""
        if self._voxels:
            map_points = np.array(list(self._voxels.values()), dtype="<f4")
        else:
            map_points = np.zeros((0, 3), dtype="<f4")
        current = np.array(self._frame, dtype="<f4", order='C', copy=True).reshape(-1, 3)
        return np.ascontiguousarray(map_points).reshape(-1, 3), current
