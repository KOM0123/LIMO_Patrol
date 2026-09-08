"""Bounded visualization cloud accumulation and durable versioned PLY output.

This is not SLAM: it consumes already transformed map-frame coordinates and
never publishes map->odom. Revisions must be separated when the 2D map changes.
"""

import math
import os
from pathlib import Path
import tempfile
from uuid import uuid4


class VoxelCloud:
    """Retain the first finite point per voxel with a strict memory ceiling."""

    def __init__(self, voxel_size, max_voxels):
        if (not math.isfinite(voxel_size) or voxel_size <= 0
                or type(max_voxels) is not int or max_voxels <= 0):
            raise ValueError('positive finite voxel size and capacity required')
        self.size, self.limit = voxel_size, max_voxels
        self.points = {}
        self.full = False

    def add(self, points):
        added = 0
        for point in points:
            if len(point) != 3 or not all(math.isfinite(v) for v in point):
                continue
            key = tuple(math.floor(v / self.size) for v in point)
            if key in self.points:
                continue
            if len(self.points) >= self.limit:
                self.full = True
                continue
            self.points[key] = tuple(float(v) for v in point)
            added += 1
        return added

    def save(self, directory):
        """Create a unique file; never replace an existing map or revision."""
        root = Path(directory)
        if not root.is_absolute() or not root.is_dir() or root.is_symlink():
            raise ValueError('existing absolute nonsymlink output dir required')
        final = root / (str(uuid4()) + '.ply')
        fd, temporary = tempfile.mkstemp(prefix='.cloud-', dir=root)
        try:
            with os.fdopen(fd, 'w', encoding='ascii') as stream:
                stream.write('ply\nformat ascii 1.0\n')
                stream.write(f'element vertex {len(self.points)}\n')
                stream.write('property double x\nproperty double y\n')
                stream.write('property double z\nend_header\n')
                for point in self.points.values():
                    stream.write(' '.join(repr(v) for v in point) + '\n')
                stream.flush()
                os.fsync(stream.fileno())
            # Link is atomic and fails if the destination somehow exists.
            os.link(temporary, final)
            os.unlink(temporary)
            directory_fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
        return final
