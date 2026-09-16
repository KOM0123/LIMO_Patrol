#!/usr/bin/env python3
"""Build browser map assets from the navigation package's PGM/PCD files."""

import argparse
import json
from pathlib import Path
import shutil

import numpy as np
from PIL import Image


def read_pcd_header(path):
    """Return parsed PCD header values and the byte offset of binary data."""
    values = {}
    with Path(path).open('rb') as handle:
        while True:
            line = handle.readline()
            if not line:
                raise ValueError('PCD header has no DATA line')
            text = line.decode('ascii').strip()
            if not text or text.startswith('#'):
                continue
            key, *items = text.split()
            values[key.upper()] = items
            if key.upper() == 'DATA':
                if items != ['binary']:
                    raise ValueError('only binary PCD files are supported')
                return values, handle.tell()


def pcd_dtype(header):
    fields = header.get('FIELDS', [])
    sizes = [int(item) for item in header.get('SIZE', [])]
    types = header.get('TYPE', [])
    counts = [int(item) for item in header.get('COUNT', ['1'] * len(fields))]
    if not (fields and len(fields) == len(sizes) == len(types) == len(counts)):
        raise ValueError('invalid PCD FIELDS/SIZE/TYPE/COUNT header')
    formats = []
    for size, kind, count in zip(sizes, types, counts):
        code = {('F', 4): '<f4', ('F', 8): '<f8',
                ('U', 1): 'u1', ('U', 2): '<u2', ('U', 4): '<u4',
                ('I', 1): 'i1', ('I', 2): '<i2', ('I', 4): '<i4'}.get(
                    (kind, size))
        if code is None:
            raise ValueError(f'unsupported PCD field type {kind}{size}')
        formats.append(code if count == 1 else (code, (count,)))
    dtype = np.dtype({'names': fields, 'formats': formats})
    for required in ('x', 'y', 'z', 'rgb'):
        if required not in dtype.names:
            raise ValueError(f'PCD field {required} is required')
    return dtype


def convert_pcd(pcd_path, output_path, voxel_size=0.05):
    """Write xyz + RGBA interleaved vertices, keeping one point per voxel."""
    if voxel_size <= 0:
        raise ValueError('voxel_size must be positive')
    header, offset = read_pcd_header(pcd_path)
    dtype = pcd_dtype(header)
    count = int((header.get('POINTS') or header.get('WIDTH') or ['0'])[0])
    if count <= 0:
        raise ValueError('PCD point count must be positive')
    points = np.memmap(
        pcd_path, dtype=dtype, mode='r', offset=offset, shape=(count,))
    coordinates = np.column_stack((points['x'], points['y'], points['z'])).astype(
        np.float32, copy=False)
    finite = np.isfinite(coordinates).all(axis=1)
    source_indices = np.flatnonzero(finite)
    coordinates = coordinates[finite]
    voxels = np.floor(coordinates / np.float32(voxel_size)).astype(np.int32)
    _, first = np.unique(voxels, axis=0, return_index=True)
    first.sort()
    source_indices = source_indices[first]
    coordinates = coordinates[first]

    rgb = np.asarray(points['rgb'][source_indices]).view(np.uint32)
    vertices = np.empty(coordinates.shape[0], dtype=np.dtype([
        ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgba', 'u1', (4,)),
    ]))
    vertices['x'], vertices['y'], vertices['z'] = coordinates.T
    vertices['rgba'][:, 0] = (rgb >> 16) & 0xff
    vertices['rgba'][:, 1] = (rgb >> 8) & 0xff
    vertices['rgba'][:, 2] = rgb & 0xff
    vertices['rgba'][:, 3] = 255
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    vertices.tofile(output_path)
    return int(vertices.shape[0])


def convert_pgm(pgm_path, output_path):
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with Image.open(pgm_path) as image:
        image.save(output_path, format='PNG', optimize=True)
        return image.size


def prepare_assets(map_yaml, pcd_path, output_dir, voxel_size=0.05):
    """Generate the three static fallbacks consumed by map3d.js."""
    import yaml

    map_yaml = Path(map_yaml)
    output_dir = Path(output_dir)
    metadata = yaml.safe_load(map_yaml.read_text(encoding='utf-8'))
    image_path = map_yaml.parent / metadata['image']
    output_dir.mkdir(parents=True, exist_ok=True)
    width, height = convert_pgm(image_path, output_dir / 'mapping.png')
    point_count = convert_pcd(
        pcd_path, output_dir / 'mapping_cloud_5cm.bin', voxel_size)
    browser_metadata = dict(metadata)
    browser_metadata['image'] = 'mapping.png'
    (output_dir / 'mapping.yaml').write_text(
        yaml.safe_dump(browser_metadata, sort_keys=False), encoding='utf-8')
    manifest = {
        'source_map': map_yaml.name,
        'source_cloud': Path(pcd_path).name,
        'width': width,
        'height': height,
        'resolution': float(metadata['resolution']),
        'origin': metadata['origin'],
        'voxel_size': float(voxel_size),
        'point_count': point_count,
    }
    (output_dir / 'mapping_assets.json').write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8')
    return manifest


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map-yaml', required=True)
    parser.add_argument('--pcd', required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--voxel-size', type=float, default=0.05)
    args = parser.parse_args()
    manifest = prepare_assets(
        args.map_yaml, args.pcd, args.output_dir, args.voxel_size)
    print(json.dumps(manifest, ensure_ascii=False))


if __name__ == '__main__':
    main()
