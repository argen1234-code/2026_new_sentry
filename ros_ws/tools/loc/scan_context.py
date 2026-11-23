#!/usr/bin/env python3
"""Build and query a Scan Context index at surveyed, lidar-height viewpoints."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial import cKDTree


VERSION = 1


def map_digest(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_xyz(path):
    # PCL handles binary_compressed and the point fields present in both lab maps.
    with TemporaryDirectory(prefix="loc-pcd-") as temp:
        binary = Path(temp) / "cloud.pcd"
        subprocess.run(["pcl_convert_pcd_ascii_binary", str(path.resolve()), str(binary), "1"],
                       check=True, capture_output=True)
        with binary.open("rb") as stream:
            header = {}
            while line := stream.readline():
                name, *values = line.decode("ascii").split()
                header[name] = values
                if name == "DATA":
                    break
            if header.get("DATA") != ["binary"]:
                raise ValueError("PCD converter did not produce binary data")
            fields = header["FIELDS"]
            counts = header.get("COUNT", [1] * len(fields))
            dtype = np.dtype([
                (name, f"<{kind.lower()}{size}", (int(count),))
                for name, kind, size, count in zip(fields, header["TYPE"], header["SIZE"], counts)
            ])
            data = np.fromfile(stream, dtype=dtype, count=int(header["POINTS"][0]))
        if len(data) != int(header["POINTS"][0]):
            raise ValueError("PCD payload is truncated")
        points = np.column_stack([data[axis][:, 0] for axis in ("x", "y", "z")])
        return points[np.isfinite(points).all(axis=1)]


def describe(points, rings, sectors, radius, lidar_height):
    ranges = np.linalg.norm(points[:, :2], axis=1)
    use = (ranges > 0) & (ranges <= radius)
    points, ranges = points[use], ranges[use]
    radial = np.minimum((ranges * rings / radius).astype(int), rings - 1)
    azimuth = np.mod(np.arctan2(points[:, 1], points[:, 0]), 2 * np.pi)
    bearings = np.minimum((azimuth * sectors / (2 * np.pi)).astype(int), sectors - 1)
    image = np.full((rings, sectors), -np.inf, dtype=np.float32)
    np.maximum.at(image, (radial, bearings), points[:, 2] + lidar_height)
    image[~np.isfinite(image)] = 0
    return image


def build(args):
    points = load_xyz(args.map)
    viewpoints = np.loadtxt(args.viewpoints, delimiter=",", ndmin=2)
    if viewpoints.shape[1] != 3 or not viewpoints.size or not np.isfinite(viewpoints).all():
        raise ValueError("Viewpoints must be finite lidar x,y,z coordinates, one per CSV row")
    tree = cKDTree(points[:, :2])
    images = []
    for viewpoint in viewpoints:
        cloud = points[tree.query_ball_point(viewpoint[:2], args.radius)] - viewpoint
        images.append(describe(cloud, args.rings, args.sectors, args.radius, args.lidar_height))
    images = np.stack(images)
    if not np.all(np.any(images, axis=(1, 2))):
        raise ValueError("At least one viewpoint had no valid descriptor")
    metadata = {
        "version": VERSION, "map_sha256": map_digest(args.map), "rings": args.rings,
        "sectors": args.sectors, "radius": args.radius, "lidar_height": args.lidar_height,
    }
    with args.output.open("xb") as output:
        np.savez_compressed(output, viewpoints=viewpoints, images=images,
                            metadata=json.dumps(metadata))
    print(f"Saved {len(images)} descriptors to {args.output}")


def query(args):
    with np.load(args.index, allow_pickle=False) as index:
        metadata = json.loads(index["metadata"].item())
        images = index["images"]
        viewpoints = index["viewpoints"]
    if metadata["version"] != VERSION or metadata["map_sha256"] != map_digest(args.map):
        raise ValueError("Descriptor index version or point cloud digest does not match")
    params = [metadata[key] for key in ("rings", "sectors", "radius", "lidar_height")]
    image = describe(load_xyz(args.scan), *params)
    sectors = metadata["sectors"]
    source_norm = np.linalg.norm(image, axis=0)
    target_norm = np.linalg.norm(images, axis=1)
    scores = np.full((sectors, len(images)), -np.inf)
    for shift in range(sectors):
        source = np.roll(image, shift, axis=1)
        denominator = np.roll(source_norm, shift) * target_norm
        valid = denominator > 0
        overlap = valid.sum(axis=1)
        cosine = np.divide((source * images).sum(axis=1), denominator,
                           out=np.zeros_like(denominator), where=valid)
        scores[shift] = np.divide(cosine.sum(axis=1), overlap,
                                  out=np.full(len(images), -np.inf),
                                  where=(overlap >= args.min_sectors))
    best_shift = scores.argmax(axis=0)
    best_score = scores.max(axis=0)
    order = np.argsort(-best_score, kind="stable")
    results = []
    for idx in order[np.isfinite(best_score[order])][:args.top_k]:
        yaw = (best_shift[idx] * 2 * np.pi / sectors + np.pi) % (2 * np.pi) - np.pi
        results.append({"xyz": viewpoints[idx].tolist(), "yaw_rad": float(yaw),
                        "descriptor_score": float(best_score[idx])})
    print(json.dumps(results, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    builder = commands.add_parser("build")
    builder.add_argument("map", type=Path)
    builder.add_argument("viewpoints", type=Path, help="CSV with lidar x,y,z positions")
    builder.add_argument("output", type=Path)
    builder.add_argument("--rings", type=int, default=20)
    builder.add_argument("--sectors", type=int, default=60)
    builder.add_argument("--radius", type=float, default=12.0)
    builder.add_argument("--lidar-height", type=float, default=0.35)
    reader = commands.add_parser("query")
    reader.add_argument("index", type=Path)
    reader.add_argument("map", type=Path)
    reader.add_argument("scan", type=Path, help="Gravity-aligned local lidar PCD")
    reader.add_argument("--top-k", type=int, default=10)
    reader.add_argument("--min-sectors", type=int, default=6)
    args = parser.parse_args()
    if args.command == "build":
        if args.rings < 1 or args.sectors < 1 or not (np.isfinite(args.radius) and args.radius > 0):
            parser.error("Positive rings, sectors and radius are required")
        if not np.isfinite(args.lidar_height):
            parser.error("Lidar height must be finite")
        build(args)
    else:
        if args.top_k < 1 or args.min_sectors < 1:
            parser.error("Positive top-k and minimum sector overlap are required")
        query(args)


if __name__ == "__main__":
    main()
