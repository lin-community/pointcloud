# pointcloud

Pure-Lin 3D point cloud processing library with spatial indexing (`KdTree3D`, `Octree`), geometric filtering & segmentation (`VoxelDownsample`, `StatisticalOutlierRemoval`, Jacobi `EstimateNormals`, deterministic `FitPlaneRansac`), and fail-closed PLY / PCD v0.7 / LAS 1.2 & 1.4 codecs.

- **100% Pure Lin (`[pure]`)**: Zero `std.ffi`, zero `@Extern`, zero `@Link`, zero external dependencies — compiles cleanly across native targets and `wasm32-wasi`.
- **Fail-Closed Binary & ASCII Codecs**: Strict bounds, finite-value, header-consistency, and OOM-guard checks on untrusted inputs.

## Installation

Add `lin-community/pointcloud` to your `lin.toml`:

```toml
[dependencies]
"lin-community/pointcloud" = ">=0.1.0"
```

## Module Overview

All public symbols are re-exported from the root `pointcloud` package via `pub import`:

| Module | Contents |
|---|---|
| `pointcloud.types` | `Point3D`, `Vec3`, `Mat4`, `Aabb3D`, `PointCloud`, `PointCloudError`, `PointCloudErrorKind` |
| `pointcloud.spatial` | Balanced `KdTree3D` (`Nearest`, `NearestK`, `RadiusSearch`), `Octree` (`QueryBox`, `QueryRadius`), `NeighborResult` |
| `pointcloud.ops` | `VoxelDownsample`, `StatisticalOutlierRemoval`, `StatisticalOutlierRemovalDetailed`, `EstimateNormals`, `EstimateNormalsOriented`, `JacobiEigen3x3`, `FitPlaneRansac`, `PlaneModel` |
| `pointcloud.codecs` | `EncodePly` / `DecodePly` (ASCII & binary LE), `EncodePcd` / `DecodePcd` (PCD v0.7 ASCII & binary), `EncodeLas` / `EncodeLasDefault` / `DecodeLas` / `DecodeLasHeader` (LAS 1.2 & 1.4, Point Formats 0 & 2) |

## Quick Start

```lin
import pointcloud {
	DecodePly
	EncodeLasDefault
	EstimateNormalsOriented
	FitPlaneRansac
	KdTree3D
	Point3D
	PointCloud
	StatisticalOutlierRemoval
	Vec3
	VoxelDownsample
}

fun ProcessScan(plyBytes: Slice[U8]) -> List[U8] ! pointcloud.PointCloudError {
	let raw = try DecodePly(plyBytes)
	let cleaned = try StatisticalOutlierRemoval(raw, 8, 1.5)
	let downsampled = try VoxelDownsample(cleaned, 0.05)
	let oriented = try EstimateNormalsOriented(downsampled, 12, Vec3.New(0.0, 0.0, 10.0))

	let planeFit = try FitPlaneRansac(oriented, 0.02, 200, 42u64)
	let tree = KdTree3D.Build(oriented)
	_ = tree.NearestK(Vec3.Zero(), 5)
	_ = planeFit.inlierIndices

	EncodeLasDefault(oriented)
}
```

## Development & Verification

```bash
lin fmt --check .
lin check --deny-warnings --include-tests .
lin check --deny-warnings --include-tests --target x86_64-linux .
lin check --deny-warnings --include-tests --target wasm32-wasi .
lin test --no-cache -v .
lin test --no-cache --race -v .
```

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
