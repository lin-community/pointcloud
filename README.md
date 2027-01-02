# pointcloud

Pure-Lin 3D point cloud processing library with spatial indexing (`KdTree3D`, `Octree`), geometric filtering & segmentation (`VoxelDownsample`, `StatisticalOutlierRemoval`, Jacobi `EstimateNormals`, deterministic `FitPlaneRansac`), and fail-closed PLY / PCD v0.7 / LAS 1.2 & 1.4 codecs.

- **100% Pure Lin (`[pure]`, `0 unsafe`)**: Zero `unsafe`, zero `std.ffi`, zero `@Extern`, zero `@Link`, zero external dependencies — compiles cleanly across native targets, `wasm32-wasi`, and `js-none`.
- **Fail-Closed Binary & ASCII Codecs**: Strict bounds, finite-value, header-consistency, and OOM-guard checks on untrusted inputs.

## Installation

Add `lin-community/pointcloud` to your `lin.toml`:

```toml
[dependencies]
"lin-community/pointcloud" = ">=0.1.4"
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

## Benchmarks (`Lin 0.22.0`, Apple Silicon `aarch64-macos`)

Measured with `lin bench --opt speed --time 100ms --samples 3 .` (`0.1.3 -> 0.1.4`, modularized `<= 391L` files, `0 unsafe`):

| Benchmark | `0.1.3` Median | `0.1.4` Median | `0.1.4` B/op | Allocs (`0.1.3 -> 0.1.4`) |
|---|---:|---:|---:|---:|
| `BenchKdTreeNearest64` | `26.3 us` | `26.3 us` | `0 B` | `0 -> 0` (**`0 B/op`**) |
| `BenchKdTreeRadius64` | `175.3 us` | `154.1 us` | `95.5 KB` | `350 -> 157` (**-55.1%**) |
| `BenchOctreeQueryRadius64` | `171.1 us` | `157.2 us` | `95.5 KB` | `350 -> 157` (**-55.1%**) |
| `BenchKdTreeNearestK12_64` | `188.9 us` | `190.2 us` | `23.0 KB` | `130 -> 128` |
| `BenchLasV14RoundTrip2000` | `306.2 us` | `303.6 us` | `145.0 KB` | `4 -> 4` |
| `BenchPlyBinaryRoundTrip2000` | `415.6 us` | `380.7 us` | `182.8 KB` | `56 -> 54` |
| `BenchPcdBinaryRoundTrip2000` | `437.9 us` | `476.3 us` | `186.9 KB` | `83 -> 65` (**-21.7%**) |
| `BenchOctreeBuild4000` | `510.4 us` | `457.0 us` | `461.4 KB` | `19 -> 19` |
| `BenchVoxelDownsample4000` | `615.4 us` | `680.9 us` | `390.7 KB` | `6 -> 6` |
| `BenchFitPlaneRansac4000` | `799.4 us` | `830.4 us` | `148.7 KB` | `8 -> 8` |
| `BenchKdTreeBuild4000` | `1.1 ms` | `996.8 us` | `344.0 KB` | `10 -> 10` |
| `BenchSor1000` | `1.7 ms` | `1.6 ms` | `150.8 KB` | `23 -> 23` |
| `BenchEstimateNormals1000` | `2.8 ms` | `2.8 ms` | `133.1 KB` | `12 -> 12` |

## Development & Verification

```bash
lin fmt --check .
lin check --deny-warnings --include-tests .
lin check --deny-warnings --include-tests --target x86_64-linux .
lin check --deny-warnings --include-tests --target x86_64-windows .
lin check --deny-warnings --include-tests --target wasm32-wasi .
lin test --no-cache -v .
lin test --no-cache --opt speed -v .
lin test --no-cache --race -v .
lin bench --opt speed --time 100ms --samples 3 .
```

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
