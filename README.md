# pointcloud

Pure-Lin 3D point cloud processing library with spatial indexing (`KdTree3D`, `Octree`), geometric filtering & segmentation (`VoxelDownsample`, `StatisticalOutlierRemoval`, Jacobi `EstimateNormals`, deterministic `FitPlaneRansac`), and fail-closed PLY / PCD v0.7 / LAS 1.2 & 1.4 codecs.

- **100% Pure Lin (`[pure]`, `0 unsafe`)**: Zero `unsafe`, zero `std.ffi`, zero `@Extern`, zero `@Link`, zero external dependencies — compiles cleanly across native targets, `wasm32-wasi`, and `js-none`.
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

## Benchmarks (`Lin 0.22.0-rc.1`, Apple Silicon `aarch64-macos`)

Measured with `lin bench --opt speed --samples 5 --time 300ms .` (`0.1.1 -> 0.1.2`, `5 -> 0 unsafe`):

| Benchmark | `0.1.1` Median | `0.1.2` Median | Speedup | Allocs (`0.1.1 -> 0.1.2`) |
|---|---:|---:|---:|---:|
| `BenchFitPlaneRansac4000` | `3.2 ms` | `762.9 us` | **4.19×** | `24 -> 8` |
| `BenchPcdBinaryRoundTrip2000` | `1.5 ms` | `417.7 us` | **3.59×** | `84 -> 83` (`357.8 -> 187.5 KB`) |
| `BenchSor1000` | `5.3 ms` | `1.5 ms` | **3.53×** | `4023 -> 23` (**-99.4%**) |
| `BenchLasV14RoundTrip2000` | `1.0 ms` | `289.1 us` | **3.46×** | `4 -> 4` |
| `BenchKdTreeNearest64` | `81.4 us` | `25.2 us` | **3.23×** | `258 -> 0` (**`0 B/op`**) |
| `BenchPlyBinaryRoundTrip2000` | `1.2 ms` | `397.5 us` | **3.02×** | `57 -> 56` (`331.7 -> 182.9 KB`) |
| `BenchKdTreeRadius64` | `482.1 us` | `169.1 us` | **2.85×** | `349 -> 350` |
| `BenchEstimateNormals1000` | `7.2 ms` | `2.7 ms` | **2.67×** | `6012 -> 12` (**-99.8%**) |
| `BenchOctreeQueryRadius64` | `406.0 us` | `162.6 us` | **2.50×** | `349 -> 351` |
| `BenchVoxelDownsample4000` | `1.5 ms` | `623.4 us` | **2.41×** | `14 -> 6` |
| `BenchKdTreeNearestK12_64` | `316.2 us` | `182.7 us` | **1.73×** | `256 -> 129` (**-49.6%**) |
| `BenchKdTreeBuild4000` | `1.7 ms` | `981.6 us` | **1.73×** | `10 -> 10` |
| `BenchOctreeBuild4000` | `717.9 us` | `466.7 us` | **1.54×** | `2213 -> 19` (**-99.1%**) |

## Development & Verification

```bash
lin fmt --check .
lin check --deny-warnings --include-tests .
lin check --deny-warnings --include-tests --target x86_64-linux .
lin check --deny-warnings --include-tests --target wasm32-wasi .
lin test --no-cache -v .
lin test --no-cache --race -v .
lin bench --opt speed --samples 5 --time 300ms .
```

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
