# pointcloud

纯 Lin 3D 点云处理库，提供平衡 `KdTree3D` 与 `Octree` 空间索引、体素网格降采样（`VoxelDownsample`）、统计离群点去除（`StatisticalOutlierRemoval`）、基于 3×3 协方差矩阵 Jacobi 特征值求解器的法线估计（`EstimateNormals`）、确定性 RANSAC 平面分割（`FitPlaneRansac`），以及严格 fail-closed 校验的 PLY / PCD v0.7 / LAS 1.2 & 1.4 编解码器。

- **100% 纯 Lin（`[pure]`，`0 unsafe`）**：零 `unsafe`、零 `std.ffi`、零 `@Extern`、零 `@Link`、零外部依赖，原生、`wasm32-wasi` 与 `js-none` 跨目标直接通过。
- **Fail-Closed 安全解码**：对畸形文件头、非有限浮点数（`NaN`/`Inf`）、载荷截断、尾部脏字节及超大点云计数 OOM 进行严格拒绝。

## 安装

在 `lin.toml` 中添加依赖：

```toml
[dependencies]
"lin-community/pointcloud" = ">=0.1.0"
```

## 模块结构

所有公共 API 均通过根模块 `pointcloud` 的 `pub import` 统一导出：

| 子模块 | 核心能力 |
|---|---|
| `pointcloud.types` | `Point3D`、`Vec3`、`Mat4`、`Aabb3D`、`PointCloud`、`PointCloudError`、`PointCloudErrorKind` |
| `pointcloud.spatial` | 平衡 3D `KdTree3D`（`Nearest`、`NearestK`、`RadiusSearch`）、`Octree`（`QueryBox`、`QueryRadius`）、`NeighborResult` |
| `pointcloud.ops` | `VoxelDownsample`、`StatisticalOutlierRemoval`、`StatisticalOutlierRemovalDetailed`、`EstimateNormals`、`EstimateNormalsOriented`、`JacobiEigen3x3`、`FitPlaneRansac`、`PlaneModel` |
| `pointcloud.codecs` | PLY（ASCII 与 binary little-endian）、PCD v0.7（ASCII 与 binary）、LAS 1.2 / 1.4（公开文件头 + Point Data Record Format 0 & 2 缩放/偏移编解码） |

## 快速开始

```lin
import pointcloud {
	DecodePly
	EncodeLasDefault
	EstimateNormalsOriented
	FitPlaneRansac
	KdTree3D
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

## 性能基准（`Lin 0.22.0-rc.1`，Apple Silicon `aarch64-macos`）

使用 `lin bench --opt speed --samples 5 --time 300ms .` 实测（`0.1.1 -> 0.1.2`，`5 -> 0 unsafe`）：

| 基准项 | `0.1.1` 中位数 | `0.1.2` 中位数 | 加速比 | 分配次数（`0.1.1 -> 0.1.2`） |
|---|---:|---:|---:|---:|
| `BenchFitPlaneRansac4000` | `3.2 ms` | `762.9 us` | **4.19×** | `24 -> 8` |
| `BenchPcdBinaryRoundTrip2000` | `1.5 ms` | `417.7 us` | **3.59×** | `84 -> 83`（`357.8 -> 187.5 KB`） |
| `BenchSor1000` | `5.3 ms` | `1.5 ms` | **3.53×** | `4023 -> 23`（**-99.4%**） |
| `BenchLasV14RoundTrip2000` | `1.0 ms` | `289.1 us` | **3.46×** | `4 -> 4` |
| `BenchKdTreeNearest64` | `81.4 us` | `25.2 us` | **3.23×** | `258 -> 0`（**`0 B/op`**） |
| `BenchPlyBinaryRoundTrip2000` | `1.2 ms` | `397.5 us` | **3.02×** | `57 -> 56`（`331.7 -> 182.9 KB`） |
| `BenchKdTreeRadius64` | `482.1 us` | `169.1 us` | **2.85×** | `349 -> 350` |
| `BenchEstimateNormals1000` | `7.2 ms` | `2.7 ms` | **2.67×** | `6012 -> 12`（**-99.8%**） |
| `BenchOctreeQueryRadius64` | `406.0 us` | `162.6 us` | **2.50×** | `349 -> 351` |
| `BenchVoxelDownsample4000` | `1.5 ms` | `623.4 us` | **2.41×** | `14 -> 6` |
| `BenchKdTreeNearestK12_64` | `316.2 us` | `182.7 us` | **1.73×** | `256 -> 129`（**-49.6%**） |
| `BenchKdTreeBuild4000` | `1.7 ms` | `981.6 us` | **1.73×** | `10 -> 10` |
| `BenchOctreeBuild4000` | `717.9 us` | `466.7 us` | **1.54×** | `2213 -> 19`（**-99.1%**） |

## 本地验证

```bash
lin fmt --check .
lin check --deny-warnings --include-tests .
lin check --deny-warnings --include-tests --target x86_64-linux .
lin check --deny-warnings --include-tests --target wasm32-wasi .
lin test --no-cache -v .
lin test --no-cache --race -v .
lin bench --opt speed --samples 5 --time 300ms .
```

## 许可证

采用 [Apache License 2.0](LICENSE) 开源许可协议。
