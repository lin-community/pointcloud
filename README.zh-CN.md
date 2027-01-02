# pointcloud

纯 Lin 3D 点云处理库，提供平衡 `KdTree3D` 与 `Octree` 空间索引、体素网格降采样（`VoxelDownsample`）、统计离群点去除（`StatisticalOutlierRemoval`）、基于 3×3 协方差矩阵 Jacobi 特征值求解器的法线估计（`EstimateNormals`）、确定性 RANSAC 平面分割（`FitPlaneRansac`），以及严格 fail-closed 校验的 PLY / PCD v0.7 / LAS 1.2 & 1.4 编解码器。

- **100% 纯 Lin（`[pure]`，`0 unsafe`）**：零 `unsafe`、零 `std.ffi`、零 `@Extern`、零 `@Link`、零外部依赖，原生、`wasm32-wasi` 与 `js-none` 跨目标直接通过。
- **Fail-Closed 安全解码**：对畸形文件头、非有限浮点数（`NaN`/`Inf`）、载荷截断、尾部脏字节及超大点云计数 OOM 进行严格拒绝。

## 安装

在 `lin.toml` 中添加依赖：

```toml
[dependencies]
"lin-community/pointcloud" = ">=0.1.4"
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

## 性能基准（`Lin 0.22.0`，Apple Silicon `aarch64-macos`）

使用 `lin bench --opt speed --time 100ms --samples 3 .` 实测（`0.1.3 -> 0.1.4`，模块化拆分后单文件 `<= 391L`，`0 unsafe`）：

| 基准项 | `0.1.3` 中位数 | `0.1.4` 中位数 | `0.1.4` 内存/op | 分配次数（`0.1.3 -> 0.1.4`） |
|---|---:|---:|---:|---:|
| `BenchKdTreeNearest64` | `26.3 us` | `26.3 us` | `0 B` | `0 -> 0`（**`0 B/op`**） |
| `BenchKdTreeRadius64` | `175.3 us` | `154.1 us` | `95.5 KB` | `350 -> 157`（**-55.1%**） |
| `BenchOctreeQueryRadius64` | `171.1 us` | `157.2 us` | `95.5 KB` | `350 -> 157`（**-55.1%**） |
| `BenchKdTreeNearestK12_64` | `188.9 us` | `190.2 us` | `23.0 KB` | `130 -> 128` |
| `BenchLasV14RoundTrip2000` | `306.2 us` | `303.6 us` | `145.0 KB` | `4 -> 4` |
| `BenchPlyBinaryRoundTrip2000` | `415.6 us` | `380.7 us` | `182.8 KB` | `56 -> 54` |
| `BenchPcdBinaryRoundTrip2000` | `437.9 us` | `476.3 us` | `186.9 KB` | `83 -> 65`（**-21.7%**） |
| `BenchOctreeBuild4000` | `510.4 us` | `457.0 us` | `461.4 KB` | `19 -> 19` |
| `BenchVoxelDownsample4000` | `615.4 us` | `680.9 us` | `390.7 KB` | `6 -> 6` |
| `BenchFitPlaneRansac4000` | `799.4 us` | `830.4 us` | `148.7 KB` | `8 -> 8` |
| `BenchKdTreeBuild4000` | `1.1 ms` | `996.8 us` | `344.0 KB` | `10 -> 10` |
| `BenchSor1000` | `1.7 ms` | `1.6 ms` | `150.8 KB` | `23 -> 23` |
| `BenchEstimateNormals1000` | `2.8 ms` | `2.8 ms` | `133.1 KB` | `12 -> 12` |

## 本地验证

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

## 许可证

采用 [Apache License 2.0](LICENSE) 开源许可协议。
