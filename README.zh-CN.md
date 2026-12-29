# pointcloud

纯 Lin 3D 点云处理库，提供平衡 `KdTree3D` 与 `Octree` 空间索引、体素网格降采样（`VoxelDownsample`）、统计离群点去除（`StatisticalOutlierRemoval`）、基于 3×3 协方差矩阵 Jacobi 特征值求解器的法线估计（`EstimateNormals`）、确定性 RANSAC 平面分割（`FitPlaneRansac`），以及严格 fail-closed 校验的 PLY / PCD v0.7 / LAS 1.2 & 1.4 编解码器。

- **100% 纯 Lin（`[pure]`）**：零 `std.ffi`、零 `@Extern`、零 `@Link`、零外部依赖，原生与 `wasm32-wasi` 跨目标直接通过。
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

## 本地验证

```bash
lin fmt --check .
lin check --deny-warnings --include-tests .
lin check --deny-warnings --include-tests --target x86_64-linux .
lin check --deny-warnings --include-tests --target wasm32-wasi .
lin test --no-cache -v .
lin test --no-cache --race -v .
```

## 许可证

采用 [Apache License 2.0](LICENSE) 开源许可协议。
