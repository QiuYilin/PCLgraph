# PCLgraph filter scene regression

这个测试覆盖 manifest 里全部 30 个 `pcl.filter.*` 节点。固定种子合成场景只用于无窗口统计和断言，不作为用户示例；全部输入在运行时生成，仓库不提交 PCD。

## 输入场景

`PrepareFilterScene` 在工程根目录写出下列文件，固定种子 `20261207`：

| 文件 | 点类型 | 形状 | 用途 |
| --- | --- | --- | --- |
| `filter-input.pcd` | xyz | 10,000 点，`height=1` | 大多数滤波分支的主输入 |
| `filter-input-organized.pcd` | xyz | `100 x 100`，10,000 点 | `MedianFilter`、`FastBilateralFilter`、`FastBilateralFilterOMP` 要求 organized |
| `filter-input-xyzi.pcd` | xyzi | 10,000 点，`intensity = z` | `BilateralFilter` |
| `filter-input-xyzrgbl.pcd` | xyzrgbl | 10,000 点，`label = x > 0 ? 1 : 2` | `VoxelGridLabel` |
| `filter-input-nan.pcd` | xyz | 主输入替换 20 个点为 NaN | `RemoveNan` |
| `filter-hull.pcd` | xyz | 约 300 点的球状簇 | `ConvexHull` → `CropHull` |
| `filter-camera-source.pcd` | xyz | 干净表面子集 | `ICP` 的 source |
| `filter-camera-target.pcd` | xyz | 干净表面沿 z 平移 `0.5` | `ICP` 的 target，位姿供 `FrustumCulling` |

主表面为

```text
z = 0.5 + 0.05*sin(5x)*cos(5y) + 0.1*step(x > 0.15) + 0.12*gaussian_bump + noise
```

`x,y ∈ [-0.6, 0.6]`，噪声 `σ = 0.004`。约 300 个网格点被替换成球状簇（中心 `(0.4, 0.4, 0.55)`，半径 `0.08`），另有约 3%（300 个）网格点替换成空间离群点。`filter-input.pcd` 保持 `width/height` 不变（`height=1` 的扁平云）。

organized 与 unorganized 分开的原因：`MedianFilter` 和两个 fast bilateral 节点在 PCL 中要求 organized 输入；而 `StatisticalOutlierRemoval`、`RadiusOutlierRemoval`、`LocalMaximum` 在 organized 但非投影相机产生的合成云上会初始化 `OrganizedNeighbor` 失败（PCL 1.15.1 行为）。因此主输入保持 unorganized，organized 需求单独一份文件。

测试工程里的 Reader 使用显式 `point_type`（xyz / xyzi / xyzrgbl），不依赖 PCD 头推断。夹具在 `tests/filter_scene/filter-project`；运行时复制到 exe 旁，先生成上表的输入 PCD。

## 运行

```powershell
./build/bin/Release/pclgraph-filter-scene-check.exe
```

也可以直接跑 CTest：

```powershell
ctest --test-dir build -C Release -R pclgraph_filter_scene_check --output-on-failure
```

参数：

- `--project <dir>`：工程目录，默认 exe 旁 `filter-project`。
- `--out <dir>`：输出 PCD 目录，默认 `<project>/output`。

程序顺序：生成输入 → 打开工程 → 打印每张 graph 的节点/连线数并检查连线与图备注 → 跑全部 graph → 打印对比表 → 写 PCD → 断言。任一断言失败返回非零。

## 5 张 graph

每张图的顶层 `remark` 说明这张图的筛选主题；`--check` 会拒绝缺图备注的工程。

```text
graph-000  filter-input.pcd ─┬─ VoxelGrid
                             ├─ ApproximateVoxelGrid
                             ├─ UniformSampling
                             ├─ FarthestPointSampling
                             ├─ RandomSample
                             ├─ GridMinimum
                             ├─ LocalMaximum
                             ├─ VoxelGridCovariance
                             └─ VoxelGridOcclusionEstimation (output 1: DoubleData)

graph-001  filter-input.pcd ─┬─ StatisticalOutlierRemoval
                             ├─ RadiusOutlierRemoval
                             ├─ NormalEstimation -> Convert -> ShadowPoints(normals)
                             └─ RemoveNan
          filter-input-organized.pcd ─┬─ MedianFilter
                                       ├─ FastBilateralFilter
                                       └─ FastBilateralFilterOMP
          filter-input-xyzi.pcd ── BilateralFilter
          filter-input-nan.pcd  ── RemoveNan

graph-002  filter-input.pcd ─┬─ PassThrough
                             ├─ CropBox
                             ├─ ConditionalRemoval
                             ├─ CropHull (hull: filter-hull.pcd -> ConvexHull 3D)
                             ├─ ExtractIndices (SAC inliers)
                             ├─ ProjectInliers (SAC model)
                             ├─ ModelOutlierRemoval (SAC model)
                             └─ FrustumCulling (camera: camera-source/target -> ICP)

graph-003  filter-input.pcd ── NormalEstimation ─┬─ Convert -> NormalSpaceSampling / CovarianceSampling
                                                  ├─ NormalRefinement
                                                  └─ SamplingSurfaceNormal

graph-004  filter-input-xyzrgbl.pcd ── VoxelGridLabel
```

`CropHull` 的 `dim=1` 对应 PCL 的 3D；`crop_outside=false` 表示移除凸包内部点、保留外部点。

## 30 个算子

| # | graph | 节点 | type id | 关键参数 |
| --- | --- | --- | --- | --- |
| 1 | Sampling | Voxel Grid | `pcl.filter.voxel_grid` | leaf `0.04` |
| 2 | Sampling | Approximate Voxel | `pcl.filter.approximate_voxel_grid` | leaf `0.04` |
| 3 | Sampling | Uniform Sampling | `pcl.filter.uniform_sampling` | radius `0.05` |
| 4 | Sampling | Farthest Point | `pcl.filter.farthest_point_sampling` | sample `500` |
| 5 | Sampling | Random Sample | `pcl.filter.random_sample` | sample `500` |
| 6 | Sampling | Grid Minimum | `pcl.filter.grid_minimum` | resolution `0.05` |
| 7 | Sampling | Local Maximum | `pcl.filter.local_maximum` | radius `0.08` |
| 8 | Sampling | Voxel Covariance | `pcl.filter.voxel_grid_covariance` | leaf `0.04`，min_points `3` |
| 9 | Sampling | Voxel Occlusion | `pcl.filter.voxel_grid_occlusion_estimation` | leaf `0.04` |
| 10 | Outlier & Smoothing | Statistical Outlier | `pcl.filter.statistical_outlier_removal` | mean_k `20`，stddev `1.0` |
| 11 | Outlier & Smoothing | Radius Outlier | `pcl.filter.radius_outlier_removal` | radius `0.03`，min_neighbors `5` |
| 12 | Outlier & Smoothing | Median | `pcl.filter.median_filter` | window `5` |
| 13 | Outlier & Smoothing | Bilateral | `pcl.filter.bilateral_filter` | sigma_s `15`，sigma_r `0.05` |
| 14 | Outlier & Smoothing | Fast Bilateral | `pcl.filter.fast_bilateral_filter` | sigma_s `15`，sigma_r `0.05` |
| 15 | Outlier & Smoothing | Fast Bilateral OMP | `pcl.filter.fast_bilateral_filter_omp` | sigma_s `15`，sigma_r `0.05`，threads `1` |
| 16 | Outlier & Smoothing | Shadow Points | `pcl.filter.shadow_points` | threshold `0` |
| 17 | Outlier & Smoothing | Remove NaN | `pcl.filter.remove_nan` | 无 |
| 18 | ROI & Model | Pass Through | `pcl.filter.passthrough` | z `[0.45, 0.65]` |
| 19 | ROI & Model | Crop Box | `pcl.filter.crop_box` | 中心盒子 `0.6 x 0.6 x 0.3` |
| 20 | ROI & Model | Conditional | `pcl.filter.conditional_removal` | x `GT 0.1` |
| 21 | ROI & Model | Crop Hull | `pcl.filter.crop_hull` | dim 3D，crop_outside `false` |
| 22 | ROI & Model | Extract Inliers | `pcl.filter.extract_indices` | SAC inliers |
| 23 | ROI & Model | Project Inliers | `pcl.filter.project_inliers` | SAC model |
| 24 | ROI & Model | Model Outlier | `pcl.filter.model_outlier_removal` | threshold `0.03` |
| 25 | ROI & Model | Frustum | `pcl.filter.frustum_culling` | FOV `60/45`，near `0.05`，far `2.0` |
| 26 | Normal Based | Covariance Sampling | `pcl.filter.covariance_sampling` | number_samples `500` |
| 27 | Normal Based | Normal Space Sampling | `pcl.filter.normal_space_sampling` | sample `500`，bins `10/10/10` |
| 28 | Normal Based | Normal Refinement | `pcl.filter.normal_refinement` | k `10`，iterations `15` |
| 29 | Normal Based | Surface Normal Sampling | `pcl.filter.sampling_surface_normal` | sample `500`，ratio `0.2` |
| 30 | Specialized Type | Voxel Grid Label | `pcl.filter.voxel_grid_label` | leaf `0.04` |

`SamplingSurfaceNormal` 的 `ratio` 必须大于 0；为 0 时 PCL 会打印错误并返回空云。示例取 `0.2`。

## 输出

每个滤波节点输出 0 写到 `<project>/output/<graph>__<node>.pcd`。文件名里的空格和特殊字符替换成 `-`。`VoxelGridOcclusionEstimation` 的输出 1 是 `DoubleData`（遮挡体素数），只进入对比表，不写 PCD。

对比表列：

```text
graph | filter node | type id | input type/points | output type/points | removed% | organized | key params
```

断言：

- `filter_scene` 工程恰好 30 个滤波节点。
- 每个节点输出点数大于 0。
- `ProjectInliers`、`NormalRefinement`、`MedianFilter`、`BilateralFilter`、`FastBilateralFilter`、`FastBilateralFilterOMP` 输出点数等于输入点数。
- `RemoveNan` 输出点数严格小于输入点数。
- 其余节点输出点数不超过输入点数。
- `SamplingSurfaceNormal`、`NormalRefinement` 输出 `xyznormal`；`VoxelGridLabel` 输出 `xyzrgbl`；`BilateralFilter` 输出 `xyzi`。
- `VoxelGridOcclusionEstimation` 的输出 1 存在且非负。

## 不是 UI 示例

这个夹具只服务于覆盖回归，`pclgraph-ui-example` 默认打开 `examples/ui/projects/demo`；UI 的 `--check` 不再生成滤波输入或打印滤波对比表。
