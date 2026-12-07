# PCL 滤波模块节点覆盖

针对本机 vcpkg `PCL 1.15.1`（`C:/vcpkg/installed/x64-windows/include/pcl/filters`）逐头文件核对 manifest。`Status` 取值：已实现、已补齐（本次新增）、不适用（基类/工具）、未纳入（设计暂缓）。

覆盖检查由 `tests/filter_scene` 的 `pclgraph-filter-scene-check` 运行，是回归测试，不是用户示例。

## `pcl/filters`

| Header | Class | Node | Status |
| --- | --- | --- | --- |
| `approximate_voxel_grid.h` | ApproximateVoxelGrid | `pcl.filter.approximate_voxel_grid` | 已实现 |
| `bilateral.h` | BilateralFilter | `pcl.filter.bilateral_filter` | 已实现 |
| `box_clipper3D.h` | BoxClipper3D | — | 不适用（裁剪工具，非滤波节点） |
| `clipper3D.h` | Clipper3D | — | 不适用（基类） |
| `conditional_removal.h` | ConditionalRemoval | `pcl.filter.conditional_removal` | 已补齐 |
| `convolution.h` | Convolution | — | 未纳入（2D 卷积，需要核输入） |
| `convolution_3d.h` | Convolution3D | — | 未纳入（需要核输入） |
| `covariance_sampling.h` | CovarianceSampling | `pcl.filter.covariance_sampling` | 已实现 |
| `crop_box.h` | CropBox | `pcl.filter.crop_box` | 已实现 |
| `crop_hull.h` | CropHull | `pcl.filter.crop_hull` | 已补齐 |
| `extract_indices.h` | ExtractIndices | `pcl.filter.extract_indices` | 已补齐 |
| `farthest_point_sampling.h` | FarthestPointSampling | `pcl.filter.farthest_point_sampling` | 已实现 |
| `fast_bilateral.h` | FastBilateralFilter | `pcl.filter.fast_bilateral_filter` | 已实现 |
| `fast_bilateral_omp.h` | FastBilateralFilterOMP | `pcl.filter.fast_bilateral_filter_omp` | 已实现 |
| `filter.h` | Filter | — | 不适用（基类） |
| `filter_indices.h` | FilterIndices、`removeNaNFromPointCloud` | `pcl.filter.remove_nan` | 已实现（函数节点） |
| `frustum_culling.h` | FrustumCulling | `pcl.filter.frustum_culling` | 已补齐 |
| `grid_minimum.h` | GridMinimum | `pcl.filter.grid_minimum` | 已实现 |
| `local_maximum.h` | LocalMaximum | `pcl.filter.local_maximum` | 已实现 |
| `median_filter.h` | MedianFilter | `pcl.filter.median_filter` | 已实现 |
| `model_outlier_removal.h` | ModelOutlierRemoval | `pcl.filter.model_outlier_removal` | 已补齐 |
| `morphological_filter.h` | MorphologicalFilter | — | 不适用（抽象基类，PMF 依赖） |
| `normal_refinement.h` | NormalRefinement | `pcl.filter.normal_refinement` | 已补齐 |
| `normal_space.h` | NormalSpaceSampling | `pcl.filter.normal_space_sampling` | 已实现 |
| `passthrough.h` | PassThrough | `pcl.filter.passthrough` | 已实现 |
| `plane_clipper3D.h` | PlaneClipper3D | — | 不适用（裁剪工具） |
| `project_inliers.h` | ProjectInliers | `pcl.filter.project_inliers` | 已补齐 |
| `radius_outlier_removal.h` | RadiusOutlierRemoval | `pcl.filter.radius_outlier_removal` | 已实现 |
| `random_sample.h` | RandomSample | `pcl.filter.random_sample` | 已实现 |
| `sampling_surface_normal.h` | SamplingSurfaceNormal | `pcl.filter.sampling_surface_normal` | 已补齐 |
| `shadowpoints.h` | ShadowPoints | `pcl.filter.shadow_points` | 已实现 |
| `statistical_outlier_removal.h` | StatisticalOutlierRemoval | `pcl.filter.statistical_outlier_removal` | 已实现 |
| `uniform_sampling.h` | UniformSampling | `pcl.filter.uniform_sampling` | 已实现 |
| `voxel_grid.h` | VoxelGrid | `pcl.filter.voxel_grid` | 已实现 |
| `voxel_grid_covariance.h` | VoxelGridCovariance | `pcl.filter.voxel_grid_covariance` | 已补齐 |
| `voxel_grid_label.h` | VoxelGridLabel | `pcl.filter.voxel_grid_label` | 已补齐 |
| `voxel_grid_occlusion_estimation.h` | VoxelGridOcclusionEstimation | `pcl.filter.voxel_grid_occlusion_estimation` | 已补齐 |
| `experimental/functor_filter.h` | FunctorFilter | — | 未纳入（任意仿函数无法参数化） |

## 为消费节点补充的生产节点

| Header | Class | Node | Module |
| --- | --- | --- | --- |
| `pcl/segmentation/sac_segmentation.h` | SACSegmentation | `pcl.segmentation.sac_segmentation` | 3D/segmentation |
| `pcl/surface/convex_hull.h` | ConvexHull | `pcl.surface.convex_hull` | 3D/surface |
| `pcl/surface/concave_hull.h` | ConcaveHull | `pcl.surface.concave_hull` | 3D/surface |

## 新增数据类型

- `IndicesData`（`indices`）：`SAC Segmentation` 产出，`ExtractIndices` 消费。
- `ModelCoefficientsData`（`model_coefficients`）：`SAC Segmentation` 产出，`ProjectInliers`、`ModelOutlierRemoval` 消费。
- `PolygonMeshData`（`polygon_mesh`）：`Convex Hull`、`Concave Hull` 产出，`CropHull` 消费。

## 类型范围

新节点先按 PCL 保证预编译的类型接入，避免链接缺失：

- `SamplingSurfaceNormal`：`PointNormal`（类内部需要 normal/curvature 字段）。
- `VoxelGridLabel`：`PointXYZRGBL`（PCL 该类非模板，写死该类型）。
- `NormalRefinement`：`PointNormal`。
- 其余新增滤波节点：`PointXYZ`。
- 校验时未使用 `--skip-libclang`；`generate.py` 已对每个 manifest 节点的 PCL 类与 setter 做 libclang 校验。

后续若要扩大类型范围，需先确认对应 `pcl_filters` / `pcl_segmentation` / `pcl_surface` 导入库确实导出了该类型的模板实例，再同步 `point_types` 与 hook 的 `DispatchTags` 列表。
