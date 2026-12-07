# Nodes

PCLgraph registers its nodes with `pg::RegisterPclNodes(tg::Controller&)`. Point clouds travel through the graph as `pg::CloudData` (a type-erased handle plus a concrete point-type descriptor); ports match point-type ids strictly, so changing type requires the Convert node.

## Node list

The generated table is the authoritative list: [nodes.generated.md](nodes.generated.md).

Categories follow the PCL module directory (`pcl/io`, `pcl/filters`, `pcl/features`, `pcl/keypoints`, `pcl/registration`, `pcl/segmentation`, `pcl/surface`). The three non-PCL utility nodes use `3D/tool`. Category names are single `3D/<module>` strings; taskgraph groups nodes by that string and does not render a two-level tree. The manifest can add an optional `subcategory`/`subcategory_zh`, which the generator composes as `3D/<module>/<subcategory>`. Filters currently use four subcategories: `roi` (感兴趣区域), `sampling` (采样), `denoising` (去噪), and `other` (其他).

On first launch the ImGui workbench seeds **My Catalog** from these category strings, so each `3D/<module>` value becomes one folder in registration order; the Node Catalog view then lets users add, remove, and reorganize entries. See [ui.md](ui.md#node-catalog).

Each descriptor also carries a Chinese category name, English and Chinese descriptions, and an optional documentation URL. The generator takes the English description from PCL's `\brief` and the Chinese description from `tools/pcl_import/translations/zh.json`; the manifest can override either. PCLgraph sets no documentation URL yet, so the Description tab shows no **Open Documentation** link.

| Type id | Caption | Category |
| --- | --- | --- |
| `pcl.io.reader` | PointCloud Reader | `3D/io` |
| `pcl.io.writer` | PointCloud Writer | `3D/io` |
| `pcl.io.concatenate_fields` | Concatenate Fields | `3D/io` |
| `pcl.io.merge` | Merge | `3D/io` |
| `pcl.filter.voxel_grid` | VoxelGrid | `3D/filters` |
| `pcl.filter.passthrough` | PassThrough | `3D/filters` |
| `pcl.filter.median_filter` | MedianFilter3d | `3D/filters` |
| `pcl.filter.radius_outlier_removal` | RadiusOutlierRemoval | `3D/filters` |
| `pcl.filter.crop_box` | CropBox | `3D/filters` |
| `pcl.filter.approximate_voxel_grid` | ApproximateVoxelGrid | `3D/filters` |
| `pcl.filter.uniform_sampling` | UniformSampling | `3D/filters` |
| `pcl.filter.farthest_point_sampling` | FarthestPointSampling | `3D/filters` |
| `pcl.filter.grid_minimum` | GridMinimum | `3D/filters` |
| `pcl.filter.local_maximum` | LocalMaximum | `3D/filters` |
| `pcl.filter.random_sample` | RandomSample | `3D/filters` |
| `pcl.filter.statistical_outlier_removal` | StatisticalOutlierRemoval | `3D/filters` |
| `pcl.filter.remove_nan` | RemoveNan | `3D/filters` |
| `pcl.filter.bilateral_filter` | BilateralFilter | `3D/filters` |
| `pcl.filter.fast_bilateral_filter_omp` | FastBilateralFilterOMP | `3D/filters` |
| `pcl.filter.fast_bilateral_filter` | FastBilateralFilter | `3D/filters` |
| `pcl.filter.shadow_points` | ShadowPoints | `3D/filters` |
| `pcl.filter.covariance_sampling` | CovarianceSampling | `3D/filters` |
| `pcl.filter.normal_space_sampling` | NormalSpaceSampling | `3D/filters` |
| `pcl.filter.sampling_surface_normal` | SamplingSurfaceNormal | `3D/filters/sampling` |
| `pcl.filter.frustum_culling` | FrustumCulling | `3D/filters/roi` |
| `pcl.filter.voxel_grid_label` | VoxelGridLabel | `3D/filters/sampling` |
| `pcl.filter.extract_indices` | ExtractIndices | `3D/filters/roi` |
| `pcl.filter.project_inliers` | ProjectInliers | `3D/filters/other` |
| `pcl.filter.model_outlier_removal` | ModelOutlierRemoval | `3D/filters/denoising` |
| `pcl.filter.conditional_removal` | ConditionalRemoval | `3D/filters/roi` |
| `pcl.filter.crop_hull` | CropHull | `3D/filters/roi` |
| `pcl.filter.normal_refinement` | NormalRefinement | `3D/filters/other` |
| `pcl.filter.voxel_grid_covariance` | VoxelGridCovariance | `3D/filters/sampling` |
| `pcl.filter.voxel_grid_occlusion_estimation` | VoxelGridOcclusionEstimation | `3D/filters/sampling` |
| `pcl.segmentation.sac_segmentation` | SAC Segmentation | `3D/segmentation` |
| `pcl.surface.convex_hull` | Convex Hull | `3D/surface` |
| `pcl.surface.concave_hull` | Concave Hull | `3D/surface` |
| `pcl.keypoints.sift` | SIFT | `3D/keypoints` |
| `pcl.keypoints.iss_3d` | ISS3D | `3D/keypoints` |
| `pcl.keypoints.harris_3d` | Harris3D | `3D/keypoints` |
| `pcl.features.normal_estimation` | NormalEstimation | `3D/features` |
| `pcl.features.fpfh` | FPFH | `3D/features` |
| `pcl.registration.icp_point_to_point` | ICP Point-to-Point | `3D/registration` |
| `pcl.registration.ndt` | NDT | `3D/registration` |
| `pcl.registration.sac_ia` | SAC-IA | `3D/registration` |
| `pcl.registration.icp_point_to_plane` | ICP Point-to-Plane | `3D/registration` |
| `pcl.registration.fpcs` | FPCS | `3D/registration` |
| `pcl.tool.convert` | PointCloud Convert | `3D/tool` |
| `pcl.tool.transform_point_cloud` | Transform PointCloud | `3D/tool` |
| `pcl.tool.calc_model_reso` | Calc Model Reso | `3D/tool` |

## Point types

- Supported XYZ types follow the installed PCL's `PCL_XYZ_POINT_TYPES`, plus `pcl::Normal`.
- Filter type dropdowns are generated from PCL's precompiled instantiations.
- Reader `point_type` defaults to `Auto` and infers from the file header.
- Writer `input_type` must match its upstream.
- Type selectors (`point_type` / `input_type` / `output_type`) appear on the port, not in the property table.

## Type constraints

### IO

- `Concatenate Fields` takes a main cloud plus a `Normal` cloud and outputs `PointXYZ / PointXYZI / PointXYZRGB / PointXYZL` combinations.
- `Merge` concatenates two clouds of the same type.
- `Reader` and `Writer` follow the rules in [Point types](#point-types).

### Filters

- `MedianFilter3d` requires an organized cloud.
- `BilateralFilter` supports only `PointXYZI / PointXYZINormal`.
- `FastBilateralFilterOMP` and `FastBilateralFilter` support only `PointXYZ / PointXYZRGB / PointXYZRGBA`, and require an organized cloud.
- Naming note: generated filter type ids follow the PCL class name. `pcl.filter.fast_bilateral_filter` now means `FastBilateralFilter`; projects that used that id for `FastBilateralFilterOMP` should switch to `pcl.filter.fast_bilateral_filter_omp`.
- `LocalMaximum` uses PCL's precompiled range: `PointXYZ / PointXYZI / PointXYZRGB / PointXYZRGBA`.
- `FarthestPointSampling` and `RandomSample` take a target sample count and seed.
- `GridMinimum` takes a required grid resolution.
- `StatisticalOutlierRemoval` exposes `mean_k` and the standard-deviation multiplier.
- `ShadowPoints` and `CovarianceSampling` take a second `Normal` input.
- `CovarianceSampling` supports only PCL's 5 precompiled main point types.
- `NormalSpaceSampling` requires `Normal` and supports `PointXYZ / PointXYZI`.
- Other filters use PCL's precompiled instantiations.
- New nodes are scoped to PCL's guaranteed precompiled types: `SamplingSurfaceNormal` takes and returns `PointNormal` and requires `ratio > 0` / `sample >= 5`; `VoxelGridLabel` is fixed `PointXYZRGBL`; the rest default to `PointXYZ` until wider instantiations are verified.
- `FrustumCulling` takes a `Transform` input as the camera pose plus horizontal/vertical FOV and near/far plane.
- `ExtractIndices` takes an `Indices` input; use `SAC Segmentation` to produce one.
- `ProjectInliers` and `ModelOutlierRemoval` take a `Model Coefficients` input; use `SAC Segmentation` to produce one.
- `ConditionalRemoval` supports one or two field comparisons (`x/y/z`) combined with AND/OR.
- `ExtractIndices` and `ModelOutlierRemoval` support `negative` / `keep_organized`; `ConditionalRemoval` supports `keep_organized` / `user_filter_value`; `CropHull` supports `crop_outside` / `negative`.
- `CropHull` takes a `Polygon Mesh` input; use `Convex Hull` or `Concave Hull` to produce one.
- `NormalRefinement` takes `PointNormal` and builds kNN correspondences internally.
- `VoxelGridCovariance` outputs voxel centroid clouds; covariances stay internal.
- `VoxelGridOcclusionEstimation` outputs the filtered cloud plus the occluded voxel count as a `Double`.

### Segmentation

- `SAC Segmentation` takes a `PointXYZ` cloud and outputs `Indices` + `Model Coefficients`.
- Model choices: PLANE, LINE, CIRCLE2D, CIRCLE3D, SPHERE, CYLINDER, CONE, STICK; methods: RANSAC, LMEDS, MSAC, RRANSAC, RMSAC, MLESAC, PROSAC.

### Surface

- `Convex Hull` and `Concave Hull` take a `PointXYZ` cloud and output `Polygon Mesh` + the hull point cloud (`same_as_input:0`).

### Keypoints

- `SIFT` is fixed `PointXYZI → PointXYZ`.
- `ISS3D` takes and outputs `PointXYZ`.
- `Harris3D` takes `PointXYZ + Normal` and outputs `PointXYZI`.

### Features

- `NormalEstimation` uses PCL's precompiled type pairs.
- `FPFH` takes a `Normal` input, supports PCL's 5 core main types, and outputs `FPFHSignature33`.

### Registration

- `ICP Point-to-Point` outputs an aligned cloud and a `Transform`; it supports only PCL's precompiled `PointXYZ / PointXYZI / PointXYZRGB` same-type pairs.
- `NDT` outputs a `Transform` with the same type range as Point-to-Point.
- `SAC-IA` takes source/target clouds plus their `FPFH` features (4 inputs), supports the FPFH type range, and outputs an aligned cloud and a `Transform`.
- `ICP Point-to-Plane` supports only `PointNormal / PointXYZINormal`.
- `FPCS` supports `PointXYZ / PointXYZI`, accepts optional normals, and outputs an aligned cloud and a `Transform`.

### Tools

- `Convert` changes the point type.
- `Transform PointCloud` applies a `Transform` to any registered XYZ cloud.
- `Calc Model Reso` takes a fixed `PointXYZ` cloud and outputs a `Double` mean nearest-neighbor distance (the original plugin outputs the squared value).

Each node's port type selector is the final authority for its supported set.

For the extension API, see [custom-nodes.md](custom-nodes.md).
