#pragma once

namespace pg {

// 分类键跟随 PCL 模块目录（<PCL 源码>/pcl/<module>）。用户可以在清单里给
// module 增加 subcategory，生成器会拼成 `3D/<module>/<subcategory>`。
inline constexpr char kCategoryIo[] = "3D/io";
inline constexpr char kCategoryFilters[] = "3D/filters";
inline constexpr char kCategoryFeatures[] = "3D/features";
inline constexpr char kCategoryKeypoints[] = "3D/keypoints";
inline constexpr char kCategoryRegistration[] = "3D/registration";
inline constexpr char kCategoryTool[] = "3D/tool";

// 兼容旧代码的别名；内置节点现在统一按 PCL 模块分组。
inline constexpr const char* kCategoryFilterDenoising = "3D/filters";
inline constexpr const char* kCategoryFilterRoi = "3D/filters";
inline constexpr const char* kCategoryFilterSampling = "3D/filters";
inline constexpr const char* kCategoryFilterTool = "3D/filters";

}  // namespace pg
