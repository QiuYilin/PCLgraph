#include "hooks.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include <pcl/ModelCoefficients.h>
#include <pcl/PolygonMesh.h>
#include <pcl/conversions.h>
#include <pcl/filters/conditional_removal.h>
#include <pcl/filters/covariance_sampling.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/crop_hull.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/filter_indices.h>
#include <pcl/filters/frustum_culling.h>
#include <pcl/filters/impl/normal_space.hpp>
#include <pcl/filters/model_outlier_removal.h>
#include <pcl/filters/normal_refinement.h>
#include <pcl/filters/normal_space.h>
#include <pcl/filters/project_inliers.h>
#include <pcl/filters/sampling_surface_normal.h>
#include <pcl/filters/impl/sampling_surface_normal.hpp>
#include <pcl/filters/shadowpoints.h>
#include <pcl/filters/voxel_grid_covariance.h>
#include <pcl/filters/voxel_grid_label.h>
#include <pcl/filters/voxel_grid_occlusion_estimation.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <taskgraph/Error.hpp>

#include "helpers.hpp"
#include "pclgraph/double_data.hpp"
#include "pclgraph/indices_data.hpp"
#include "pclgraph/model_coefficients_data.hpp"
#include "pclgraph/polygon_mesh_data.hpp"

namespace pg::hooks {
namespace {

constexpr int kFieldCount = 3;
constexpr int kSamplingSurfaceNormalMinSample = 5;
constexpr float kSamplingRatioFloor = 0.0f;

struct CropBoxParams {
  float min[kFieldCount] = {-1.0f, -1.0f, -1.0f};
  float max[kFieldCount] = {1.0f, 1.0f, 1.0f};
  float rotation[kFieldCount] = {0.0f, 0.0f, 0.0f};
  float translation[kFieldCount] = {0.0f, 0.0f, 0.0f};
  bool keep_organized = false;
  bool negative = false;
};

CropBoxParams ReadCropBoxParams(PclComputeContext& ctx) {
  CropBoxParams params;
  params.min[0] = static_cast<float>(ctx.GetDouble("min_x"));
  params.min[1] = static_cast<float>(ctx.GetDouble("min_y"));
  params.min[2] = static_cast<float>(ctx.GetDouble("min_z"));
  params.max[0] = static_cast<float>(ctx.GetDouble("max_x"));
  params.max[1] = static_cast<float>(ctx.GetDouble("max_y"));
  params.max[2] = static_cast<float>(ctx.GetDouble("max_z"));
  params.rotation[0] = static_cast<float>(ctx.GetDouble("rotation_x"));
  params.rotation[1] = static_cast<float>(ctx.GetDouble("rotation_y"));
  params.rotation[2] = static_cast<float>(ctx.GetDouble("rotation_z"));
  params.translation[0] =
      static_cast<float>(ctx.GetDouble("translation_x"));
  params.translation[1] =
      static_cast<float>(ctx.GetDouble("translation_y"));
  params.translation[2] =
      static_cast<float>(ctx.GetDouble("translation_z"));
  params.keep_organized = ctx.GetBool("keep_organized");
  params.negative = ctx.GetBool("negative");
  return params;
}

template <typename PointT>
std::shared_ptr<CloudData> CropBoxOp(const CloudData& input,
                                     const CropBoxParams& params) {
  const auto cloud = input.as<PointT>();
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::CropBox<PointT> filter;
  filter.setInputCloud(cloud);
  filter.setMin(Eigen::Vector4f(params.min[0], params.min[1], params.min[2],
                                1.0f));
  filter.setMax(Eigen::Vector4f(params.max[0], params.max[1], params.max[2],
                                1.0f));
  filter.setRotation(Eigen::Vector3f(
      params.rotation[0], params.rotation[1], params.rotation[2]));
  filter.setTranslation(Eigen::Vector3f(params.translation[0],
                                        params.translation[1],
                                        params.translation[2]));
  filter.setKeepOrganized(params.keep_organized);
  filter.setNegative(params.negative);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> RemoveNanOp(const CloudData& input) {
  const auto cloud = input.as<PointT>();
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::Indices indices;
  pcl::removeNaNFromPointCloud(*cloud, *output, indices);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct ShadowParams {
  pcl::PointCloud<pcl::Normal>::ConstPtr normals;
  float threshold = 0.0f;
  bool keep_organized = false;
};

template <typename PointT>
std::shared_ptr<CloudData> ShadowOp(const CloudData& input,
                                    const ShadowParams& params) {
  const auto cloud = input.as<PointT>();
  if (params.normals == nullptr ||
      params.normals->size() != cloud->size()) {
    throw tg::NodeError("ShadowPoints: normals size does not match input");
  }
  auto normals =
      std::const_pointer_cast<pcl::PointCloud<pcl::Normal>>(params.normals);
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::ShadowPoints<PointT, pcl::Normal> filter;
  filter.setInputCloud(cloud);
  filter.setNormals(normals);
  filter.setThreshold(params.threshold);
  filter.setKeepOrganized(params.keep_organized);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct CovarianceParams {
  pcl::PointCloud<pcl::Normal>::ConstPtr normals;
  unsigned int samples = 5;
};

template <typename PointT>
std::shared_ptr<CloudData> CovarianceOp(const CloudData& input,
                                        const CovarianceParams& params) {
  const auto cloud = input.as<PointT>();
  if (params.normals == nullptr ||
      params.normals->size() != cloud->size()) {
    throw tg::NodeError(
        "CovarianceSampling: normals size does not match input");
  }
  if (params.samples == 0 || params.samples > cloud->size()) {
    throw tg::NodeError(
        "CovarianceSampling: number_samples exceeds input point count");
  }
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::CovarianceSampling<PointT, pcl::Normal> filter;
  filter.setInputCloud(cloud);
  filter.setNormals(params.normals);
  filter.setNumberOfSamples(params.samples);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct NormalSpaceParams {
  pcl::PointCloud<pcl::Normal>::ConstPtr normals;
  unsigned int sample = 0;
  unsigned int seed = 0;
  unsigned int bins[kFieldCount] = {10, 10, 10};
  bool keep_organized = false;
};

template <typename PointT>
std::shared_ptr<CloudData> NormalSpaceOp(const CloudData& input,
                                         const NormalSpaceParams& params) {
  const auto cloud = input.as<PointT>();
  if (params.normals == nullptr ||
      params.normals->size() != cloud->size()) {
    throw tg::NodeError(
        "NormalSpaceSampling: normals size does not match input");
  }
  if (params.bins[0] == 0 || params.bins[1] == 0 ||
      params.bins[2] == 0) {
    throw tg::NodeError("NormalSpaceSampling: bins must be positive");
  }
  const unsigned int sample =
      params.sample == 0
          ? static_cast<unsigned int>(cloud->size())
          : std::min(params.sample,
                     static_cast<unsigned int>(cloud->size()));
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::NormalSpaceSampling<PointT, pcl::Normal> filter;
  filter.setInputCloud(cloud);
  filter.setNormals(params.normals);
  filter.setSample(sample);
  filter.setSeed(params.seed);
  filter.setBins(params.bins[0], params.bins[1], params.bins[2]);
  filter.setKeepOrganized(params.keep_organized);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

}  // namespace

void ComputeCropBox(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "CropBox");
  RequireSelectedPointType(ctx, *cloud, "CropBox");
  const CropBoxParams params = ReadCropBoxParams(ctx);
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>,
                   TypeTag<pcl::PointXYZL>, TypeTag<pcl::PointXYZRGBA>,
                   TypeTag<pcl::PointXYZRGB>, TypeTag<pcl::PointXYZRGBL>,
                   TypeTag<pcl::PointXYZLAB>, TypeTag<pcl::PointXYZHSV>,
                   TypeTag<pcl::InterestPoint>, TypeTag<pcl::PointNormal>,
                   TypeTag<pcl::PointXYZRGBNormal>,
                   TypeTag<pcl::PointXYZINormal>,
                   TypeTag<pcl::PointXYZLNormal>, TypeTag<pcl::PointWithRange>,
                   TypeTag<pcl::PointWithViewpoint>,
                   TypeTag<pcl::PointWithScale>, TypeTag<pcl::PointSurfel>,
                   TypeTag<pcl::PointDEM>>(
          *cloud, "CropBox",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return CropBoxOp<PointT>(*cloud, params);
          });
}

void ComputeRemoveNan(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "RemoveNan");
  RequireSelectedPointType(ctx, *cloud, "RemoveNan");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>,
                   TypeTag<pcl::PointXYZL>, TypeTag<pcl::PointXYZRGBA>,
                   TypeTag<pcl::PointXYZRGB>, TypeTag<pcl::PointXYZRGBL>,
                   TypeTag<pcl::PointXYZLAB>, TypeTag<pcl::PointXYZHSV>,
                   TypeTag<pcl::InterestPoint>, TypeTag<pcl::PointNormal>,
                   TypeTag<pcl::PointXYZRGBNormal>,
                   TypeTag<pcl::PointXYZINormal>,
                   TypeTag<pcl::PointXYZLNormal>, TypeTag<pcl::PointWithRange>,
                   TypeTag<pcl::PointWithViewpoint>,
                   TypeTag<pcl::PointWithScale>, TypeTag<pcl::PointSurfel>,
                   TypeTag<pcl::PointDEM>>(
          *cloud, "RemoveNan",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return RemoveNanOp<PointT>(*cloud);
          });
}

void ComputeShadowPoints(PclComputeContext& ctx) {
  const auto cloud =
      RequireCloud(ctx, 0, "ShadowPoints", "cloud");
  const auto normals =
      RequireCloud(ctx, 1, "ShadowPoints", "normals");
  if (normals->desc() == nullptr || normals->desc()->id != kPointTypeNormal) {
    throw tg::NodeError("ShadowPoints: normals input must be a Normal cloud");
  }
  RequireSelectedPointType(ctx, *cloud, "ShadowPoints");
  ShadowParams params;
  params.normals = normals->as<pcl::Normal>();
  if (params.normals == nullptr) {
    throw tg::NodeError("ShadowPoints: normals input must be a Normal cloud");
  }
  params.threshold = static_cast<float>(ctx.GetDouble("threshold"));
  params.keep_organized = ctx.GetBool("keep_organized");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>,
                   TypeTag<pcl::PointXYZL>, TypeTag<pcl::PointXYZRGBA>,
                   TypeTag<pcl::PointXYZRGB>, TypeTag<pcl::PointXYZRGBL>,
                   TypeTag<pcl::PointXYZLAB>, TypeTag<pcl::PointXYZHSV>,
                   TypeTag<pcl::InterestPoint>, TypeTag<pcl::PointNormal>,
                   TypeTag<pcl::PointXYZRGBNormal>,
                   TypeTag<pcl::PointXYZINormal>,
                   TypeTag<pcl::PointXYZLNormal>, TypeTag<pcl::PointWithRange>,
                   TypeTag<pcl::PointWithViewpoint>,
                   TypeTag<pcl::PointWithScale>, TypeTag<pcl::PointSurfel>,
                   TypeTag<pcl::PointDEM>>(
          *cloud, "ShadowPoints",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return ShadowOp<PointT>(*cloud, params);
          });
}

void ComputeCovarianceSampling(PclComputeContext& ctx) {
  const auto cloud =
      RequireCloud(ctx, 0, "CovarianceSampling", "cloud");
  const auto normals =
      RequireCloud(ctx, 1, "CovarianceSampling", "normals");
  if (normals->desc() == nullptr || normals->desc()->id != kPointTypeNormal) {
    throw tg::NodeError(
        "CovarianceSampling: normals input must be a Normal cloud");
  }
  RequireSelectedPointType(ctx, *cloud, "CovarianceSampling");
  CovarianceParams params;
  params.normals = normals->as<pcl::Normal>();
  if (params.normals == nullptr) {
    throw tg::NodeError(
        "CovarianceSampling: normals input must be a Normal cloud");
  }
  const int samples = ctx.GetInt("number_samples");
  if (samples <= 0) {
    throw tg::NodeError(
        "CovarianceSampling: number_samples must be positive");
  }
  params.samples = static_cast<unsigned int>(samples);
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointNormal>,
                   TypeTag<pcl::PointXYZRGB>, TypeTag<pcl::PointXYZRGBA>,
                   TypeTag<pcl::PointXYZRGBNormal>>(
          *cloud, "CovarianceSampling",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return CovarianceOp<PointT>(*cloud, params);
          });
}

void ComputeNormalSpaceSampling(PclComputeContext& ctx) {
  const auto cloud =
      RequireCloud(ctx, 0, "NormalSpaceSampling", "cloud");
  const auto normals =
      RequireCloud(ctx, 1, "NormalSpaceSampling", "normals");
  if (normals->desc() == nullptr || normals->desc()->id != kPointTypeNormal) {
    throw tg::NodeError(
        "NormalSpaceSampling: normals input must be a Normal cloud");
  }
  RequireSelectedPointType(ctx, *cloud, "NormalSpaceSampling");
  NormalSpaceParams params;
  params.normals = normals->as<pcl::Normal>();
  if (params.normals == nullptr) {
    throw tg::NodeError(
        "NormalSpaceSampling: normals input must be a Normal cloud");
  }
  const int sample = ctx.GetInt("sample");
  params.sample = sample <= 0 ? 0u : static_cast<unsigned int>(sample);
  params.seed =
      static_cast<unsigned int>(std::max(0, ctx.GetInt("seed")));
  params.bins[0] =
      static_cast<unsigned int>(std::max(1, ctx.GetInt("bins_x")));
  params.bins[1] =
      static_cast<unsigned int>(std::max(1, ctx.GetInt("bins_y")));
  params.bins[2] =
      static_cast<unsigned int>(std::max(1, ctx.GetInt("bins_z")));
  params.keep_organized = ctx.GetBool("keep_organized");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>>(
          *cloud, "NormalSpaceSampling",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return NormalSpaceOp<PointT>(*cloud, params);
          });
}

namespace {

pcl::ComparisonOps::CompareOp CompareOpFromIndex(int index) {
  switch (index) {
    case 0:
      return pcl::ComparisonOps::GT;
    case 1:
      return pcl::ComparisonOps::GE;
    case 2:
      return pcl::ComparisonOps::LT;
    case 3:
      return pcl::ComparisonOps::LE;
    case 4:
      return pcl::ComparisonOps::EQ;
    default:
      return pcl::ComparisonOps::EQ;
  }
}

const char* FieldNameFromIndex(int index) {
  switch (index) {
    case 0:
      return "x";
    case 1:
      return "y";
    default:
      return "z";
  }
}

struct FrustumParams {
  float horizontal_fov = 60.0f;
  float vertical_fov = 45.0f;
  float near_plane = 0.1f;
  float far_plane = 100.0f;
  bool negative = false;
  bool keep_organized = false;
};

template <typename PointT>
std::shared_ptr<CloudData> FrustumOp(const CloudData& input,
                                     const TransformData& camera,
                                     const FrustumParams& params) {
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::FrustumCulling<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setCameraPose(camera.matrix());
  filter.setHorizontalFOV(params.horizontal_fov);
  filter.setVerticalFOV(params.vertical_fov);
  filter.setNearPlaneDistance(params.near_plane);
  filter.setFarPlaneDistance(params.far_plane);
  filter.setNegative(params.negative);
  filter.setKeepOrganized(params.keep_organized);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct ExtractParams {
  bool negative = false;
  bool keep_organized = false;
};

template <typename PointT>
std::shared_ptr<CloudData> ExtractOp(const CloudData& input,
                                     pcl::IndicesConstPtr indices,
                                     const ExtractParams& params) {
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::ExtractIndices<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setIndices(indices);
  filter.setNegative(params.negative);
  filter.setKeepOrganized(params.keep_organized);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> ProjectInliersOp(
    const CloudData& input, const ModelCoefficientsData& model,
    bool copy_all_data) {
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::ProjectInliers<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setModelType(static_cast<int>(model.modelType()));
  filter.setModelCoefficients(model.coefficients());
  filter.setCopyAllData(copy_all_data);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct ModelOutlierParams {
  float threshold = 0.01f;
  bool negative = false;
  bool keep_organized = false;
};

template <typename PointT>
std::shared_ptr<CloudData> ModelOutlierOp(
    const CloudData& input, const ModelCoefficientsData& model,
    const ModelOutlierParams& params) {
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::ModelOutlierRemoval<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setModelType(model.modelType());
  filter.setModelCoefficients(*model.coefficients());
  filter.setThreshold(params.threshold);
  filter.setNegative(params.negative);
  filter.setKeepOrganized(params.keep_organized);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct ConditionParams {
  int field = 0;
  int op = 0;
  double value = 0.0;
  bool second_enabled = false;
  int field2 = 0;
  int op2 = 0;
  double value2 = 0.0;
  bool logic_or = false;
  bool keep_organized = false;
  float user_filter_value = 0.0f;
};

template <typename PointT>
std::shared_ptr<CloudData> ConditionalRemovalOp(const CloudData& input,
                                                const ConditionParams& params) {
  auto first = pcl::FieldComparison<PointT>::ConstPtr(
      new pcl::FieldComparison<PointT>(
          FieldNameFromIndex(params.field),
          CompareOpFromIndex(params.op), params.value));
  typename pcl::ConditionBase<PointT>::Ptr condition;
  if (params.second_enabled) {
    auto second = pcl::FieldComparison<PointT>::ConstPtr(
        new pcl::FieldComparison<PointT>(
            FieldNameFromIndex(params.field2),
            CompareOpFromIndex(params.op2), params.value2));
    if (params.logic_or) {
      auto combined = std::make_shared<pcl::ConditionOr<PointT>>();
      combined->addComparison(first);
      combined->addComparison(second);
      condition = combined;
    } else {
      auto combined = std::make_shared<pcl::ConditionAnd<PointT>>();
      combined->addComparison(first);
      combined->addComparison(second);
      condition = combined;
    }
  } else {
    auto single = std::make_shared<pcl::ConditionAnd<PointT>>();
    single->addComparison(first);
    condition = single;
  }
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::ConditionalRemoval<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setCondition(condition);
  filter.setKeepOrganized(params.keep_organized);
  filter.setUserFilterValue(params.user_filter_value);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> CropHullOp(const CloudData& input,
                                      const PolygonMeshData& mesh,
                                      int dim, bool crop_outside,
                                      bool negative) {
  auto hull_cloud = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::fromPCLPointCloud2(mesh.mesh()->cloud, *hull_cloud);
  if (hull_cloud->empty() || mesh.mesh()->polygons.empty()) {
    throw tg::NodeError("CropHull: hull mesh is empty");
  }
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::CropHull<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setHullCloud(hull_cloud);
  filter.setHullIndices(mesh.mesh()->polygons);
  filter.setDim(dim);
  filter.setCropOutside(crop_outside);
  filter.setNegative(negative);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct NormalRefinementParams {
  int max_iterations = 15;
  float convergence_threshold = 0.00001f;
  int k = 10;
};

template <typename PointT>
std::shared_ptr<CloudData> NormalRefinementOp(
    const CloudData& input, const NormalRefinementParams& params) {
  const auto cloud = input.as<PointT>();
  pcl::search::KdTree<PointT> tree;
  tree.setInputCloud(cloud);
  const int k = std::max(1, std::min(params.k,
                                     static_cast<int>(cloud->size()) - 1));
  std::vector<pcl::Indices> k_indices(cloud->size());
  std::vector<std::vector<float>> k_sqr_distances(cloud->size());
  for (std::size_t i = 0; i < cloud->size(); ++i) {
    const PointT& point = cloud->points[i];
    if (std::isfinite(point.x) && std::isfinite(point.y) &&
        std::isfinite(point.z)) {
      tree.nearestKSearch(point, k, k_indices[i], k_sqr_distances[i]);
    }
  }
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::NormalRefinement<PointT> filter;
  filter.setInputCloud(cloud);
  filter.setCorrespondences(k_indices, k_sqr_distances);
  filter.setMaxIterations(
      static_cast<unsigned int>(std::max(0, params.max_iterations)));
  filter.setConvergenceThreshold(params.convergence_threshold);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

struct VoxelCovarianceParams {
  float leaf[3] = {0.01f, 0.01f, 0.01f};
  int min_points = 3;
  double inflation = 1.5;
};

template <typename PointT>
std::shared_ptr<CloudData> VoxelCovarianceOp(
    const CloudData& input, const VoxelCovarianceParams& params) {
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::VoxelGridCovariance<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setLeafSize(params.leaf[0], params.leaf[1], params.leaf[2]);
  filter.setMinPointPerVoxel(params.min_points);
  filter.setCovEigValueInflationRatio(params.inflation);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> VoxelOcclusionOp(PclComputeContext& ctx,
                                            const CloudData& input,
                                            const VoxelCovarianceParams& params) {
  pcl::VoxelGridOcclusionEstimation<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setLeafSize(params.leaf[0], params.leaf[1], params.leaf[2]);
  filter.initializeVoxelGrid();
  std::vector<Eigen::Vector3i, Eigen::aligned_allocator<Eigen::Vector3i>>
      occluded_voxels;
  filter.occlusionEstimationAll(occluded_voxels);
  auto output = std::make_shared<pcl::PointCloud<PointT>>(
      std::move(filter.getFilteredPointCloud()));
  ctx.outputs[1] = std::make_shared<DoubleData>(
      static_cast<double>(occluded_voxels.size()));
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

}  // namespace

template <typename PointT>
std::shared_ptr<CloudData> SamplingSurfaceNormalOp(const CloudData& input,
                                                   unsigned int sample,
                                                   unsigned int seed,
                                                   float ratio) {
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::SamplingSurfaceNormal<PointT> filter;
  filter.setInputCloud(input.as<PointT>());
  filter.setSample(sample);
  filter.setSeed(seed);
  filter.setRatio(ratio);
  filter.filter(*output);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   input.desc());
}

void ComputeSamplingSurfaceNormal(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "SamplingSurfaceNormal");
  RequireSelectedPointType(ctx, *cloud, "SamplingSurfaceNormal");
  const auto sample =
      ClampUnsigned(ctx.GetInt("sample"), kSamplingSurfaceNormalMinSample);
  const auto seed = ClampUnsigned(ctx.GetInt("seed"), 0);
  const float ratio = static_cast<float>(ctx.GetDouble("ratio"));
  if (ratio <= kSamplingRatioFloor) {
    throw tg::NodeError(
        "SamplingSurfaceNormal: ratio must be greater than zero");
  }
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointNormal>>(
          *cloud, "SamplingSurfaceNormal", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return SamplingSurfaceNormalOp<PointT>(*cloud, sample, seed,
                                                   ratio);
          });
}

void ComputeFrustumCulling(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "FrustumCulling");
  const auto camera = RequireTransform(ctx, 1, "FrustumCulling", "camera");
  RequireSelectedPointType(ctx, *cloud, "FrustumCulling");
  FrustumParams params;
  params.horizontal_fov =
      static_cast<float>(ctx.GetDouble("horizontal_fov"));
  params.vertical_fov = static_cast<float>(ctx.GetDouble("vertical_fov"));
  params.near_plane = static_cast<float>(ctx.GetDouble("near_plane"));
  params.far_plane = static_cast<float>(ctx.GetDouble("far_plane"));
  params.negative = ctx.GetBool("negative");
  params.keep_organized = ctx.GetBool("keep_organized");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "FrustumCulling", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return FrustumOp<PointT>(*cloud, *camera, params);
          });
}

void ComputeVoxelGridLabel(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "VoxelGridLabel");
  RequirePointType(*cloud, kPointTypeXyzRgbL, "VoxelGridLabel");
  RequireSelectedPointType(ctx, *cloud, "VoxelGridLabel");
  const auto input = cloud->as<pcl::PointXYZRGBL>();
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZRGBL>>();
  pcl::VoxelGridLabel filter;
  filter.setInputCloud(input);
  filter.setLeafSize(static_cast<float>(ctx.GetDouble("leaf_x")),
                     static_cast<float>(ctx.GetDouble("leaf_y")),
                     static_cast<float>(ctx.GetDouble("leaf_z")));
  filter.setMinimumPointsNumberPerVoxel(
      ClampUnsigned(ctx.GetInt("min_points"), 1));
  filter.setDownsampleAllData(ctx.GetBool("downsample_all_data"));
  filter.filter(*output);
  ctx.outputs[0] = WrapCloud(
      std::shared_ptr<const void>(std::move(output)), cloud->desc());
}

void ComputeExtractIndices(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "ExtractIndices");
  const auto indices = RequireIndices(ctx, 1, "ExtractIndices", "indices");
  RequireSelectedPointType(ctx, *cloud, "ExtractIndices");
  const std::size_t point_count = cloud->pointCount();
  const auto& index_values = indices->indices();
  for (const auto index : index_values) {
    if (index < 0 ||
        static_cast<std::size_t>(index) >= point_count) {
      throw tg::NodeError("ExtractIndices: index out of range");
    }
  }
  const pcl::IndicesConstPtr indices_ptr(indices, &index_values);
  ExtractParams params;
  params.negative = ctx.GetBool("negative");
  params.keep_organized = ctx.GetBool("keep_organized");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "ExtractIndices", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return ExtractOp<PointT>(*cloud, indices_ptr, params);
          });
}

void ComputeProjectInliers(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "ProjectInliers");
  const auto model =
      RequireModelCoefficients(ctx, 1, "ProjectInliers", "model");
  RequireSelectedPointType(ctx, *cloud, "ProjectInliers");
  const bool copy_all_data = ctx.GetBool("copy_all_data");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "ProjectInliers", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return ProjectInliersOp<PointT>(*cloud, *model, copy_all_data);
          });
}

void ComputeModelOutlierRemoval(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "ModelOutlierRemoval");
  const auto model =
      RequireModelCoefficients(ctx, 1, "ModelOutlierRemoval", "model");
  RequireSelectedPointType(ctx, *cloud, "ModelOutlierRemoval");
  ModelOutlierParams params;
  params.threshold = static_cast<float>(ctx.GetDouble("threshold"));
  params.negative = ctx.GetBool("negative");
  params.keep_organized = ctx.GetBool("keep_organized");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "ModelOutlierRemoval", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return ModelOutlierOp<PointT>(*cloud, *model, params);
          });
}

void ComputeConditionalRemoval(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "ConditionalRemoval");
  RequireSelectedPointType(ctx, *cloud, "ConditionalRemoval");
  ConditionParams params;
  params.field = ctx.GetInt("field");
  params.op = ctx.GetInt("op");
  params.value = ctx.GetDouble("value");
  params.second_enabled = ctx.GetBool("second_enabled");
  params.field2 = ctx.GetInt("field2");
  params.op2 = ctx.GetInt("op2");
  params.value2 = ctx.GetDouble("value2");
  params.logic_or = ctx.GetInt("logic") == 1;
  params.keep_organized = ctx.GetBool("keep_organized");
  params.user_filter_value =
      static_cast<float>(ctx.GetDouble("user_filter_value"));
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "ConditionalRemoval", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return ConditionalRemovalOp<PointT>(*cloud, params);
          });
}

void ComputeCropHull(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "CropHull");
  const auto mesh = RequirePolygonMesh(ctx, 1, "CropHull", "hull");
  RequireSelectedPointType(ctx, *cloud, "CropHull");
  const int dim = ctx.GetInt("dim") == 1 ? 3 : 2;
  const bool crop_outside = ctx.GetBool("crop_outside");
  const bool negative = ctx.GetBool("negative");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "CropHull", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return CropHullOp<PointT>(*cloud, *mesh, dim, crop_outside,
                                      negative);
          });
}

void ComputeNormalRefinement(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "NormalRefinement");
  RequireSelectedPointType(ctx, *cloud, "NormalRefinement");
  NormalRefinementParams params;
  params.max_iterations = ctx.GetInt("max_iterations");
  params.convergence_threshold =
      static_cast<float>(ctx.GetDouble("convergence_threshold"));
  params.k = ctx.GetInt("k");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointNormal>>(
          *cloud, "NormalRefinement", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return NormalRefinementOp<PointT>(*cloud, params);
          });
}

void ComputeVoxelGridCovariance(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "VoxelGridCovariance");
  RequireSelectedPointType(ctx, *cloud, "VoxelGridCovariance");
  VoxelCovarianceParams params;
  params.leaf[0] = static_cast<float>(ctx.GetDouble("leaf_x"));
  params.leaf[1] = static_cast<float>(ctx.GetDouble("leaf_y"));
  params.leaf[2] = static_cast<float>(ctx.GetDouble("leaf_z"));
  params.min_points = ctx.GetInt("min_points");
  params.inflation = ctx.GetDouble("cov_eig_inflation");
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "VoxelGridCovariance", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return VoxelCovarianceOp<PointT>(*cloud, params);
          });
}

void ComputeVoxelGridOcclusionEstimation(PclComputeContext& ctx) {
  const auto cloud =
      RequireCloud(ctx, 0, "VoxelGridOcclusionEstimation");
  RequireSelectedPointType(ctx, *cloud, "VoxelGridOcclusionEstimation");
  VoxelCovarianceParams params;
  params.leaf[0] = static_cast<float>(ctx.GetDouble("leaf_x"));
  params.leaf[1] = static_cast<float>(ctx.GetDouble("leaf_y"));
  params.leaf[2] = static_cast<float>(ctx.GetDouble("leaf_z"));
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>>(
          *cloud, "VoxelGridOcclusionEstimation", [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return VoxelOcclusionOp<PointT>(ctx, *cloud, params);
          });
}

}  // namespace pg::hooks
