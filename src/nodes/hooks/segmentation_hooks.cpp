#include "hooks.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <taskgraph/Error.hpp>

#include "helpers.hpp"
#include "pclgraph/double_data.hpp"
#include "pclgraph/indices_data.hpp"
#include "pclgraph/model_coefficients_data.hpp"

namespace pg::hooks {
namespace {

constexpr int kModelCount = 8;
constexpr int kMethodCount = 7;

constexpr std::array<pcl::SacModel, kModelCount> kModels{
    pcl::SACMODEL_PLANE,    pcl::SACMODEL_LINE,   pcl::SACMODEL_CIRCLE2D,
    pcl::SACMODEL_CIRCLE3D, pcl::SACMODEL_SPHERE, pcl::SACMODEL_CYLINDER,
    pcl::SACMODEL_CONE,     pcl::SACMODEL_STICK};

constexpr std::array<int, kMethodCount> kMethods{
    pcl::SAC_RANSAC, pcl::SAC_LMEDS, pcl::SAC_MSAC,  pcl::SAC_RRANSAC,
    pcl::SAC_RMSAC,  pcl::SAC_MLESAC, pcl::SAC_PROSAC};

template <typename PointT>
void SacSegment(PclComputeContext& ctx, const CloudData& cloud,
                pcl::SacModel model_type, int method, double threshold,
                int max_iterations, bool optimize, bool negative) {
  pcl::SACSegmentation<PointT> segmentation;
  segmentation.setOptimizeCoefficients(optimize);
  segmentation.setModelType(model_type);
  segmentation.setMethodType(method);
  segmentation.setDistanceThreshold(threshold);
  segmentation.setMaxIterations(max_iterations);
  const auto input = cloud.as<PointT>();
  segmentation.setInputCloud(input);

  pcl::PointIndices inliers;
  auto coefficients = std::make_shared<pcl::ModelCoefficients>();
  segmentation.segment(inliers, *coefficients);
  if (negative) {
    const std::size_t point_count = input->size();
    std::vector<bool> is_inlier(point_count, false);
    for (const auto index : inliers.indices) {
      if (index >= 0 && static_cast<std::size_t>(index) < point_count) {
        is_inlier[static_cast<std::size_t>(index)] = true;
      }
    }
    pcl::Indices inverted;
    inverted.reserve(point_count);
    for (std::size_t i = 0; i < point_count; ++i) {
      if (!is_inlier[i]) {
        inverted.push_back(static_cast<pcl::index_t>(i));
      }
    }
    inliers.indices.swap(inverted);
  }

  ctx.outputs[0] =
      std::make_shared<IndicesData>(std::move(inliers.indices));
  ctx.outputs[1] =
      std::make_shared<ModelCoefficientsData>(coefficients, model_type);
}

}  // namespace

void ComputeSacSegmentation(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "SACSegmentation");
  RequireSelectedPointType(ctx, *cloud, "SACSegmentation");
  const int model_index = std::clamp(ctx.GetInt("model_type"), 0,
                                     kModelCount - 1);
  const int method = kMethods[static_cast<std::size_t>(
      std::clamp(ctx.GetInt("method"), 0, kMethodCount - 1))];
  const pcl::SacModel model_type =
      kModels[static_cast<std::size_t>(model_index)];
  const double threshold = ctx.GetDouble("distance_threshold");
  const int max_iterations = ctx.GetInt("max_iterations");
  const bool optimize = ctx.GetBool("optimize_coefficients");
  const bool negative = ctx.GetBool("negative");

  DispatchTagsVoid<TypeTag<pcl::PointXYZ>>(
      *cloud, "SACSegmentation", [&](auto tag) {
        using PointT = typename decltype(tag)::type;
        SacSegment<PointT>(ctx, *cloud, model_type, method, threshold,
                           max_iterations, optimize, negative);
      });
}

void ComputeEuclideanClusterExtraction(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "EuclideanCluster");
  if (cloud->desc() == nullptr || cloud->desc()->id != kPointTypeXyz) {
    throw tg::NodeError("EuclideanCluster: input must be a PointXYZ cloud");
  }
  const auto input = cloud->as<pcl::PointXYZ>();
  if (input == nullptr) {
    throw tg::NodeError("EuclideanCluster: input must be a PointXYZ cloud");
  }

  const double tolerance = ctx.GetDouble("cluster_tolerance");
  const int min_size = std::max(1, ctx.GetInt("min_cluster_size"));
  const int max_size = std::max(min_size, ctx.GetInt("max_cluster_size"));

  pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
  extraction.setInputCloud(input);
  extraction.setClusterTolerance(tolerance);
  extraction.setMinClusterSize(min_size);
  extraction.setMaxClusterSize(max_size);

  std::vector<pcl::PointIndices> clusters;
  extraction.extract(clusters);

  // 欧氏聚类输出顺序不稳定；按点数选最大簇，等大时取首索引更小者保证可重复。
  pcl::Indices largest;
  std::size_t largest_size = 0;
  bool found = false;
  for (const pcl::PointIndices& cluster : clusters) {
    if (cluster.indices.empty()) {
      continue;
    }
    const bool bigger = cluster.indices.size() > largest_size;
    const bool same_size_smaller_first =
        cluster.indices.size() == largest_size && !largest.empty() &&
        cluster.indices.front() < largest.front();
    if (!found || bigger || same_size_smaller_first) {
      largest = cluster.indices;
      largest_size = cluster.indices.size();
      found = true;
    }
  }

  ctx.outputs[0] = std::make_shared<IndicesData>(std::move(largest));
  ctx.outputs[1] = std::make_shared<DoubleData>(
      static_cast<double>(clusters.size()));
  ctx.outputs[2] =
      std::make_shared<DoubleData>(static_cast<double>(largest_size));
}

}  // namespace pg::hooks
