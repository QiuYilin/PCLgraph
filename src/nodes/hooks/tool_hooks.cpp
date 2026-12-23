#include "hooks.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include <pcl/common/point_tests.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <taskgraph/Error.hpp>

#include "pclgraph/double_data.hpp"
#include "helpers.hpp"

namespace pg::hooks {
namespace {

void RequireXyzCloud(const CloudData& cloud, std::string_view label) {
  if (cloud.desc() == nullptr || cloud.desc()->id != kPointTypeXyz) {
    throw tg::NodeError(std::string(label) +
                        ": input must be a PointXYZ cloud");
  }
}

std::size_t CountFinitePoints(const CloudData& cloud) {
  const auto points = cloud.as<pcl::PointXYZ>();
  if (points == nullptr) {
    return 0;
  }
  std::size_t count = 0;
  for (const pcl::PointXYZ& point : *points) {
    if (pcl::isFinite(point)) {
      ++count;
    }
  }
  return count;
}

}  // namespace

void ComputeCalcModelReso(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "CalcModelReso");
  if (cloud->desc() == nullptr || cloud->desc()->id != kPointTypeXyz) {
    throw tg::NodeError("CalcModelReso: input must be a PointXYZ cloud");
  }
  const auto src = cloud->as<pcl::PointXYZ>();
  if (src == nullptr || src->empty()) {
    throw tg::NodeError("CalcModelReso: input cloud is empty");
  }

  const int k = std::max(2, ctx.GetInt("k"));
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(src);
  pcl::Indices indices;
  std::vector<float> sqr_distances;

  double distance_sum = 0.0;
  int counted_points = 0;
  for (std::size_t i = 0; i < src->size(); ++i) {
    if (!pcl::isFinite(src->at(i))) {
      continue;
    }
    const int found =
        tree.nearestKSearch(src->at(i), k, indices, sqr_distances);
    if (found <= 0) {
      continue;
    }
    const int neighbor_count =
        std::min(found, static_cast<int>(sqr_distances.size()));
    for (int neighbor = 0; neighbor < neighbor_count; ++neighbor) {
      const float sqr_distance =
          sqr_distances[static_cast<std::size_t>(neighbor)];
      if (sqr_distance == 0.0f) {
        continue;
      }
      distance_sum += std::sqrt(static_cast<double>(sqr_distance));
      ++counted_points;
      break;
    }
  }

  const double resolution =
      counted_points > 0
          ? distance_sum / static_cast<double>(counted_points)
          : 0.0;
  ctx.outputs[0] = std::make_shared<DoubleData>(resolution);
}

void ComputePointCount(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "PointCount");
  RequireXyzCloud(*cloud, "PointCount");
  ctx.outputs[0] = std::make_shared<DoubleData>(
      static_cast<double>(CountFinitePoints(*cloud)));
}

void ComputeAxisExtent(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "AxisExtent");
  RequireXyzCloud(*cloud, "AxisExtent");
  const auto points = cloud->as<pcl::PointXYZ>();
  if (points == nullptr) {
    throw tg::NodeError("AxisExtent: input must be a PointXYZ cloud");
  }
  const int axis = std::clamp(ctx.GetInt("axis"), 0, 2);

  double minimum = 0.0;
  double maximum = 0.0;
  bool found = false;
  for (const pcl::PointXYZ& point : *points) {
    if (!pcl::isFinite(point)) {
      continue;
    }
    const float value = axis == 0 ? point.x : (axis == 1 ? point.y : point.z);
    const double coordinate = static_cast<double>(value);
    if (!found) {
      minimum = coordinate;
      maximum = coordinate;
      found = true;
    } else {
      minimum = std::min(minimum, coordinate);
      maximum = std::max(maximum, coordinate);
    }
  }
  if (!found) {
    throw tg::NodeError("AxisExtent: input has no finite points");
  }
  ctx.outputs[0] = std::make_shared<DoubleData>(maximum - minimum);
}

void ComputeRetentionRatio(PclComputeContext& ctx) {
  const auto before = RequireCloud(ctx, 0, "RetentionRatio", "before");
  const auto after = RequireCloud(ctx, 1, "RetentionRatio", "after");
  RequireXyzCloud(*before, "RetentionRatio");
  RequireXyzCloud(*after, "RetentionRatio");

  const std::size_t before_count = CountFinitePoints(*before);
  if (before_count == 0) {
    throw tg::NodeError("RetentionRatio: before cloud has no finite points");
  }
  const std::size_t after_count = CountFinitePoints(*after);
  const double ratio =
      static_cast<double>(after_count) / static_cast<double>(before_count);
  ctx.outputs[0] = std::make_shared<DoubleData>(ratio);
}

}  // namespace pg::hooks
