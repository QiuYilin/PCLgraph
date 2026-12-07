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

}  // namespace pg::hooks
