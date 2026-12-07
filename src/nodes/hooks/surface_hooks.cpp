#include "hooks.hpp"

#include <memory>
#include <utility>
#include <vector>

#include <pcl/PolygonMesh.h>
#include <pcl/conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/surface/concave_hull.h>
#include <pcl/surface/convex_hull.h>
#include <taskgraph/Error.hpp>

#include "helpers.hpp"
#include "pclgraph/polygon_mesh_data.hpp"

namespace pg::hooks {
namespace {

template <typename PointT>
void EmitHull(PclComputeContext& ctx, const CloudData& cloud,
              pcl::PointCloud<PointT>& hull_points,
              std::vector<pcl::Vertices>& polygons) {
  auto mesh = std::make_shared<pcl::PolygonMesh>();
  pcl::toPCLPointCloud2(hull_points, mesh->cloud);
  mesh->polygons = polygons;
  ctx.outputs[0] = std::make_shared<PolygonMeshData>(mesh);
  ctx.outputs[1] =
      WrapCloud(std::shared_ptr<const void>(
                    std::make_shared<pcl::PointCloud<PointT>>(
                        std::move(hull_points))),
                cloud.desc());
}

template <typename Hull>
void Reconstruct(PclComputeContext& ctx, const CloudData& cloud, Hull& hull) {
  hull.setInputCloud(cloud.as<pcl::PointXYZ>());
  pcl::PointCloud<pcl::PointXYZ> hull_points;
  std::vector<pcl::Vertices> polygons;
  hull.reconstruct(hull_points, polygons);
  EmitHull(ctx, cloud, hull_points, polygons);
}

int DimensionFromIndex(int index) { return index == 1 ? 3 : 2; }

}  // namespace

void ComputeConvexHull(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "ConvexHull");
  RequireSelectedPointType(ctx, *cloud, "ConvexHull");
  pcl::ConvexHull<pcl::PointXYZ> hull;
  hull.setDimension(DimensionFromIndex(ctx.GetInt("dim")));
  Reconstruct(ctx, *cloud, hull);
}

void ComputeConcaveHull(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "ConcaveHull");
  RequireSelectedPointType(ctx, *cloud, "ConcaveHull");
  pcl::ConcaveHull<pcl::PointXYZ> hull;
  hull.setDimension(DimensionFromIndex(ctx.GetInt("dim")));
  hull.setAlpha(ctx.GetDouble("alpha"));
  Reconstruct(ctx, *cloud, hull);
}

}  // namespace pg::hooks
