#include "hooks.hpp"

#include <algorithm>
#include <memory>
#include <utility>

#include <pcl/common/point_tests.h>
#include <pcl/keypoints/harris_3d.h>
#include <pcl/keypoints/iss_3d.h>
#include <pcl/keypoints/sift_keypoint.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <taskgraph/Error.hpp>

#include "helpers.hpp"

namespace pg::hooks {

void ComputeSift(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "SIFT");
  if (cloud->desc() == nullptr || cloud->desc()->id != kPointTypeXyzi) {
    throw tg::NodeError("SIFT: input must be a PointXYZI cloud");
  }
  const auto src = cloud->as<pcl::PointXYZI>();
  if (src == nullptr || src->empty()) {
    throw tg::NodeError("SIFT: input cloud is empty");
  }

  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::SIFTKeypoint<pcl::PointXYZI, pcl::PointXYZ> sift;
  pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(
      new pcl::search::KdTree<pcl::PointXYZI>());
  sift.setSearchMethod(tree);
  sift.setScales(static_cast<float>(ctx.GetDouble("min_scale")),
                 ctx.GetInt("nr_octaves"),
                 ctx.GetInt("nr_scales_per_octave"));
  sift.setMinimumContrast(
      static_cast<float>(ctx.GetDouble("min_contrast")));
  sift.setInputCloud(src);
  sift.compute(*output);

  const PointTypeDesc* desc = FindType(kPointTypeXyz);
  if (desc == nullptr) {
    throw tg::NodeError("SIFT: PointXYZ is not registered");
  }
  ctx.outputs[0] =
      WrapCloud(std::shared_ptr<const void>(std::move(output)), desc);
}

void ComputeIssKeypoint3D(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "ISS3D");
  if (cloud->desc() == nullptr || cloud->desc()->id != kPointTypeXyz) {
    throw tg::NodeError("ISS3D: input must be a PointXYZ cloud");
  }
  const auto src = cloud->as<pcl::PointXYZ>();
  if (src == nullptr || src->empty()) {
    throw tg::NodeError("ISS3D: input cloud is empty");
  }

  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::ISSKeypoint3D<pcl::PointXYZ, pcl::PointXYZ> iss;
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
      new pcl::search::KdTree<pcl::PointXYZ>());
  iss.setSearchMethod(tree);
  iss.setInputCloud(src);
  iss.setSalientRadius(ctx.GetDouble("salient_radius"));
  iss.setNonMaxRadius(ctx.GetDouble("non_max_radius"));
  iss.setNormalRadius(ctx.GetDouble("normal_radius"));
  iss.setBorderRadius(ctx.GetDouble("border_radius"));
  iss.setThreshold21(ctx.GetDouble("gamma_21"));
  iss.setThreshold32(ctx.GetDouble("gamma_32"));
  iss.setMinNeighbors(ctx.GetInt("min_neighbors"));
  iss.setNumberOfThreads(
      static_cast<unsigned int>(std::max(0, ctx.GetInt("threads"))));
  iss.compute(*output);

  const PointTypeDesc* desc = FindType(kPointTypeXyz);
  if (desc == nullptr) {
    throw tg::NodeError("ISS3D: PointXYZ is not registered");
  }
  ctx.outputs[0] =
      WrapCloud(std::shared_ptr<const void>(std::move(output)), desc);
}

void ComputeHarrisKeypoint3D(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "Harris3D", "cloud");
  const auto normals = RequireCloud(ctx, 1, "Harris3D", "normals");
  if (cloud->desc() == nullptr || cloud->desc()->id != kPointTypeXyz) {
    throw tg::NodeError("Harris3D: cloud input must be a PointXYZ cloud");
  }
  if (normals->desc() == nullptr || normals->desc()->id != kPointTypeNormal) {
    throw tg::NodeError("Harris3D: normals input must be a Normal cloud");
  }
  const auto src = cloud->as<pcl::PointXYZ>();
  const auto normal_cloud = normals->as<pcl::Normal>();
  if (src == nullptr || src->empty()) {
    throw tg::NodeError("Harris3D: input cloud is empty");
  }
  if (normal_cloud == nullptr || normal_cloud->size() != src->size()) {
    throw tg::NodeError("Harris3D: normals size does not match cloud");
  }

  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  pcl::HarrisKeypoint3D<pcl::PointXYZ, pcl::PointXYZI> harris;
  harris.setInputCloud(src);
  harris.setNormals(normal_cloud);
  harris.setRadius(static_cast<float>(ctx.GetDouble("radius")));
  harris.setThreshold(static_cast<float>(ctx.GetDouble("threshold")));
  harris.setNonMaxSupression(ctx.GetBool("non_max_suppression"));
  harris.setRefine(ctx.GetBool("refine"));
  harris.setNumberOfThreads(
      static_cast<unsigned int>(std::max(0, ctx.GetInt("threads"))));
  switch (ctx.GetInt("method")) {
    case 1:
      harris.setMethod(harris.NOBLE);
      break;
    case 2:
      harris.setMethod(harris.LOWE);
      break;
    case 3:
      harris.setMethod(harris.TOMASI);
      break;
    case 4:
      harris.setMethod(harris.CURVATURE);
      break;
    default:
      harris.setMethod(harris.HARRIS);
      break;
  }
  harris.compute(*output);

  const PointTypeDesc* desc = FindType(kPointTypeXyzi);
  if (desc == nullptr) {
    throw tg::NodeError("Harris3D: PointXYZI is not registered");
  }
  ctx.outputs[0] =
      WrapCloud(std::shared_ptr<const void>(std::move(output)), desc);
}

}  // namespace pg::hooks
