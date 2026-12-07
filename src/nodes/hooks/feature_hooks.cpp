#include "hooks.hpp"

#include <algorithm>
#include <memory>
#include <utility>

#include <pcl/features/fpfh_omp.h>
#include <pcl/features/normal_3d.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <taskgraph/Error.hpp>

#include "helpers.hpp"

namespace pg::hooks {
namespace {

template <typename PointT, typename OutT>
std::shared_ptr<CloudData> NormalEstimationOp(const CloudData& input,
                                              int k_search,
                                              double radius_search) {
  const auto cloud = input.as<PointT>();
  if (cloud == nullptr) {
    throw tg::NodeError("NormalEstimation: input point type mismatch");
  }
  auto output = std::make_shared<pcl::PointCloud<OutT>>();
  pcl::NormalEstimation<PointT, OutT> estimator;
  estimator.setInputCloud(cloud);
  if (radius_search > 0.0) {
    estimator.setRadiusSearch(radius_search);
  } else {
    estimator.setKSearch(k_search > 0 ? k_search : 10);
  }
  estimator.compute(*output);
  CopySharedFields(*cloud, *output);

  const PointTypeDesc* out_desc = NormalTypeFor(input.desc());
  if (out_desc == nullptr) {
    throw tg::NodeError("NormalEstimation: unsupported output point type");
  }
  return WrapCloud(std::shared_ptr<const void>(std::move(output)), out_desc);
}

template <typename PointT>
std::shared_ptr<CloudData> FpfhOp(const CloudData& input,
                                  const pcl::PointCloud<pcl::Normal>& normals,
                                  int k, int bins_f1, int bins_f2, int bins_f3,
                                  unsigned int threads) {
  const auto cloud = input.as<PointT>();
  if (cloud == nullptr) {
    throw tg::NodeError("FPFH: input point type mismatch");
  }
  if (normals.size() != cloud->size()) {
    throw tg::NodeError("FPFH: normals size does not match input");
  }
  auto output = std::make_shared<pcl::PointCloud<pcl::FPFHSignature33>>();
  pcl::FPFHEstimationOMP<PointT, pcl::Normal, pcl::FPFHSignature33> fpfh;
  fpfh.setInputCloud(cloud);
  fpfh.setInputNormals(
      std::make_shared<pcl::PointCloud<pcl::Normal>>(normals));
  fpfh.setKSearch(k);
  fpfh.setNrSubdivisions(bins_f1, bins_f2, bins_f3);
  fpfh.setNumberOfThreads(threads);
  fpfh.compute(*output);

  const PointTypeDesc* desc = SignatureType();
  if (desc == nullptr) {
    throw tg::NodeError("FPFH: FPFHSignature33 type is not registered");
  }
  return WrapCloud(std::shared_ptr<const void>(std::move(output)), desc);
}

}  // namespace

void ComputeNormalEstimation(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "NormalEstimation");
  if (ctx.selected_type == nullptr || cloud->desc() == nullptr ||
      ctx.selected_type->id != cloud->desc()->id) {
    throw tg::NodeError("NormalEstimation: input point type mismatch");
  }
  const int k_search = ctx.GetInt("k_search");
  const double radius_search = ctx.GetDouble("radius_search");
  const std::string& id = cloud->desc()->id;
  if (id == kPointTypeXyz) {
    ctx.outputs[0] = NormalEstimationOp<pcl::PointXYZ, pcl::PointNormal>(
        *cloud, k_search, radius_search);
  } else if (id == kPointTypeXyzi) {
    ctx.outputs[0] = NormalEstimationOp<pcl::PointXYZI, pcl::PointNormal>(
        *cloud, k_search, radius_search);
  } else if (id == kPointTypeXyzNormal) {
    ctx.outputs[0] = NormalEstimationOp<pcl::PointNormal, pcl::PointNormal>(
        *cloud, k_search, radius_search);
  } else if (id == kPointTypeSurfel) {
    ctx.outputs[0] = NormalEstimationOp<pcl::PointSurfel, pcl::PointNormal>(
        *cloud, k_search, radius_search);
  } else if (id == kPointTypeXyzRgb) {
    ctx.outputs[0] =
        NormalEstimationOp<pcl::PointXYZRGB, pcl::PointXYZRGBNormal>(
            *cloud, k_search, radius_search);
  } else if (id == kPointTypeXyzRgba) {
    ctx.outputs[0] =
        NormalEstimationOp<pcl::PointXYZRGBA, pcl::PointXYZRGBNormal>(
            *cloud, k_search, radius_search);
  } else {
    throw tg::NodeError("NormalEstimation: input point type mismatch");
  }
}

void ComputeFpfh(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "FPFH", "cloud");
  const auto normals = RequireCloud(ctx, 1, "FPFH", "normals");
  if (normals->desc() == nullptr || normals->desc()->id != kPointTypeNormal) {
    throw tg::NodeError("FPFH: normals input must be a Normal cloud");
  }
  if (ctx.selected_type == nullptr || cloud->desc() == nullptr ||
      ctx.selected_type->id != cloud->desc()->id) {
    throw tg::NodeError("FPFH: input point type mismatch");
  }
  const auto normal_cloud = normals->as<pcl::Normal>();
  if (normal_cloud == nullptr) {
    throw tg::NodeError("FPFH: normals input must be a Normal cloud");
  }
  const int k = ctx.GetInt("k");
  const int bins_f1 = ctx.GetInt("nr_bins_f1");
  const int bins_f2 = ctx.GetInt("nr_bins_f2");
  const int bins_f3 = ctx.GetInt("nr_bins_f3");
  const unsigned int threads =
      static_cast<unsigned int>(std::max(0, ctx.GetInt("threads")));
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>,
                   TypeTag<pcl::PointXYZRGB>, TypeTag<pcl::PointXYZRGBA>,
                   TypeTag<pcl::PointNormal>>(
          *cloud, "FPFH",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return FpfhOp<PointT>(*cloud, *normal_cloud, k, bins_f1, bins_f2,
                                  bins_f3, threads);
          });
}

}  // namespace pg::hooks
