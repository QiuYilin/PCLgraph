#include "hooks.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#include <Eigen/Eigenvalues>
#include <pcl/common/point_tests.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ia_fpcs.h>
#include <pcl/registration/ia_ransac.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/transformation_estimation_2D.h>
#include <pcl/registration/transformation_estimation_dual_quaternion.h>
#include <pcl/registration/transformation_estimation_lm.h>
#include <pcl/registration/transformation_estimation_svd.h>
#include <taskgraph/Error.hpp>

#include "helpers.hpp"

namespace pg::hooks {
namespace {

constexpr double kDefaultSacIaErrorThreshold = 100.0;
constexpr float kMinNormalRankRatio = 1.0e-3f;

template <typename PointT>
std::shared_ptr<CloudData> IcpOp(const CloudData& source,
                                 const CloudData& target,
                                 int max_iterations,
                                 double max_correspondence_distance,
                                 double transformation_epsilon,
                                 double euclidean_fitness_epsilon,
                                 bool use_reciprocal, unsigned int threads,
                                 Eigen::Matrix4f& transform) {
  const auto src = source.as<PointT>();
  if (src == nullptr) {
    throw tg::NodeError("ICP: source point type mismatch");
  }
  const auto tgt = target.as<PointT>();
  if (tgt == nullptr) {
    throw tg::NodeError("ICP: target point type mismatch");
  }
  auto aligned = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::IterativeClosestPoint<PointT, PointT> icp;
  icp.setInputSource(src);
  icp.setInputTarget(tgt);
  icp.setMaximumIterations(max_iterations);
  icp.setMaxCorrespondenceDistance(max_correspondence_distance);
  icp.setTransformationEpsilon(transformation_epsilon);
  icp.setEuclideanFitnessEpsilon(euclidean_fitness_epsilon);
  icp.setUseReciprocalCorrespondences(use_reciprocal);
  icp.setNumberOfThreads(threads);
  icp.align(*aligned);
  transform = icp.getFinalTransformation();
  return WrapCloud(std::shared_ptr<const void>(std::move(aligned)),
                   source.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> NdtOp(const CloudData& source,
                                 const CloudData& target, double resolution,
                                 int min_points_per_voxel, double step_size,
                                 int max_iterations,
                                 double transformation_epsilon,
                                 double euclidean_fitness_epsilon,
                                 Eigen::Matrix4f& transform) {
  const auto src = source.as<PointT>();
  if (src == nullptr) {
    throw tg::NodeError("NDT: source point type mismatch");
  }
  const auto tgt = target.as<PointT>();
  if (tgt == nullptr) {
    throw tg::NodeError("NDT: target point type mismatch");
  }
  auto aligned = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::NormalDistributionsTransform<PointT, PointT> ndt;
  ndt.setInputSource(src);
  ndt.setInputTarget(tgt);
  ndt.setResolution(static_cast<float>(resolution));
  ndt.setMinPointPerVoxel(min_points_per_voxel);
  ndt.setStepSize(step_size);
  ndt.setMaximumIterations(max_iterations);
  ndt.setTransformationEpsilon(transformation_epsilon);
  ndt.setEuclideanFitnessEpsilon(euclidean_fitness_epsilon);
  ndt.align(*aligned);
  transform = ndt.getFinalTransformation();
  return nullptr;
}

template <typename PointT>
std::shared_ptr<CloudData> SacIaOp(
    const CloudData& source, const CloudData& target,
    const CloudData& source_features, const CloudData& target_features,
    int transform_estimation, int max_iterations, double min_sample_distance,
    int nr_samples, int k_correspondences, int error_functor,
    double error_threshold, Eigen::Matrix4f& transform) {
  const auto src = source.as<PointT>();
  if (src == nullptr) {
    throw tg::NodeError("SAC-IA: source point type mismatch");
  }
  const auto tgt = target.as<PointT>();
  if (tgt == nullptr) {
    throw tg::NodeError("SAC-IA: target point type mismatch");
  }
  const auto source_fpfh = source_features.as<pcl::FPFHSignature33>();
  const auto target_fpfh = target_features.as<pcl::FPFHSignature33>();
  if (source_fpfh == nullptr || target_fpfh == nullptr) {
    throw tg::NodeError("SAC-IA: feature point type mismatch");
  }
  if (source_fpfh->size() != src->size() ||
      target_fpfh->size() != tgt->size()) {
    throw tg::NodeError(
        "SAC-IA: feature count does not match point count");
  }

  pcl::SampleConsensusInitialAlignment<PointT, PointT,
                                       pcl::FPFHSignature33>
      sac_ia;
  sac_ia.setInputSource(src);
  sac_ia.setInputTarget(tgt);
  sac_ia.setSourceFeatures(source_fpfh);
  sac_ia.setTargetFeatures(target_fpfh);

  switch (transform_estimation) {
    case 1:
      sac_ia.setTransformationEstimation(
          std::make_shared<
              pcl::registration::TransformationEstimationDualQuaternion<
                  PointT, PointT>>());
      break;
    case 2:
      sac_ia.setTransformationEstimation(
          std::make_shared<pcl::registration::TransformationEstimation2D<
              PointT, PointT>>());
      break;
    case 3:
      sac_ia.setTransformationEstimation(
          std::make_shared<pcl::registration::TransformationEstimationLM<
              PointT, PointT>>());
      break;
    default:
      sac_ia.setTransformationEstimation(
          std::make_shared<pcl::registration::TransformationEstimationSVD<
              PointT, PointT>>());
      break;
  }

  sac_ia.setMaximumIterations(std::max(1, max_iterations));
  sac_ia.setMinSampleDistance(static_cast<float>(min_sample_distance));
  sac_ia.setNumberOfSamples(std::max(3, nr_samples));
  sac_ia.setCorrespondenceRandomness(std::max(1, k_correspondences));
  if (error_threshold > 0.0) {
    const auto threshold = static_cast<float>(error_threshold);
    if (error_functor == 1) {
      sac_ia.setErrorFunction(
          std::make_shared<typename pcl::SampleConsensusInitialAlignment<
              PointT, PointT, pcl::FPFHSignature33>::HuberPenalty>(
              threshold));
    } else {
      sac_ia.setErrorFunction(
          std::make_shared<typename pcl::SampleConsensusInitialAlignment<
              PointT, PointT, pcl::FPFHSignature33>::TruncatedError>(
              threshold));
    }
  }

  auto aligned = std::make_shared<pcl::PointCloud<PointT>>();
  sac_ia.align(*aligned);
  transform = sac_ia.getFinalTransformation();
  return WrapCloud(std::shared_ptr<const void>(std::move(aligned)),
                   source.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> FpcsOp(
    const CloudData& source, const CloudData& target, int ransac_iterations,
    double delta, double approx_overlap, double score_threshold, int nr_samples,
    bool use_normals, double max_norm_diff, int max_runtime, int threads,
    const CloudData* source_normals, const CloudData* target_normals,
    Eigen::Matrix4f& transform) {
  const auto src = source.as<PointT>();
  if (src == nullptr) {
    throw tg::NodeError("FPCS: source point type mismatch");
  }
  const auto tgt = target.as<PointT>();
  if (tgt == nullptr) {
    throw tg::NodeError("FPCS: target point type mismatch");
  }

  pcl::registration::FPCSInitialAlignment<PointT, PointT, pcl::Normal> fpcs;
  fpcs.setInputSource(src);
  fpcs.setInputTarget(tgt);
  fpcs.setRANSACIterations(std::max(0, ransac_iterations));
  fpcs.setDelta(static_cast<float>(delta), true);
  fpcs.setApproxOverlap(static_cast<float>(approx_overlap));
  fpcs.setScoreThreshold(static_cast<float>(score_threshold));
  fpcs.setNumberOfSamples(std::max(3, nr_samples));
  fpcs.setMaxNormalDifference(static_cast<float>(max_norm_diff));
  fpcs.setMaxComputationTime(std::max(0, max_runtime));
  fpcs.setNumberOfThreads(std::max(0, threads));

  if (use_normals) {
    const auto source_normal_cloud =
        source_normals == nullptr ? nullptr
                                  : source_normals->as<pcl::Normal>();
    const auto target_normal_cloud =
        target_normals == nullptr ? nullptr
                                  : target_normals->as<pcl::Normal>();
    if (source_normal_cloud == nullptr || target_normal_cloud == nullptr ||
        source_normal_cloud->size() != src->size() ||
        target_normal_cloud->size() != tgt->size()) {
      throw tg::NodeError("FPCS: normals size does not match clouds");
    }
    fpcs.setSourceNormals(source_normal_cloud);
    fpcs.setTargetNormals(target_normal_cloud);
  }

  auto aligned = std::make_shared<pcl::PointCloud<PointT>>();
  fpcs.align(*aligned);
  transform = fpcs.getFinalTransformation();
  return WrapCloud(std::shared_ptr<const void>(std::move(aligned)),
                   source.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> IcpPointToPlaneOp(
    const CloudData& source, const CloudData& target, int max_iterations,
    double max_correspondence_distance, double transformation_epsilon,
    double rotation_epsilon, double euclidean_fitness_epsilon,
    int ransac_iterations, double inlier_threshold, bool use_reciprocal,
    bool use_symmetric_objective, bool enforce_same_direction_normals,
    unsigned int threads, Eigen::Matrix4f& transform) {
  const auto src = source.as<PointT>();
  if (src == nullptr) {
    throw tg::NodeError("ICP Point-to-Plane: source point type mismatch");
  }
  const auto tgt = target.as<PointT>();
  if (tgt == nullptr) {
    throw tg::NodeError("ICP Point-to-Plane: target point type mismatch");
  }
  if (src->empty() || tgt->empty()) {
    throw tg::NodeError("ICP Point-to-Plane: empty input cloud");
  }
  for (const auto& point : *src) {
    if (!pcl::isFinite(point) || !std::isfinite(point.normal_x) ||
        !std::isfinite(point.normal_y) || !std::isfinite(point.normal_z)) {
      throw tg::NodeError(
          "ICP Point-to-Plane: source contains invalid normals");
    }
  }
  for (const auto& point : *tgt) {
    if (!pcl::isFinite(point) || !std::isfinite(point.normal_x) ||
        !std::isfinite(point.normal_y) || !std::isfinite(point.normal_z)) {
      throw tg::NodeError(
          "ICP Point-to-Plane: target contains invalid normals");
    }
  }

  Eigen::Matrix3f normal_covariance = Eigen::Matrix3f::Zero();
  std::size_t valid_normals = 0;
  for (const auto& point : *tgt) {
    Eigen::Vector3f normal(point.normal_x, point.normal_y, point.normal_z);
    const float length = normal.norm();
    if (length <= 0.0f) {
      continue;
    }
    normal /= length;
    normal_covariance.noalias() += normal * normal.transpose();
    ++valid_normals;
  }
  if (valid_normals < 3) {
    throw tg::NodeError(
        "ICP Point-to-Plane: target needs at least three normals");
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(
      normal_covariance);
  if (solver.info() != Eigen::Success ||
      solver.eigenvalues()(0) <
          kMinNormalRankRatio * solver.eigenvalues()(2)) {
    throw tg::NodeError(
        "ICP Point-to-Plane: target normals are degenerate");
  }

  auto aligned = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::IterativeClosestPointWithNormals<PointT, PointT> icp;
  icp.setInputSource(src);
  icp.setInputTarget(tgt);
  icp.setUseSymmetricObjective(use_symmetric_objective);
  icp.setEnforceSameDirectionNormals(enforce_same_direction_normals);
  icp.setMaximumIterations(std::max(0, max_iterations));
  icp.setMaxCorrespondenceDistance(max_correspondence_distance);
  icp.setTransformationEpsilon(transformation_epsilon);
  icp.setTransformationRotationEpsilon(rotation_epsilon);
  icp.setEuclideanFitnessEpsilon(euclidean_fitness_epsilon);
  icp.setRANSACIterations(std::max(0, ransac_iterations));
  icp.setRANSACOutlierRejectionThreshold(inlier_threshold);
  icp.setUseReciprocalCorrespondences(use_reciprocal);
  icp.setNumberOfThreads(threads);
  icp.align(*aligned);
  transform = icp.getFinalTransformation();
  return WrapCloud(std::shared_ptr<const void>(std::move(aligned)),
                   source.desc());
}

bool SameSelectedType(PclComputeContext& ctx, const CloudData& source,
                      const CloudData& target, std::string_view label) {
  if (ctx.selected_type == nullptr || source.desc() == nullptr ||
      target.desc() == nullptr ||
      ctx.selected_type->id != source.desc()->id ||
      ctx.selected_type->id != target.desc()->id) {
    throw tg::NodeError(std::string(label) +
                        ": source/target point type mismatch");
  }
  return true;
}

}  // namespace

void ComputeIcpPointToPoint(PclComputeContext& ctx) {
  const auto source = RequireCloud(ctx, 0, "ICP", "source");
  const auto target = RequireCloud(ctx, 1, "ICP", "target");
  SameSelectedType(ctx, *source, *target, "ICP");
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>,
                   TypeTag<pcl::PointXYZRGB>>(
          *source, "ICP",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return IcpOp<PointT>(
                *source, *target, ctx.GetInt("max_iterations"),
                ctx.GetDouble("max_correspondence_distance"),
                ctx.GetDouble("transformation_epsilon"),
                ctx.GetDouble("euclidean_fitness_epsilon"),
                ctx.GetBool("use_reciprocal_correspondence"),
                static_cast<unsigned int>(
                    std::max(0, ctx.GetInt("threads"))),
                transform);
          });
  ctx.outputs[1] = std::make_shared<TransformData>(transform);
}

void ComputeNdt(PclComputeContext& ctx) {
  const auto source = RequireCloud(ctx, 0, "NDT", "source");
  const auto target = RequireCloud(ctx, 1, "NDT", "target");
  SameSelectedType(ctx, *source, *target, "NDT");
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>,
               TypeTag<pcl::PointXYZRGB>>(
      *source, "NDT",
      [&](auto tag) {
        using PointT = typename decltype(tag)::type;
        return NdtOp<PointT>(
            *source, *target, ctx.GetDouble("resolution"),
            ctx.GetInt("min_points_per_voxel"), ctx.GetDouble("step_size"),
            ctx.GetInt("max_iterations"),
            ctx.GetDouble("transformation_epsilon"),
            ctx.GetDouble("euclidean_fitness_epsilon"), transform);
      });
  ctx.outputs[0] = std::make_shared<TransformData>(transform);
}

void ComputeSacIa(PclComputeContext& ctx) {
  const auto source = RequireCloud(ctx, 0, "SAC-IA", "source");
  const auto source_features =
      RequireCloud(ctx, 1, "SAC-IA", "source features");
  const auto target = RequireCloud(ctx, 2, "SAC-IA", "target");
  const auto target_features =
      RequireCloud(ctx, 3, "SAC-IA", "target features");
  if (source_features->desc() == nullptr ||
      source_features->desc()->id != kPointTypeFpfhSignature33) {
    throw tg::NodeError("SAC-IA: source features must be FPFH");
  }
  if (target_features->desc() == nullptr ||
      target_features->desc()->id != kPointTypeFpfhSignature33) {
    throw tg::NodeError("SAC-IA: target features must be FPFH");
  }
  SameSelectedType(ctx, *source, *target, "SAC-IA");
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>,
                   TypeTag<pcl::PointXYZRGB>, TypeTag<pcl::PointXYZRGBA>,
                   TypeTag<pcl::PointNormal>>(
          *source, "SAC-IA",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return SacIaOp<PointT>(
                *source, *target, *source_features, *target_features,
                ctx.GetInt("transform_estimation"),
                ctx.GetInt("max_iterations"),
                ctx.GetDouble("min_sample_distance"), ctx.GetInt("nr_samples"),
                ctx.GetInt("k_correspondences"), ctx.GetInt("error_functor"),
                ctx.GetDouble("error_threshold"), transform);
          });
  ctx.outputs[1] = std::make_shared<TransformData>(transform);
}

void ComputeFpcs(PclComputeContext& ctx) {
  const auto source = RequireCloud(ctx, 0, "FPCS", "source");
  const auto target = RequireCloud(ctx, 1, "FPCS", "target");
  SameSelectedType(ctx, *source, *target, "FPCS");
  const bool use_normals = ctx.GetBool("use_normals");
  const CloudData* source_normals = nullptr;
  const CloudData* target_normals = nullptr;
  if (use_normals) {
    const std::shared_ptr<tg::NodeData> source_normals_data =
        ctx.node.InputData(2);
    const std::shared_ptr<tg::NodeData> target_normals_data =
        ctx.node.InputData(3);
    if (source_normals_data == nullptr || target_normals_data == nullptr) {
      throw tg::NodeError("FPCS: missing normals inputs");
    }
    const auto source_normal_cloud =
        std::dynamic_pointer_cast<CloudData>(source_normals_data);
    const auto target_normal_cloud =
        std::dynamic_pointer_cast<CloudData>(target_normals_data);
    if (source_normal_cloud == nullptr || target_normal_cloud == nullptr ||
        source_normal_cloud->desc() == nullptr ||
        target_normal_cloud->desc() == nullptr ||
        source_normal_cloud->desc()->id != kPointTypeNormal ||
        target_normal_cloud->desc()->id != kPointTypeNormal) {
      throw tg::NodeError("FPCS: normals inputs must be Normal clouds");
    }
    source_normals = source_normal_cloud.get();
    target_normals = target_normal_cloud.get();
  }
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointXYZ>, TypeTag<pcl::PointXYZI>>(
          *source, "FPCS",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return FpcsOp<PointT>(
                *source, *target, ctx.GetInt("ransac_iterations"),
                ctx.GetDouble("delta"), ctx.GetDouble("approx_overlap"),
                ctx.GetDouble("score_threshold"), ctx.GetInt("nr_samples"),
                use_normals, ctx.GetDouble("max_norm_diff"),
                ctx.GetInt("max_runtime"), ctx.GetInt("threads"),
                source_normals, target_normals, transform);
          });
  ctx.outputs[1] = std::make_shared<TransformData>(transform);
}

void ComputeIcpPointToPlane(PclComputeContext& ctx) {
  const auto source = RequireCloud(ctx, 0, "ICP Point-to-Plane", "source");
  const auto target = RequireCloud(ctx, 1, "ICP Point-to-Plane", "target");
  SameSelectedType(ctx, *source, *target, "ICP Point-to-Plane");
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  ctx.outputs[0] =
      DispatchTags<TypeTag<pcl::PointNormal>, TypeTag<pcl::PointXYZINormal>>(
          *source, "ICP Point-to-Plane",
          [&](auto tag) {
            using PointT = typename decltype(tag)::type;
            return IcpPointToPlaneOp<PointT>(
                *source, *target, ctx.GetInt("max_iterations"),
                ctx.GetDouble("max_correspondence_distance"),
                ctx.GetDouble("transformation_epsilon"),
                ctx.GetDouble("rotation_epsilon"),
                ctx.GetDouble("euclidean_fitness_epsilon"),
                ctx.GetInt("ransac_iterations"),
                ctx.GetDouble("inlier_threshold"),
                ctx.GetBool("use_reciprocal"),
                ctx.GetBool("use_symmetric_objective"),
                ctx.GetBool("enforce_same_direction_normals"),
                static_cast<unsigned int>(
                    std::max(0, ctx.GetInt("threads"))),
                transform);
          });
  ctx.outputs[1] = std::make_shared<TransformData>(transform);
}

}  // namespace pg::hooks
