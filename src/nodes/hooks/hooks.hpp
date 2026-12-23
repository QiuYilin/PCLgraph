#pragma once

#include <string>

#include "pclgraph/nodes/node_descriptor.hpp"
#include "pclgraph/nodes/pcl_algorithm_node.hpp"

namespace pg::hooks {

const PointTypeDesc* ResolveReaderPointType(const std::string& path);

void ComputeReader(PclComputeContext& ctx);
void ComputeWriter(PclComputeContext& ctx);
void ComputeConcatenateFields(PclComputeContext& ctx);
void ComputeMerge(PclComputeContext& ctx);
void ComputeCropBox(PclComputeContext& ctx);
void ComputeRemoveNan(PclComputeContext& ctx);
void ComputeShadowPoints(PclComputeContext& ctx);
void ComputeCovarianceSampling(PclComputeContext& ctx);
void ComputeNormalSpaceSampling(PclComputeContext& ctx);
void ComputeSamplingSurfaceNormal(PclComputeContext& ctx);
void ComputeFrustumCulling(PclComputeContext& ctx);
void ComputeVoxelGridLabel(PclComputeContext& ctx);
void ComputeExtractIndices(PclComputeContext& ctx);
void ComputeProjectInliers(PclComputeContext& ctx);
void ComputeModelOutlierRemoval(PclComputeContext& ctx);
void ComputeConditionalRemoval(PclComputeContext& ctx);
void ComputeCropHull(PclComputeContext& ctx);
void ComputeNormalRefinement(PclComputeContext& ctx);
void ComputeVoxelGridCovariance(PclComputeContext& ctx);
void ComputeVoxelGridOcclusionEstimation(PclComputeContext& ctx);
void ComputeSacSegmentation(PclComputeContext& ctx);
void ComputeConvexHull(PclComputeContext& ctx);
void ComputeConcaveHull(PclComputeContext& ctx);
void ComputeSift(PclComputeContext& ctx);
void ComputeIssKeypoint3D(PclComputeContext& ctx);
void ComputeHarrisKeypoint3D(PclComputeContext& ctx);
void ComputeNormalEstimation(PclComputeContext& ctx);
void ComputeFpfh(PclComputeContext& ctx);
void ComputeIcpPointToPoint(PclComputeContext& ctx);
void ComputeNdt(PclComputeContext& ctx);
void ComputeSacIa(PclComputeContext& ctx);
void ComputeFpcs(PclComputeContext& ctx);
void ComputeIcpPointToPlane(PclComputeContext& ctx);
void ComputePointCloudConvert(PclComputeContext& ctx);
void ComputeTransformPointCloud(PclComputeContext& ctx);
void ComputeCalcModelReso(PclComputeContext& ctx);
void ComputeEuclideanClusterExtraction(PclComputeContext& ctx);
void ComputePointCount(PclComputeContext& ctx);
void ComputeAxisExtent(PclComputeContext& ctx);
void ComputeRetentionRatio(PclComputeContext& ctx);

}  // namespace pg::hooks
