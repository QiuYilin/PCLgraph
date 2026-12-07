#include "hooks.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>

#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <taskgraph/Error.hpp>

#include "helpers.hpp"

namespace pg::hooks {
namespace {

std::string LowerExtension(const std::string& path) {
  std::string ext = std::filesystem::path(path).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(),
                 [](unsigned char c) {
                   return static_cast<char>(std::tolower(c));
                 });
  return ext;
}

bool IsPly(const std::string& path) { return LowerExtension(path) == ".ply"; }

struct KnownField {
  const char* name;
  PointFields bit;
};

constexpr KnownField kKnownFields[] = {
    {"x", kFieldX},
    {"y", kFieldY},
    {"z", kFieldZ},
    {"normal_x", kFieldNormalX},
    {"normal_y", kFieldNormalY},
    {"normal_z", kFieldNormalZ},
    {"intensity", kFieldIntensity},
    {"rgb", kFieldRgb},
    {"rgba", kFieldRgba},
    {"curvature", kFieldCurvature},
    {"label", kFieldLabel},
    {"h", kFieldH},
    {"s", kFieldS},
    {"v", kFieldV},
    {"l", kFieldL},
    {"a", kFieldA},
    {"b", kFieldB},
    {"range", kFieldRange},
    {"vp_x", kFieldVpX},
    {"vp_y", kFieldVpY},
    {"vp_z", kFieldVpZ},
    {"scale", kFieldScale},
    {"strength", kFieldStrength},
    {"radius", kFieldRadius},
    {"confidence", kFieldConfidence},
    {"intensity_variance", kFieldIntensityVariance},
};

bool FieldsFromCloud2(const pcl::PCLPointCloud2& blob, PointFields& fields) {
  PointFields bits = 0;
  for (const auto& field : blob.fields) {
    if (!field.name.empty() && field.name.front() == '_') {
      continue;
    }
    bool known = false;
    for (const auto& candidate : kKnownFields) {
      if (field.name == candidate.name) {
        bits |= candidate.bit;
        known = true;
        break;
      }
    }
    if (!known) {
      return false;
    }
  }
  fields = bits;
  return bits != 0;
}

bool ReadHeaderFields(const std::string& path, PointFields& fields) {
  pcl::PCLPointCloud2 blob;
  if (IsPly(path)) {
    pcl::PLYReader reader;
    Eigen::Vector4f origin;
    Eigen::Quaternionf orientation;
    int version = 0;
    int data_type = 0;
    unsigned int data_index = 0;
    if (reader.readHeader(path, blob, origin, orientation, version, data_type,
                          data_index) != 0) {
      return false;
    }
  } else {
    pcl::PCDReader reader;
    if (reader.readHeader(path, blob) != 0) {
      return false;
    }
  }
  return FieldsFromCloud2(blob, fields);
}

const PointTypeDesc* MatchType(PointFields fields) {
  const PointTypeDesc* exact = nullptr;
  int exact_count = 0;
  const PointTypeDesc* superset = nullptr;
  int superset_count = 0;
  for (const PointTypeDesc& desc : PointTypeRegistry::Instance().All()) {
    if (desc.fields == fields) {
      exact = &desc;
      ++exact_count;
    } else if ((desc.fields & fields) == fields) {
      superset = &desc;
      ++superset_count;
    }
  }
  if (exact_count == 1) {
    return exact;
  }
  if (exact_count > 1) {
    return nullptr;
  }
  return superset_count == 1 ? superset : nullptr;
}

bool LoadCloud2(const std::string& path, pcl::PCLPointCloud2& blob) {
  if (IsPly(path)) {
    return pcl::io::loadPLYFile(path, blob) == 0;
  }
  return pcl::io::loadPCDFile(path, blob) == 0;
}

template <typename PointT, typename OutT>
std::shared_ptr<CloudData> ConcatenateOp(const CloudData& cloud,
                                         const CloudData& normals) {
  const auto input = cloud.as<PointT>();
  if (input == nullptr) {
    throw tg::NodeError("ConcatenateFields: input point type mismatch");
  }
  const auto normal_cloud = normals.as<pcl::Normal>();
  if (normal_cloud == nullptr || normal_cloud->size() != input->size()) {
    throw tg::NodeError(
        "ConcatenateFields: normals size does not match input");
  }
  auto output = std::make_shared<pcl::PointCloud<OutT>>();
  pcl::concatenateFields(*input, *normal_cloud, *output);
  const PointTypeDesc* desc = FindType(kPointTypeId<OutT>);
  if (desc == nullptr) {
    throw tg::NodeError(
        "ConcatenateFields: output point type is not registered");
  }
  return WrapCloud(std::shared_ptr<const void>(std::move(output)), desc);
}

template <typename PointT>
std::shared_ptr<CloudData> MergeOp(const CloudData& first,
                                   const CloudData& second) {
  const auto first_cloud = first.as<PointT>();
  if (first_cloud == nullptr) {
    throw tg::NodeError("Merge: input point type mismatch");
  }
  const auto second_cloud = second.as<PointT>();
  if (second_cloud == nullptr) {
    throw tg::NodeError("Merge: second point type mismatch");
  }
  pcl::PointCloud<PointT> first_copy = *first_cloud;
  auto output =
      std::make_shared<pcl::PointCloud<PointT>>(first_copy + *second_cloud);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   first.desc());
}

template <typename PointT>
std::shared_ptr<CloudData> TransformOp(const CloudData& cloud,
                                       const Eigen::Matrix4f& matrix) {
  const auto input = cloud.as<PointT>();
  if (input == nullptr) {
    throw tg::NodeError("TransformPointCloud: point type mismatch");
  }
  auto output = std::make_shared<pcl::PointCloud<PointT>>();
  pcl::transformPointCloud(*input, *output, matrix);
  return WrapCloud(std::shared_ptr<const void>(std::move(output)),
                   cloud.desc());
}

}  // namespace

const PointTypeDesc* ResolveReaderPointType(const std::string& path) {
  if (path.empty()) {
    return nullptr;
  }
  PointFields fields = 0;
  if (!ReadHeaderFields(path, fields)) {
    return nullptr;
  }
  return MatchType(fields);
}

void ComputeReader(PclComputeContext& ctx) {
  const PointTypeDesc* desc = ctx.selected_type;
  if (desc == nullptr) {
    throw tg::NodeError(
        "PointCloudReader: cannot resolve point type; select a file or set "
        "point_type");
  }
  const std::string& path = ctx.GetString("path");
  if (path.empty()) {
    throw tg::NodeError("PointCloudReader: path is empty");
  }
  pcl::PCLPointCloud2 blob;
  if (!LoadCloud2(path, blob)) {
    throw tg::NodeError("PointCloudReader: failed to read '" + path + "'");
  }
  auto cloud = desc->from_cloud2(blob);
  if (cloud == nullptr) {
    throw tg::NodeError("PointCloudReader: failed to convert '" + path + "'");
  }
  ctx.outputs[0] = WrapCloud(std::move(cloud), desc);
}

void ComputeWriter(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "PointCloudWriter");
  const PointTypeDesc* desc = ctx.selected_type;
  if (desc == nullptr || cloud->desc() == nullptr ||
      desc->id != cloud->desc()->id) {
    throw tg::NodeError("PointCloudWriter: input point type mismatch");
  }
  const std::string& path = ctx.GetString("path");
  if (path.empty()) {
    throw tg::NodeError("PointCloudWriter: path is empty");
  }

  pcl::PCLPointCloud2 blob;
  desc->to_cloud2(cloud->cloud(), blob);

  int result = 0;
  switch (ctx.GetInt("format")) {
    case 0: {
      pcl::PCDWriter writer;
      result = writer.write(path, blob, Eigen::Vector4f::Zero(),
                            Eigen::Quaternionf::Identity(), false);
      break;
    }
    case 1: {
      pcl::PCDWriter writer;
      result = writer.write(path, blob, Eigen::Vector4f::Zero(),
                            Eigen::Quaternionf::Identity(), true);
      break;
    }
    default: {
      pcl::PLYWriter writer;
      result = writer.write(path, blob, Eigen::Vector4f::Zero(),
                            Eigen::Quaternionf::Identity(), false, true);
      break;
    }
  }
  if (result != 0) {
    throw tg::NodeError("PointCloudWriter: failed to write '" + path + "'");
  }
}

void ComputeConcatenateFields(PclComputeContext& ctx) {
  const auto cloud =
      RequireCloud(ctx, 0, "ConcatenateFields", "cloud");
  const auto normals =
      RequireCloud(ctx, 1, "ConcatenateFields", "normals");
  if (normals->desc() == nullptr || normals->desc()->id != kPointTypeNormal) {
    throw tg::NodeError(
        "ConcatenateFields: normals input must be a Normal cloud");
  }
  if (ctx.selected_type == nullptr || cloud->desc() == nullptr ||
      ctx.selected_type->id != cloud->desc()->id) {
    throw tg::NodeError("ConcatenateFields: input point type mismatch");
  }

  const std::string& id = cloud->desc()->id;
  if (id == kPointTypeXyz) {
    ctx.outputs[0] =
        ConcatenateOp<pcl::PointXYZ, pcl::PointNormal>(*cloud, *normals);
  } else if (id == kPointTypeXyzi) {
    ctx.outputs[0] = ConcatenateOp<pcl::PointXYZI, pcl::PointXYZINormal>(
        *cloud, *normals);
  } else if (id == kPointTypeXyzRgb) {
    ctx.outputs[0] = ConcatenateOp<pcl::PointXYZRGB, pcl::PointXYZRGBNormal>(
        *cloud, *normals);
  } else if (id == kPointTypeXyzL) {
    ctx.outputs[0] = ConcatenateOp<pcl::PointXYZL, pcl::PointXYZLNormal>(
        *cloud, *normals);
  } else {
    throw tg::NodeError("ConcatenateFields: input point type mismatch");
  }
}

void ComputeMerge(PclComputeContext& ctx) {
  const auto first = RequireCloud(ctx, 0, "Merge", "first");
  const auto second = RequireCloud(ctx, 1, "Merge", "second");
  if (ctx.selected_type == nullptr || first->desc() == nullptr ||
      second->desc() == nullptr ||
      ctx.selected_type->id != first->desc()->id ||
      ctx.selected_type->id != second->desc()->id) {
    throw tg::NodeError("Merge: input point type mismatch");
  }
  using Dispatch = std::shared_ptr<CloudData> (*)(const CloudData&,
                                                   const CloudData&);
  const std::string& id = first->desc()->id;
  Dispatch op = nullptr;
  if (id == kPointTypeXyz) {
    op = &MergeOp<pcl::PointXYZ>;
  } else if (id == kPointTypeXyzi) {
    op = &MergeOp<pcl::PointXYZI>;
  } else if (id == kPointTypeXyzL) {
    op = &MergeOp<pcl::PointXYZL>;
  } else if (id == kPointTypeXyzRgba) {
    op = &MergeOp<pcl::PointXYZRGBA>;
  } else if (id == kPointTypeXyzRgb) {
    op = &MergeOp<pcl::PointXYZRGB>;
  } else if (id == kPointTypeXyzRgbL) {
    op = &MergeOp<pcl::PointXYZRGBL>;
  } else if (id == kPointTypeXyzLab) {
    op = &MergeOp<pcl::PointXYZLAB>;
  } else if (id == kPointTypeXyzHsv) {
    op = &MergeOp<pcl::PointXYZHSV>;
  } else if (id == kPointTypeInterest) {
    op = &MergeOp<pcl::InterestPoint>;
  } else if (id == kPointTypeXyzNormal) {
    op = &MergeOp<pcl::PointNormal>;
  } else if (id == kPointTypeXyzRgbNormal) {
    op = &MergeOp<pcl::PointXYZRGBNormal>;
  } else if (id == kPointTypeXyziNormal) {
    op = &MergeOp<pcl::PointXYZINormal>;
  } else if (id == kPointTypeXyzLNormal) {
    op = &MergeOp<pcl::PointXYZLNormal>;
  } else if (id == kPointTypeWithRange) {
    op = &MergeOp<pcl::PointWithRange>;
  } else if (id == kPointTypeWithViewpoint) {
    op = &MergeOp<pcl::PointWithViewpoint>;
  } else if (id == kPointTypeWithScale) {
    op = &MergeOp<pcl::PointWithScale>;
  } else if (id == kPointTypeSurfel) {
    op = &MergeOp<pcl::PointSurfel>;
  } else if (id == kPointTypeDem) {
    op = &MergeOp<pcl::PointDEM>;
  }
  if (op == nullptr) {
    throw tg::NodeError("Merge: input point type mismatch");
  }
  ctx.outputs[0] = op(*first, *second);
}

void ComputePointCloudConvert(PclComputeContext& ctx) {
  const auto cloud = RequireCloud(ctx, 0, "PointCloudConvert");
  const PointTypeDesc* input_type =
      ctx.node.SelectedPointType("input_type");
  const PointTypeDesc* output_type =
      ctx.node.SelectedPointType("output_type");
  if (input_type == nullptr || output_type == nullptr) {
    throw tg::NodeError("PointCloudConvert: point type is not selected");
  }
  if (cloud->desc() == nullptr || cloud->desc()->id != input_type->id) {
    throw tg::NodeError("PointCloudConvert: input point type mismatch");
  }
  if (input_type->id == output_type->id) {
    ctx.outputs[0] =
        std::make_shared<CloudData>(cloud->cloud(), output_type);
    return;
  }

  pcl::PCLPointCloud2 blob;
  input_type->to_cloud2(cloud->cloud(), blob);
  auto converted = output_type->from_cloud2(blob);
  if (converted == nullptr) {
    throw tg::NodeError("PointCloudConvert: conversion failed");
  }
  ctx.outputs[0] =
      WrapCloud(std::move(converted), output_type);
}

void ComputeTransformPointCloud(PclComputeContext& ctx) {
  const auto cloud =
      RequireCloud(ctx, 0, "TransformPointCloud", "cloud");
  const auto transform =
      RequireTransform(ctx, 1, "TransformPointCloud", "transform");
  if (ctx.selected_type == nullptr || cloud->desc() == nullptr ||
      ctx.selected_type->id != cloud->desc()->id) {
    throw tg::NodeError("TransformPointCloud: input point type mismatch");
  }
  const Eigen::Matrix4f& matrix = transform->matrix();
  using Dispatch = std::shared_ptr<CloudData> (*)(const CloudData&,
                                                   const Eigen::Matrix4f&);
  const std::string& id = cloud->desc()->id;
  Dispatch op = nullptr;
  if (id == kPointTypeXyz) {
    op = &TransformOp<pcl::PointXYZ>;
  } else if (id == kPointTypeXyzi) {
    op = &TransformOp<pcl::PointXYZI>;
  } else if (id == kPointTypeXyzL) {
    op = &TransformOp<pcl::PointXYZL>;
  } else if (id == kPointTypeXyzRgba) {
    op = &TransformOp<pcl::PointXYZRGBA>;
  } else if (id == kPointTypeXyzRgb) {
    op = &TransformOp<pcl::PointXYZRGB>;
  } else if (id == kPointTypeXyzRgbL) {
    op = &TransformOp<pcl::PointXYZRGBL>;
  } else if (id == kPointTypeXyzLab) {
    op = &TransformOp<pcl::PointXYZLAB>;
  } else if (id == kPointTypeXyzHsv) {
    op = &TransformOp<pcl::PointXYZHSV>;
  } else if (id == kPointTypeInterest) {
    op = &TransformOp<pcl::InterestPoint>;
  } else if (id == kPointTypeXyzNormal) {
    op = &TransformOp<pcl::PointNormal>;
  } else if (id == kPointTypeXyzRgbNormal) {
    op = &TransformOp<pcl::PointXYZRGBNormal>;
  } else if (id == kPointTypeXyziNormal) {
    op = &TransformOp<pcl::PointXYZINormal>;
  } else if (id == kPointTypeXyzLNormal) {
    op = &TransformOp<pcl::PointXYZLNormal>;
  } else if (id == kPointTypeWithRange) {
    op = &TransformOp<pcl::PointWithRange>;
  } else if (id == kPointTypeWithViewpoint) {
    op = &TransformOp<pcl::PointWithViewpoint>;
  } else if (id == kPointTypeWithScale) {
    op = &TransformOp<pcl::PointWithScale>;
  } else if (id == kPointTypeSurfel) {
    op = &TransformOp<pcl::PointSurfel>;
  } else if (id == kPointTypeDem) {
    op = &TransformOp<pcl::PointDEM>;
  }
  if (op == nullptr) {
    throw tg::NodeError("TransformPointCloud: input point type mismatch");
  }
  ctx.outputs[0] = op(*cloud, matrix);
}

}  // namespace pg::hooks
