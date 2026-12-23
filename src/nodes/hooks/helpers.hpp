#pragma once

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <taskgraph/Error.hpp>

#include "pclgraph/nodes/choice_id.hpp"
#include "pclgraph/nodes/node_descriptor.hpp"
#include "pclgraph/indices_data.hpp"
#include "pclgraph/model_coefficients_data.hpp"
#include "pclgraph/polygon_mesh_data.hpp"
#include "pclgraph/point_type.hpp"
#include "pclgraph/transform_data.hpp"

namespace pg::hooks {

template <typename T>
struct TypeTag {
  using type = T;
};

inline tg::PropertyHints NumericHints(tg::PropertyEditor editor, double min,
                                      double max, double step, int decimals) {
  tg::PropertyHints hints;
  hints.editor = editor;
  hints.min = min;
  hints.max = max;
  hints.step = step;
  hints.decimals = decimals;
  return hints;
}

inline tg::PropertyHints EnumHints(
    std::initializer_list<const char*> choices) {
  tg::PropertyHints hints;
  hints.editor = tg::PropertyEditor::Enum;
  for (const char* choice : choices) {
    hints.choices.emplace_back(choice);
    hints.choice_ids.push_back(ChoiceIdForLabel(choice));
  }
  return hints;
}

inline tg::PropertyHints FileHints() {
  tg::PropertyHints hints;
  hints.editor = tg::PropertyEditor::File;
  return hints;
}

inline std::shared_ptr<CloudData> WrapCloud(std::shared_ptr<const void> cloud,
                                            const PointTypeDesc* desc) {
  return std::make_shared<CloudData>(std::move(cloud), desc);
}

inline const PointTypeDesc* FindType(std::string_view id) {
  return PointTypeRegistry::Instance().Find(id);
}

inline std::shared_ptr<CloudData> RequireCloud(PclComputeContext& ctx,
                                               unsigned int index,
                                               std::string_view label,
                                               std::string_view role = {}) {
  const std::shared_ptr<tg::NodeData> data =
      index < ctx.inputs.size() ? ctx.inputs[index] : nullptr;
  const std::string suffix =
      role.empty() ? std::string(" input")
                   : " " + std::string(role) + " input";
  if (data == nullptr) {
    throw tg::NodeError(std::string(label) + ": missing" + suffix);
  }
  const auto cloud = std::dynamic_pointer_cast<CloudData>(data);
  if (cloud == nullptr || cloud->desc() == nullptr) {
    throw tg::NodeError(std::string(label) + ":" + suffix +
                        " is not a point cloud");
  }
  return cloud;
}

inline std::shared_ptr<TransformData> RequireTransform(
    PclComputeContext& ctx, unsigned int index, std::string_view label,
    std::string_view role) {
  const std::shared_ptr<tg::NodeData> data =
      index < ctx.inputs.size() ? ctx.inputs[index] : nullptr;
  if (data == nullptr) {
    throw tg::NodeError(std::string(label) + ": missing " +
                        std::string(role) + " input");
  }
  const auto transform = std::dynamic_pointer_cast<TransformData>(data);
  if (transform == nullptr) {
    throw tg::NodeError(std::string(label) + ": " + std::string(role) +
                        " input is not a Transform");
  }
  return transform;
}

inline std::shared_ptr<IndicesData> RequireIndices(
    PclComputeContext& ctx, unsigned int index, std::string_view label,
    std::string_view role = {}) {
  const std::shared_ptr<tg::NodeData> data =
      index < ctx.inputs.size() ? ctx.inputs[index] : nullptr;
  const std::string suffix =
      role.empty() ? std::string(" input")
                   : " " + std::string(role) + " input";
  if (data == nullptr) {
    throw tg::NodeError(std::string(label) + ": missing" + suffix);
  }
  const auto indices = std::dynamic_pointer_cast<IndicesData>(data);
  if (indices == nullptr) {
    throw tg::NodeError(std::string(label) + ":" + suffix +
                        " is not an Indices");
  }
  return indices;
}

inline std::size_t ExpectedModelCoefficientCount(pcl::SacModel model) {
  switch (model) {
    case pcl::SACMODEL_PLANE:
    case pcl::SACMODEL_SPHERE:
      return 4;
    case pcl::SACMODEL_LINE:
      return 6;
    case pcl::SACMODEL_CIRCLE2D:
      return 3;
    case pcl::SACMODEL_CIRCLE3D:
    case pcl::SACMODEL_CYLINDER:
    case pcl::SACMODEL_CONE:
    case pcl::SACMODEL_STICK:
      return 7;
    default:
      return 0;
  }
}

inline std::shared_ptr<ModelCoefficientsData> RequireModelCoefficients(
    PclComputeContext& ctx, unsigned int index, std::string_view label,
    std::string_view role = {}) {
  const std::shared_ptr<tg::NodeData> data =
      index < ctx.inputs.size() ? ctx.inputs[index] : nullptr;
  const std::string suffix =
      role.empty() ? std::string(" input")
                   : " " + std::string(role) + " input";
  if (data == nullptr) {
    throw tg::NodeError(std::string(label) + ": missing" + suffix);
  }
  const auto model = std::dynamic_pointer_cast<ModelCoefficientsData>(data);
  if (model == nullptr || model->coefficients() == nullptr) {
    throw tg::NodeError(std::string(label) + ":" + suffix +
                        " is not Model Coefficients");
  }
  const std::size_t expected =
      ExpectedModelCoefficientCount(model->modelType());
  const std::size_t actual = model->coefficients()->values.size();
  if (actual == 0 || (expected != 0 && actual != expected)) {
    throw tg::NodeError(std::string(label) + ":" + suffix +
                        " has invalid model coefficients");
  }
  return model;
}

inline std::shared_ptr<PolygonMeshData> RequirePolygonMesh(
    PclComputeContext& ctx, unsigned int index, std::string_view label,
    std::string_view role = {}) {
  const std::shared_ptr<tg::NodeData> data =
      index < ctx.inputs.size() ? ctx.inputs[index] : nullptr;
  const std::string suffix =
      role.empty() ? std::string(" input")
                   : " " + std::string(role) + " input";
  if (data == nullptr) {
    throw tg::NodeError(std::string(label) + ": missing" + suffix);
  }
  const auto mesh = std::dynamic_pointer_cast<PolygonMeshData>(data);
  if (mesh == nullptr || mesh->mesh() == nullptr) {
    throw tg::NodeError(std::string(label) + ":" + suffix +
                        " is not a Polygon Mesh");
  }
  return mesh;
}

inline void RequireSelectedPointType(PclComputeContext& ctx,
                                     const CloudData& cloud,
                                     std::string_view label) {
  if (ctx.selected_type == nullptr || cloud.desc() == nullptr ||
      ctx.selected_type->id != cloud.desc()->id) {
    throw tg::NodeError(std::string(label) +
                        ": input point type mismatch");
  }
}

inline void RequirePointType(const CloudData& cloud, std::string_view type_id,
                             std::string_view label,
                             std::string_view role = {}) {
  if (cloud.desc() == nullptr || cloud.desc()->id != type_id) {
    throw tg::NodeError(std::string(label) + ": " +
                        (role.empty() ? std::string("input")
                                      : std::string(role)) +
                        " point type mismatch");
  }
}

template <typename... Tags, typename Fn>
std::shared_ptr<CloudData> DispatchTags(const CloudData& input,
                                        std::string_view label, Fn&& fn) {
  if (input.desc() == nullptr) {
    throw tg::NodeError(std::string(label) +
                        ": input point type mismatch");
  }
  std::shared_ptr<CloudData> result;
  bool matched = false;
  (void)std::initializer_list<int>{
      (input.desc()->id ==
               std::string_view(kPointTypeId<typename Tags::type>)
           ? (result = fn(Tags{}), matched = true, 0)
           : 0)...};
  if (!matched) {
    throw tg::NodeError(std::string(label) +
                        ": input point type mismatch");
  }
  return result;
}

template <typename... Tags, typename Fn>
void DispatchTagsVoid(const CloudData& input, std::string_view label,
                      Fn&& fn) {
  if (input.desc() == nullptr) {
    throw tg::NodeError(std::string(label) +
                        ": input point type mismatch");
  }
  bool matched = false;
  (void)std::initializer_list<int>{
      (input.desc()->id ==
               std::string_view(kPointTypeId<typename Tags::type>)
           ? (fn(Tags{}), matched = true, 0)
           : 0)...};
  if (!matched) {
    throw tg::NodeError(std::string(label) +
                        ": input point type mismatch");
  }
}

inline unsigned int ClampUnsigned(int value, int minimum) {
  return static_cast<unsigned int>(std::max(minimum, value));
}

inline const char* EnumName(std::initializer_list<const char*> choices,
                            int index) {
  if (choices.size() == 0) {
    return "";
  }
  const int clamped = std::clamp(
      index, 0, static_cast<int>(choices.size()) - 1);
  return *(choices.begin() + clamped);
}

inline const PointTypeDesc* NormalType() {
  return FindType(kPointTypeNormal);
}

inline const PointTypeDesc* SignatureType() {
  return FindType(kPointTypeFpfhSignature33);
}

inline const PointTypeDesc* NormalTypeFor(const PointTypeDesc* input) {
  if (input == nullptr) {
    return nullptr;
  }
  auto& registry = PointTypeRegistry::Instance();
  if (input->id == kPointTypeXyz || input->id == kPointTypeXyzi ||
      input->id == kPointTypeXyzNormal || input->id == kPointTypeSurfel) {
    return registry.Find(kPointTypeXyzNormal);
  }
  if (input->id == kPointTypeXyzRgb || input->id == kPointTypeXyzRgba) {
    return registry.Find(kPointTypeXyzRgbNormal);
  }
  return nullptr;
}

inline const PointTypeDesc* NormalFieldsTypeFor(const PointTypeDesc* input) {
  if (input == nullptr) {
    return nullptr;
  }
  auto& registry = PointTypeRegistry::Instance();
  const char* id = nullptr;
  if (input->id == kPointTypeXyz) {
    id = kPointTypeXyzNormal;
  } else if (input->id == kPointTypeXyzi) {
    id = kPointTypeXyziNormal;
  } else if (input->id == kPointTypeXyzRgb) {
    id = kPointTypeXyzRgbNormal;
  } else if (input->id == kPointTypeXyzL) {
    id = kPointTypeXyzLNormal;
  }
  return id == nullptr ? nullptr : registry.Find(id);
}

template <typename PointT, typename OutT>
void CopySharedFields(const pcl::PointCloud<PointT>& input,
                      pcl::PointCloud<OutT>& output) {
  const std::size_t count = std::min(input.size(), output.size());
  for (std::size_t i = 0; i < count; ++i) {
    if constexpr (pcl::traits::has_field<PointT, pcl::fields::x>::value &&
                  pcl::traits::has_field<OutT, pcl::fields::x>::value) {
      output[i].x = input[i].x;
      output[i].y = input[i].y;
      output[i].z = input[i].z;
    }
    if constexpr (pcl::traits::has_field<PointT,
                                         pcl::fields::intensity>::value &&
                  pcl::traits::has_field<OutT,
                                         pcl::fields::intensity>::value) {
      output[i].intensity = input[i].intensity;
    }
    if constexpr (pcl::traits::has_field<PointT, pcl::fields::rgb>::value &&
                  pcl::traits::has_field<OutT, pcl::fields::rgb>::value) {
      output[i].rgb = input[i].rgb;
    }
    if constexpr (pcl::traits::has_field<PointT, pcl::fields::rgba>::value &&
                  pcl::traits::has_field<OutT, pcl::fields::rgba>::value) {
      output[i].rgba = input[i].rgba;
    }
    if constexpr (pcl::traits::has_field<PointT, pcl::fields::rgba>::value &&
                  !pcl::traits::has_field<OutT, pcl::fields::rgba>::value &&
                  pcl::traits::has_field<OutT, pcl::fields::rgb>::value) {
      output[i].rgb = input[i].rgba;
    }
  }
}

}  // namespace pg::hooks
