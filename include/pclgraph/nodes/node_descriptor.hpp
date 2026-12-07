#pragma once

#include <memory>
#include <string_view>
#include <vector>

#include <taskgraph/Node.hpp>
#include <taskgraph/NodeData.hpp>
#include <taskgraph/NodeRegistry.hpp>

#include "pclgraph/point_type.hpp"

namespace pg {

class PclAlgorithmNode;

/** \brief 端口类型的来源。 */
enum class PortTypeRuleKind {
  Selected,      /**< 由点类型属性选中的类型。 */
  SelectedAuto,  /**< 同上，但 0 表示 Auto，由 resolve_auto 解析。 */
  Fixed,         /**< 固定点类型 id。 */
  Transform,     /**< TransformData。 */
  Double,        /**< DoubleData。 */
  Indices,       /**< IndicesData。 */
  ModelCoefficients, /**< ModelCoefficientsData。 */
  PolygonMesh,   /**< PolygonMeshData。 */
  SameAsInput,   /**< 与某个输入的实际类型相同。 */
  DerivedNormal, /**< 输入点类型映射到法线点类型。 */
  DerivedNormalFields, /**< 输入点类型映射到带法线字段的点类型。 */
};

/** \brief 点类型属性候选值的来源。 */
enum class PointTypeChoiceSource {
  None,      /**< 不是点类型选择器。 */
  Algorithm, /**< 使用描述符里的算法点类型列表。 */
  All,       /**< 使用运行时点类型注册表的全部类型。 */
};

struct PortTypeRule {
  PortTypeRuleKind kind = PortTypeRuleKind::Fixed;
  std::string_view property;     /**< Selected / SelectedAuto 的属性名。 */
  std::string_view point_type;   /**< Fixed 的点类型 id。 */
  unsigned int input_index = 0;  /**< SameAsInput 的输入下标。 */
  PointTypeChoiceSource source = PointTypeChoiceSource::Algorithm;
  bool with_auto = false;        /**< SelectedAuto 用；候选值前是否加 Auto。 */
};

struct PortSpec {
  std::string_view id;
  std::string_view caption;
  PortTypeRule type;
  /**< 端口类型下拉框对应的属性名；空则沿用 Selected 的属性名。 */
  std::string_view selector;
};

struct PropertySpec {
  std::string_view name;
  tg::PropertyValue default_value;
  tg::PropertyHints hints;
  PointTypeChoiceSource choices = PointTypeChoiceSource::None;
  bool with_auto = false;
};

struct PclNodeDesc;

/** \brief 通用 compute 的输入上下文；输入输出和属性都按名字访问。 */
struct PclComputeContext {
  const PclNodeDesc& desc;
  PclAlgorithmNode& node;
  const std::vector<std::shared_ptr<tg::NodeData>>& inputs;
  std::vector<std::shared_ptr<tg::NodeData>>& outputs;
  const std::vector<const PointTypeDesc*>& types;
  const PointTypeDesc* selected_type = nullptr;

  tg::Node::Property& Property(std::string_view name) const;
  int GetInt(std::string_view name) const;
  double GetDouble(std::string_view name) const;
  bool GetBool(std::string_view name) const;
  const std::string& GetString(std::string_view name) const;
};

using PclComputeFn = void (*)(PclComputeContext&);

/** \brief SelectedAuto 的文件类型推断；path 来自描述符的 auto_path_property。 */
using PclAutoTypeFn = const PointTypeDesc* (*)(const std::string& path);

struct PclNodeDesc {
  std::string_view type_id;
  std::string_view caption;
  std::string_view category;
  tg::NodeTypeText text;
  std::vector<PortSpec> inputs;
  std::vector<PortSpec> outputs;
  std::vector<PropertySpec> properties;
  std::vector<std::string_view> point_types;
  std::string_view primary_point_type_property;
  std::string_view auto_path_property = "path";
  PclAutoTypeFn resolve_auto = nullptr;
  PclComputeFn compute = nullptr;
};

/** \brief 按注册顺序返回全部内置 PCL 节点描述。 */
const std::vector<const PclNodeDesc*>& AllPclNodeDescs();

}  // namespace pg
