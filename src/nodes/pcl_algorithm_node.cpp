#include "pclgraph/nodes/pcl_algorithm_node.hpp"

#include <string>
#include <string_view>
#include <utility>
#include <variant>

#include <taskgraph/Error.hpp>

#include "pclgraph/double_data.hpp"
#include "pclgraph/indices_data.hpp"
#include "pclgraph/model_coefficients_data.hpp"
#include "pclgraph/polygon_mesh_data.hpp"

namespace pg {
namespace {

tg::NodeDataType DataTypeOf(const PointTypeDesc* desc) {
  if (desc == nullptr) {
    return {};
  }
  return tg::NodeDataType{desc->id, desc->display_name};
}

const PointTypeDesc* NormalTypeFor(const PointTypeDesc* input) {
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

const PointTypeDesc* NormalFieldsTypeFor(const PointTypeDesc* input) {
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

const char* CStr(std::string_view text) {
  return text.empty() ? "" : text.data();
}

}  // namespace

PclAlgorithmNode::PclAlgorithmNode(const PclNodeDesc* desc) : _desc(desc) {
  if (_desc == nullptr) {
    return;
  }
  setTypeId(std::string(_desc->type_id));
  for (const std::string_view id : _desc->point_types) {
    if (const PointTypeDesc* type = PointTypeRegistry::Instance().Find(id)) {
      _algorithm_types.push_back(type);
    }
  }
  _inputs.resize(_desc->inputs.size());
  _outputs.resize(_desc->outputs.size());

  for (std::size_t index = 0; index < _desc->properties.size(); ++index) {
    const PropertySpec& spec = _desc->properties[index];
    tg::PropertyHints hints = spec.hints;
    if (spec.choices != PointTypeChoiceSource::None) {
      hints.editor = tg::PropertyEditor::Enum;
      hints.placement = tg::PropertyPlacement::Port;
      hints.choices.clear();
      hints.choice_ids.clear();
      if (spec.with_auto) {
        hints.choices.emplace_back("Auto");
        hints.choice_ids.emplace_back("auto");
      }
      for (const PointTypeDesc* type : TypesFor(spec.choices)) {
        hints.choices.push_back(type->display_name);
        hints.choice_ids.push_back(type->id);
      }
    }
    addProperty(std::string(spec.name), spec.default_value, std::move(hints));
    _property_index.emplace(spec.name, index);
  }
}

unsigned int PclAlgorithmNode::nFixedPorts(tg::PortType port_type) const {
  if (_desc == nullptr) {
    return 0;
  }
  return port_type == tg::PortType::In
             ? static_cast<unsigned int>(_desc->inputs.size())
             : static_cast<unsigned int>(_desc->outputs.size());
}

const PortSpec* PclAlgorithmNode::PortSpecAt(tg::PortType port_type,
                                             unsigned int index) const {
  if (_desc == nullptr) {
    return nullptr;
  }
  const std::vector<PortSpec>& ports =
      port_type == tg::PortType::In ? _desc->inputs : _desc->outputs;
  if (index >= ports.size()) {
    return nullptr;
  }
  return &ports[index];
}

const PointTypeDesc* PclAlgorithmNode::TypeAt(
    int index, PointTypeChoiceSource source, bool with_auto) const {
  const std::vector<const PointTypeDesc*>& types = TypesFor(source);
  const int offset = with_auto ? 1 : 0;
  const int type_index = index - offset;
  if (type_index < 0 || static_cast<std::size_t>(type_index) >= types.size()) {
    return nullptr;
  }
  return types[static_cast<std::size_t>(type_index)];
}

const PointTypeDesc* PclAlgorithmNode::SelectedPropertyType(
    std::string_view property, PointTypeChoiceSource source,
    bool with_auto) const {
  const std::shared_ptr<tg::Node::Property> stored =
      FindProperty(property);
  if (stored == nullptr) {
    return nullptr;
  }
  const auto* index = std::get_if<int>(&stored->value);
  if (index == nullptr) {
    return nullptr;
  }
  if (with_auto && *index == 0) {
    return ResolveAutoType();
  }
  return TypeAt(*index, source, with_auto);
}

const PointTypeDesc* PclAlgorithmNode::ResolveAutoType() const {
  if (_desc == nullptr || _desc->resolve_auto == nullptr) {
    return nullptr;
  }
  const std::shared_ptr<tg::Node::Property> path =
      FindProperty(_desc->auto_path_property);
  if (path == nullptr) {
    return nullptr;
  }
  const auto* text = std::get_if<std::string>(&path->value);
  if (text == nullptr) {
    return nullptr;
  }
  if (_auto_cache_valid && _auto_cache_path == *text) {
    return _auto_cache_desc;
  }
  _auto_cache_path = *text;
  _auto_cache_valid = true;
  try {
    _auto_cache_desc = _desc->resolve_auto(*text);
  } catch (...) {
    _auto_cache_desc = nullptr;
  }
  return _auto_cache_desc;
}

const PointTypeDesc* PclAlgorithmNode::RuleType(
    const PortTypeRule& rule) const {
  switch (rule.kind) {
    case PortTypeRuleKind::Selected:
      return SelectedPropertyType(rule.property, rule.source, false);
    case PortTypeRuleKind::SelectedAuto:
      return SelectedPropertyType(rule.property, rule.source, true);
    case PortTypeRuleKind::Fixed:
      return PointTypeRegistry::Instance().Find(rule.point_type);
    case PortTypeRuleKind::DerivedNormal: {
      const std::string_view property =
          rule.property.empty() ? _desc->primary_point_type_property
                                : rule.property;
      return NormalTypeFor(
          SelectedPropertyType(property, rule.source, false));
    }
    case PortTypeRuleKind::DerivedNormalFields: {
      const std::string_view property =
          rule.property.empty() ? _desc->primary_point_type_property
                                : rule.property;
      return NormalFieldsTypeFor(
          SelectedPropertyType(property, rule.source, false));
    }
    case PortTypeRuleKind::SameAsInput: {
      if (rule.input_index < _inputs.size()) {
        const auto cloud =
            std::dynamic_pointer_cast<CloudData>(_inputs[rule.input_index]);
        if (cloud != nullptr && cloud->desc() != nullptr) {
          return cloud->desc();
        }
      }
      const std::string_view property =
          rule.property.empty() ? _desc->primary_point_type_property
                                : rule.property;
      return SelectedPropertyType(property, rule.source, false);
    }
    case PortTypeRuleKind::Transform:
    case PortTypeRuleKind::Double:
    case PortTypeRuleKind::Indices:
    case PortTypeRuleKind::ModelCoefficients:
    case PortTypeRuleKind::PolygonMesh:
      return nullptr;
  }
  return nullptr;
}

tg::NodeDataType PclAlgorithmNode::fixedDataType(
    tg::PortType port_type, unsigned int index) const {
  const PortSpec* spec = PortSpecAt(port_type, index);
  if (spec == nullptr) {
    return {};
  }
  if (spec->type.kind == PortTypeRuleKind::Transform) {
    return tg::NodeDataType{"transform", "Transform"};
  }
  if (spec->type.kind == PortTypeRuleKind::Double) {
    return DoubleData{}.type();
  }
  if (spec->type.kind == PortTypeRuleKind::Indices) {
    return IndicesData{}.type();
  }
  if (spec->type.kind == PortTypeRuleKind::ModelCoefficients) {
    return ModelCoefficientsData{}.type();
  }
  if (spec->type.kind == PortTypeRuleKind::PolygonMesh) {
    return PolygonMeshData{}.type();
  }
  return DataTypeOf(RuleType(spec->type));
}

std::string_view PclAlgorithmNode::SelectorFor(const PortSpec& port) const {
  if (!port.selector.empty()) {
    return port.selector;
  }
  if (port.type.kind == PortTypeRuleKind::Selected ||
      port.type.kind == PortTypeRuleKind::SelectedAuto) {
    return port.type.property;
  }
  return {};
}

const char* PclAlgorithmNode::fixedPortId(tg::PortType port_type,
                                          unsigned int index) const {
  const PortSpec* spec = PortSpecAt(port_type, index);
  return spec == nullptr ? "" : CStr(spec->id);
}

const char* PclAlgorithmNode::fixedPortCaption(tg::PortType port_type,
                                               unsigned int index) const {
  const PortSpec* spec = PortSpecAt(port_type, index);
  if (spec == nullptr) {
    return "";
  }
  return spec->caption.empty() ? CStr(spec->id) : CStr(spec->caption);
}

int PclAlgorithmNode::portTypeProperty(tg::PortType port_type,
                                       unsigned int index) const {
  const PortSpec* spec = PortSpecAt(port_type, index);
  if (spec == nullptr) {
    return -1;
  }
  const std::string_view selector = SelectorFor(*spec);
  if (selector.empty()) {
    return -1;
  }
  const auto it = _property_index.find(selector);
  if (it == _property_index.end()) {
    return -1;
  }
  return static_cast<int>(it->second);
}

void PclAlgorithmNode::onSetInPortData(
    unsigned int index, std::shared_ptr<tg::NodeData> data) {
  if (index < _inputs.size()) {
    _inputs[index] = std::move(data);
  }
}

std::shared_ptr<tg::NodeData> PclAlgorithmNode::getOutPortData(
    unsigned int index) {
  return index < _outputs.size() ? _outputs[index] : nullptr;
}

std::shared_ptr<tg::NodeData> PclAlgorithmNode::InputData(
    unsigned int index) const {
  return index < _inputs.size() ? _inputs[index] : nullptr;
}

void PclAlgorithmNode::compute() {
  if (_desc == nullptr || _desc->compute == nullptr) {
    throw tg::NodeError("PclAlgorithmNode: missing compute");
  }
  PclComputeContext context{*_desc,          *this, _inputs, _outputs,
                            AlgorithmTypes(), SelectedPointType()};
  _desc->compute(context);
}

std::shared_ptr<tg::Node::Property> PclAlgorithmNode::FindProperty(
    std::string_view name) const {
  const auto it = _property_index.find(name);
  if (it == _property_index.end()) {
    return nullptr;
  }
  return getProperties()[it->second];
}

tg::Node::Property& PclAlgorithmNode::Property(
    std::string_view name) const {
  const auto it = _property_index.find(name);
  if (it == _property_index.end()) {
    throw tg::NodeError("PclAlgorithmNode: property not found: " +
                        std::string(name));
  }
  return *getProperties()[it->second];
}

bool PclAlgorithmNode::SetPropertyValue(std::string_view name,
                                        tg::PropertyValue value) {
  const auto it = _property_index.find(name);
  if (it == _property_index.end()) {
    return false;
  }
  setProperty(static_cast<int>(it->second), std::move(value));
  return true;
}

bool PclAlgorithmNode::SetPropertyValue(std::string_view name,
                                        const char* value) {
  return SetPropertyValue(name, tg::PropertyValue(std::string(value)));
}

int PclAlgorithmNode::GetInt(std::string_view name) const {
  return std::get<int>(Property(name).value);
}

double PclAlgorithmNode::GetDouble(std::string_view name) const {
  return std::get<double>(Property(name).value);
}

bool PclAlgorithmNode::GetBool(std::string_view name) const {
  return std::get<bool>(Property(name).value);
}

const std::string& PclAlgorithmNode::GetString(
    std::string_view name) const {
  return std::get<std::string>(Property(name).value);
}

const std::vector<const PointTypeDesc*>& PclAlgorithmNode::AllTypes() const {
  if (!_all_types_ready) {
    _all_types.clear();
    for (const PointTypeDesc& desc : PointTypeRegistry::Instance().All()) {
      _all_types.push_back(&desc);
    }
    _all_types_ready = true;
  }
  return _all_types;
}

const std::vector<const PointTypeDesc*>& PclAlgorithmNode::TypesFor(
    PointTypeChoiceSource source) const {
  return source == PointTypeChoiceSource::All ? AllTypes()
                                              : _algorithm_types;
}

const PointTypeDesc* PclAlgorithmNode::SelectedPointType(
    std::string_view property) const {
  return SelectedPropertyType(property, PointTypeChoiceSource::Algorithm,
                              false);
}

const PointTypeDesc* PclAlgorithmNode::SelectedPointType() const {
  if (_desc == nullptr || _desc->primary_point_type_property.empty()) {
    return nullptr;
  }
  const PropertySpec* primary = nullptr;
  for (const PropertySpec& spec : _desc->properties) {
    if (spec.name == _desc->primary_point_type_property) {
      primary = &spec;
      break;
    }
  }
  if (primary == nullptr) {
    return nullptr;
  }
  return SelectedPropertyType(primary->name, primary->choices,
                              primary->with_auto);
}

tg::Node::Property& PclComputeContext::Property(
    std::string_view name) const {
  return node.Property(name);
}

int PclComputeContext::GetInt(std::string_view name) const {
  return node.GetInt(name);
}

double PclComputeContext::GetDouble(std::string_view name) const {
  return node.GetDouble(name);
}

bool PclComputeContext::GetBool(std::string_view name) const {
  return node.GetBool(name);
}

const std::string& PclComputeContext::GetString(
    std::string_view name) const {
  return node.GetString(name);
}

}  // namespace pg
