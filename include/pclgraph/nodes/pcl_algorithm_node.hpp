#pragma once

#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <taskgraph/Node.hpp>

#include "pclgraph/nodes/node_descriptor.hpp"
#include "pclgraph/point_type.hpp"

namespace pg {

/** \brief 由描述符驱动的通用 PCL 节点。
 *
 *  端口、属性、点类型规则和 compute 入口都来自 PclNodeDesc；内置节点不再各写一个
 *  C++ 类。第三方节点仍可继续继承 PclNodeBase。
 */
class PclAlgorithmNode final : public tg::Node {
 public:
  explicit PclAlgorithmNode(const PclNodeDesc* desc);

  const PclNodeDesc& desc() const { return *_desc; }

  unsigned int nFixedPorts(tg::PortType port_type) const override;
  tg::NodeDataType fixedDataType(tg::PortType port_type,
                                 unsigned int index) const override;
  const char* fixedPortId(tg::PortType port_type,
                          unsigned int index) const override;
  const char* fixedPortCaption(tg::PortType port_type,
                               unsigned int index) const override;
  int portTypeProperty(tg::PortType port_type,
                       unsigned int index) const override;

  void compute() override;
  void onSetInPortData(unsigned int index,
                       std::shared_ptr<tg::NodeData> data) override;
  std::shared_ptr<tg::NodeData> getOutPortData(unsigned int index) override;

  bool allowsPropertyPresentation(unsigned int) const override { return false; }

  /** \brief 按名字写属性；走 Node::setProperty，保留 refreshPortTypes。 */
  bool SetPropertyValue(std::string_view name, tg::PropertyValue value);

  /** \brief 字符串字面量重载，避免 variant 在 string/bool 之间歧义。 */
  bool SetPropertyValue(std::string_view name, const char* value);

  /** \brief 按名字读属性；找不到时返回 nullptr。 */
  std::shared_ptr<tg::Node::Property> FindProperty(
      std::string_view name) const;

  /** \brief 按名字读属性值；找不到时抛 tg::NodeError。 */
  tg::Node::Property& Property(std::string_view name) const;

  int GetInt(std::string_view name) const;
  double GetDouble(std::string_view name) const;
  bool GetBool(std::string_view name) const;
  const std::string& GetString(std::string_view name) const;

  /** \brief 算法点类型列表（描述符里声明的顺序）。 */
  const std::vector<const PointTypeDesc*>& AlgorithmTypes() const {
    return _algorithm_types;
  }

  /** \brief 全部已注册点类型（注册表顺序）。 */
  const std::vector<const PointTypeDesc*>& AllTypes() const;

  /** \brief 从点类型属性解析当前选中的类型。 */
  const PointTypeDesc* SelectedPointType(std::string_view property) const;

  /** \brief 主点类型属性对应的当前类型；没有时返回 nullptr。 */
  const PointTypeDesc* SelectedPointType() const;

  /** \brief 输入数据按端口下标读取。 */
  std::shared_ptr<tg::NodeData> InputData(unsigned int index) const;

 private:
  const PointTypeDesc* RuleType(const PortTypeRule& rule) const;
  const PointTypeDesc* SelectedPropertyType(std::string_view property,
                                            PointTypeChoiceSource source,
                                            bool with_auto) const;
  const PointTypeDesc* ResolveAutoType() const;
  const PointTypeDesc* TypeAt(int index, PointTypeChoiceSource source,
                              bool with_auto) const;
  const std::vector<const PointTypeDesc*>& TypesFor(
      PointTypeChoiceSource source) const;
  std::string_view SelectorFor(const PortSpec& port) const;
  const PortSpec* PortSpecAt(tg::PortType port_type,
                             unsigned int index) const;

  const PclNodeDesc* _desc = nullptr;
  std::unordered_map<std::string_view, std::size_t> _property_index;
  std::vector<const PointTypeDesc*> _algorithm_types;
  mutable std::vector<const PointTypeDesc*> _all_types;
  mutable bool _all_types_ready = false;
  std::vector<std::shared_ptr<tg::NodeData>> _inputs;
  std::vector<std::shared_ptr<tg::NodeData>> _outputs;
  mutable std::string _auto_cache_path;
  mutable const PointTypeDesc* _auto_cache_desc = nullptr;
  mutable bool _auto_cache_valid = false;
};

}  // namespace pg
