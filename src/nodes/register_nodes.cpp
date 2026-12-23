#include "pclgraph/nodes/register_nodes.hpp"

#include <memory>
#include <string>

#include <taskgraph/ControlFlow.hpp>
#include <taskgraph/Controller.hpp>

#include "pclgraph/double_data.hpp"
#include "pclgraph/nodes/generated_node_table.hpp"
#include "pclgraph/nodes/pcl_algorithm_node.hpp"

namespace pg {
namespace {

inline constexpr const char* kFlowCategory = "Flow";

tg::NodeTypeText FlowText(const char* description_en,
                          const char* description_zh) {
  tg::NodeTypeText text;
  text.category_zh = "流程";
  text.description_en = description_en;
  text.description_zh = description_zh;
  return text;
}

void RegisterControlNodes(tg::Controller& controller) {
  controller.registerNodeType<tg::StartNode>(
      "Start", kFlowCategory,
      FlowText("Entry point that starts one execution path.",
               "启动一条执行路径的入口。"));
  controller.registerNodeType<tg::BranchNode>(
      "Branch", kFlowCategory,
      FlowText("Pick the then or else execution path from a bool predicate.",
               "按布尔谓词在 then / else 两条执行路径中选择一条。"));
  controller.registerNodeType<tg::ForLoopNode>(
      "For Loop", kFlowCategory,
      FlowText("Counted loop: repeats the loop body, then runs completed.",
               "计数循环：重复执行循环体，结束后走 Completed。"));
  controller.registerNodeType<tg::WhileLoopNode>(
      "While Loop", kFlowCategory,
      FlowText("Test-first loop: an unknown iteration count drops to completed.",
               "前测循环：循环体结束后回到条件，条件为假时走 Completed。"));
  controller.registerNodeType<tg::Compare<pg::DoubleData>>(
      "Compare", kFlowCategory,
      FlowText("Compare a double input with a threshold and output a bool.",
               "把 double 输入与阈值比较，输出布尔结果。"));
  controller.registerNodeType<tg::BoolAnd>(
      "Bool And", kFlowCategory,
      FlowText("Logical and of two bool inputs.",
               "两个布尔输入求逻辑与。"));
  controller.registerNodeType<tg::BoolOr>(
      "Bool Or", kFlowCategory,
      FlowText("Logical or of two bool inputs.",
               "两个布尔输入求逻辑或。"));
  controller.registerNodeType<tg::BoolNot>(
      "Bool Not", kFlowCategory,
      FlowText("Logical not of one bool input.",
               "单个布尔输入求逻辑非。"));
}

}  // namespace

void RegisterPclNodes(tg::Controller& controller) {
  for (const PclNodeDesc* desc : AllPclNodeDescs()) {
    if (desc == nullptr) {
      continue;
    }
    controller.registerNodeType(
        std::string(desc->type_id),
        [desc] { return std::make_shared<PclAlgorithmNode>(desc); },
        std::string(desc->caption), std::string(desc->category), desc->text);
  }
  RegisterControlNodes(controller);
}

}  // namespace pg
