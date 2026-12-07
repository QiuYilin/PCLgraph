#include "pclgraph/nodes/register_nodes.hpp"

#include <memory>
#include <string>

#include <taskgraph/Controller.hpp>

#include "pclgraph/nodes/generated_node_table.hpp"
#include "pclgraph/nodes/pcl_algorithm_node.hpp"

namespace pg {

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
}

}  // namespace pg
