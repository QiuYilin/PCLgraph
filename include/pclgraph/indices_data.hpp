#pragma once

#include <utility>

#include <pcl/types.h>
#include <taskgraph/NodeData.hpp>

namespace pg {

/** \brief 图里传递的一组点索引。 */
class IndicesData final : public tg::NodeData {
 public:
  IndicesData() = default;
  explicit IndicesData(pcl::Indices indices) : _indices(std::move(indices)) {}

  tg::NodeDataType type() const override {
    return tg::NodeDataType{"indices", "Indices"};
  }

  const pcl::Indices& indices() const { return _indices; }

 private:
  pcl::Indices _indices;
};

}  // namespace pg
