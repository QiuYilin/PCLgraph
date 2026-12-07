#pragma once

#include <memory>
#include <utility>

#include <pcl/PolygonMesh.h>
#include <taskgraph/NodeData.hpp>

namespace pg {

/** \brief 图里传递的多边形网格（顶点云 + 多边形索引）。 */
class PolygonMeshData final : public tg::NodeData {
 public:
  PolygonMeshData() = default;
  explicit PolygonMeshData(pcl::PolygonMesh::Ptr mesh)
      : _mesh(std::move(mesh)) {}

  tg::NodeDataType type() const override {
    return tg::NodeDataType{"polygon_mesh", "Polygon Mesh"};
  }

  const pcl::PolygonMesh::Ptr& mesh() const { return _mesh; }

 private:
  pcl::PolygonMesh::Ptr _mesh;
};

}  // namespace pg
