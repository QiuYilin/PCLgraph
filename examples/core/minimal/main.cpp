#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <system_error>

#include <pcl/io/pcd_io.h>
#include <pclgraph/pclgraph.hpp>
#include <taskgraph/Controller.hpp>

int main() {
  using std::filesystem::path;

  const path dir =
      std::filesystem::temp_directory_path() / "pclgraph-core-example";
  std::error_code error;
  std::filesystem::create_directories(dir, error);
  const path input_path = dir / "points.pcd";
  const path output_path = dir / "downsampled.pcd";

  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 12; ++i) {
    cloud->push_back(pcl::PointXYZ{static_cast<float>(i % 2),
                                   static_cast<float>(i % 3),
                                   static_cast<float>(i % 4)});
  }
  pcl::PCDWriter writer;
  if (writer.write(input_path.string(), *cloud, false) != 0) {
    std::cerr << "failed to write " << input_path << '\n';
    return EXIT_FAILURE;
  }

  tg::Controller project;
  pg::RegisterPclNodes(project);
  auto graph = project.createGraph();
  auto reader = std::dynamic_pointer_cast<pg::PclAlgorithmNode>(
      project.createNode("pcl.io.reader"));
  auto grid = std::dynamic_pointer_cast<pg::PclAlgorithmNode>(
      project.createNode("pcl.filter.voxel_grid"));
  auto sink = std::dynamic_pointer_cast<pg::PclAlgorithmNode>(
      project.createNode("pcl.io.writer"));
  if (reader == nullptr || grid == nullptr || sink == nullptr) {
    std::cerr << "failed to create PCL nodes\n";
    return EXIT_FAILURE;
  }
  graph->addNode(reader);
  graph->addNode(grid);
  graph->addNode(sink);

  reader->SetPropertyValue("path", input_path.string());
  grid->SetPropertyValue("leaf_x", 2.0);
  grid->SetPropertyValue("leaf_y", 2.0);
  grid->SetPropertyValue("leaf_z", 2.0);
  sink->SetPropertyValue("path", output_path.string());

  if (!graph->connect(reader->outputPort(0), grid->inputPort(0))) {
    std::cerr << "failed to connect reader -> voxel grid\n";
    return EXIT_FAILURE;
  }
  if (!graph->connect(grid->outputPort(0), sink->inputPort(0))) {
    std::cerr << "failed to connect voxel grid -> writer\n";
    return EXIT_FAILURE;
  }

  // 数据边不参与调度：每条数据边都要有对应的控制边才能运行。
  if (!graph->connectControl(reader, grid) ||
      !graph->connectControl(grid, sink)) {
    std::cerr << "failed to connect control edges\n";
    return EXIT_FAILURE;
  }

  if (const auto run_error = project.tryRun(*graph)) {
    std::cerr << "run failed: " << *run_error << '\n';
    return EXIT_FAILURE;
  }

  const auto downsampled =
      std::dynamic_pointer_cast<pg::CloudData>(grid->getOutPortData(0));
  const std::size_t output_size =
      downsampled != nullptr ? downsampled->as<pcl::PointXYZ>()->size() : 0;

  std::cout << "input:  " << input_path.string() << " (" << cloud->size()
            << " points)\n";
  std::cout << "voxel:  " << output_size << " points\n";
  std::cout << "output: " << output_path.string()
            << " (exists=" << std::filesystem::exists(output_path) << ")\n";
  return EXIT_SUCCESS;
}
