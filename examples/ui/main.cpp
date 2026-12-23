#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pclgraph/pclgraph.hpp>
#include <taskgraph/taskgraph.hpp>
// PCL 带进 windows.h 后，CreateWindow 宏会改写 MonitorWorkspace::CreateWindow。
#ifdef CreateWindow
#undef CreateWindow
#endif
#include <Ui.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "point_cloud_view.hpp"
#include "troubleshooting_data.hpp"

namespace {

constexpr const char* kChefPcdName = "chef.pcd";
constexpr const char* kSourcePcdName = "source.pcd";
constexpr const char* kTargetPcdName = "target.pcd";
constexpr const char* kAlignedPcdName = "aligned.pcd";
constexpr const char* kSourceKeypointNodeName = "Source ISS3D";
constexpr const char* kTargetKeypointNodeName = "Target ISS3D";
constexpr const char* kAppConfigName = "pclgraph";
constexpr int kSkipReturnCode = 77;
constexpr const char* kProjectsDirName = "projects";
constexpr const char* kDemoProjectDirName = "demo";
constexpr const char* kPrepareFileName = "prepare.txt";
constexpr const char* kPrepareDemo = "demo";
constexpr const char* kPrepareRegistration = "registration";
constexpr const char* kPrepareTroubleshooting = "troubleshooting";
constexpr const char* kFilterTypePrefix = "pcl.filter.";
constexpr const char* kReaderTypeId = "pcl.io.reader";
constexpr const char* kWriterTypeId = "pcl.io.writer";
constexpr const char* kEuclideanClusterTypeId =
    "pcl.segmentation.euclidean_cluster_extraction";

constexpr const char* kRoiTightPcdName = "roi-tight.pcd";
constexpr const char* kCoarseClusterNodeName = "Coarse Cluster";
constexpr const char* kTightClusterNodeName = "Tight Cluster";
constexpr const char* kDenoiseRetentionNodeName = "SOR Retention";
constexpr const char* kDenoiseSorPcdName = "denoise-sor.pcd";
constexpr const char* kUniformSamplingNodeName = "Uniform Sampling";
constexpr const char* kThinWallUniformPcdName = "thin-wall-uniform.pcd";
constexpr const char* kRetentionANodeName = "Retention A";
constexpr const char* kRetentionBNodeName = "Retention B";
constexpr const char* kFrameBSorPcdName = "frame-b-sor.pcd";
constexpr double kStuckClusterCount = 2.0;
constexpr double kMinimumDenoiseRetention = 0.9;
constexpr double kMinimumFrameRetention = 0.85;
constexpr double kClusterCountEpsilon = 1.0e-6;

constexpr float kDemoExtent = 1.0f;
constexpr float kHalfSpan = 0.5f;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kTargetRotationZDegrees = 11.0;
constexpr double kTargetRotationYDegrees = 4.0;
constexpr double kTargetTranslationX = 0.10;
constexpr double kTargetTranslationY = -0.06;
constexpr double kTargetTranslationZ = 0.08;
constexpr double kMaxMeanAlignmentError = 0.02;
constexpr std::size_t kMinimumKeypointCount = 12;

// 可执行文件所在目录（argv[0] 解析）；解析失败则退回当前目录。
std::filesystem::path ExecutableDirectory(const char* argv0) {
  std::error_code error;
  std::filesystem::path invoked(argv0 != nullptr ? argv0 : "");
  if (invoked.empty()) {
    return std::filesystem::current_path(error);
  }
  const std::filesystem::path absolute =
      std::filesystem::absolute(invoked, error);
  if (error) {
    return std::filesystem::current_path(error);
  }
  return absolute.parent_path();
}

std::string ReadPrepareMode(const std::filesystem::path& project_root) {
  std::ifstream input(project_root / kPrepareFileName);
  std::string mode;
  if (!std::getline(input, mode)) {
    return {};
  }
  const auto first = mode.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return {};
  }
  const auto last = mode.find_last_not_of(" \t\r\n");
  return mode.substr(first, last - first + 1);
}

std::string FileName(const std::string& text) {
  return std::filesystem::path(text).filename().string();
}

void PrintGraphConnections(const tg::Controller& project) {
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    std::size_t connections = 0;
    for (const auto& node : graph->getNodes()) {
      if (node != nullptr) {
        connections += node->outgoing().size();
      }
    }
    std::cout << "graph: " << graph->getName()
              << " nodes=" << graph->getNodes().size()
              << " connections=" << connections << '\n';
  }
}

bool CheckConnections(const tg::Controller& project, std::string& error) {
  error.clear();
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const auto& node : graph->getNodes()) {
      if (node == nullptr) {
        continue;
      }
      if (node->typeId().rfind(kFilterTypePrefix, 0) == 0 &&
          node->incoming().empty()) {
        error = graph->getName() + " / " + node->getName() +
                " has no incoming connection";
        return false;
      }
    }
  }
  return true;
}

bool HasRegistrationCheck(const tg::Controller& project) {
  bool has_target_reader = false;
  bool has_aligned_writer = false;
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const auto& node : graph->getNodes()) {
      if (node == nullptr) {
        continue;
      }
      const auto algorithm =
          std::dynamic_pointer_cast<pg::PclAlgorithmNode>(node);
      if (algorithm == nullptr) {
        continue;
      }
      const std::string& type_id = node->typeId();
      if (type_id == kReaderTypeId &&
          FileName(algorithm->GetString("path")) == kTargetPcdName) {
        has_target_reader = true;
      } else if (type_id == kWriterTypeId &&
                 FileName(algorithm->GetString("path")) == kAlignedPcdName) {
        has_aligned_writer = true;
      }
    }
  }
  return has_target_reader && has_aligned_writer;
}

bool IsRegistrationGraph(const tg::Graph& graph) {
  for (const auto& node : graph.getNodes()) {
    if (node == nullptr || node->typeId() != kReaderTypeId) {
      continue;
    }
    const auto algorithm =
        std::dynamic_pointer_cast<pg::PclAlgorithmNode>(node);
    if (algorithm == nullptr) {
      continue;
    }
    const std::string name = FileName(algorithm->GetString("path"));
    if (name == kSourcePcdName || name == kTargetPcdName) {
      return true;
    }
  }
  return false;
}

bool HasTroubleshootingCheck(const tg::Controller& project) {
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const auto& node : graph->getNodes()) {
      if (node != nullptr && node->typeId() == kEuclideanClusterTypeId) {
        return true;
      }
    }
  }
  return false;
}

bool PrepareDemoData(const std::filesystem::path& demo_root,
                     std::string& error) {
  const std::filesystem::path chef_path = demo_root / kChefPcdName;
  if (!std::filesystem::exists(chef_path)) {
    error = "missing " + chef_path.string() +
            "; rebuild with PCLGRAPH_DEMO_PCD set or allow the demo PCD download";
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ> loaded;
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(chef_path.string(), loaded) < 0) {
    error = "failed to read " + chef_path.string();
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ> finite;
  finite.reserve(loaded.size());
  for (const pcl::PointXYZ& point : loaded) {
    if (std::isfinite(point.x) && std::isfinite(point.y) &&
        std::isfinite(point.z)) {
      finite.push_back(point);
    }
  }
  if (finite.empty()) {
    error = "demo point cloud has no finite points";
    return false;
  }

  float min_x = finite.front().x;
  float min_y = finite.front().y;
  float min_z = finite.front().z;
  float max_x = finite.front().x;
  float max_y = finite.front().y;
  float max_z = finite.front().z;
  for (const pcl::PointXYZ& point : finite) {
    min_x = std::min(min_x, point.x);
    min_y = std::min(min_y, point.y);
    min_z = std::min(min_z, point.z);
    max_x = std::max(max_x, point.x);
    max_y = std::max(max_y, point.y);
    max_z = std::max(max_z, point.z);
  }
  const float center_x = (min_x + max_x) * kHalfSpan;
  const float center_y = (min_y + max_y) * kHalfSpan;
  const float center_z = (min_z + max_z) * kHalfSpan;
  const float max_extent =
      std::max({max_x - min_x, max_y - min_y, max_z - min_z});
  if (!(max_extent > 0.0f)) {
    error = "demo point cloud has zero extent";
    return false;
  }
  const float scale = kDemoExtent / max_extent;
  for (pcl::PointXYZ& point : finite) {
    point.x = (point.x - center_x) * scale;
    point.y = (point.y - center_y) * scale;
    point.z = (point.z - center_z) * scale;
  }

  const std::filesystem::path source_path = demo_root / kSourcePcdName;
  if (pcl::io::savePCDFileASCII(source_path.string(), finite) != 0) {
    error = "failed to write " + source_path.string();
    return false;
  }

  const Eigen::Affine3f target_transform =
      Eigen::Translation3f(static_cast<float>(kTargetTranslationX),
                           static_cast<float>(kTargetTranslationY),
                           static_cast<float>(kTargetTranslationZ)) *
      Eigen::AngleAxisf(
          static_cast<float>(kTargetRotationZDegrees * kDegreesToRadians),
          Eigen::Vector3f::UnitZ()) *
      Eigen::AngleAxisf(
          static_cast<float>(kTargetRotationYDegrees * kDegreesToRadians),
          Eigen::Vector3f::UnitY());
  pcl::PointCloud<pcl::PointXYZ> target;
  pcl::transformPointCloud(finite, target, target_transform.matrix());

  const std::filesystem::path target_path = demo_root / kTargetPcdName;
  if (pcl::io::savePCDFileASCII(target_path.string(), target) != 0) {
    error = "failed to write " + target_path.string();
    return false;
  }
  return true;
}

std::size_t CountCloudPoints(tg::Controller& project,
                             std::string_view node_name) {
  for (const std::shared_ptr<tg::Graph>& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const std::shared_ptr<tg::Node>& node : graph->getNodes()) {
      if (node == nullptr || std::string_view(node->getName()) != node_name) {
        continue;
      }
      const auto cloud = std::dynamic_pointer_cast<pg::CloudData>(
          node->getOutPortData(0));
      if (cloud == nullptr || cloud->desc() == nullptr) {
        return 0;
      }
      const auto points = cloud->as<pcl::PointXYZ>();
      return points != nullptr ? points->size() : 0;
    }
  }
  return 0;
}

bool EvaluateAlignment(const std::filesystem::path& aligned_path,
                       const std::filesystem::path& target_path,
                       double& mean_error, std::string& error) {
  auto aligned = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  auto target = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(aligned_path.string(), *aligned) <
      0) {
    error = "failed to read " + aligned_path.string();
    return false;
  }
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(target_path.string(), *target) < 0) {
    error = "failed to read " + target_path.string();
    return false;
  }
  if (aligned->empty() || target->empty()) {
    error = "alignment check needs two non-empty clouds";
    return false;
  }

  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(target);
  std::vector<int> indices(1);
  std::vector<float> squared_distances(1);
  double distance_sum = 0.0;
  std::size_t count = 0;
  for (const pcl::PointXYZ& point : *aligned) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      continue;
    }
    if (tree.nearestKSearch(point, 1, indices, squared_distances) > 0) {
      distance_sum += std::sqrt(static_cast<double>(squared_distances[0]));
      ++count;
    }
  }
  if (count == 0) {
    error = "alignment check found no finite aligned points";
    return false;
  }
  mean_error = distance_sum / static_cast<double>(count);
  return true;
}

// --check 不开窗时也走一遍点云到 VTK 的转换，确认数据链路可显示。
void PrintComputedClouds(tg::Controller& project) {
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const auto& node : graph->getNodes()) {
      if (node == nullptr) {
        continue;
      }
      for (unsigned int port = 0; port < node->outputPortCount(); ++port) {
        const auto cloud = std::dynamic_pointer_cast<pg::CloudData>(
            node->getOutPortData(port));
        if (cloud == nullptr || cloud->desc() == nullptr ||
            cloud->cloud() == nullptr) {
          continue;
        }
        const PointCloudActorResult result = BuildPointCloudActor(*cloud);
        if (result.actor == nullptr) {
          continue;
        }
        const char* caption =
            node->fixedPortCaption(tg::PortType::Out, port);
        std::cout << "cloud: " << graph->getName() << " / " << node->getName()
                  << " / "
                  << (caption != nullptr && caption[0] != '\0' ? caption
                                                               : "cloud")
                  << " points=" << result.point_count << '\n';
      }
    }
  }
}

void PrintNodeOutputs(tg::Controller& project) {
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const auto& node : graph->getNodes()) {
      if (node == nullptr) {
        continue;
      }
      for (unsigned int port = 0; port < node->outputPortCount(); ++port) {
        const std::shared_ptr<tg::NodeData> data =
            node->getOutPortData(port);
        if (data == nullptr) {
          continue;
        }
        std::cout << "output: " << graph->getName() << " / "
                  << node->getName() << " / " << port << " "
                  << data->debugSummary();
        if (const auto value = std::dynamic_pointer_cast<pg::DoubleData>(data)) {
          std::cout << " value=" << value->value();
        }
        std::cout << '\n';
      }
    }
  }
}

bool RunRegistrationCheck(tg::Controller& project,
                          const std::filesystem::path& project_root,
                          std::string& prepare_error) {
  const std::size_t source_keypoints =
      CountCloudPoints(project, kSourceKeypointNodeName);
  const std::size_t target_keypoints =
      CountCloudPoints(project, kTargetKeypointNodeName);
  std::cout << "keypoints: source=" << source_keypoints
            << " target=" << target_keypoints << '\n';
  if (source_keypoints < kMinimumKeypointCount ||
      target_keypoints < kMinimumKeypointCount) {
    std::cerr << "keypoint count below " << kMinimumKeypointCount
              << "; tune ISS3D radii or use a denser PCL sample\n";
    return false;
  }

  const std::filesystem::path output = project_root / kAlignedPcdName;
  std::cout << "output: " << output.string()
            << " (exists=" << std::filesystem::exists(output) << ")\n";
  double mean_error = 0.0;
  if (!EvaluateAlignment(output, project_root / kTargetPcdName, mean_error,
                         prepare_error)) {
    std::cerr << "alignment check failed: " << prepare_error << '\n';
    return false;
  }
  std::cout << "alignment: mean_nearest_neighbor=" << mean_error
            << " limit=" << kMaxMeanAlignmentError << '\n';
  return mean_error <= kMaxMeanAlignmentError;
}

std::shared_ptr<pg::DoubleData> NodeOutputDouble(tg::Controller& project,
                                                 std::string_view node_name,
                                                 unsigned int port) {
  for (const std::shared_ptr<tg::Graph>& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const std::shared_ptr<tg::Node>& node : graph->getNodes()) {
      if (node == nullptr || std::string_view(node->getName()) != node_name) {
        continue;
      }
      return std::dynamic_pointer_cast<pg::DoubleData>(
          node->getOutPortData(port));
    }
  }
  return nullptr;
}

bool ExpectFile(const std::filesystem::path& path, std::string& error) {
  std::cout << "output: " << path.string()
            << " (exists=" << std::filesystem::exists(path) << ")\n";
  if (!std::filesystem::exists(path)) {
    error = "missing troubleshooting output " + path.string();
    return false;
  }
  return true;
}

bool RunTroubleshootingCheck(tg::Controller& project,
                             const std::filesystem::path& project_root,
                             std::string& error) {
  const auto coarse =
      NodeOutputDouble(project, kCoarseClusterNodeName, 1);
  const auto tight = NodeOutputDouble(project, kTightClusterNodeName, 1);
  if (coarse == nullptr || tight == nullptr) {
    error = "missing Euclidean cluster count output";
    return false;
  }
  std::cout << "clusters: coarse=" << coarse->value()
            << " tight=" << tight->value() << '\n';
  if (coarse->value() >= kStuckClusterCount) {
    error = "coarse cluster tolerance already separates the boxes";
    return false;
  }
  if (std::abs(tight->value() - kStuckClusterCount) > kClusterCountEpsilon) {
    error = "tight cluster tolerance should split the two boxes";
    return false;
  }
  if (!ExpectFile(project_root / kRoiTightPcdName, error)) {
    return false;
  }

  const auto denoise_retention =
      NodeOutputDouble(project, kDenoiseRetentionNodeName, 0);
  if (denoise_retention == nullptr ||
      denoise_retention->value() < kMinimumDenoiseRetention) {
    error = "denoise retention below expected range";
    return false;
  }
  std::cout << "denoise retention=" << denoise_retention->value() << '\n';
  if (!ExpectFile(project_root / kDenoiseSorPcdName, error)) {
    return false;
  }

  if (CountCloudPoints(project, kUniformSamplingNodeName) == 0u) {
    error = "uniform sampling produced an empty thin-wall cloud";
    return false;
  }
  if (!ExpectFile(project_root / kThinWallUniformPcdName, error)) {
    return false;
  }

  const auto retention_a = NodeOutputDouble(project, kRetentionANodeName, 0);
  const auto retention_b = NodeOutputDouble(project, kRetentionBNodeName, 0);
  if (retention_a == nullptr || retention_b == nullptr) {
    error = "missing frame retention output";
    return false;
  }
  std::cout << "frame retention: a=" << retention_a->value()
            << " b=" << retention_b->value() << '\n';
  if (retention_a->value() < kMinimumFrameRetention) {
    error = "frame A retention should stay inside the parameter domain";
    return false;
  }
  if (retention_b->value() >= kMinimumFrameRetention) {
    error = "frame B retention should fall outside the parameter domain";
    return false;
  }
  return ExpectFile(project_root / kFrameBSorPcdName, error);
}

int RunCheck(tg::Controller& project,
             const std::filesystem::path& project_root,
             bool registration_ready) {
  std::cout << "project: " << project.projectName() << '\n';
  PrintGraphConnections(project);
  std::string connection_error;
  if (!CheckConnections(project, connection_error)) {
    std::cerr << "connection check failed: " << connection_error << '\n';
    return 1;
  }
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    if (!registration_ready && IsRegistrationGraph(*graph)) {
      std::cout << "skip: " << graph->getName()
                << " needs registration demo data\n";
      continue;
    }
    if (const auto error = project.tryRun(*graph)) {
      std::cerr << "run failed: " << graph->getName() << ": " << *error
                << '\n';
      return 1;
    }
  }
  PrintNodeOutputs(project);
  PrintComputedClouds(project);

  std::string check_error;
  if (registration_ready && HasRegistrationCheck(project) &&
      !RunRegistrationCheck(project, project_root, check_error)) {
    return 1;
  }
  if (HasTroubleshootingCheck(project) &&
      !RunTroubleshootingCheck(project, project_root, check_error)) {
    std::cerr << "troubleshooting check failed: " << check_error << '\n';
    return 1;
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  tg::Controller project;
  pg::RegisterPclNodes(project);

  const char* argv0 = argc > 0 ? argv[0] : nullptr;
  std::filesystem::path project_root =
      ExecutableDirectory(argv0) / kProjectsDirName / kDemoProjectDirName;
  bool check_mode = false;

  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--check") {
      check_mode = true;
    } else if (argument == "--project" && index + 1 < argc) {
      project_root = argv[++index];
    } else if (argument == "--help" || argument == "-h") {
      std::cout << "usage: pclgraph-ui-example [--check] [--project <dir>]\n";
      return 0;
    } else {
      std::cerr << "unknown argument: " << argument << '\n';
      return 2;
    }
  }

  const std::string prepare_mode = ReadPrepareMode(project_root);
  if (check_mode && prepare_mode == kPrepareRegistration &&
      !std::filesystem::exists(project_root / kChefPcdName)) {
    std::cerr << "skip: missing " << (project_root / kChefPcdName) << '\n';
    // CTest 用 SKIP_RETURN_CODE 把它标成 skipped，离线构建不算失败。
    return kSkipReturnCode;
  }
  std::string prepare_error;
  bool prepared = true;
  bool registration_ready = false;
  if (prepare_mode == kPrepareDemo) {
    // 一个工程同时含配准与排查图：配准数据缺失时仍跑排查图。
    registration_ready = PrepareDemoData(project_root, prepare_error);
    if (!registration_ready) {
      std::cerr << "warning: registration demo data unavailable: "
                << prepare_error << '\n';
    }
    std::string troubleshooting_error;
    if (!pg::ui_demo::PrepareTroubleshootingData(project_root,
                                                 troubleshooting_error)) {
      prepared = false;
      prepare_error = troubleshooting_error;
    }
  } else if (prepare_mode == kPrepareRegistration) {
    registration_ready = PrepareDemoData(project_root, prepare_error);
    prepared = registration_ready;
  } else if (prepare_mode == kPrepareTroubleshooting) {
    prepared =
        pg::ui_demo::PrepareTroubleshootingData(project_root, prepare_error);
  }
  if (!prepared) {
    tg::logError("Demo data unavailable: {}", prepare_error);
    std::cerr << "Failed to prepare demo data: " << prepare_error << '\n';
    std::cerr << "project opened without prepared inputs; graph runs will fail "
                 "until inputs are generated\n";
    // GUI 模式继续启动工作台；--check 仍然失败。
    if (check_mode) {
      return 1;
    }
  }
  if (!project.openProject(project_root)) {
    std::cerr << "Failed to open demo project: " << project_root << '\n';
    return 1;
  }

  if (check_mode) {
    return RunCheck(project, project_root, registration_ready);
  }

  Ui ui(project, kAppConfigName);
  // 监视器注册进 Ui 后由 MonitorView 的 shared_ptr 持有，随 Ui 在 GL 上下文之前析构。
  auto point_cloud = std::make_shared<PointCloudPanel>();
  ui.AddMonitorView(point_cloud->MakeMonitorView());
  ui.Run();
  return 0;
}
