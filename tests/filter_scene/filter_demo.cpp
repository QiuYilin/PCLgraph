#include "filter_demo.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <pclgraph/nodes/pcl_algorithm_node.hpp>
#include <pclgraph/pclgraph.hpp>
#include <taskgraph/Controller.hpp>
#include <taskgraph/Graph.hpp>

namespace pg::filter_demo {
namespace {

constexpr const char* kFilterTypePrefix = "pcl.filter.";
constexpr const char* kSceneInputName = "filter-input.pcd";
constexpr const char* kSceneOrganizedName = "filter-input-organized.pcd";
constexpr const char* kSceneIntensityName = "filter-input-xyzi.pcd";
constexpr const char* kSceneLabelName = "filter-input-xyzrgbl.pcd";
constexpr const char* kSceneNanName = "filter-input-nan.pcd";
constexpr const char* kHullName = "filter-hull.pcd";
constexpr const char* kCameraSourceName = "filter-camera-source.pcd";
constexpr const char* kCameraTargetName = "filter-camera-target.pcd";
constexpr const char* kOutputSuffix = ".pcd";
constexpr const char* kOutputSeparator = "__";

constexpr int kSceneWidth = 100;
constexpr int kSceneHeight = 100;
constexpr float kSceneHalfExtent = 0.6f;
constexpr float kSurfaceBaseZ = 0.5f;
constexpr float kWaveAmplitude = 0.05f;
constexpr float kWaveFrequency = 5.0f;
constexpr float kStepHeight = 0.1f;
constexpr float kStepThreshold = 0.15f;
constexpr float kBumpAmplitude = 0.12f;
constexpr float kBumpCenterX = -0.2f;
constexpr float kBumpCenterY = 0.2f;
constexpr float kBumpSigma = 0.12f;
constexpr float kGaussianDenominatorScale = 2.0f;
constexpr float kBumpDenominator =
    kGaussianDenominatorScale * kBumpSigma * kBumpSigma;
constexpr float kNoiseSigma = 0.004f;
constexpr float kGridSpanScale = 2.0f;

constexpr std::size_t kClusterPointCount = 300;
constexpr float kClusterCenterX = 0.4f;
constexpr float kClusterCenterY = 0.4f;
constexpr float kClusterCenterZ = 0.55f;
constexpr float kClusterRadius = 0.08f;
constexpr float kMinDirectionLength = 1.0e-6f;

constexpr std::size_t kOutlierCount = 300;
constexpr float kOutlierHalfExtent = 0.9f;
constexpr float kOutlierMinZ = 0.3f;
constexpr float kOutlierMaxZ = 0.9f;

constexpr std::size_t kNanPointCount = 20;

constexpr std::uint32_t kLabelPositive = 1u;
constexpr std::uint32_t kLabelNegative = 2u;
constexpr std::uint8_t kStrongChannel = 220;
constexpr std::uint8_t kMidChannel = 80;
constexpr std::uint8_t kLowChannel = 40;

constexpr unsigned int kSceneSeed = 20261207u;

constexpr int kCameraWidth = 40;
constexpr int kCameraHeight = 40;
constexpr float kCameraHalfExtent = 0.4f;
constexpr float kCameraTranslateZ = 0.5f;

constexpr double kPercentScale = 100.0;

constexpr std::size_t kFilterNodeCount = 30;

struct ExpectedGraphConnections {
  const char* graph;
  std::size_t connections;
};

constexpr ExpectedGraphConnections kExpectedGraphConnections[] = {
    {"Sampling Filters", 9},
    {"Outlier And Smoothing Filters", 11},
    {"Roi And Model Filters", 17},
    {"Normal Based Filters", 8},
    {"Specialized Type Filters", 1},
};

constexpr std::size_t kExpectedConnectionTotal = 46;

constexpr const char* kProjectInliersId = "pcl.filter.project_inliers";
constexpr const char* kNormalRefinementId = "pcl.filter.normal_refinement";
constexpr const char* kMedianFilterId = "pcl.filter.median_filter";
constexpr const char* kBilateralFilterId = "pcl.filter.bilateral_filter";
constexpr const char* kFastBilateralFilterId =
    "pcl.filter.fast_bilateral_filter";
constexpr const char* kFastBilateralFilterOmpId =
    "pcl.filter.fast_bilateral_filter_omp";
constexpr const char* kRemoveNanId = "pcl.filter.remove_nan";
constexpr const char* kSamplingSurfaceNormalId =
    "pcl.filter.sampling_surface_normal";
constexpr const char* kVoxelGridLabelId = "pcl.filter.voxel_grid_label";
constexpr const char* kVoxelGridOcclusionId =
    "pcl.filter.voxel_grid_occlusion_estimation";

float WaveOffset(float x, float y) {
  const float wave = kWaveAmplitude * std::sin(kWaveFrequency * x) *
                     std::cos(kWaveFrequency * y);
  const float step = x > kStepThreshold ? kStepHeight : 0.0f;
  const float dx = x - kBumpCenterX;
  const float dy = y - kBumpCenterY;
  const float bump = kBumpAmplitude * std::exp(-(dx * dx + dy * dy) /
                                               kBumpDenominator);
  return wave + step + bump;
}

float GridCoordinate(int index, int extent, float half_extent) {
  const float ratio =
      static_cast<float>(index) / static_cast<float>(extent - 1);
  return -half_extent + kGridSpanScale * half_extent * ratio;
}

std::string SanitizeName(const std::string& text) {
  std::string result = text;
  for (char& character : result) {
    const bool keep = (character >= 'a' && character <= 'z') ||
                      (character >= 'A' && character <= 'Z') ||
                      (character >= '0' && character <= '9') ||
                      character == '-' || character == '_' || character == '.';
    if (!keep) {
      character = '-';
    }
  }
  return result;
}

std::filesystem::path CloudPath(const std::filesystem::path& output_dir,
                                const std::string& graph,
                                const std::string& node) {
  return output_dir / (SanitizeName(graph) + std::string(kOutputSeparator) +
                       SanitizeName(node) + std::string(kOutputSuffix));
}

bool SaveCloud(const std::filesystem::path& path,
               const pcl::PointCloud<pcl::PointXYZ>& cloud,
               std::string& error) {
  if (pcl::io::savePCDFileASCII(path.string(), cloud) != 0) {
    error = "failed to write " + path.string();
    return false;
  }
  return true;
}

bool SaveCloud(const std::filesystem::path& path,
               const pcl::PointCloud<pcl::PointXYZI>& cloud,
               std::string& error) {
  if (pcl::io::savePCDFileASCII(path.string(), cloud) != 0) {
    error = "failed to write " + path.string();
    return false;
  }
  return true;
}

bool SaveCloud(const std::filesystem::path& path,
               const pcl::PointCloud<pcl::PointXYZRGBL>& cloud,
               std::string& error) {
  if (pcl::io::savePCDFileASCII(path.string(), cloud) != 0) {
    error = "failed to write " + path.string();
    return false;
  }
  return true;
}

std::string KeyParams(const tg::Node& node) {
  std::ostringstream text;
  bool first = true;
  for (const auto& property : node.getProperties()) {
    if (property == nullptr) {
      continue;
    }
    if (property->name == "point_type" || property->name == "input_type" ||
        property->name == "output_type") {
      continue;
    }
    if (!first) {
      text << ", ";
    }
    first = false;
    text << property->name << '=';
    std::visit([&text](const auto& value) { text << value; },
               property->value);
  }
  return text.str();
}

bool IsEqualityFilter(const std::string& type_id) {
  return type_id == kProjectInliersId || type_id == kNormalRefinementId ||
         type_id == kMedianFilterId || type_id == kBilateralFilterId ||
         type_id == kFastBilateralFilterId ||
         type_id == kFastBilateralFilterOmpId;
}

bool IsNormalFilter(const std::string& type_id) {
  return type_id == kSamplingSurfaceNormalId ||
         type_id == kNormalRefinementId;
}

}  // namespace

bool PrepareFilterScene(const std::filesystem::path& project_root,
                        std::string& error) {
  error.clear();
  std::error_code directory_error;
  std::filesystem::create_directories(project_root, directory_error);
  if (directory_error) {
    error = "failed to create " + project_root.string();
    return false;
  }

  std::mt19937 generator(kSceneSeed);
  std::normal_distribution<float> noise(0.0f, kNoiseSigma);

  pcl::PointCloud<pcl::PointXYZ> organized;
  organized.resize(static_cast<std::size_t>(kSceneWidth) * kSceneHeight);
  organized.width = static_cast<std::uint32_t>(kSceneWidth);
  organized.height = static_cast<std::uint32_t>(kSceneHeight);
  organized.is_dense = true;
  for (int row = 0; row < kSceneHeight; ++row) {
    const float y = GridCoordinate(row, kSceneHeight, kSceneHalfExtent);
    for (int column = 0; column < kSceneWidth; ++column) {
      const float x = GridCoordinate(column, kSceneWidth, kSceneHalfExtent);
      const float z = kSurfaceBaseZ + WaveOffset(x, y) + noise(generator);
      organized[static_cast<std::size_t>(row) * kSceneWidth + column] =
          pcl::PointXYZ{x, y, z};
    }
  }

  std::vector<std::size_t> order(organized.size());
  std::iota(order.begin(), order.end(), std::size_t{0});
  std::shuffle(order.begin(), order.end(), generator);

  const std::size_t reserve_count = kClusterPointCount + kOutlierCount +
                                    kNanPointCount;
  if (organized.size() < reserve_count) {
    error = "scene grid is smaller than the reserved point counts";
    return false;
  }

  std::normal_distribution<float> direction(0.0f, 1.0f);
  pcl::PointCloud<pcl::PointXYZ> hull;
  hull.reserve(kClusterPointCount);
  for (std::size_t index = 0; index < kClusterPointCount;) {
    const float dx = direction(generator);
    const float dy = direction(generator);
    const float dz = direction(generator);
    const float length = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (length < kMinDirectionLength) {
      continue;
    }
    const float scale = kClusterRadius / length;
    const pcl::PointXYZ point{kClusterCenterX + dx * scale,
                              kClusterCenterY + dy * scale,
                              kClusterCenterZ + dz * scale};
    organized[order[index]] = point;
    hull.push_back(point);
    ++index;
  }

  std::uniform_real_distribution<float> outlier_xy(-kOutlierHalfExtent,
                                                   kOutlierHalfExtent);
  std::uniform_real_distribution<float> outlier_z(kOutlierMinZ, kOutlierMaxZ);
  for (std::size_t index = 0; index < kOutlierCount; ++index) {
    organized[order[kClusterPointCount + index]] =
        pcl::PointXYZ{outlier_xy(generator), outlier_xy(generator),
                      outlier_z(generator)};
  }

  pcl::PointCloud<pcl::PointXYZ> base = organized;
  base.height = 1;
  base.width = static_cast<std::uint32_t>(base.size());

  if (!SaveCloud(project_root / kSceneOrganizedName, organized, error)) {
    return false;
  }
  if (!SaveCloud(project_root / kSceneInputName, base, error)) {
    return false;
  }

  pcl::PointCloud<pcl::PointXYZI> intensity;
  intensity.resize(base.size());
  intensity.width = base.width;
  intensity.height = base.height;
  intensity.is_dense = base.is_dense;
  for (std::size_t index = 0; index < base.size(); ++index) {
    intensity[index] = pcl::PointXYZI{base[index].x, base[index].y,
                                      base[index].z, base[index].z};
  }
  if (!SaveCloud(project_root / kSceneIntensityName, intensity, error)) {
    return false;
  }

  pcl::PointCloud<pcl::PointXYZRGBL> labels;
  labels.resize(base.size());
  labels.width = base.width;
  labels.height = base.height;
  labels.is_dense = base.is_dense;
  for (std::size_t index = 0; index < base.size(); ++index) {
    pcl::PointXYZRGBL point;
    point.x = base[index].x;
    point.y = base[index].y;
    point.z = base[index].z;
    point.label = base[index].x > 0.0f ? kLabelPositive : kLabelNegative;
    if (point.label == kLabelPositive) {
      point.r = kStrongChannel;
      point.g = kLowChannel;
      point.b = kLowChannel;
    } else {
      point.r = kLowChannel;
      point.g = kMidChannel;
      point.b = kStrongChannel;
    }
    labels[index] = point;
  }
  if (!SaveCloud(project_root / kSceneLabelName, labels, error)) {
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ> with_nan = base;
  with_nan.is_dense = false;
  const std::size_t nan_begin = kClusterPointCount + kOutlierCount;
  for (std::size_t index = 0; index < kNanPointCount; ++index) {
    pcl::PointXYZ& point = with_nan[order[nan_begin + index]];
    point.x = std::numeric_limits<float>::quiet_NaN();
    point.y = std::numeric_limits<float>::quiet_NaN();
    point.z = std::numeric_limits<float>::quiet_NaN();
  }
  if (!SaveCloud(project_root / kSceneNanName, with_nan, error)) {
    return false;
  }

  if (!SaveCloud(project_root / kHullName, hull, error)) {
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ> camera_source;
  camera_source.resize(static_cast<std::size_t>(kCameraWidth) * kCameraHeight);
  camera_source.is_dense = true;
  for (int row = 0; row < kCameraHeight; ++row) {
    const float y = GridCoordinate(row, kCameraHeight, kCameraHalfExtent);
    for (int column = 0; column < kCameraWidth; ++column) {
      const float x = GridCoordinate(column, kCameraWidth, kCameraHalfExtent);
      camera_source[static_cast<std::size_t>(row) * kCameraWidth + column] =
          pcl::PointXYZ{x, y, WaveOffset(x, y)};
    }
  }
  pcl::PointCloud<pcl::PointXYZ> camera_target = camera_source;
  for (pcl::PointXYZ& point : camera_target) {
    point.z += kCameraTranslateZ;
  }

  if (!SaveCloud(project_root / kCameraSourceName, camera_source, error)) {
    return false;
  }
  return SaveCloud(project_root / kCameraTargetName, camera_target, error);
}

std::vector<FilterStat> CollectFilterStats(const tg::Controller& project) {
  std::vector<FilterStat> stats;
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const auto& node : graph->getNodes()) {
      if (node == nullptr) {
        continue;
      }
      const std::string& type_id = node->typeId();
      if (type_id.rfind(kFilterTypePrefix, 0) != 0) {
        continue;
      }
      FilterStat stat;
      stat.graph = graph->getName();
      stat.node = node->getName();
      stat.type_id = type_id;

      const auto algorithm =
          std::dynamic_pointer_cast<PclAlgorithmNode>(node);
      if (algorithm != nullptr) {
        const auto input =
            std::dynamic_pointer_cast<CloudData>(algorithm->InputData(0));
        if (input != nullptr) {
          if (input->desc() != nullptr) {
            stat.input_type = input->desc()->id;
          }
          stat.input_points = input->pointCount();
        }
      }

      const auto output =
          std::dynamic_pointer_cast<CloudData>(node->getOutPortData(0));
      if (output != nullptr) {
        if (output->desc() != nullptr) {
          stat.output_type = output->desc()->id;
          stat.organized =
              output->desc()->summary(output->cloud()).height > 1;
        }
        stat.output_points = output->pointCount();
      }

      const auto value =
          std::dynamic_pointer_cast<DoubleData>(node->getOutPortData(1));
      if (value != nullptr) {
        stat.has_double = true;
        stat.double_value = value->value();
      }

      stat.key_params = KeyParams(*node);
      stats.push_back(std::move(stat));
    }
  }
  return stats;
}

bool WriteFilterClouds(const tg::Controller& project,
                       const std::filesystem::path& output_dir,
                       std::string& error) {
  error.clear();
  std::error_code directory_error;
  std::filesystem::create_directories(output_dir, directory_error);
  if (directory_error) {
    error = "failed to create " + output_dir.string();
    return false;
  }

  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    for (const auto& node : graph->getNodes()) {
      if (node == nullptr ||
          node->typeId().rfind(kFilterTypePrefix, 0) != 0) {
        continue;
      }
      const auto cloud =
          std::dynamic_pointer_cast<CloudData>(node->getOutPortData(0));
      if (cloud == nullptr || cloud->desc() == nullptr ||
          cloud->cloud() == nullptr) {
        error = "missing output cloud for " + graph->getName() + " / " +
                node->getName();
        return false;
      }
      pcl::PCLPointCloud2 blob;
      cloud->desc()->to_cloud2(cloud->cloud(), blob);
      pcl::PCDWriter writer;
      const std::filesystem::path path =
          CloudPath(output_dir, graph->getName(), node->getName());
      if (writer.write(path.string(), blob, Eigen::Vector4f::Zero(),
                       Eigen::Quaternionf::Identity(), true) != 0) {
        error = "failed to write " + path.string();
        return false;
      }
    }
  }
  return true;
}

bool CheckFilterStats(const std::vector<FilterStat>& stats,
                      bool require_all_filters, std::string& error) {
  error.clear();
  if (require_all_filters && stats.size() != kFilterNodeCount) {
    error = "expected " + std::to_string(kFilterNodeCount) +
            " filter nodes, found " + std::to_string(stats.size());
    return false;
  }

  for (const FilterStat& stat : stats) {
    const std::string label = stat.graph + " / " + stat.node;
    if (stat.output_points == 0) {
      error = label + " produced no points";
      return false;
    }
    if (IsEqualityFilter(stat.type_id)) {
      if (stat.output_points != stat.input_points) {
        error = label + " changed point count (" +
                std::to_string(stat.input_points) + " -> " +
                std::to_string(stat.output_points) + ")";
        return false;
      }
    } else if (stat.type_id == kRemoveNanId) {
      if (!(stat.output_points < stat.input_points)) {
        error = label + " should remove NaN points";
        return false;
      }
    } else if (stat.output_points > stat.input_points) {
      error = label + " produced more points than input";
      return false;
    }

    if (IsNormalFilter(stat.type_id) && stat.output_type != kPointTypeXyzNormal) {
      error = label + " output type should be xyznormal, got " +
              stat.output_type;
      return false;
    }
    if (stat.type_id == kVoxelGridLabelId &&
        stat.output_type != kPointTypeXyzRgbL) {
      error = label + " output type should be xyzrgbl, got " +
              stat.output_type;
      return false;
    }
    if (stat.type_id == kBilateralFilterId &&
        stat.output_type != kPointTypeXyzi) {
      error = label + " output type should be xyzi, got " +
              stat.output_type;
      return false;
    }
    if (stat.type_id == kVoxelGridOcclusionId &&
        (!stat.has_double || stat.double_value < 0.0)) {
      error = label + " occluded voxel count is missing or negative";
      return false;
    }
  }
  return true;
}

void PrintFilterTable(const std::vector<FilterStat>& stats) {
  std::cout << std::left << std::setw(34) << "graph" << std::setw(28)
            << "filter node" << std::setw(48) << "type id" << std::setw(20)
            << "input" << std::setw(20) << "output" << std::setw(10)
            << "removed%" << std::setw(10) << "organized" << "key params\n";
  for (const FilterStat& stat : stats) {
    const std::string input = stat.input_type + "/" +
                              std::to_string(stat.input_points);
    const std::string output = stat.output_type + "/" +
                               std::to_string(stat.output_points);
    const double removed =
        stat.input_points == 0
            ? 0.0
            : (static_cast<double>(stat.input_points) -
               static_cast<double>(stat.output_points)) /
                  static_cast<double>(stat.input_points) * kPercentScale;
    std::cout << std::left << std::setw(34) << stat.graph << std::setw(28)
              << stat.node << std::setw(48) << stat.type_id << std::setw(20)
              << input << std::setw(20) << output << std::setw(10)
              << std::fixed << std::setprecision(1) << removed
              << std::setprecision(6) << std::setw(10)
              << (stat.organized ? "yes" : "no") << stat.key_params;
    if (stat.has_double) {
      std::cout << " occluded_voxels=" << stat.double_value;
    }
    std::cout << '\n';
  }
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

bool CheckConnections(const tg::Controller& project, bool require_filter_scene,
                      std::string& error) {
  error.clear();
  std::size_t total = 0;
  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    std::size_t connections = 0;
    for (const auto& node : graph->getNodes()) {
      if (node == nullptr) {
        continue;
      }
      connections += node->outgoing().size();
      if (node->typeId().rfind(kFilterTypePrefix, 0) == 0 &&
          node->incoming().empty()) {
        error = graph->getName() + " / " + node->getName() +
                " has no incoming connection";
        return false;
      }
    }
    total += connections;

    if (!require_filter_scene) {
      continue;
    }
    if (graph->remark().empty()) {
      error = graph->getName() + " has no graph remark";
      return false;
    }
    bool matched = false;
    for (const ExpectedGraphConnections& expected : kExpectedGraphConnections) {
      if (graph->getName() == expected.graph) {
        matched = true;
        if (connections != expected.connections) {
          error = graph->getName() + " has " + std::to_string(connections) +
                  " connections, expected " +
                  std::to_string(expected.connections);
          return false;
        }
        break;
      }
    }
    if (!matched) {
      error = "unexpected graph " + graph->getName() +
              " without an expected connection count";
      return false;
    }
  }
  if (require_filter_scene && total != kExpectedConnectionTotal) {
    error = "expected " + std::to_string(kExpectedConnectionTotal) +
            " connections, found " + std::to_string(total);
    return false;
  }
  return true;
}

}  // namespace pg::filter_demo
