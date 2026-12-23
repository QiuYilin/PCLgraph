#include "troubleshooting_data.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <random>
#include <string>
#include <system_error>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace pg::ui_demo {
namespace {

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

constexpr float kRoiBoxHalfSize = 0.05f;
constexpr float kRoiInnerEdge = 0.01f;
constexpr float kRoiStep = 0.005f;
constexpr int kRoiIntervals = 20;
constexpr float kFrameHalfSize = 0.15f;
constexpr float kFrameStep = 0.01f;
constexpr int kFrameIntervals = 30;

constexpr float kPlaneHalfSize = 0.25f;
constexpr float kPlaneStep = 0.005f;
constexpr int kPlaneIntervals = 100;
constexpr float kFlyerFraction = 0.05f;
constexpr float kSpikeFraction = 0.01f;
constexpr float kFlyerZMin = 0.06f;
constexpr float kFlyerZMax = 0.15f;
constexpr float kSpikeZMin = 0.02f;
constexpr float kSpikeZMax = 0.04f;

constexpr float kThinWallHalfSize = 0.025f;
constexpr float kThinWallStep = 0.00025f;
constexpr int kThinWallIntervals = 200;
constexpr float kThinWallHalfThickness = 0.001f;

constexpr float kFrameFlipFraction = 0.02f;
constexpr float kFrameBrokenFraction = 0.40f;
constexpr float kFrameFlyerZMin = 0.05f;
constexpr float kFrameFlyerZMax = 0.12f;

constexpr std::uint32_t kRandomSeed = 20260101u;

bool SaveCloud(const std::filesystem::path& path, const Cloud& cloud,
               std::string& error) {
  if (pcl::io::savePCDFileASCII(path.string(), cloud) != 0) {
    error = "failed to write " + path.string();
    return false;
  }
  return true;
}

void AddSimpleSurface(Cloud& cloud, int intervals, float step, float z) {
  for (int iy = 0; iy <= intervals; ++iy) {
    for (int ix = 0; ix <= intervals; ++ix) {
      cloud.push_back(pcl::PointXYZ{static_cast<float>(ix) * step,
                                    static_cast<float>(iy) * step, z});
    }
  }
}

float SignOf(std::mt19937& generator) {
  std::uniform_int_distribution<int> sign(0, 1);
  return sign(generator) == 0 ? -1.0f : 1.0f;
}

void AddFlyers(Cloud& cloud, std::size_t count, float half_size, float z_min,
               float z_max, std::mt19937& generator) {
  std::uniform_real_distribution<float> xy(-half_size, half_size);
  std::uniform_real_distribution<float> z(z_min, z_max);
  for (std::size_t index = 0; index < count; ++index) {
    cloud.push_back(
        pcl::PointXYZ{xy(generator), xy(generator), SignOf(generator) * z(generator)});
  }
}

bool WriteRoiInput(const std::filesystem::path& path, std::string& error) {
  Cloud cloud;
  const float first_start = -(kRoiInnerEdge + 2.0f * kRoiBoxHalfSize);
  const float second_start = kRoiInnerEdge;
  for (int iy = 0; iy <= kRoiIntervals; ++iy) {
    for (int iz = 0; iz <= kRoiIntervals; ++iz) {
      for (int ix = 0; ix <= kRoiIntervals; ++ix) {
        const float y = -kRoiBoxHalfSize + static_cast<float>(iy) * kRoiStep;
        const float z = -kRoiBoxHalfSize + static_cast<float>(iz) * kRoiStep;
        cloud.push_back(pcl::PointXYZ{
            first_start + static_cast<float>(ix) * kRoiStep, y, z});
        cloud.push_back(pcl::PointXYZ{
            second_start + static_cast<float>(ix) * kRoiStep, y, z});
      }
    }
  }
  for (int iy = 0; iy <= kFrameIntervals; ++iy) {
    const float offset =
        -kFrameHalfSize + static_cast<float>(iy) * kFrameStep;
    for (float z : {-kRoiBoxHalfSize, 0.0f, kRoiBoxHalfSize}) {
      cloud.push_back(pcl::PointXYZ{kFrameHalfSize, offset, z});
      cloud.push_back(pcl::PointXYZ{-kFrameHalfSize, offset, z});
      cloud.push_back(pcl::PointXYZ{offset, kFrameHalfSize, z});
      cloud.push_back(pcl::PointXYZ{offset, -kFrameHalfSize, z});
    }
  }
  return SaveCloud(path, cloud, error);
}

bool WriteDenoiseInput(const std::filesystem::path& path, std::string& error) {
  Cloud cloud;
  AddSimpleSurface(cloud, kPlaneIntervals, kPlaneStep, 0.0f);
  const auto base_count = static_cast<std::size_t>(cloud.size());
  std::mt19937 generator(kRandomSeed);
  const auto flyer_count = static_cast<std::size_t>(
      static_cast<float>(base_count) * kFlyerFraction);
  const auto spike_count = static_cast<std::size_t>(
      static_cast<float>(base_count) * kSpikeFraction);
  AddFlyers(cloud, flyer_count, kPlaneHalfSize, kFlyerZMin, kFlyerZMax,
            generator);
  AddFlyers(cloud, spike_count, kPlaneHalfSize, kSpikeZMin, kSpikeZMax,
            generator);
  return SaveCloud(path, cloud, error);
}

bool WriteThinWallInput(const std::filesystem::path& path,
                        std::string& error) {
  Cloud cloud;
  for (float z : {-kThinWallHalfThickness, kThinWallHalfThickness}) {
    for (int iy = 0; iy <= kThinWallIntervals; ++iy) {
      for (int ix = 0; ix <= kThinWallIntervals; ++ix) {
        cloud.push_back(pcl::PointXYZ{
            -kThinWallHalfSize + static_cast<float>(ix) * kThinWallStep,
            -kThinWallHalfSize + static_cast<float>(iy) * kThinWallStep, z});
      }
    }
  }
  return SaveCloud(path, cloud, error);
}

bool WriteFrameInputs(const std::filesystem::path& a_path,
                      const std::filesystem::path& b_path, std::string& error) {
  Cloud base;
  AddSimpleSurface(base, kPlaneIntervals, kPlaneStep, 0.0f);
  const auto base_count = static_cast<std::size_t>(base.size());

  std::mt19937 generator(kRandomSeed);
  Cloud frame_a = base;
  AddFlyers(frame_a,
            static_cast<std::size_t>(
                static_cast<float>(base_count) * kFrameFlipFraction),
            kPlaneHalfSize, kFrameFlyerZMin, kFrameFlyerZMax, generator);
  Cloud frame_b = base;
  AddFlyers(frame_b,
            static_cast<std::size_t>(
                static_cast<float>(base_count) * kFrameBrokenFraction),
            kPlaneHalfSize, kFrameFlyerZMin, kFrameFlyerZMax, generator);

  return SaveCloud(a_path, frame_a, error) &&
         SaveCloud(b_path, frame_b, error);
}

}  // namespace

bool PrepareTroubleshootingData(const std::filesystem::path& root,
                                std::string& error) {
  std::error_code code;
  std::filesystem::create_directories(root, code);
  if (!WriteRoiInput(root / "roi-in.pcd", error)) {
    return false;
  }
  if (!WriteDenoiseInput(root / "denoise-in.pcd", error)) {
    return false;
  }
  if (!WriteThinWallInput(root / "thin-wall-in.pcd", error)) {
    return false;
  }
  return WriteFrameInputs(root / "frame-a-in.pcd", root / "frame-b-in.pcd",
                          error);
}

}  // namespace pg::ui_demo
