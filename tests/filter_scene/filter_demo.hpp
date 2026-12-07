#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace tg {
class Controller;
}

namespace pg::filter_demo {

/** \brief 一个滤波节点在本次运行里的统计。 */
struct FilterStat {
  std::string graph;
  std::string node;
  std::string type_id;
  std::string input_type;
  std::size_t input_points = 0;
  std::string output_type;
  std::size_t output_points = 0;
  bool organized = false;
  bool has_double = false;
  double double_value = 0.0;
  std::string key_params;
};

/** \brief 生成滤波示例的全部输入 PCD；固定种子，可复现。 */
bool PrepareFilterScene(const std::filesystem::path& project_root,
                        std::string& error);

/** \brief 遍历所有 graph，收集 pcl.filter.* 节点的输入/输出统计。 */
std::vector<FilterStat> CollectFilterStats(const tg::Controller& project);

/** \brief 把每个滤波节点输出 0 写成 PCD 到 output_dir。 */
bool WriteFilterClouds(const tg::Controller& project,
                       const std::filesystem::path& output_dir,
                       std::string& error);

/** \brief 检查统计表；require_all_filters 为真时要求恰好 30 个滤波节点。 */
bool CheckFilterStats(const std::vector<FilterStat>& stats,
                      bool require_all_filters, std::string& error);

/** \brief 打印 CLI 滤波对比表。 */
void PrintFilterTable(const std::vector<FilterStat>& stats);

/** \brief 打印每张图的节点数和连线数。 */
void PrintGraphConnections(const tg::Controller& project);

/** \brief 检查每张图的连线数，以及每个滤波节点的入边。 */
bool CheckConnections(const tg::Controller& project, bool require_filter_scene,
                      std::string& error);

}  // namespace pg::filter_demo
