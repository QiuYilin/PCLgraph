#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <system_error>

#include <pclgraph/pclgraph.hpp>
#include <taskgraph/Controller.hpp>

#include "filter_demo.hpp"

namespace {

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

void PrintUsage() {
  std::cout << "usage: pclgraph-filter-scene-check [--project <dir>] "
               "[--out <dir>]\n";
}

}  // namespace

int main(int argc, char** argv) {
  using std::filesystem::path;

  const char* argv0 = argc > 0 ? argv[0] : nullptr;
  path project_root = ExecutableDirectory(argv0) / "filter-project";
  path output_dir;

  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--project" && index + 1 < argc) {
      project_root = argv[++index];
    } else if (argument == "--out" && index + 1 < argc) {
      output_dir = argv[++index];
    } else if (argument == "--help" || argument == "-h") {
      PrintUsage();
      return EXIT_SUCCESS;
    } else {
      std::cerr << "unknown argument: " << argument << '\n';
      PrintUsage();
      return EXIT_FAILURE;
    }
  }
  if (output_dir.empty()) {
    output_dir = project_root / "output";
  }

  std::string error;
  if (!pg::filter_demo::PrepareFilterScene(project_root, error)) {
    std::cerr << "failed to prepare filter scene: " << error << '\n';
    return EXIT_FAILURE;
  }

  tg::Controller project;
  pg::RegisterPclNodes(project);
  if (!project.openProject(project_root)) {
    std::cerr << "failed to open filter project: " << project_root << '\n';
    return EXIT_FAILURE;
  }

  pg::filter_demo::PrintGraphConnections(project);
  if (!pg::filter_demo::CheckConnections(project, true, error)) {
    std::cerr << "connection check failed: " << error << '\n';
    return EXIT_FAILURE;
  }

  for (const auto& graph : project.getGraphs()) {
    if (graph == nullptr) {
      continue;
    }
    if (const auto run_error = project.tryRun(*graph)) {
      std::cerr << "run failed: " << graph->getName() << ": " << *run_error
                << '\n';
      return EXIT_FAILURE;
    }
  }

  const std::vector<pg::filter_demo::FilterStat> stats =
      pg::filter_demo::CollectFilterStats(project);
  pg::filter_demo::PrintFilterTable(stats);

  if (!pg::filter_demo::WriteFilterClouds(project, output_dir, error)) {
    std::cerr << "failed to write filter clouds: " << error << '\n';
    return EXIT_FAILURE;
  }
  if (!pg::filter_demo::CheckFilterStats(stats, true, error)) {
    std::cerr << "filter check failed: " << error << '\n';
    return EXIT_FAILURE;
  }

  std::cout << "filter nodes: " << stats.size() << '\n';
  std::cout << "output: " << output_dir.string() << '\n';
  return EXIT_SUCCESS;
}
