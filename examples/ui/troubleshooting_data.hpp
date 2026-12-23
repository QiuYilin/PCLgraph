#pragma once

#include <filesystem>
#include <string>

namespace pg::ui_demo {

/** \brief 生成 troubleshooting 工程的四张图所需的确定性合成点云。 */
bool PrepareTroubleshootingData(const std::filesystem::path& root,
                                std::string& error);

}  // namespace pg::ui_demo
