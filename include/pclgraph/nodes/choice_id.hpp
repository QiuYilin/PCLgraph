#pragma once

#include <cctype>
#include <string>
#include <string_view>

namespace pg {

/** \brief 枚举标签的稳定存盘身份。
 *
 *  taskgraph 自 fileVersion 6 起按 `PropertyHints.choice_ids` 存枚举值，不再存
 *  下标。这里把标签规整成小写 ASCII 身份：字母数字保留，其余连续字符折成一个
 *  下划线。标签须为 ASCII；同一属性内规整结果必须非空且互不重复。
 */
inline std::string ChoiceIdForLabel(std::string_view label) {
  std::string id;
  id.reserve(label.size());
  bool pending_separator = false;
  for (const char ch : label) {
    const unsigned char byte = static_cast<unsigned char>(ch);
    if (std::isalnum(byte) != 0) {
      if (pending_separator && !id.empty()) {
        id.push_back('_');
      }
      pending_separator = false;
      id.push_back(static_cast<char>(std::tolower(byte)));
    } else {
      pending_separator = true;
    }
  }
  return id;
}

}  // namespace pg
