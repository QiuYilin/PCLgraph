# 统一的 vcpkg 工具链入口，避免 CMakePresets 绑定某一个平台的环境变量名。
#
# 查找顺序：
#   1. CMAKE_TOOLCHAIN_FILE 调用方已设置的 VCPKG_ROOT 变量
#   2. 环境变量 VCPKG_ROOT（vcpkg 官方约定）
#   3. 环境变量 USER_VCPKG_ROOT（本工程 Windows 预设的历史用法）
#   4. 常见安装位置：$HOME/vcpkg、%USERPROFILE%/vcpkg、C:/vcpkg

if(NOT VCPKG_ROOT)
  if(DEFINED ENV{VCPKG_ROOT} AND NOT "$ENV{VCPKG_ROOT}" STREQUAL "")
    set(VCPKG_ROOT "$ENV{VCPKG_ROOT}")
  elseif(DEFINED ENV{USER_VCPKG_ROOT} AND NOT "$ENV{USER_VCPKG_ROOT}" STREQUAL "")
    set(VCPKG_ROOT "$ENV{USER_VCPKG_ROOT}")
  else()
    foreach(_vcpkg_candidate
            "$ENV{HOME}/vcpkg"
            "$ENV{USERPROFILE}/vcpkg"
            "C:/vcpkg")
      if(EXISTS "${_vcpkg_candidate}/scripts/buildsystems/vcpkg.cmake")
        set(VCPKG_ROOT "${_vcpkg_candidate}")
        break()
      endif()
    endforeach()
  endif()
endif()

if(NOT VCPKG_ROOT)
  message(FATAL_ERROR
    "找不到 vcpkg。请将环境变量 VCPKG_ROOT（或 USER_VCPKG_ROOT）设置为 vcpkg 根目录。")
endif()

set(_vcpkg_toolchain "${VCPKG_ROOT}/scripts/buildsystems/vcpkg.cmake")
if(NOT EXISTS "${_vcpkg_toolchain}")
  message(FATAL_ERROR
    "VCPKG_ROOT=${VCPKG_ROOT} 下不存在 scripts/buildsystems/vcpkg.cmake。")
endif()

message(STATUS "Using vcpkg toolchain: ${_vcpkg_toolchain}")
include("${_vcpkg_toolchain}")

unset(_vcpkg_candidate)
unset(_vcpkg_toolchain)
