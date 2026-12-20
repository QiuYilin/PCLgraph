cmake_minimum_required(VERSION 3.18)

project(pclgraph VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
  add_compile_options(/utf-8 /bigobj)
endif()

# 调试期直接吃本地 taskgraph 源码；发布期走 registry 的 find_package。
set(PCLGRAPH_TASKGRAPH_DIR "" CACHE PATH "Local taskgraph source dir (dev only)")
set(PCLGRAPH_TASKGRAPH_UI "none" CACHE STRING "taskgraph UI frontend: imgui, qt, none")
if(PCLGRAPH_TASKGRAPH_DIR)
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
  set(TASKGRAPH_UI "${PCLGRAPH_TASKGRAPH_UI}" CACHE STRING "" FORCE)
  add_subdirectory(${PCLGRAPH_TASKGRAPH_DIR} ${CMAKE_BINARY_DIR}/_taskgraph)
else()
  if(PCLGRAPH_TASKGRAPH_UI STREQUAL "none")
    find_package(taskgraph 0.5 CONFIG REQUIRED COMPONENTS Core)
  else()
    find_package(taskgraph 0.5 CONFIG REQUIRED COMPONENTS Core Ui)
  endif()
endif()

enable_testing()

find_package(PCL CONFIG REQUIRED COMPONENTS common filters io features search
             kdtree registration keypoints segmentation surface)
find_package(GTest CONFIG REQUIRED)

# 依赖分层：Nodes -> Core -> 本地 taskgraph。
add_library(pclgraph_core STATIC
  src/algorithm_registry.cpp
  src/point_type.cpp)
add_library(pclgraph::Core ALIAS pclgraph_core)
target_include_directories(pclgraph_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(pclgraph_core PUBLIC taskgraph::Core pcl_common)

add_library(pclgraph_nodes STATIC
  src/nodes/pcl_algorithm_node.cpp
  src/nodes/pcl_node_base.cpp
  src/nodes/generated/generated_node_table.cpp
  src/nodes/hooks/feature_hooks.cpp
  src/nodes/hooks/filter_hooks.cpp
  src/nodes/hooks/io_hooks.cpp
  src/nodes/hooks/keypoint_hooks.cpp
  src/nodes/hooks/registration_hooks.cpp
  src/nodes/hooks/segmentation_hooks.cpp
  src/nodes/hooks/surface_hooks.cpp
  src/nodes/hooks/tool_hooks.cpp
  src/nodes/register_nodes.cpp)
add_library(pclgraph::Nodes ALIAS pclgraph_nodes)
target_link_libraries(pclgraph_nodes PUBLIC
  pclgraph::Core
  pcl_filters
  pcl_io
  pcl_features
  pcl_keypoints
  pcl_search
  pcl_kdtree
  pcl_registration
  pcl_segmentation
  pcl_surface)

# 最小消费者：走 Nodes -> Core -> taskgraph 的完整链路。
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
add_executable(pclgraph_smoke src/smoke.cpp)
target_link_libraries(pclgraph_smoke PRIVATE pclgraph::Nodes)

add_executable(pclgraph_tests
  tests/core_test.cpp
  tests/nodes_test.cpp)
target_link_libraries(pclgraph_tests PRIVATE pclgraph::Nodes GTest::gtest_main)
target_compile_definitions(pclgraph_tests PRIVATE
  PCLGRAPH_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
# Windows 下运行测试需要把 vcpkg 的 bin 目录加入 PATH（分隔符为 ;）。
# Linux 上可执行文件通过构建树 RPATH 找到依赖库，不需要额外处理 PATH。
if(WIN32)
  add_test(NAME pclgraph_core_tests
    COMMAND ${CMAKE_COMMAND} -E env
      "PATH=$<IF:$<CONFIG:Debug>,${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/debug/bin,${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/bin>;$<TARGET_FILE_DIR:pclgraph_tests>;$ENV{PATH}"
      $<TARGET_FILE:pclgraph_tests>)
else()
  add_test(NAME pclgraph_core_tests
    COMMAND $<TARGET_FILE:pclgraph_tests>)
endif()

add_subdirectory(tests/filter_scene)

# 节点清单生成：普通构建不会运行，只有显式构建 pclgraph_generate 时才调用 Python。
# 扫描的 PCL 头文件目录和版本默认取自 vcpkg 提供的 find_package(PCL)，无需手动填写。
if(PCL_CONF_INCLUDE_DIR)
  set(_pclgraph_pcl_include_default "${PCL_CONF_INCLUDE_DIR}")
elseif(PCL_INCLUDE_DIRS)
  list(GET PCL_INCLUDE_DIRS 0 _pclgraph_pcl_include_default)
else()
  set(_pclgraph_pcl_include_default "")
endif()
set(PCLGRAPH_PCL_INCLUDE_DIR "${_pclgraph_pcl_include_default}" CACHE PATH
    "PCL include dir used by tools/pcl_import/generate.py (defaults to find_package(PCL))")
set(PCLGRAPH_PCL_VERSION "${PCL_VERSION}" CACHE STRING
    "PCL version used by tools/pcl_import/generate.py (defaults to find_package(PCL))")
# 兼容旧缓存里已经存在的空值。
if(NOT PCLGRAPH_PCL_INCLUDE_DIR)
  set(PCLGRAPH_PCL_INCLUDE_DIR "${_pclgraph_pcl_include_default}")
endif()
if(NOT PCLGRAPH_PCL_VERSION)
  set(PCLGRAPH_PCL_VERSION "${PCL_VERSION}")
endif()
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  set(PCLGRAPH_GENERATE_COMMAND
      ${Python3_EXECUTABLE}
      ${PROJECT_SOURCE_DIR}/tools/pcl_import/generate.py
      --manifest ${PROJECT_SOURCE_DIR}/tools/pcl_import/manifest/pcl_nodes.json
      --translations ${PROJECT_SOURCE_DIR}/tools/pcl_import/translations/zh.json
      --out ${PROJECT_SOURCE_DIR})
  if(PCLGRAPH_PCL_INCLUDE_DIR)
    list(APPEND PCLGRAPH_GENERATE_COMMAND
         --include-dir ${PCLGRAPH_PCL_INCLUDE_DIR})
  endif()
  if(PCLGRAPH_PCL_VERSION)
    list(APPEND PCLGRAPH_GENERATE_COMMAND
         --pcl-version ${PCLGRAPH_PCL_VERSION})
  endif()
  add_custom_target(pclgraph_generate
    COMMAND ${PCLGRAPH_GENERATE_COMMAND}
    COMMENT "Generating PCLgraph node table and docs"
    VERBATIM)
  add_custom_target(pclgraph_generate_check
    COMMAND ${PCLGRAPH_GENERATE_COMMAND} --check
    COMMENT "Checking generated PCLgraph node table and docs"
    VERBATIM)
  if(PCLGRAPH_PCL_INCLUDE_DIR)
    add_custom_target(pclgraph_discover_candidates
      COMMAND ${Python3_EXECUTABLE}
              ${PROJECT_SOURCE_DIR}/tools/pcl_import/discover.py
              --include-dir ${PCLGRAPH_PCL_INCLUDE_DIR}
      COMMENT "Auditing PCL node candidates"
      VERBATIM)
  endif()
endif()

option(PCLGRAPH_BUILD_EXAMPLES "Build PCLgraph examples" ON)
if(PCLGRAPH_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()

# Doxygen 默认关闭；只有显式开启且找到 Doxygen 时才创建 doc 目标。
option(PCLGRAPH_BUILD_DOCS "Build API documentation with Doxygen" OFF)
if(PCLGRAPH_BUILD_DOCS)
  find_package(Doxygen QUIET)
  if(NOT Doxygen_FOUND)
    message(FATAL_ERROR "PCLGRAPH_BUILD_DOCS=ON requires Doxygen")
  endif()
  set(DOXYGEN_OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/docs")
  set(DOXYGEN_INPUT
      "\"${PROJECT_SOURCE_DIR}/include/pclgraph\" \"${PROJECT_SOURCE_DIR}/examples/core/custom-node\"")
  configure_file("${PROJECT_SOURCE_DIR}/docs/Doxyfile.in"
                 "${CMAKE_CURRENT_BINARY_DIR}/Doxyfile" @ONLY)
  add_custom_target(doc
    COMMAND ${DOXYGEN_EXECUTABLE} "${CMAKE_CURRENT_BINARY_DIR}/Doxyfile"
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    COMMENT "Generating API documentation with Doxygen"
    VERBATIM)
endif()
