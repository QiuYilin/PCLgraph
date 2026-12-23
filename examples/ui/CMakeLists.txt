find_package(imgui-vtk CONFIG REQUIRED)

# 示例点云不提交到仓库：默认在构建时下载 PCL 1.15.1 的 chef.pcd，
# 或由调用方通过 -DPCLGRAPH_DEMO_PCD=<local chef.pcd> 提供。
set(PCLGRAPH_DEMO_PCD "" CACHE FILEPATH
    "Local chef.pcd for the UI demo; empty downloads the pinned PCL sample")

set(_pclgraph_demo_pcd "${PCLGRAPH_DEMO_PCD}")
if(NOT "${_pclgraph_demo_pcd}" STREQUAL "" AND
   NOT IS_ABSOLUTE "${_pclgraph_demo_pcd}")
  get_filename_component(_pclgraph_demo_pcd "${_pclgraph_demo_pcd}" ABSOLUTE
                         BASE_DIR "${CMAKE_SOURCE_DIR}")
endif()

set(_pclgraph_demo_pcd_download_target "")
if(_pclgraph_demo_pcd STREQUAL "")
  set(_pclgraph_demo_pcd "${CMAKE_BINARY_DIR}/demo-data/chef.pcd")
  set(_pclgraph_demo_pcd_url
      "https://raw.githubusercontent.com/PointCloudLibrary/pcl/pcl-1.15.1/doc/tutorials/content/sources/alignment_prerejective/chef.pcd")
  set(_pclgraph_demo_pcd_sha256
      "a4924fc43c78c07d3fba6a0b7226ccf5c2134ea0a2e3e50d5e65b40c2f09fdfc")
  add_custom_target(pclgraph-demo-pcd
    COMMAND ${CMAKE_COMMAND}
            "-DURL=${_pclgraph_demo_pcd_url}"
            "-DSHA256=${_pclgraph_demo_pcd_sha256}"
            "-DOUTPUT=${_pclgraph_demo_pcd}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/download_demo_pcd.cmake"
    COMMENT "Preparing chef.pcd for pclgraph-ui-example"
    VERBATIM)
  set(_pclgraph_demo_pcd_download_target pclgraph-demo-pcd)
elseif(NOT EXISTS "${_pclgraph_demo_pcd}")
  message(FATAL_ERROR "PCLGRAPH_DEMO_PCD does not exist: ${_pclgraph_demo_pcd}")
endif()
message(STATUS "PCLgraph UI demo sample: ${_pclgraph_demo_pcd}")

add_executable(pclgraph-ui-example main.cpp point_cloud_view.cpp
               troubleshooting_data.cpp)
target_compile_definitions(pclgraph-ui-example PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
target_link_libraries(pclgraph-ui-example PRIVATE
  pclgraph::Nodes
  taskgraph::Ui
  imgui-vtk::imgui_vtk)
imgui_vtk_autoinit(pclgraph-ui-example)

# taskgraph 的中文字体在 Ui assets 里；不复制到 exe 旁边时中文会缺字形。
# 不用 taskgraph_ui_copy_assets：它在子目录里用 PROJECT_SOURCE_DIR，会指向本工程。
set(_pclgraph_taskgraph_assets "")
if(DEFINED taskgraph_SOURCE_DIR AND
   EXISTS "${taskgraph_SOURCE_DIR}/ui/imgui/assets")
  set(_pclgraph_taskgraph_assets "${taskgraph_SOURCE_DIR}/ui/imgui/assets")
elseif(DEFINED taskgraph_DIR AND EXISTS "${taskgraph_DIR}/assets")
  set(_pclgraph_taskgraph_assets "${taskgraph_DIR}/assets")
endif()
if(_pclgraph_taskgraph_assets)
  add_custom_command(
    TARGET pclgraph-ui-example
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${_pclgraph_taskgraph_assets}"
            "$<TARGET_FILE_DIR:pclgraph-ui-example>/assets"
    COMMENT "Copy taskgraph Ui assets next to pclgraph-ui-example"
    VERBATIM)
else()
  message(WARNING
    "taskgraph Ui assets not found; Chinese UI text may miss glyphs")
endif()

if(_pclgraph_demo_pcd_download_target)
  add_dependencies(pclgraph-ui-example ${_pclgraph_demo_pcd_download_target})
endif()

# 模板留在源码树；运行时只打开 exe 旁副本，避免改写污染 Git。
# 一个 demo 工程含配准图与四张排查图；复制后清掉上次运行生成的 PCD。
add_custom_command(
  TARGET pclgraph-ui-example
  POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_CURRENT_SOURCE_DIR}/projects/demo"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo"
  COMMAND ${CMAKE_COMMAND} -E rm -f
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/source.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/target.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/aligned.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/points.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/out.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/roi-in.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/denoise-in.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/thin-wall-in.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/frame-a-in.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/frame-b-in.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/roi-voxel.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/roi-tight.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/roi-clean.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/denoise-hole.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/denoise-sor.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/denoise-ror.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/thin-wall-uniform.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/thin-wall-roi.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/frames-merged.pcd"
          "$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/frame-b-sor.pcd"
  COMMAND ${CMAKE_COMMAND}
          "-DSOURCE=${_pclgraph_demo_pcd}"
          "-DDEST=$<TARGET_FILE_DIR:pclgraph-ui-example>/projects/demo/chef.pcd"
          -P "${CMAKE_CURRENT_SOURCE_DIR}/copy_demo_pcd.cmake"
  COMMENT "Copy pclgraph-ui-example demo project and sample PCD"
)

# PATH 跟工具链的安装树走：Debug 用 debug/bin，其余配置用 bin。
add_test(NAME pclgraph_ui_demo_check
  COMMAND ${CMAKE_COMMAND} -E env
    "PATH=$<IF:$<CONFIG:Debug>,${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/debug/bin,${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/bin>;${CMAKE_BINARY_DIR}/bin/$<CONFIG>;$ENV{PATH}"
    $<TARGET_FILE:pclgraph-ui-example> --check)
