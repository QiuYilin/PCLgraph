add_executable(pclgraph-filter-scene-check main.cpp filter_demo.cpp)
target_link_libraries(pclgraph-filter-scene-check PRIVATE pclgraph::Nodes)

# 夹具留在源码树；运行时只读写 exe 旁副本，避免生成物污染 Git。
add_custom_command(
  TARGET pclgraph-filter-scene-check
  POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_CURRENT_SOURCE_DIR}/filter-project"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project"
  COMMAND ${CMAKE_COMMAND} -E remove_directory
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/output"
  COMMAND ${CMAKE_COMMAND} -E rm -f
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-input.pcd"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-input-organized.pcd"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-input-xyzi.pcd"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-input-xyzrgbl.pcd"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-input-nan.pcd"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-hull.pcd"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-camera-source.pcd"
          "$<TARGET_FILE_DIR:pclgraph-filter-scene-check>/filter-project/filter-camera-target.pcd"
  COMMENT "Copy filter-project next to pclgraph-filter-scene-check"
  VERBATIM)

# PATH 跟工具链的安装树走：Debug 用 debug/bin，其余配置用 bin。
add_test(NAME pclgraph_filter_scene_check
  COMMAND ${CMAKE_COMMAND} -E env
    "PATH=$<IF:$<CONFIG:Debug>,${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/debug/bin,${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/bin>;${CMAKE_BINARY_DIR}/bin/$<CONFIG>;$ENV{PATH}"
    $<TARGET_FILE:pclgraph-filter-scene-check>)
