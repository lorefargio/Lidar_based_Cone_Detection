cmake_minimum_required(VERSION 3.16)
project(lidar_perception)

# --- 1. BUILD TYPE CONFIGURATION ---
# Default to 'Release' build type for optimized perception performance.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  message(STATUS "Setting build type to Release as none was specified.")
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
endif()

# --- 2. C++ STANDARD ---
# C++20 is required for Patchwork++ integration.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- 3. COMPILER OPTIMIZATIONS ---
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    -Wall -Wextra -Wpedantic
    -O3   
    # Do not use -ffast-math here: it turns std::isfinite into "always true" and, on ARM, it breaks
    # Eigen::Quaternion::conjugate() (the sign mask made of -0.0 is optimised away).
    -fno-math-errno
    -fno-trapping-math
  )

  # Target the host CPU architecture (AVX2, FMA, SSE4.2, etc. on x86)
  # This provides a massive speedup for heavy math calculations in Eigen and PCL.
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-march=native" COMPILER_SUPPORTS_MARCH_NATIVE)
  if(COMPILER_SUPPORTS_MARCH_NATIVE)
    # PCL and patchwork++ are built without AVX. Eigen would otherwise use 32-byte alignment only in this
    # package, and memory allocated here and freed there (or vice versa) would corrupt the heap.
    add_compile_options(-march=native -DEIGEN_MAX_ALIGN_BYTES=16)
    message(STATUS "Enabled CPU host-specific vectorization flags (-march=native)")
  endif()
endif()

# --- 4. DEPENDENCIES ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(patchworkpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(geometry_msgs REQUIRED)

# Eigen: Required for matrix transformations and linear algebra
find_package(Eigen3 REQUIRED)

# PCL: Point Cloud Library for processing 3D data
find_package(PCL REQUIRED)

# OpenMP: Enables CPU parallelism for significantly improved performance
find_package(OpenMP)

# --- 5. TARGET DEFINITION ---
add_library(lidar_perception_component SHARED
  src/node/perception_node.cpp
  src/node/perception_pipeline.cpp
  src/node/visualization_bridge.cpp
  src/filtering/point_filters.cpp
  src/filtering/bin_based_ground_remover.cpp
  src/filtering/slope_based_ground_remover.cpp
  src/filtering/patchworkpp_ground_remover.cpp
  src/clustering/hdbscan_clusterer.cpp
  src/clustering/depth_clusterer.cpp
  src/clustering/euclidean_clusterer.cpp
  src/clustering/grid_clusterer.cpp
  src/clustering/dbscan_clusterer.cpp
  src/clustering/voxel_connected_components.cpp
  src/estimation/cone_estimator.cpp
  src/utils/performance_profiler.cpp
  src/utils/cluster_logger.cpp
  src/utils/transform_manager.cpp
  src/utils/imu_buffer.cpp
  src/utils/deskewer.cpp
  src/utils/clock_aligner.cpp
)

# --- 6. INCLUDE DIRECTORIES ---
target_include_directories(lidar_perception_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

# --- 7. PCL DEFINITIONS ---
# Required definitions to avoid memory alignment issues between Eigen and PCL
target_compile_definitions(lidar_perception_component PUBLIC ${PCL_DEFINITIONS})

# --- 8. LINKING ---
# ROS 2 Dependencies
ament_target_dependencies(lidar_perception_component
  rclcpp
  rclcpp_components
  sensor_msgs
  visualization_msgs
  pcl_conversions
  pcl_ros
  patchworkpp
  tf2
  tf2_ros
  tf2_eigen
  geometry_msgs
)

# External Library Linking
target_link_libraries(lidar_perception_component
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  patchworkpp::ground_seg_cores
)

# Enable OpenMP if found
if(OpenMP_CXX_FOUND)
  target_link_libraries(lidar_perception_component OpenMP::OpenMP_CXX)
endif()

# Register as Component
rclcpp_components_register_node(lidar_perception_component
  PLUGIN "lidar_perception::PerceptionNode"
  EXECUTABLE perception_node
)

# --- 9. INTERPROCEDURAL OPTIMIZATION (IPO/LTO) ---
# Enables cross-file inlining and advanced linker optimizations.
include(CheckIPOSupported)
check_ipo_supported(RESULT result OUTPUT output)
if(result)
  set_property(TARGET lidar_perception_component PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
  message(STATUS "IPO/LTO enabled for lidar_perception_component")
else()
  message(WARNING "IPO/LTO not supported: ${output}")
endif()

# --- 10. INSTALLATION ---
install(TARGETS lidar_perception_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_deskewer test_clock_and_buffer test_filters_and_clustering)
    ament_add_gtest(${name} test/${name}.cpp)
    target_link_libraries(${name} lidar_perception_component)
  endforeach()
endif()

ament_package()
