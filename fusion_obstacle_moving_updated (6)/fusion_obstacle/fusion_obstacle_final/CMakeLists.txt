cmake_minimum_required(VERSION 3.8)
project(fusion_obstacle)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Dependencies ─────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation features search)
find_package(Eigen3 REQUIRED)

set(ROS_DEPS
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
  pcl_conversions
  tf2_ros
  tf2_sensor_msgs
)

# کتابخانه CSF (Cloth Simulation Filter) — نصب:
#   git clone https://github.com/jianboqi/CSF.git && cd CSF/build && cmake .. && make && sudo make install
find_library(CSF_LIBRARY NAMES CSF libCSF
  PATHS /usr/local/lib /usr/lib /usr/lib/x86_64-linux-gnu)

# ── include مشترک ────────────────────────────────────────────────────────────
include_directories(include ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

# ═══════════════════════════════════════════════════════════════════════════
#  ۱. نود سگمنتاسیون تک‌سنسوری (csf / gem / gpf)
# ═══════════════════════════════════════════════════════════════════════════
add_executable(ground_segmentation_node
  src/ground_segmentation_ros.cpp
  src/ground_segmentation.cpp
)
ament_target_dependencies(ground_segmentation_node ${ROS_DEPS})
target_link_libraries(ground_segmentation_node ${PCL_LIBRARIES} ${CSF_LIBRARY})

# ═══════════════════════════════════════════════════════════════════════════
#  ۲. نود فیوژن (۲ لیدار + دوربین عمق) + تشخیص مانع — نود اصلی
# ═══════════════════════════════════════════════════════════════════════════
add_executable(ground_segmentation_fusion_node
  src/ground_segmentation_fusion_ros.cpp
  src/ground_segmentation.cpp
  src/obstacle_detection.cpp
)
ament_target_dependencies(ground_segmentation_fusion_node ${ROS_DEPS})
target_link_libraries(ground_segmentation_fusion_node ${PCL_LIBRARIES} ${CSF_LIBRARY})

# ═══════════════════════════════════════════════════════════════════════════
#  ۳. نود مستقل تشخیص مانع
# ═══════════════════════════════════════════════════════════════════════════
add_executable(obstacle_detection_node
  src/obstacle_detection_node.cpp
  src/obstacle_detection.cpp
)
ament_target_dependencies(obstacle_detection_node ${ROS_DEPS})
target_link_libraries(obstacle_detection_node ${PCL_LIBRARIES})

# ═══════════════════════════════════════════════════════════════════════════
#  ۴. نود ارزیابی (نسخه بدون GT)
# ═══════════════════════════════════════════════════════════════════════════
add_executable(evaluation_node
  src/evaluation_node.cpp
)
ament_target_dependencies(evaluation_node ${ROS_DEPS})
target_link_libraries(evaluation_node ${PCL_LIBRARIES})

# ── Install ──────────────────────────────────────────────────────────────────
install(TARGETS
  ground_segmentation_node
  ground_segmentation_fusion_node
  obstacle_detection_node
  evaluation_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
        DESTINATION share/${PROJECT_NAME})
        
install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
