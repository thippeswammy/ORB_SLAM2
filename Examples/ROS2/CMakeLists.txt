cmake_minimum_required(VERSION 3.8)
project(orb_slam2_ros)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Pangolin REQUIRED)

# Add ORB_SLAM2 library
include_directories(
  ../../../include
  ${Pangolin_INCLUDE_DIRS}
)
link_directories(../../../lib)
set(ORB_SLAM2_LIBRARIES libORB_SLAM2.so)

add_executable(mono_node src/ros_mono.cc)
target_link_libraries(mono_node
  ${ORB_SLAM2_LIBRARIES}
  ${rclcpp_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${cv_bridge_LIBRARIES}
  ${OpenCV_LIBS}
  ${EIGEN3_LIBS}
  ${Pangolin_LIBRARIES}
)

add_executable(stereo_node src/ros_stereo.cc)
target_link_libraries(stereo_node
  ${ORB_SLAM2_LIBRARIES}
  ${rclcpp_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${cv_bridge_LIBRARIES}
  ${message_filters_LIBRARIES}
  ${OpenCV_LIBS}
  ${EIGEN3_LIBS}
  ${Pangolin_LIBRARIES}
)

add_executable(rgbd_node src/ros_rgbd.cc)
target_link_libraries(rgbd_node
  ${ORB_SLAM2_LIBRARIES}
  ${rclcpp_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${cv_bridge_LIBRARIES}
  ${message_filters_LIBRARIES}
  ${OpenCV_LIBS}
  ${EIGEN3_LIBS}
  ${Pangolin_LIBRARIES}
)

add_executable(mono_ar_node src/ros_mono_ar.cc src/ViewerAR.cc)
target_link_libraries(mono_ar_node
  ${ORB_SLAM2_LIBRARIES}
  ${rclcpp_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${cv_bridge_LIBRARIES}
  ${OpenCV_LIBS}
  ${EIGEN3_LIBS}
  ${Pangolin_LIBRARIES}
)


install(TARGETS
  mono_node
  stereo_node
  rgbd_node
  mono_ar_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()