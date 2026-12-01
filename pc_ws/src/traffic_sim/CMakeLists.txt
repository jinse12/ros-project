cmake_minimum_required(VERSION 3.8)
project(traffic_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(turtlesim REQUIRED)   # Pose 메시지 형식만 사용
find_package(OpenCV REQUIRED)

include_directories(include ${OpenCV_INCLUDE_DIRS})

add_executable(fig8_sim src/fig8_sim.cpp)
ament_target_dependencies(fig8_sim rclcpp geometry_msgs std_msgs turtlesim)
target_link_libraries(fig8_sim ${OpenCV_LIBS})

add_executable(vehicle_node src/vehicle_node.cpp)
ament_target_dependencies(vehicle_node rclcpp geometry_msgs std_msgs turtlesim)

install(TARGETS fig8_sim vehicle_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()
