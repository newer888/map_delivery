cmake_minimum_required(VERSION 3.8)
project(map_delivery)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Protobuf REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(PahoMqttCpp REQUIRED)

set(PROTO_FILE ${CMAKE_CURRENT_SOURCE_DIR}/src/map_delivery.proto)
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTO_FILE})

add_executable(map_delivery_node src/map_delivery_node.cpp)
ament_target_dependencies(map_delivery_node rclcpp geometry_msgs nav_msgs)
target_sources(map_delivery_node PRIVATE ${PROTO_SRCS} ${PROTO_HDRS})
target_include_directories(map_delivery_node PRIVATE ${Protobuf_INCLUDE_DIRS} ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(map_delivery_node ${Protobuf_LIBRARIES})
target_link_libraries(map_delivery_node nlohmann_json::nlohmann_json)
target_link_libraries(map_delivery_node PahoMqttCpp::paho-mqttpp3)

install(TARGETS
  map_delivery_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
