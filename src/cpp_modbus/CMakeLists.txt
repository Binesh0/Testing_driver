cmake_minimum_required(VERSION 3.8)
project(cpp_modbus)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ================= Dependencies =================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# ================= Executable =================
add_executable(cpp_modbus src/modbus.cpp)

ament_target_dependencies(cpp_modbus
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2_ros
)

# ================= libmodbus =================
find_library(MODBUS_LIBRARY NAMES modbus REQUIRED)
target_link_libraries(cpp_modbus ${MODBUS_LIBRARY})

# ================= Install =================
install(TARGETS cpp_modbus
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()