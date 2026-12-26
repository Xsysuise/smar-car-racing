cmake_minimum_required(VERSION 3.10)
project(scorpio_encoder_probe)
# Standalone optional target. Do not replace the existing launch executable.
find_package(catkin REQUIRED COMPONENTS roscpp roslib sensor_msgs nav_msgs tf
    dynamic_reconfigure ackermann_msgs geometry_msgs scorpio_base)
find_package(PythonInterp 3 REQUIRED)
set(base "${SCORPIO_WS}/src/scorpio_driver/base")
set(generated "${CMAKE_CURRENT_BINARY_DIR}/instrumented.cpp")
add_custom_command(OUTPUT "${generated}"
    COMMAND "${PYTHON_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/overlay.py"
            "${base}/scorpio_base/src/scorpio_base.cpp" "${generated}"
    DEPENDS overlay.py "${base}/scorpio_base/src/scorpio_base.cpp"
    VERBATIM)
add_executable(scorpio_base_encoder_node "${generated}")
target_compile_features(scorpio_base_encoder_node PRIVATE cxx_std_14)
target_compile_options(scorpio_base_encoder_node PRIVATE -Werror=return-type)
target_include_directories(scorpio_base_encoder_node PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}" "${base}/scorpio_base/src"
    "${base}/cereal_port/include" ${catkin_INCLUDE_DIRS})
find_library(CEREAL_PORT cereal_port PATHS "${SCORPIO_WS}/devel/lib" NO_DEFAULT_PATH)
target_link_libraries(scorpio_base_encoder_node PRIVATE ${catkin_LIBRARIES} ${CEREAL_PORT} yaml-cpp)
