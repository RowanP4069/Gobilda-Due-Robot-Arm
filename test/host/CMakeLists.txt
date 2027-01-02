# Builds the host tests. In CLion, open this file as a project.
cmake_minimum_required(VERSION 3.16)
project(robot_arm_host_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

# One program per test. To add a test, add its name here and to the loop in README.md.
foreach(test joint_command_test joint_index_test increment_step_test conversion_test arm_state_test)
  add_executable(${test} ${test}.cpp)
  target_include_directories(${test} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}) # The stub headers
  target_compile_options(${test} PRIVATE -Wno-cpp) # Hide the sketch's "designed for Arduino DUE" #warning
  add_test(NAME ${test} COMMAND ${test})
endforeach()
