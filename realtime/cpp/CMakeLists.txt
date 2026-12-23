cmake_minimum_required(VERSION 3.18)
project(g1rt_core LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
option(G1RT_NATIVE "Tune for the build machine" ON)

find_package(Python COMPONENTS Interpreter Development.Module REQUIRED)
execute_process(COMMAND ${Python_EXECUTABLE} -m pybind11 --cmakedir OUTPUT_VARIABLE pybind11_DIR
                OUTPUT_STRIP_TRAILING_WHITESPACE)
find_package(pybind11 CONFIG REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenMP REQUIRED)

file(GLOB G1RT_SOURCES CONFIGURE_DEPENDS src/*.cpp)
pybind11_add_module(_core ${G1RT_SOURCES})
target_include_directories(_core PRIVATE include)
target_link_libraries(_core PRIVATE Eigen3::Eigen OpenMP::OpenMP_CXX)
# NaN checks are used to reject bad sensor data, so -ffast-math must stay off.
target_compile_options(_core PRIVATE -O3 -Wall -Wextra -fno-math-errno -fno-trapping-math)
if(G1RT_NATIVE)
  target_compile_options(_core PRIVATE -march=native)
endif()

# The module is installed next to the Python sources by an atomic rename, so a program that starts
# while a build is running never loads a half-written library.
if(NOT G1RT_INSTALL_DIR)
  set(G1RT_INSTALL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
endif()
add_custom_command(TARGET _core POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:_core> ${G1RT_INSTALL_DIR}/_core.tmp
  COMMAND ${CMAKE_COMMAND} -E rename ${G1RT_INSTALL_DIR}/_core.tmp ${G1RT_INSTALL_DIR}/$<TARGET_FILE_NAME:_core>)
