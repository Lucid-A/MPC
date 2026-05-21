cmake_minimum_required(VERSION 3.10)
project(MPC)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 11) #（OsqpEigen 需要 C++11 或更高)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

find_package(Eigen3 REQUIRED)
find_package(OSQP REQUIRED)
find_package(OsqpEigen REQUIRED)

add_subdirectory(test)

add_executable(mpc mpc.cpp)
target_include_directories(mpc PRIVATE "${CMAKE_SOURCE_DIR}/include")
target_link_libraries(mpc
    Eigen3::Eigen
    osqp::osqp
    OsqpEigen::OsqpEigen
)