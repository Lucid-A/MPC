cmake_minimum_required(VERSION 3.10)
project(MPC)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 11) #（OsqpEigen 需要 C++11 或更高)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)
find_package(OSQP REQUIRED)
find_package(OsqpEigen REQUIRED)

add_executable(test_partition test_partition.cpp)

# 链接库：OsqpEigen 会自动处理依赖（包括 OSQP 和 Eigen3 的头文件路径）
target_link_libraries(test_partition
    OsqpEigen::OsqpEigen
    osqp::osqp              # 显式链接 OSQP 库（某些版本中 OsqpEigen 会传递依赖，显式写更安全）
)