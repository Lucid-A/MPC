set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin/test)

add_executable(test_mat_concat test_mat_concat.cpp)

# 链接库：OsqpEigen 会自动处理依赖（包括 OSQP 和 Eigen3 的头文件路径）
target_link_libraries(test_mat_concat
    OsqpEigen::OsqpEigen
    osqp::osqp              # 显式链接 OSQP 库（某些版本中 OsqpEigen 会传递依赖，显式写更安全）
)

add_executable(test_system_model test_system_model.cpp)
target_include_directories(test_system_model PRIVATE "${CMAKE_SOURCE_DIR}/include")
target_link_libraries(test_system_model
    Eigen3::Eigen
)