#include <Eigen/Dense>
#include <iostream>

int main() {
    // 第一行块 (2 行)
    Eigen::MatrixXd A(2, 2); A << 1, 2, 7, 8;
    Eigen::MatrixXd B(2, 3); B << 3, 4, 5, 9, 10, 11;
    Eigen::MatrixXd C(2, 1); C << 6, 12;

    // 第二行块 (1 行)
    Eigen::MatrixXd D(1, 2); D << 13, 14;
    Eigen::MatrixXd E(1, 3); E << 15, 16, 17;
    Eigen::MatrixXd F(1, 1); F << 18;

    // 总尺寸: 行 = 2+1 = 3, 列 = 2+3+1 = 6
    Eigen::MatrixXd result(3, 6);
    result << A, B, C,
              D, E, F;   // 换行只是为了可读性，语义等同于 result << A, B, C, D, E, F;

    std::cout << result << "\n";
    return 0;
}