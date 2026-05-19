#include <iostream>
using std::cout;
using std::endl;

#include <Eigen/Dense>
#include "system_model.hpp"

int main() {
    unsigned int hp = 3; // 预测时域

    double Ts = 0.1; // 采样时间
    double v_ref = 1.0; // 参考线速度
    double w_ref = 0.5; // 参考角速度

    Eigen::MatrixXd A = A_setup(Ts, v_ref, w_ref);
    cout << "A matrix:\n" << A << endl;

    Eigen::MatrixXd B = B_setup(Ts);
    cout << "B matrix:\n" << B << endl;

    Eigen::Vector2d u = u_setup(v_ref, w_ref);
    cout << "u vector:" << u.transpose() << endl;

    Eigen::Vector3d e = e_setup(0.1, 0.2, 0.05);
    cout << "e vector:" << e.transpose() << endl;

    Eigen::MatrixXd x_aug = x_aug_setup(e, u);
    cout << "x_aug vector:" << x_aug.transpose() << endl;

    Eigen::MatrixXd A_aug = A_aug_setup(A, B);
    cout << "A_aug matrix:\n" << A_aug << endl;

    Eigen::MatrixXd B_aug = B_aug_setup(B);
    cout << "B_aug matrix:\n" << B_aug << endl;

    Eigen::MatrixXd A_pred = A_pred_setup(hp, A);
    cout << "A_pred matrix:\n" << A_pred << endl;

    Eigen::MatrixXd B_pred = B_pred_setup(hp, A, B);
    cout << "B_pred matrix:\n" << B_pred     << endl;

    return 0;
}