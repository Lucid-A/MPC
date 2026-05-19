#include <Eigen/Dense>

Eigen::VectorXd u_setup(const double v, const double w) {
    // 示例输入: 线速度 v 和角速度 w
    Eigen::VectorXd u = Eigen::Vector2d::Zero();
    u << v, w;
    return u;
}

Eigen::VectorXd e_setup(const double dx, const double dy, const double dtheta) {
    // 位置变化 dx, dy 和角度变化 dtheta
    Eigen::VectorXd e = Eigen::Vector3d::Zero();
    e << dx, dy, dtheta;
    return e;
}

Eigen::MatrixXd A_setup(const double Ts, double v_ref, double w_ref) {
    Eigen::MatrixXd A(3, 3);
    // 示例系统矩阵（可以根据实际系统进行修改）
    A <<           1, w_ref * Ts,          0,
         -w_ref * Ts,          1, v_ref * Ts,
                   0,          0,          1;
    return A;
}

Eigen::MatrixXd B_setup(const double Ts) {
    Eigen::MatrixXd B(3, 2);
    // 示例输入矩阵（可以根据实际系统进行修改）
    B << Ts,  0,
          0,  0,
          0, Ts;
    return B;
}

Eigen::MatrixXd x_aug_setup(const Eigen::Vector3d& x, const Eigen::Vector2d& u) {
    Eigen::VectorXd x_aug(x.size() + u.size());
    x_aug << x, u;
    return x_aug;
}

Eigen::MatrixXd A_aug_setup(const Eigen::MatrixXd& A, const Eigen::MatrixXd& B) {
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(B.cols(), B.cols());
    Eigen::MatrixXd O = Eigen::MatrixXd::Zero(I.rows(), A.cols());
    Eigen::MatrixXd A_ext = Eigen::MatrixXd::Zero(A.rows() + I.rows(), A.cols() + B.cols());
    A_ext << A, B,
             O, I;
    return A_ext;
}

Eigen::MatrixXd B_aug_setup(const Eigen::MatrixXd& B) {
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(B.cols(), B.cols());
    Eigen::MatrixXd B_aug = Eigen::MatrixXd::Zero(B.rows() + I.rows(), B.cols());
    B_aug << B,
             I;
    return B_aug;
}

Eigen::MatrixXd A_pred_setup(unsigned int const hp, const Eigen::MatrixXd& A) {
    const int n = A.cols();
    Eigen::MatrixXd A_pred = Eigen::MatrixXd::Zero((hp + 1) * n, n);
    Eigen::MatrixXd An = Eigen::MatrixXd::Identity(n, n);
    for (unsigned int i = 0; i <= hp; ++i) {
        A_pred.block(i * n, 0, n, n) = An;
        An = A * An;
    }
    return A_pred;
}

Eigen::MatrixXd B_pred_setup(unsigned int const hp, const Eigen::MatrixXd& A, const Eigen::MatrixXd& B) {
    const int r_B = B.rows();
    const int c_B = B.cols();
    Eigen::MatrixXd B_pred = Eigen::MatrixXd::Zero((hp + 1) * r_B, hp * c_B);
    Eigen::MatrixXd AnB = B;
    for (unsigned int r = 1; r <= hp; ++r) {
        B_pred.block(r * r_B, 0, r_B, c_B) = AnB;
        AnB = A * AnB;
    }
    for (unsigned int c = 1; c < hp; ++c) {
        B_pred.block((c + 1) * r_B, c * c_B, (hp - c) * r_B, c_B) = B_pred.block(c * r_B, (c-1) * c_B, (hp - c) * r_B, c_B);
    }

    return B_pred;
}