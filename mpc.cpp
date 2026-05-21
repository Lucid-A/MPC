#include <iostream>
using std::cout;
using std::endl;

#include <cmath>
#include <Eigen/Dense>
#include <OsqpEigen/OsqpEigen.h>

#include <CLI11/CLI11.hpp>

#include "system_model.hpp"

Eigen::MatrixXd sine_traj(const double A, const double f, const double Ts, int length) {
    Eigen::MatrixXd traj = Eigen::MatrixXd::Zero(5, length);
    double x_prev = 0, y_prev = 0, theta_prev = M_PI / 4;
    traj(2,0) = theta_prev;
    for (int i = 1; i < length; ++i) {
        double t = i * Ts;

        double x = t; // x
        double y = A * std::sin(2 * M_PI * f * t); // y
        double theta = std::atan(2 * M_PI * f * A * std::cos(2 * M_PI * f * t));

        double v = std::hypot(x - x_prev, y - y_prev) / Ts;
        double w = (theta - theta_prev) / Ts;

        traj.block<5,1>(0,i) << x, y, theta, v, w;

        x_prev = x;
        y_prev = y;
        theta_prev = theta;
    }
    return traj;
}

Eigen::VectorXd u_max_setup(const double v_max=OsqpEigen::INFTY, const double w_max=OsqpEigen::INFTY) {
    // 输入约束: 线速度最大值和角速度最大值
    Eigen::VectorXd u_max = Eigen::Vector2d::Zero();
    u_max << v_max, w_max; // 线速度最大值为v_max m/s，角速度最大值为w_max rad/s
    return u_max;
}

Eigen::VectorXd u_min_setup(const double v_min=-OsqpEigen::INFTY, const double w_min=-OsqpEigen::INFTY) {
    // 输入约束: 线速度最小值和角速度最小值
    Eigen::VectorXd u_min = Eigen::Vector2d::Zero();
    u_min << v_min, w_min; // 线速度最小值为v_min m/s，角速度最小值为w_min rad/s
    return u_min;
}


int main(int argc, char** argv) {
    CLI::App app{"MPC Trajectory Tracking"};
    argv = app.ensure_utf8(argv);

    // 参考轨迹参数
    double Ts = 0.1;
    app.add_option("-T,--sample_time", Ts, "Ts: Sample time for both Trajectory and Control (s)")->capture_default_str();
    int traj_len = 20;
    app.add_option("-l,--length", traj_len,"Trajectory length (number of points)")->capture_default_str()->group("Trajectory");
    double A = 1.0, f = 0.2;
    app.add_option("-A,--amplitude", A, "A: Sine wave amplitude")->capture_default_str()->group("Trajectory");
    app.add_option("-f,--frequency", f, "f: Sine wave frequency (Hz)")->capture_default_str()->group("Trajectory");

    // MPC参数
    int hp = 10;
    app.add_option("-p,--predict_horizon", hp, "hp: Prediction horizon")->capture_default_str()->group("MPC");

    // 初始位姿
    double x = 0, y = 0, theta = M_PI / 4, v = 0, w = 0;
    app.add_option("-x, --x0", x, "x0: Initial x position (m)")->capture_default_str()->group("Initial State");
    app.add_option("-y, --y0", y, "y0: Initial y position (m)")->capture_default_str()->group("Initial State");
    app.add_option("-t, --theta0", theta, "theta0: Initial orientation (rad)")->capture_default_str()->group("Initial State");
    app.add_option("-v, --v0", v, "v0: Initial linear velocity (m/s)")->capture_default_str()->group("Initial State");
    app.add_option("-w, --w0", w, "w0: Initial angular velocity (rad/s)")->capture_default_str()->group("Initial State");

    bool b_verbose = false, b_warm_start = false;
    app.add_flag("-V,--verbose", b_verbose, "Enable verbose output from OSQP")->group("Solver Settings");
    app.add_flag("-W,--warm_start", b_warm_start, "Enable warm start for OSQP")->group("Solver Settings");

    // 解析命令行参数
    CLI11_PARSE(app, argc, argv);

    // 生成参考轨迹
    Eigen::MatrixXd traj_ref = sine_traj(A, f, Ts, traj_len);
    cout << "Reference trajectory:\n" << traj_ref.transpose() << endl;

    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(5 * (hp + 1), 5 * (hp + 1));
    Eigen::MatrixXd P = Eigen::MatrixXd::Identity(2 * hp, 2 * hp);
    Eigen::MatrixXd R1 = Eigen::MatrixXd::Identity(2 * hp, 2 * hp);
    Eigen::MatrixXd R2 = Eigen::MatrixXd::Zero(2 * hp, 2 * hp);
    for (int i = 0; i < hp; ++i) {
        for (int j = 0; j <= i; ++j) {   // 下三角（含对角线）
            R2.block<2, 2>(2 * i, 2 * j).setIdentity();
        }
    }
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(4 * hp, 2 * hp);
    R << R1, R2;

    double dv = 0.5; // 线速度增量约束 (m/s)
    double dw = 0.5; // 角速度增量约束 (rad/s)
    Eigen::VectorXd du_max = Eigen::VectorXd::Zero(2 * hp);
    for (int i = 0; i < hp; ++i) {
        du_max.segment<2>(2 * i) << dv, dw;
    }
    double v_max = 1.0, v_min = -0.5; // 线速度最大值 (m/s)
    double w_max = 1.0, w_min = -1.0; // 角速度最大值 (rad/s)、

    // instantiate the solver
    // cout << __LINE__ << endl;
    OsqpEigen::Solver solver;

    // settings
    solver.settings()->setVerbosity(b_verbose);
    solver.settings()->setWarmStart(b_warm_start);

    // set the initial data of the QP solver
    // cout << __LINE__ << endl;
    solver.data()->setNumberOfVariables(2 * hp);
    solver.data()->setNumberOfConstraints(4 * hp);
    Eigen::SparseMatrix<double> H_sparse; H_sparse.resize(2 * hp, 2 * hp);
    Eigen::SparseMatrix<double> R_sparse; R_sparse.resize(4 * hp, 2 * hp);
    Eigen::VectorXd _q = Eigen::VectorXd::Zero(2 * hp);
    Eigen::VectorXd _u = Eigen::VectorXd::Zero(4 * hp);
    // cout << __LINE__ << endl;
    if (!solver.data()->setHessianMatrix(H_sparse))
        return 1;
    if (!solver.data()->setGradient(_q))
        return 1;
    if (!solver.data()->setLinearConstraintsMatrix(R_sparse))
        return 1;
    if (!solver.data()->setLowerBound(_u))
        return 1;
    if (!solver.data()->setUpperBound(_u))
        return 1;
    // cout << __LINE__ << endl;
    // instantiate the solver
    if (!solver.initSolver())
        return 1;
    // cout << __LINE__ << endl;

    for (int k = 0; k < traj_len - hp; ++k){
        double x_ref = traj_ref(0,k);
        double y_ref = traj_ref(1,k);
        double theta_ref = traj_ref(2,k);
        double v_ref = traj_ref(3,k);
        double w_ref = traj_ref(4,k);
        // cout << __LINE__ << endl;

        Eigen::VectorXd e_k = e_setup(x-x_ref, y-y_ref, theta-theta_ref);
        Eigen::VectorXd u_k_1 = u_setup(v, w);
        Eigen::VectorXd x_k = x_aug_setup(e_k, u_k_1);
        // cout << __LINE__ << endl;

        Eigen::MatrixXd A = A_setup(Ts, v_ref, w_ref);
        Eigen::MatrixXd B = B_setup(Ts);
        Eigen::MatrixXd A_aug = A_aug_setup(A, B);
        Eigen::MatrixXd B_aug = B_aug_setup(B);
        // cout << __LINE__ << endl;

        Eigen::MatrixXd A_pred = A_pred_setup(hp, A_aug);
        Eigen::MatrixXd B_pred = B_pred_setup(hp, A_aug, B_aug);
        // cout << __LINE__ << endl;
        // cout << B_pred.transpose().rows() << "x" << B_pred.transpose().cols() << " "
        //     << Q.rows() << "x" << Q.cols() << " "
        //     << B_pred.rows() << "x" << B_pred.cols()
        //     << P.rows() << "x" << P.cols()<< endl;

        Eigen::MatrixXd H = 2 * (B_pred.transpose() * Q * B_pred + P);
        // cout << __LINE__ << endl;
        // cout << x_k.transpose() << endl;
        // cout << x_k.rows() << "x" << x_k.cols() << endl;
        // cout << A_pred.rows() << "x" << A_pred.cols() << endl;
        // cout << Q.rows() << "x" << Q.cols() << endl;
        // cout << B_pred.rows() << "x" << B_pred.cols() << endl;
        Eigen::VectorXd q = 2 * x_k.transpose() * A_pred.transpose() * Q * B_pred;

        // cout << __LINE__ << endl;
        Eigen::VectorXd _u_max = Eigen::VectorXd::Zero(2 * hp);
        for (int i = 0; i < hp; ++i) {
            _u_max.segment<2>(2 * i) << v_max - v, w_max - w;
        }
        // cout << __LINE__ << endl;
        Eigen::VectorXd _u_min = Eigen::VectorXd::Zero(2 * hp);
        for (int i = 0; i < hp; ++i) {
            _u_min.segment<2>(2 * i) << v_min - v, w_min - w;
        }

        Eigen::VectorXd u_max = Eigen::VectorXd::Zero(4 * hp);
        Eigen::VectorXd u_min = Eigen::VectorXd::Zero(4 * hp);
        // cout << __LINE__ << endl;
        u_max <<  du_max, _u_max;
        u_min << -du_max, _u_min;

        H_sparse = H.sparseView();
        R_sparse = R.sparseView();

    // cout << __LINE__ << endl;
        solver.updateHessianMatrix(H_sparse);
    // cout << __LINE__ << endl;
        solver.updateGradient(q);
    // cout << __LINE__ << endl;
        solver.updateLinearConstraintsMatrix(R_sparse);
    // cout << __LINE__ << endl;
        solver.updateLowerBound(u_min);
    // cout << __LINE__ << endl;
        solver.updateUpperBound(u_max);

        // controller input and QPSolution vector
        Eigen::VectorXd u_k;
        Eigen::VectorXd QPSolution;

        // solve the QP problem
        if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError)
            return 1;

        // get the controller input
        QPSolution = solver.getSolution();
        u_k = u_k_1 + QPSolution.block(0, 0, 2, 1);

        cout << "Time step " << k << ": u_k = [" << u_k.transpose() << "]" << endl;
    }
}