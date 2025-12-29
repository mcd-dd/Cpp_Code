#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include "../include/kalman_filter_imm.h"

using Eigen::MatrixXd;
using Eigen::VectorXd;

/* =========================
   Constant Velocity Model
   ========================= */

KalmanModelCV::KalmanModelCV(double dt_, double std_acc, double std_meas)
    : dt(dt_)
{

    x = VectorXd::Zero(4);
    P = MatrixXd::Identity(4, 4) * 10.0;

    F.resize(4, 4);
    F << 1, 0, dt, 0,
        0, 1, 0, dt,
        0, 0, 1, 0,
        0, 0, 0, 1;

    H.resize(2, 4);
    H << 1, 0, 0, 0,
        0, 1, 0, 0;

    Q = MatrixXd::Identity(4, 4) * std_acc;
    R = MatrixXd::Identity(2, 2) * std_meas;
}

void KalmanModelCV::predict()
{
    x = F * x;
    P = F * P * F.transpose() + Q;
}

double KalmanModelCV::update(const VectorXd &z)
{
    MatrixXd S = H * P * H.transpose() + R;
    MatrixXd K = P * H.transpose() * S.inverse();

    VectorXd y = z - H * x;
    x = x + K * y;
    P = (MatrixXd::Identity(4, 4) - K * H) * P;

    return std::exp(-0.5 * y.transpose() * S.inverse() * y);
}

/* =========================
   Constant Acceleration Model
   ========================= */

KalmanModelCA::KalmanModelCA(double dt_, double std_acc, double std_meas)
    : dt(dt_)
{

    double dt2 = 0.5 * dt * dt;

    x = VectorXd::Zero(6);
    P = MatrixXd::Identity(6, 6) * 10.0;

    F.resize(6, 6);
    F << 1, 0, dt, 0, dt2, 0,
        0, 1, 0, dt, 0, dt2,
        0, 0, 1, 0, dt, 0,
        0, 0, 0, 1, 0, dt,
        0, 0, 0, 0, 1, 0,
        0, 0, 0, 0, 0, 1;

    H.resize(2, 6);
    H << 1, 0, 0, 0, 0, 0,
        0, 1, 0, 0, 0, 0;

    Q = MatrixXd::Identity(6, 6) * std_acc;
    R = MatrixXd::Identity(2, 2) * std_meas;
}

void KalmanModelCA::predict()
{
    x = F * x;
    P = F * P * F.transpose() + Q;
}

double KalmanModelCA::update(const VectorXd &z)
{
    MatrixXd S = H * P * H.transpose() + R;
    MatrixXd K = P * H.transpose() * S.inverse();

    VectorXd y = z - H * x;
    x = x + K * y;
    P = (MatrixXd::Identity(6, 6) - K * H) * P;

    return std::exp(-0.5 * y.transpose() * S.inverse() * y);
}

/* =========================
   IMM Filter
   ========================= */

IMMFilter::IMMFilter(double dt, double std_acc, double std_meas)
    : cv(dt, std_acc, std_meas),
      ca(dt, std_acc, std_meas)
{

    mu = VectorXd(2);
    mu << 0.5, 0.5;

    PI.resize(2, 2);
    PI << 0.92, 0.08,
        0.06, 0.94;
}

void IMMFilter::mix_states()
{
    VectorXd c = PI.transpose() * mu;
    MatrixXd M = (PI.array().colwise() * mu.array()).matrix();
    M.array().rowwise() /= c.transpose().array();

    VectorXd mixed = M(0, 0) * cv.x + M(1, 0) * ca.x.head(4);

    cv.x = mixed;
    ca.x.head(4) = mixed;
}

void IMMFilter::predict()
{
    mix_states();
    cv.predict();
    ca.predict();
}

VectorXd IMMFilter::update(const VectorXd &z)
{
    double ll_cv = cv.update(z);
    double ll_ca = ca.update(z);

    VectorXd ll(2);
    ll << ll_cv, ll_ca;

    mu = PI.transpose() * (mu.array() * ll.array()).matrix();
    mu /= mu.sum();

    return mu(0) * cv.x + mu(1) * ca.x.head(4);
}


Eigen::VectorXd IMMFilter::getState() const
{
    return mu(0) * cv.x + mu(1) * ca.x.head(4);
}