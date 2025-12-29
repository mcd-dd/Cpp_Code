#ifndef KALMAN_FILTER_IMM_H
#define KALMAN_FILTER_IMM_H

#include <Eigen/Dense>

using Eigen::MatrixXd;
using Eigen::VectorXd;

/* =========================
   Constant Velocity Model
   ========================= */
class KalmanModelCV {
public:
    double dt;

    VectorXd x;   // state [x, y, vx, vy]
    MatrixXd P;   // covariance
    MatrixXd F;   // transition
    MatrixXd H;   // measurement
    MatrixXd Q;   // process noise
    MatrixXd R;   // measurement noise

    KalmanModelCV(double dt, double std_acc, double std_meas);

    void predict();
    double update(const VectorXd& z);
};

/* =========================
   Constant Acceleration Model
   ========================= */
class KalmanModelCA {
public:
    double dt;

    VectorXd x;   // state [x, y, vx, vy, ax, ay]
    MatrixXd P;
    MatrixXd F;
    MatrixXd H;
    MatrixXd Q;
    MatrixXd R;

    KalmanModelCA(double dt, double std_acc, double std_meas);

    void predict();
    double update(const VectorXd& z);
};

/* =========================
   IMM Filter
   ========================= */
class IMMFilter {
public:
    KalmanModelCV cv;
    KalmanModelCA ca;

    VectorXd mu;      // model probabilities
    MatrixXd PI;      // transition matrix

    IMMFilter(double dt, double std_acc, double std_meas);

    void predict();
    VectorXd update(const VectorXd& z);

    Eigen::VectorXd getState() const;

private:
    void mix_states();
};

#endif // KALMAN_FILTER_H
