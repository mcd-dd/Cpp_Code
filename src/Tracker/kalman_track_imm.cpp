#include <vector>
#include "../include/kalman_track_imm.h"

KalmanTrack_IMM::KalmanTrack_IMM(const std::vector<double> &pt,
            double dt,
            double std_acc,
            double std_meas,
            int track_id)
    : id(track_id),
      no_losses(0),
      imm(dt, std_acc, std_meas)
{

    imm.cv.x(0) = pt[0];
    imm.cv.x(1) = pt[1];
    imm.ca.x(0) = pt[0];
    imm.ca.x(1) = pt[1];

    box = pt;

    history_size = 6;
}

VectorXd KalmanTrack_IMM::predict()
{
    imm.predict();

    VectorXd x =
        imm.mu(0) * imm.cv.x +
        imm.mu(1) * imm.ca.x.head(4);

    box = {x(0), x(1)};
    return x;
}

VectorXd KalmanTrack_IMM::update(const std::vector<double> &pt)
{
    VectorXd z(2);
    z << pt[0], pt[1];

    VectorXd x = imm.update(z);
    box = {x(0), x(1)};
    no_losses = 0;

    return x;
}

std::vector<std::vector<double>>
KalmanTrack_IMM::predict_n_steps(double dt, int n, const std::vector<double> &curr_pos)
{

    std::vector<std::vector<double>> preds;

    VectorXd state(4);
    state << curr_pos[0], curr_pos[1],
        imm.cv.x(2), imm.cv.x(3);

    MatrixXd F(4, 4);
    F << 1, 0, dt, 0,
        0, 1, 0, dt,
        0, 0, 1, 0,
        0, 0, 0, 1;

    for (int i = 0; i < n; ++i)
    {
        state = F * state;
        preds.push_back({state(0), state(1)});
    }

    return preds;
}

Point2D KalmanTrack_IMM::getPos()
{
    const Eigen::VectorXd stateM = imm.getState();

    Point2D p;
    p.x = stateM(0);
    p.y = stateM(1);

    return p;
}

// Return the current tracked velocity of the track
Point2D KalmanTrack_IMM::getVel()
{
  Eigen::MatrixXd stateM = imm.getState();
  Point2D p;
  p.x = stateM(2);
  p.y = stateM(3);

  if (history_pos.size() < history_size)
    return p;
  // Take average of all the previous velocities
  for (auto v : history_vel)
    p = v + p;

  p = p / (history_size + 1);

  return p;
}

// Return false if particular track has not been updated since last 10 times
bool KalmanTrack_IMM::isSane()
{
  return 0; //(last_measurement_time < 10);
}