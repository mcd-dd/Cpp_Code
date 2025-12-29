#ifndef KALMAN_TRACK_IMM_H
#define KALMAN_TRACK_IMM_H

#include <vector>
#include <Eigen/Dense>
#include "kalman_filter_imm.h"
#include "point2D.h"
#include <deque>
using Eigen::VectorXd;

/* =========================
   Kalman Track (IMM-based)
   ========================= */
class KalmanTrack_IMM {
public:
    int id;
    int no_losses;

    IMMFilter imm;

    // history size to maintain
	int history_size;

    // Current estimated position [x, y]
    std::vector<double> box;

    KalmanTrack_IMM(const std::vector<double>& pt,
                double dt,
                double std_acc,
                double std_meas,
                int track_id);

    VectorXd predict();
    VectorXd update(const std::vector<double>& pt);

    std::vector<std::vector<double>>
    predict_n_steps(double dt,
                    int n,
                    const std::vector<double>& curr_pos);

   Point2D getPos();

   Point2D getVel();

   // queue containing previous pose
	std::deque<Point2D> history_pos; 

    // queue containing previous vel
	std::deque<Point2D> history_vel;

   bool isSane();
};

#endif // KALMAN_TRACK_H
