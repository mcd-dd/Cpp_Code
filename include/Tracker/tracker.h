// #include <kalman_track.h>
#include <kalman_track_imm.h>
#include <vector>
#include <memory>
#include <chrono>
#include <thread>
#include <pthread.h>
#include <unistd.h>
#include <mutex>
#include <deque>
#include "../global.h"
#include <algorithm>
#include "ipc_camera_control.h"
using namespace std;
class Tracker
{
  private:

    // vector of unique pointers to tracks
	std::vector<std::unique_ptr<KalmanTrack_IMM>> tracks;

    // Count of tracks
	int _numTracks;

    // Max assosciated distance
	float _maxAssociationDist;

    // To add tracks to initialised vector
	void addTracks(std::vector<Point2D> &input, float delT);

    // vector of type double to a func. with arg
	std::vector<double> findDistToTracks(const Point2D &p);

    // Remove the unwanted tracks
    void removeTracks();

    double computeIOUCost(float *t_tlwh, float *o_tlwh);

  public:

    //Constructor
    Tracker(){};

    // Initialize the tracker
    void init();

	void updateTracks_v1(std::vector<Point2D> &input, float delT, std::vector<cv::Size2f> objsize, std::vector<Point2D> topleft, std::vector<int> classid); //,IPCHandle& handle);

    //Function overloading

	std::vector<Point2D> getTracks_v1();

	std::vector<Point2D> getTracks(std::vector<Point2D> &vels);

    float *pt;
	float *b_t_tlwh;
	// float b_t_tlwh[4];
	float *b_i_tlwh;
	// float b_i_tlwh[4];
	// float b_oe_tlwh[4];
	float *b_oe_tlwh;
	float *a_t_tlwh;
	// float a_t_tlwh[4];
	float a_t1_tlwh[4];
	float a_oe_tlwh[4];
	float *curr_t_tlwh;
	float *up_t_tlwh;

    // float to_t_tlwh[4];
    float *to_t_tlwh;
	std::vector<Point2D> copy_input,copy_input1;
	std::vector<int> indx_found_list;
	map <int, Point2D> copy_input_map;
    // float pt[4];
	// float b_t_tlwh[4];
	// float b_i_tlwh[4];
	// float b_oe_tlwh[4];
	// float a_t_tlwh[4];
	// float a_t1_tlwh[4];
	// float a_oe_tlwh[4];
	Point2D p;

};