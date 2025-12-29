#include <chrono>
#include <thread>
#include <pthread.h>
#include <unistd.h>
#include <mutex>
#include <deque>
#include <opencv2/opencv.hpp>
#include "message_queue.h"
#include <Eigen/Core>
#include "point2D.h"
#include "../include/kalman_track_imm.h"
#include "../ipc_camera_control.h"
//int start = std::chrono::high_resolution_clock::now();
//extern int frame_count;
// extern float fps;
// extern int total_frames;
using namespace std;

// extern std::mutex detectormutex,trackingmutex,displaymutex,targettrackingmutex,joysticktrackingmutex,predicttargetmutex,visca_mutex,pelco_mutex;
// extern std::mutex guncamframegrabmutex,guncamobjtrackmutex,guncamlocktargetmutex,guncampredicttargetmutex;
// extern std::condition_variable data_cond;
// extern std::condition_variable _fg_cond1;
// extern std::condition_variable _ot_cond;
// extern std::condition_variable _lt_cond;
// extern std::condition_variable _pt_cond;
// extern std::condition_variable _di_cond;

extern pthread_mutex_t detectormutex,trackingmutex,displaymutex,targettrackingmutex,joysticktrackingmutex,predicttargetmutex;
extern pthread_mutex_t framegrabmutex,guncamobjtrackmutex,guncamlocktargetmutex,guncampredicttargetmutex;
extern pthread_cond_t data_cond;
extern pthread_cond_t _fg_cond;
extern pthread_cond_t _ot_cond;
extern pthread_cond_t _lt_cond;
extern pthread_cond_t _pt_cond;
extern pthread_cond_t _di_cond;

extern pthread_mutex_t curr_pan_pos_mutex, curr_tilt_pos_mutex, curr_lrf_distance_mutex;
extern pthread_mutex_t commanded_pos_mutex, curr_pos_mutex , zoom_fov_mutex, _js_data_rcvd_mutex;

extern std::mutex visca_mutex,pelco_mutex;
extern int Joystick_cmd;
extern int current_target_track_id;
extern int prev_target_track_id;
extern int FPS;
extern bool target_approaching_fast;
extern float locked_target_vel;
extern bool Target_Hit_Confirmed;


//Camera Parameters
extern int HRES;
extern int VRES;

extern int d_fov;

extern double D;
extern double angle_per_unit;

extern float HFOV;
extern float VFOV;
extern double c_x;
extern double c_y;

extern int _camera_id;
extern std::vector<int> detectiontracklist;
extern std::vector<int> detectiontracklistIOU;
extern std::vector<std::pair<int, int>> finaldetectiontracklistIOU;

extern int state;
extern int lockindx;

extern int cameraindex;

extern map <int, std::array<float,4>> tracking_objects;
extern map <int, int> track_id_detection_no;
extern map <int, int> tracking_objects_not_found;
extern map <int, std::shared_ptr<KalmanTrack_IMM>> kalman_track_list;

extern std::mutex tracking_objects_mutex;
extern std::mutex tracking_objects_nf_mutex;
extern std::mutex kalman_track_list_mutex;
extern std::mutex tracking_id_det_no_mutex;

extern std::mutex mutex_in_position_mode, mutex_start_movement, mutex_entered_pos_counter, mutex_entered_pos;


extern int gtrack_id;

extern int gtrack_counter;

extern std::vector<Point2D> prev_points;

extern float x_mid_lock;
extern float y_mid_lock;

extern float x_mid_predict;
extern float y_mid_predict;

extern int WIDTH;
extern int HEIGHT;

extern float _LRFDistance;
extern float _pan_pos;
extern float _tilt_pos;

extern char key;

extern bool running;

extern bool det_found;
extern bool track_found;

extern double mass;
extern double density_air;
extern double drag_coeffecient;
extern double Area_Shell;
extern double muzzle_velocity;

extern double K;
extern bool hardware;
extern bool use_model_mask;
extern bool yolo_v8;

extern bool assign_tracks;

extern clock_t kt_start_time;
extern clock_t kt_end_time;

extern double centroid_x_error;
extern double centroid_y_error;

// extern std::vector<Point2D> point_clicked;
extern Point2D point_clicked;

extern int auto_mode;

extern double min_IOU_Cost;
extern double max_Centroid_distance;
extern int Max_Track_NF_Counter; 


extern std::mutex det_found_mutex, assign_tracks_mutex, track_found_mutex;

extern bool send_hmi;

extern double curr_pan_predict_error, curr_tilt_predict_error;
extern double curr_pan_lock_error, curr_tilt_lock_error;

extern double pan_error_tolerance, tilt_error_tolerance;

extern int fire_lrf;
extern int lrf_fired;
extern int lrf_updated;

extern int cam_file_option;

extern double std_acc_jet;
extern double std_acc_drone;
extern double std_acc_heli;
extern int lrf_mode;
extern bool with_hmi;

extern double visibleSensorSize;
extern double thermalSensorSize;

extern string camera_ip;  // Replace with your camera's IPu
extern string username;   //Replace with your camera's username
extern string password;  // Replace with your camera's password
extern int port_camera;

extern std::mutex pt_mutex;
extern std::mutex fov_mutex;
extern std::mutex lrf_mutex;

// extern std::queue<std::pair<int, int>> pan_tilt_buffer;
// extern std::queue<std::pair<std::string, std::string>> fov_data;
// extern std::queue<std::pair<float, float>> lrf_data;

extern int camera_option;

extern bool autoswitchlock;

extern int configuration;

extern bool DAA;

//Calculate angular velocity and thrust for multicopter for interception
extern float k1, k2 , k3 , k4 , k5 , k6 , thetad , phid ;
extern float curr_roll , curr_pitch ;
extern float mass_copter;
extern float g;
extern float linear_y_vel;

extern int pan_tilt_or_fcs;

extern float hfov;
extern float vfov;

extern std::vector<std::pair<int,int>> current_pixel_position;
extern std::vector<std::pair<int,int>> predicted_pixel_position;
extern std::vector<std::pair<int,int>> predicted_pixel_error;

extern int camera_type;
extern int hmi_command;

extern float pan_ul;
extern float pan_ll;
extern float tilt_ul;
extern float tilt_ll;

extern int kf_type;

extern int pixel_angle_kalman;
extern int zoom_pos;

extern bool lrf_use;
extern bool with_fcs;

extern bool pan_found;
extern bool tilt_found;

extern pthread_mutex_t pan_found_lock,tilt_found_lock;

extern double pan_command, tilt_command;

extern pthread_mutex_t pan_command_lock,tilt_command_lock;

extern bool fg_running;

extern float _h_fov;
extern float v_fov;

extern int _zoom_pos;

extern int CAMERA_HEIGHT;
extern int CAMERA_WIDTH;

extern int camera_channel;
extern int motor_speed;

extern bool emergency_stop;

extern bool velocity_control;

extern bool dual_channel;

extern bool anti_swarm;

extern bool use_yolov8_model;

extern int HMI_Socket_1;
extern int HMI_Socket_2;

extern bool with_direct_api;

namespace globals {
    extern uint32_t message_id;
}

extern pthread_mutex_t mtx;
extern std::queue<std::pair<float, float>> pan_tilt_buffer;
extern std::queue<std::pair<float, float>> fov_data;
extern std::queue<std::pair<float, float>> lrf_data;

extern pthread_mutex_t yaml_mtx;

extern std::string model_type;

extern int lrf_frequency;

extern float fcs_traverse;
extern float fcs_elevation;

extern cv::Mat latestFrame;

extern bool newFrameAvailable;

// global.h
#ifndef TRACKING_DATA_H
#define TRACKING_DATA_H

#include <chrono>
// Define the struct type
struct TrackingData {
    double pan_error = 0.0;
    double tilt_error = 0.0;
    double pred_pan_error = 0.0;
    double pred_tilt_error = 0.0;
    double cur_cam_pan_speed = 0.0;
    double cur_cam_tilt_speed = 0.0;
    bool camera_ack = false;
    std::chrono::steady_clock::time_point timestamp;
};

// Declare it as extern so all other .cpp files can use it
extern TrackingData tracking_data;

extern std::mutex tracking_mutex, mutex_last_cmd, fcs_mutex;

extern bool cam_pan_found, cam_tilt_found;

// extern std::string last_cmd;

extern std::chrono::steady_clock::time_point process_time;

    // ================== MODE / STATE ==================
extern std::string last_cmd;

extern bool in_position_mode;

extern std::atomic<uint32_t> fcs_angle_cnt;
#endif // GLOBAL_H
