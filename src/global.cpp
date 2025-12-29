#include "../include/global.h"
//#define USE_CUDA 0
// auto start = std::chrono::high_resolution_clock::now();
// int frame_count = 0;
// float fps = -1;
// int total_frames = 0;


// std::mutex detectormutex,trackingmutex,displaymutex,targettrackingmutex,joysticktrackingmutex,predicttargetmutex,visca_mutex,pelco_mutex;
// std::mutex guncamframegrabmutex,guncamobjtrackmutex,guncamlocktargetmutex,guncampredicttargetmutex;

// std::mutex tracking_objects_mutex;
// std::mutex tracking_objects_nf_mutex;
// std::mutex kalman_track_list_mutex;
// std::mutex tracking_id_det_no_mutex;

// std::condition_variable data_cond;
// std::condition_variable _fg_cond1;
// std::condition_variable _ot_cond;
// std::condition_variable _lt_cond;
// std::condition_variable _pt_cond;
// std::condition_variable _di_cond;


pthread_mutex_t detectormutex,trackingmutex,displaymutex,targettrackingmutex,joysticktrackingmutex,predicttargetmutex;
pthread_mutex_t framegrabmutex,guncamobjtrackmutex,guncamlocktargetmutex,guncampredicttargetmutex;
pthread_cond_t data_cond;
pthread_cond_t _fg_cond;
pthread_cond_t _ot_cond;
pthread_cond_t _lt_cond;
pthread_cond_t _pt_cond;
pthread_cond_t _di_cond;

pthread_mutex_t curr_pan_pos_mutex,curr_tilt_pos_mutex, curr_lrf_distance_mutex;
pthread_mutex_t commanded_pos_mutex, curr_pos_mutex, zoom_fov_mutex, _js_data_rcvd_mutex;

std::mutex visca_mutex,pelco_mutex;

int Joystick_cmd = 0;
int current_target_track_id = 0;
int prev_target_track_id = -1;
int FPS = 30;
bool target_approaching_fast = false;
float locked_target_vel = 0.0;
bool Target_Hit_Confirmed = false;
MessageQueue<cv::Mat> GstreamerQueue;
int _numGSFrames;

//Camera Parameterscurr_pan_pos
int HRES = 640;
int VRES = 480;

int d_fov = 10;

double D = sqrt((HRES*HRES) + (VRES*VRES));
double angle_per_unit = d_fov/D;

float HFOV = HRES * angle_per_unit;
float VFOV = VRES * angle_per_unit;
double c_x = HRES/2.0;
double c_y = VRES/2.0;

//Variable to select stream for detection
int _camera_id = 0;

std::vector<int> detectiontracklist;
std::vector<int> detectiontracklistIOU;
std::vector<std::pair<int, int>> finaldetectiontracklistIOU;

int state = 0;
int lockindx = -1;

int cameraindex = 0;

map <int, std::array<float,4>> tracking_objects;
map <int, int> track_id_detection_no;
map <int, int> tracking_objects_not_found;

// map <int, std::shared_ptr<KalmanTrack>> kalman_track_list;
map <int, std::shared_ptr<KalmanTrack_IMM>> kalman_track_list;

int gtrack_id = 0;

int gtrack_counter = 0;

std::vector<Point2D> prev_points;

float x_mid_lock = 0.00;
float y_mid_lock = 0.00;

float x_mid_predict = 0.00;
float y_mid_predict = 0.00;

char key;

bool running=true;

bool det_found=false;
bool track_found=false;

bool assign_tracks = false;

clock_t kt_start_time;
clock_t kt_end_time;

double centroid_x_error =0;
double centroid_y_error =0;

// std::vector<Point2D> point_clicked;
Point2D point_clicked;

//System Parameter
int auto_mode = 1;

bool use_model_mask = true;
bool yolo_v8 = true;

//Detection parameters
int WIDTH = 640;
int HEIGHT = 640;

//Tracking Parameter
double min_IOU_Cost = 0.5;
double max_Centroid_distance = 75.0;
int Max_Track_NF_Counter = 50; 

//Prediction Parameters
double mass=0.4; //kg
double density_air = 1;
double drag_coeffecient = 0.6;
double Area_Shell = 3.14 * (pow(0.03,2)/4);
double muzzle_velocity = 1000; //meters per second
double K = (1/(2*mass)) * density_air * drag_coeffecient * Area_Shell;
float _LRFDistance = 100.0; //LRF Distance



std::mutex det_found_mutex, assign_tracks_mutex, track_found_mutex;

bool send_hmi = true;

double curr_pan_predict_error, curr_tilt_predict_error;
double curr_pan_lock_error, curr_tilt_lock_error;

double pan_error_tolerance = 0.2, tilt_error_tolerance = 0.2;

int fire_lrf = 0;
int lrf_fired = 0;
int lrf_updated = 0;
int lrf_mode=1;


double std_acc_jet = 10.43;
double std_acc_drone = 4.755;
double std_acc_heli = 2;



double visibleSensorSize = 7.18;
double thermalSensorSize = 9.6;

//Camera settings
string camera_ip = "10.1.0.180";  // Replace with your camera's IPu
string username = "admin";   //Replace with your camera's username
string password = "Abc.12345";  // Replace with your camera's password
int port_camera = 39020;

std::mutex pt_mutex;
std::mutex fov_mutex;
std::mutex lrf_mutex;

// std::queue<std::pair<int, int>> pan_tilt_buffer;
// std::queue<std::pair<std::string, std::string>> fov_data;
// std::queue<std::pair<float, float>> lrf_data;

bool autoswitchlock = false;

int configuration = 1; //1 - Seperate camera/Gun, 2 - Camera mounted on Gun

bool DAA = false;

//Calculate angular velocity and thrust for multicopter for interception
float k1 = 0.02, k2 = 0.01, k3 = 3, k4 = 3, k5 = 0.01, k6 = 5, thetad = 0.3, phid = 0;
float  curr_roll = 1, curr_pitch = 2;
float mass_copter = 2000;
float g = 9.81;
float linear_y_vel = 0.3;

float hfov = 45;
float vfov = 35;

std::vector<std::pair<int,int>> current_pixel_position;
std::vector<std::pair<int,int>> predicted_pixel_position;
std::vector<std::pair<int,int>> predicted_pixel_error;

int hmi_command;

float pan_ul = 90;
float pan_ll = 90;
float tilt_ul = 70;
float tilt_ll = -20;

//Trial Configuration
int kf_type = 1; //1 - 2D, 2 - 3D

int pixel_angle_kalman = 1; // 1 - pixel, 2 - angle

int cam_file_option = 2; //1 - Camera, 2 - File

int camera_option = 2; //1 - Small camera, 2 - Main camera

int camera_type = 2; //1 - Day Camera, 2 - Main Camera

int pan_tilt_or_fcs = 1; // 1 - FCS, 2 - Pan Tilt Mechanism

bool with_fcs = false; // true - FCS, false - no FCS

bool with_hmi = true;

float _pan_pos = 0.0; //LRF Distance

float _tilt_pos = 0.0; //LRF Distance

int zoom_pos = 1.0;

bool hardware = true;  //true - pan tilt available, false - not available

bool lrf_use = false;  //true - lrf can be fired, false - not to be fired

bool pan_found = false;
bool tilt_found = false;

pthread_mutex_t pan_found_lock,tilt_found_lock;

double pan_command = 0, tilt_command = 0;

pthread_mutex_t pan_command_lock,tilt_command_lock;

bool fg_running=true;

float _h_fov = 62.0;
float v_fov = 35.0;

int _zoom_pos = 1.0;
int CAMERA_HEIGHT = 1080;
int CAMERA_WIDTH = 1920;

int camera_channel = CHANNEL_DAY;
int motor_speed = 20;

bool emergency_stop = false;

bool velocity_control = false;

bool dual_channel = false;

bool anti_swarm = false;

bool use_yolov8_model = true;

int HMI_Socket_1 = 8000;
int HMI_Socket_2 = 8001;

bool with_direct_api=false;

namespace globals {
    uint32_t message_id = 1;
}

pthread_mutex_t mtx;
std::queue<std::pair<float, float>> pan_tilt_buffer;
std::queue<std::pair<float, float>> fov_data;
std::queue<std::pair<float, float>> lrf_data;

pthread_mutex_t yaml_mtx;

std::string model_type;

int lrf_frequency;

float fcs_traverse = 0.0;
float fcs_elevation = 0.0;

cv::Mat latestFrame;
bool newFrameAvailable = false;

std::mutex mutex_in_position_mode, mutex_start_movement, mutex_entered_pos_counter, mutex_entered_pos, mutex_last_cmd;

bool cam_pan_found = false, cam_tilt_found = false;

TrackingData tracking_data;

std::mutex tracking_mutex, fcs_mutex;

// std::string last_cmd = "STOP";

std::chrono::steady_clock::time_point process_time;

// ================== MODE / STATE ==================
std::string last_cmd = "STOP";

bool in_position_mode = false;

std::atomic<uint32_t> fcs_angle_cnt;