#ifndef IPC_CAMERA_CONTROL_H
#define IPC_CAMERA_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>  // Added this include for uint8_t, uint64_t types

// Return codes
#define IPC_SUCCESS             0
#define IPC_ERROR_CONNECTION   -1
#define IPC_ERROR_AUTH         -2
#define IPC_ERROR_TIMEOUT      -3
#define IPC_ERROR_INVALID_PARAM -4
#define IPC_ERROR_SEND_FAILED  -5

// Camera channels
#define CHANNEL_THERMAL        1
#define CHANNEL_DAY           0

// Zoom/Focus directions
#define ZOOM_IN               1
#define ZOOM_OUT              2
#define ZOOM_STOP             3
#define FOCUS_NEAR            1
#define FOCUS_FAR             2
#define FOCUS_STOP            3
#define FOCUS_AUTO            4

// Movement directions
#define MOVE_UP               0
#define MOVE_DOWN             1
#define MOVE_LEFT             2
#define MOVE_RIGHT            3
#define MOVE_UPPER_LEFT       4
#define MOVE_LOWER_LEFT       5
#define MOVE_UPPER_RIGHT      6
#define MOVE_LOWER_RIGHT      7
#define MOVE_STOP             8

// Iris directions
#define IRIS_OPEN             1
#define IRIS_CLOSE            2
#define IRIS_STOP             3

// Thermal palettes
#define THERMAL_PALETTE_WHITE_HOT  0
#define THERMAL_PALETTE_BLACK_HOT  1

// Laser ranging actions
#define LASER_SINGLE_RANGING  0
#define LASER_MULTI_RANGING   1
#define LASER_STOP_RANGING    2

// Frame capture constants
#define MAX_FRAME_BUFFER_SIZE 10
#define DEFAULT_FRAME_BUFFER_SIZE 3
#define MAX_FRAME_DATA_SIZE (1920 * 1080 * 3)  // Max RGB frame size

// Structure definitions
// Frame formats
typedef enum {
    FRAME_FORMAT_YUV420P = 0,
    FRAME_FORMAT_RGB24 = 1,
    FRAME_FORMAT_BGR24 = 2,
    FRAME_FORMAT_GRAY8 = 3
} FrameFormat;

// Frame data structure
typedef struct {
    uint8_t* data;              // Frame pixel data
    int width;                  // Frame width
    int height;                 // Frame height
    FrameFormat format;         // Pixel format
    uint64_t timestamp;         // Capture timestamp (microseconds)
    int frame_number;           // Sequential frame number
    int data_size;              // Size of data in bytes
    bool is_valid;              // Frame validity flag
} FrameData;

// Frame capture statistics
typedef struct {
    uint64_t total_frames;      // Total frames captured
    uint64_t dropped_frames;    // Frames dropped due to buffer full
    uint64_t buffer_overruns;   // Buffer overflow events
    double current_fps;         // Current capture FPS
    uint64_t last_frame_time;   // Last frame timestamp
    bool is_capturing;          // Capture status
} FrameCaptureStats;

typedef struct {
    char ip_address[32];
    char username[64];
    char password[64];
    int port;
    int timeout_ms;
} IPCConnectionConfig;

typedef struct {
    int sockfd;
    char token[32];
    bool is_connected;
    bool is_authenticated;
} IPCHandle;

typedef struct {
    float pan;
    float tilt;
    int state;
    float ir_view;
    float cam_view;
    int cam_focal;
    int ir_focal;
} PTZStatus;

typedef struct {
    float day_zoom;
    float thermal_zoom;
    float day_fov;
    float thermal_fov;
    int day_focus;
    int thermal_focus;
} CameraStatus;

typedef struct {
    int status;
    int result;
    float distance1;
    float distance2;
} LaserRangingResult;

typedef struct {
    int pan_speed;
    int tilt_speed;
    int focus_speed;
    int pan_speed_min;
    int pan_speed_max;
    int tilt_speed_min;
    int tilt_speed_max;
    int focus_speed_min;
    int focus_speed_max;
} PTZControlParams;

typedef struct {
    int mode;
    int palette;
    int brightness;
    int contrast;
} ThermalImageSettings;

// Connection and Authentication Functions
/**
 * Initialize IPC handle with default values
 * @param handle Pointer to IPCHandle structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_init_handle(IPCHandle* handle);

/**
 * Connect to camera and authenticate
 * @param handle Pointer to IPCHandle structure
 * @param config Connection configuration
 * @return IPC_SUCCESS on success, error code on failure
 */

int ipc_connect(IPCHandle* handle);

int ipc_connect_and_authenticate(IPCHandle* handle, const IPCConnectionConfig* config);

/**
 * Disconnect from camera
 * @param handle Pointer to IPCHandle structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_disconnect(IPCHandle* handle);

/**
 * Check if connection is alive
 * @param handle Pointer to IPCHandle structure
 * @return true if connected, false otherwise
 */
bool ipc_is_connected(const IPCHandle* handle);

// Stabilization Control Functions
/**
 * Enable or disable pan motor stabilization
 * @param handle Pointer to IPCHandle structure
 * @param enable true to enable, false to disable
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_pan_stabilization(IPCHandle* handle, bool enable);

/**
 * Enable or disable tilt motor stabilization
 * @param handle Pointer to IPCHandle structure
 * @param enable true to enable, false to disable
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_tilt_stabilization(IPCHandle* handle, bool enable);

/**
 * Enable or disable both pan and tilt motor stabilization
 * @param handle Pointer to IPCHandle structure
 * @param enable true to enable, false to disable
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_stabilization(IPCHandle* handle, bool enable);

/**
 * Get current stabilization status for both motors
 * @param handle Pointer to IPCHandle structure
 * @param pan_enabled Pointer to store pan stabilization status (can be NULL)
 * @param tilt_enabled Pointer to store tilt stabilization status (can be NULL)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_stabilization_status(IPCHandle* handle, bool* pan_enabled, bool* tilt_enabled);

// Frame Capture Functions

/**
 * Start frame capture for specified channel
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel (CHANNEL_DAY or CHANNEL_THERMAL)
 * @param buffer_size Number of frames to buffer (1-10)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_start_frame_capture(IPCHandle* handle, int channel, int buffer_size);

/**
 * Stop frame capture for specified channel
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_stop_frame_capture(IPCHandle* handle, int channel);

/**
 * Check if frame capture is running
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @return true if capturing, false otherwise
 */
bool ipc_is_frame_capture_running(IPCHandle* handle, int channel);

/**
 * Get the latest captured frame (non-blocking)
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param frame Pointer to FrameData structure to fill
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_latest_frame(IPCHandle* handle, int channel, FrameData* frame);

/**
 * Copy latest frame data to user buffer
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param buffer User buffer to copy frame data
 * @param buffer_size Size of user buffer
 * @param copied_size Pointer to store actual copied size
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_copy_latest_frame(IPCHandle* handle, int channel, uint8_t* buffer, 
                         int buffer_size, int* copied_size);

/**
 * Release frame data (call after using frame from ipc_get_latest_frame)
 * @param frame Pointer to FrameData structure to release
 */
void ipc_release_frame(FrameData* frame);

/**
 * Get frame capture statistics
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param stats Pointer to FrameCaptureStats structure to fill
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_frame_capture_stats(IPCHandle* handle, int channel, FrameCaptureStats* stats);

/**
 * Set frame capture format
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param format Desired frame format
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_frame_format(IPCHandle* handle, int channel, FrameFormat format);

// PTZ Movement Functions
/**
 * Move camera in specified direction
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel (CHANNEL_THERMAL or CHANNEL_DAY)
 * @param direction Movement direction (MOVE_UP, MOVE_DOWN, etc.)
 * @param speed Movement speed (1-10)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_ptz_move(IPCHandle* handle, int channel, int direction, int speed);

/**
 * Stop all PTZ movement
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_ptz_stop(IPCHandle* handle, int channel);

/**
 * Set absolute PTZ position
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param speed Movement speed
 * @param pan Pan position
 * @param tilt Tilt position
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_ptz_set_position(IPCHandle* handle, int channel, int speed, int pan, int tilt);

/**
 * Set pan speed
 * @param handle Pointer to IPCHandle structure
 * @param speed Pan speed (1-10)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_ptz_set_pan_speed(IPCHandle* handle, int speed);

/**
 * Set tilt speed
 * @param handle Pointer to IPCHandle structure
 * @param speed Tilt speed (1-10)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_ptz_set_tilt_speed(IPCHandle* handle, int speed);

// Zoom and Focus Functions
/**
 * Control zoom
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param direction Zoom direction (ZOOM_IN, ZOOM_OUT, ZOOM_STOP)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_zoom_control(IPCHandle* handle, int channel, int direction);

/**
 * Set specific zoom value
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param zoom_value Zoom value
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_zoom_set_value(IPCHandle* handle, int channel, int zoom_value);

/**
 * Control focus
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param direction Focus direction (FOCUS_NEAR, FOCUS_FAR, FOCUS_STOP, FOCUS_AUTO)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_focus_control(IPCHandle* handle, int channel, int direction);

/**
 * Set specific focus value
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param focus_value Focus value
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_focus_set_value(IPCHandle* handle, int channel, int focus_value);

/**
 * Control iris
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param direction Iris direction (IRIS_OPEN, IRIS_CLOSE, IRIS_STOP)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_iris_control(IPCHandle* handle, int channel, int direction);

// Field of View Functions
/**
 * Get field of view for specified channel
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param fov Pointer to store FOV value
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_fov(IPCHandle* handle, int channel, float* fov);

/**
 * Set field of view for specified channel
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param fov_value FOV value to set
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_fov(IPCHandle* handle, int channel, int fov_value);

// Camera Status and Information Functions
/**
 * Get PTZ status
 * @param handle Pointer to IPCHandle structure
 * @param status Pointer to PTZStatus structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_ptz_status(IPCHandle* handle, PTZStatus* status);

/**
 * Get camera status (zoom, focus, etc.)
 * @param handle Pointer to IPCHandle structure
 * @param status Pointer to CameraStatus structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_camera_status(IPCHandle* handle, CameraStatus* status);

/**
 * Get PTZ control parameters
 * @param handle Pointer to IPCHandle structure
 * @param params Pointer to PTZControlParams structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_ptz_control_params(IPCHandle* handle, PTZControlParams* params);

/**
 * Get day camera focal information
 * @param handle Pointer to IPCHandle structure
 * @param min_focal Pointer to store minimum focal value
 * @param max_focal Pointer to store maximum focal value
 * @param cur_focal Pointer to store current focal value
 * @param cur_zoom Pointer to store current zoom value
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_day_focal_info(IPCHandle* handle, float* min_focal, float* max_focal, 
                          float* cur_focal, float* cur_zoom);

/**
 * Get thermal camera zoom information
 * @param handle Pointer to IPCHandle structure
 * @param max_zoom Pointer to store maximum zoom value
 * @param cur_zoom Pointer to store current zoom value
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_thermal_zoom_info(IPCHandle* handle, float* max_zoom, float* cur_zoom);

// Laser Ranging Functions
/**
 * Perform laser ranging
 * @param handle Pointer to IPCHandle structure
 * @param action Ranging action (LASER_SINGLE_RANGING, LASER_MULTI_RANGING, LASER_STOP_RANGING)
 * @param duration Duration in seconds (for multi ranging)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_laser_ranging(IPCHandle* handle, int action, int duration);

/**
 * Get laser ranging result (call after ranging operation)
 * @param handle Pointer to IPCHandle structure
 * @param result Pointer to LaserRangingResult structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_laser_ranging_result(IPCHandle* handle, LaserRangingResult* result);

// Thermal Camera Functions
/**
 * Set thermal camera palette
 * @param handle Pointer to IPCHandle structure
 * @param palette Palette type (THERMAL_PALETTE_WHITE_HOT, THERMAL_PALETTE_BLACK_HOT)
 * @return IPC_SUCCESS on success, error code on failure
 */

int ipc_laser_ranging_with_result(IPCHandle* handle, int action, LaserRangingResult* result);

int ipc_set_thermal_palette(IPCHandle* handle, int palette);

/**
 * Get thermal image settings
 * @param handle Pointer to IPCHandle structure
 * @param settings Pointer to ThermalImageSettings structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_get_thermal_settings(IPCHandle* handle, ThermalImageSettings* settings);

/**
 * Set thermal camera power
 * @param handle Pointer to IPCHandle structure
 * @param power_on Power state (true = on, false = off)
 * @param hour Schedule hour (0-23)
 * @param minute Schedule minute (0-59)
 * @return IPC_SUCCESS on success, error code on failure
 */
//int ipc_set_thermal_power(IPCHandle* handle, bool power_on);
int ipc_set_thermal_power(IPCHandle* handle, bool power_on, int hour, int minute);

// Snapshot Functions
/**
 * Take snapshot
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel
 * @param filename Output filename (optional, can be NULL)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_take_snapshot(IPCHandle* handle, int channel, const char* filename);

// RTSP Functions
/**
 * Build RTSP URL for camera stream
 * @param ip_address Camera IP address
 * @param username Username
 * @param password Password
 * @param channel Channel number
 * @param stream Stream number
 * @param url_buffer Buffer to store the URL
 * @param buffer_size Size of the buffer
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_build_rtsp_url(const char* ip_address, const char* username, const char* password,
                      int channel, int stream, char* url_buffer, int buffer_size);

// Utility Functions
/**
 * Set receive timeout for socket operations
 * @param handle Pointer to IPCHandle structure
 * @param timeout_ms Timeout in milliseconds
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_timeout(IPCHandle* handle, int timeout_ms);

/**
 * Send heartbeat to keep connection alive
 * @param handle Pointer to IPCHandle structure
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_send_heartbeat(IPCHandle* handle);

/**
 * Get last error message
 * @return Pointer to error message string
 */
const char* ipc_get_last_error(void);

// Callback function types for asynchronous operations
typedef void (*ipc_message_callback_t)(const char* message, void* user_data);
typedef void (*ipc_ptz_status_callback_t)(const PTZStatus* status, void* user_data);
typedef void (*ipc_laser_result_callback_t)(const LaserRangingResult* result, void* user_data);

/**
 * Set callback for receiving messages
 * @param handle Pointer to IPCHandle structure
 * @param callback Callback function
 * @param user_data User data to pass to callback
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_message_callback(IPCHandle* handle, ipc_message_callback_t callback, void* user_data);

/**
 * Set callback for PTZ status updates
 * @param handle Pointer to IPCHandle structure
 * @param callback Callback function
 * @param user_data User data to pass to callback
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_ptz_status_callback(IPCHandle* handle, ipc_ptz_status_callback_t callback, void* user_data);

/**
 * Set callback for laser ranging results
 * @param handle Pointer to IPCHandle structure
 * @param callback Callback function
 * @param user_data User data to pass to callback
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_laser_result_callback(IPCHandle* handle, ipc_laser_result_callback_t callback, void* user_data);

// Crosshair control function
/**
 * Enable or disable crosshair overlay
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel (0 for day camera, 1 for thermal)
 * @param enable true to enable crosshair, false to disable
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_crosshair(IPCHandle* handle, int channel, bool enable);

/**
 * Enable or disable digital zoom
 * @param handle Pointer to IPCHandle structure
 * @param channel Camera channel (CHANNEL_DAY or CHANNEL_THERMAL)
 * @param enable true to enable digital zoom, false to disable
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_set_digital_zoom(IPCHandle* handle, int channel, bool enable);

// Add this function declaration to your ipc_camera_control.h

/**
 * Set horizontal stabilization zero point
 * @param handle Pointer to IPCHandle structure
 * @param zeroHNum Horizontal zero value (-32767 to 32767)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_ptz_set_stable_zero_hor(IPCHandle* handle, int zeroHNum);

// Add this function declaration to your ipc_camera_control.h

/**
 * Set vertical stabilization zero point
 * @param handle Pointer to IPCHandle structure
 * @param zeroVNum Vertical zero value (-32767 to 32767)
 * @return IPC_SUCCESS on success, error code on failure
 */
int ipc_ptz_set_stable_zero_ver(IPCHandle* handle, int zeroVNum);

#ifdef __cplusplus
}
#endif

#endif // IPC_CAMERA_CONTROL_H