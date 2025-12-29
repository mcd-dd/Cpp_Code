#include <iostream>
#include <future>
#include <atomic>
#include <chrono>
#include <future>
#include <string>

#include "frame_grabber.h"
#include "message_queue.h"
#include "frame_writer.h"
#include "object_tracker.h"
#include "tracking_msg.h"
#include "../../include/Hardware/Joystick.h"
#include "../../include/Hardware/Drivers/Serial.h"
#include "lock_target.h"
#include "predict_target.h"
#include "../../include/Hardware/Frames/FCS_Frame.h"
// #include "../include/INIReader.h"
// #include "../include/Config.h"
// #include "../../include/Hardware/Frames/HMI_Frame.h"

#include <libavcodec/avcodec.h>
#include "frame_gstreamer.h"
// #include "engine.h"
#include "../include/Hardware/Drivers/Ethernet.h"

#include "../include/yolo_v8_tensorrt_detector.h"
// #include "../include/yolo_v8_tensorrt_detector_2.h"

#include "../include/HMI.h"
// #include <json/json.h>

// #include "../include/mylib.h"

#include "../include/ipc_camera_control.h"
#include "../include/pthread_wrapper.h"

#include "../include/ini_config.h"

#include "../include/Hardware/Frames/HMI_Frame.h"