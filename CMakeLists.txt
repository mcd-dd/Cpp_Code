cmake_minimum_required(VERSION 3.10.2)
project(ObjectDetectionAndTracking LANGUAGES CXX)

# Use modern C++
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Compile flags
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3 -march=native -funroll-loops -pthread -g -DFFMPEG=1 -DWITH_OPENCL=1")

# Eigen optimization
add_definitions(-DEIGEN_VECTORIZE -DEIGEN_NO_DEBUG)

# OpenCV
set(OpenCV_DIR "/home/mcd/build")
find_package(OpenCV 4.1 REQUIRED)

# Eigen
find_package(Eigen3 REQUIRED)

# YAML
find_package(yaml-cpp REQUIRED)

# JSON
find_package(jsoncpp CONFIG REQUIRED)

# ZLIB
find_package(ZLIB REQUIRED)

# OpenSSL
find_package(OpenSSL REQUIRED)

# GStreamer + GTK
find_package(PkgConfig REQUIRED)
pkg_check_modules(GSTLIBS REQUIRED
    gobject-2.0
    glib-2.0
    gstreamer-sdp-1.0
    gstreamer-pbutils-1.0
    gstreamer-check-1.0
)
pkg_check_modules(GTK3 REQUIRED IMPORTED_TARGET gtk+-3.0)
pkg_search_module(GST REQUIRED IMPORTED_TARGET gstreamer-1.0>=1.4)
pkg_search_module(GST_SDP REQUIRED IMPORTED_TARGET gstreamer-sdp-1.0>=1.4)
pkg_search_module(GST_APP REQUIRED IMPORTED_TARGET gstreamer-app-1.0>=1.4)
pkg_search_module(GST_VIDEO REQUIRED IMPORTED_TARGET gstreamer-video-1.0>=1.4)

# CUDA (optional)
option(USE_CUDA "Enable CUDA support" ON)
if(NOT APPLE AND USE_CUDA)
    find_package(CUDA REQUIRED)
    include_directories(${CUDA_INCLUDE_DIRS})
    add_definitions(-DUSE_CUDA)
else()
    set(USE_CUDA OFF)
endif()

# OpenMP (optional)
find_package(OpenMP)

# Include directories
include_directories(
    include
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/include/Detector
    ${PROJECT_SOURCE_DIR}/include/Tracker
    ${PROJECT_SOURCE_DIR}/include/Hardware/Drivers
    ${PROJECT_SOURCE_DIR}/include/Hardware/Frames
    ${PROJECT_SOURCE_DIR}/include/Hardware
    ${ONNXRUNTIME_ROOT}/include
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

# Executable
add_executable(detect_and_track
    src/main.cpp
    src/global.cpp
    src/pthread_wrapper.tpp
    
    #Pipeline
    src/Pipeline/frame_grabber.cpp 
    src/Pipeline/yolo_v8_tensorrt_detector.cpp
    src/Pipeline/object_tracker.cpp
    src/Pipeline/lock_target.cpp
    src/Pipeline/predict_target.cpp
    src/Pipeline/frame_writer.cpp

    #Tracker
    src/Tracker/kalman_filter_imm.cpp
    src/Tracker/kalman_track_imm.cpp
    src/Tracker/tracker.cpp                           
    src/Tracker/TrapezoidalProfile.cpp   

    #Detection
    src/Detection_Driver/engine_2.cpp
    src/Detection_Driver/yolo_v8_tensorrt.cpp    

    #Driver
    src/Hardware/Drivers/Ethernet.cpp
    src/Hardware/Drivers/Serial.cpp
    src/Hardware/Joystick.cpp

    #Frames
    src/Hardware/Frames/FCS_Frame.cpp
    src/Hardware/Frames/HMI_Frame.cpp
    
    #Socket HMI
    src/Hardware/Drivers/HMI.cpp

    #Config
    src/Config/INIReader.cpp
    src/Config/Config.cpp
    src/Config/ini_config.cpp
)

# Libraries (all in KEYWORD form for consistency)
target_link_libraries(detect_and_track
    PRIVATE
        yaml-cpp
        jsoncpp_lib
        ZLIB::ZLIB
        OpenSSL::Crypto
        stdc++fs
        ${OpenCV_LIBRARIES}
        Eigen3::Eigen
        PkgConfig::GTK3
        PkgConfig::GST
        PkgConfig::GST_SDP
        PkgConfig::GST_APP
        PkgConfig::GST_VIDEO
        /usr/lib/x86_64-linux-gnu/libnvinfer.so
        /usr/lib/x86_64-linux-gnu/libnvinfer_plugin.so
        /usr/lib/x86_64-linux-gnu/libnvinfer_dispatch.so
        /usr/lib/x86_64-linux-gnu/libnvinfer_lean.so
        /usr/lib/x86_64-linux-gnu/libnvonnxparser.so
        ${PROJECT_SOURCE_DIR}/library/libipc_camera_control.so
)

# Link CUDA if enabled
if(USE_CUDA)
    target_link_libraries(detect_and_track PRIVATE ${CUDA_LIBRARIES})
endif()

# Link OpenMP if found
if(OpenMP_CXX_FOUND)
    target_link_libraries(detect_and_track PRIVATE OpenMP::OpenMP_CXX)
endif()
