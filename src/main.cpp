#include "main.h"

int create_hmi_socket(int &HMI_server_socket, int &HMI_server_socket_2)
{
    try
    {
        // Create socket for sending Frame on 8000 port
        sockaddr_in sendSockAddr;

        struct hostent *host = gethostbyname("127.0.0.1");
        bzero((char *)&sendSockAddr, sizeof(sendSockAddr));
        sendSockAddr.sin_family = AF_INET;
        sendSockAddr.sin_addr.s_addr =
            inet_addr(inet_ntoa(*(struct in_addr *)*host->h_addr_list));
        sendSockAddr.sin_port = htons(HMI_Socket_1);

        HMI_server_socket = socket(AF_INET, SOCK_STREAM, 0);
        if (HMI_server_socket < 0)
        {
            cerr << "Failed to create socket." << endl;
            return -1;
        }

        if (connect(HMI_server_socket, (sockaddr *)&sendSockAddr, sizeof(sendSockAddr)) < 0)
        {
            std::cerr << "Connection 1 failed." << std::endl;
            close(HMI_server_socket);
            // WSACleanup();
            return -1;
        }

        // Create socket for recieving commands on 8001 port
        sockaddr_in sendSockAddr1;

        struct hostent *host1 = gethostbyname("127.0.0.1");
        bzero((char *)&sendSockAddr1, sizeof(sendSockAddr1));
        sendSockAddr1.sin_family = AF_INET;
        sendSockAddr1.sin_addr.s_addr =
            inet_addr(inet_ntoa(*(struct in_addr *)*host1->h_addr_list));
        sendSockAddr1.sin_port = htons(HMI_Socket_2);
        HMI_server_socket_2 = socket(AF_INET, SOCK_STREAM, 0);

        if (connect(HMI_server_socket_2, (sockaddr *)&sendSockAddr1, sizeof(sendSockAddr1)) < 0)
        {
            std::cerr << "Connection 2 failed." << std::endl;
            close(HMI_server_socket_2);
            // WSACleanup();
            return -1;
        }

        return 1;
    }
    catch (...)
    {
        std::cerr << "[MAIN] Create HMI Socket Exception\n";
    }
}

int connect_camera(IPCHandle &handle)
{
    try
    {
        // if(!with_direct_api)
        // {
        //==================================================================
        // 1. CONNECT AND AUTHENTICATE
        //==================================================================
        printf("1. Connection and Authentication:\n");
        printf("---------------------------------\n");

        // Initialize handle
        int result = ipc_init_handle(&handle);
        printf("ipc_init_handle() = %d\n", result);

        // Connect and authenticate
        result = ipc_connect(&handle);
        printf("ipc_connect() = %d\n", result);
        if (result != IPC_SUCCESS)
        {
            printf("ERROR: %s\n", ipc_get_last_error());
            return 1;
        }

        printf("Connected: %s\n", ipc_is_connected(&handle) ? "YES" : "NO");
        printf("Token: %.24s\n\n", handle.token);

        // Set initial pan tilt position
        ipc_ptz_set_position(&handle, camera_channel, motor_speed, 0, 0);

        // Set initial zoom position
        ipc_zoom_set_value(&handle, camera_channel, _zoom_pos * 100);

        if (dual_channel)
        {
            // Set initial zoom position
            ipc_zoom_set_value(&handle, CHANNEL_THERMAL, _zoom_pos * 100);
        }

        return 1;
    }
    catch (const std::exception &e)
    {
        std::cerr << "[MAIN] Connect Camera Exception\n";
    }
}

int main()
{
    cv::namedWindow("display", cv::WINDOW_AUTOSIZE);

    INIHandler ini_cfg("../config/config.ini");

    IPCHandle handle;
    IPCConnectionConfig config;

    std::string coco = "../model/new.yaml";

    std::string class_names = "../model/classes_new.txt";

    std::string engine_file_path = "../model/yolov8n.engine";

    // load output video path
    std::string video_output1 = "../videos/project_detect.avi";
    std::string video_output2 = "../videos/project_track_and_detect.avi";

    int is_cuda = 1;

    std::string file_input = "../videos/jets.mp4";

    std::string FILE_pipeline = "filesrc location=" + file_input + " ! "
                                                                   "decodebin ! "
                                                                   "videoconvert ! "
                                                                   "video/x-raw,format=BGR ! "
                                                                   "appsink name=appsink";

    std::string sPipeline =
        "v4l2src device=/dev/video0 ! "
        "videoconvert ! "
        "video/x-raw,format=BGR,width=640,height=480 ! "
        "appsink name=camsink";

    std::string video_input;

    if (cam_file_option == 1)
    {
        if (camera_type == 1)
        {
            video_input = "rtsp://zenltd:zen@12345@192.168.1.64:554/ch0/stream0/"; // cameraindex;
        }
        else
        {
            if (connect_camera(std::ref(handle)))
            {
                printf("Could not connect to camera\n");
                return 1;
            }
        }
    }
    else if (cam_file_option == 2)
    {
        video_input = "../videos/drone_new.mp4";
    }

    // Yolo v8 onnx path
    std::string yolo_v8_onnx;

    if (use_yolov8_model)
    {
        yolo_v8_onnx = "../model/yolov8n.onnx"; //_seg_fp16.onnx";
    }
    else
    {
        yolo_v8_onnx = "../model/best.onnx";
    }

    // Config config_ini("../config/application.ini");

    // config_ini.read();

    // Initialize frame grabber object

    // FrameGrabber fg(video_input, std::ref(handle)); //, std::ref(handle));
    FrameGrabber fg("/dev/video0"); //, std::ref(handle));

    // 1st implementation
    YoloV8Config yoloconfig;
    YoloV8 *yolo_tensorrt_core = new YoloV8(yolo_v8_onnx, yoloconfig);
    YOLOV8TensorRTDetector yolov8tensorrtdetector;

    // Initialize object tracker object
    ObjectTracker trck;

    // Initialise Joystick
    Serial joystickser("/dev/ttyUSB3", 9600, SERIAL_DATABITS_8, SERIAL_PARITY_NONE, SERIAL_STOPBITS_1);

    Serial fcsser("/dev/ttyUSB4", 9600, SERIAL_DATABITS_8, SERIAL_PARITY_NONE, SERIAL_STOPBITS_1);

    Joystick js;

    LockTarget lock;
    PredictTarget pt;

    int HMI_server_socket;
    int HMI_server_socket_2;
    HMI hmi;


    if (with_hmi)
    {
        if (!create_hmi_socket(std::ref(HMI_server_socket), std::ref(HMI_server_socket_2)))
        {
            printf("Could not create HMI Socket\n");
            return 1;
        }
    }

    FCS_Frame fcsf;

    // Videowriter
    cv::VideoWriter writer;
    writer.open("appsrc ! videoconvert ! x264enc ! rtph264pay ! filesink location=../videos/output.mp4", cv::CAP_GSTREAMER, 0, 20, cv::Size(640, 480), true);
    if (!writer.isOpened())
    {
        printf("Error opening Videowriter\n");
        // exit(1);
    }
    else
    {
        printf("Videowriter successfully opened\n");
    }

    Ethernet eth("127.0.0.1", 8000);

    // Initialize the input and output message queue
    MessageQueue<cv::Mat> in_queue;
    MessageQueue<cv::Mat> out_queue;

    printf("##########################################################################################\n");
    printf("##########################################################################################\n");
    printf("Welcome to Visual Servo Control Software\n");
    printf("##########################################################################################\n");
    printf("##########################################################################################\n");

    // Initialize the tracking message queue
    MessageQueue<TrackingMsg> track_queue;
    MessageQueue<LockTargetMsg> joystick_target_track_queue;
    MessageQueue<LockTargetMsg> lock_target_track_queue;
    MessageQueue<LockTargetMsg> jpredict_target_track_queue;
    MessageQueue<PredictTargetMsg> predict_target_queue;

    // Initialize the frame writer object
    CustomFrameWriter fw; //(video_output2, fg.getNumberOfFrames(), fg.getFrameRate(), fg.getFrameSize());

    pthread_t thHeartbeat, thFrameGrabber, thOYolov8tensorrtbjectDetector, thObjectTrack, thLockTargetCam, thFCSControl, thAutoTargetTracking, thPredictTarget, thDisplayFrame;

    pthread_t thReadFCS, thReadJoystickCmd, thPTUCmd, thReadFOVZoom;

    pthread_t thFireLRF, thReadLRF, thRecieveHMICmdConfig, thRecieveHMIConfig, thReadINI, thSendFCSHMI;

    int rc;

    if (cam_file_option == 1)
    {
        // Hearbeat Thread
        rc = pthread_create_member(&thHeartbeat, &fg, &FrameGrabber::heartbeat, std::ref(handle));
        if (rc)
        {
            std::cerr << "heartbeat pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }
    }

    // Frame Grabber Thread
    rc = pthread_create_member(&thFrameGrabber, &fg, &FrameGrabber::grabFramesFromVideo, std::ref(in_queue), std::ref(handle));
    if (rc)
    {
        std::cerr << "frame grabber pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    // Yolov8 Tensor RT Thread
    rc = pthread_create_member(&thOYolov8tensorrtbjectDetector, &yolov8tensorrtdetector, &YOLOV8TensorRTDetector::detectObjectInQueueAndTrack, std::ref(yolo_tensorrt_core), std::ref(in_queue), std::ref(track_queue));
    if (rc)
    {
        std::cerr << "yolo v8 tensor rt pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    // Object Tracker Thread
    rc = pthread_create_member(&thObjectTrack, &trck, &ObjectTracker::trackObjectInQueue, std::ref(track_queue), std::ref(lock_target_track_queue)); //, std::ref(handle));
    if (rc)
    {
        std::cerr << "tracking object pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    // Lock Target Thread
    rc = pthread_create_member(&thLockTargetCam, &lock, &LockTarget::LockTargetThread, std::ref(predict_target_queue), std::ref(lock_target_track_queue));
    if (rc)
    {
        std::cerr << "lock target pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    // Auto Target Tracking Thread
    rc = pthread_create_member(&thAutoTargetTracking, &lock, &LockTarget::auto_target_tracking, std::ref(handle));
    if (rc)
    {
        std::cerr << "lock target pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    if (with_fcs)
    {
        // FCS Control Thread
        rc = pthread_create_member(&thFCSControl, &lock, &LockTarget::FCSControlThread, fcsf, std::ref(fcsser));
        if (rc)
        {
            std::cerr << "lock target pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }

        // Read FCS Thread
        rc = pthread_create_member(&thReadFCS, &pt, &PredictTarget::ReadFCS, std::ref(fcsser));

        if (rc)
        {
            std::cerr << "read fcs pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }
    }

    // Predict Thread
    rc = pthread_create_member(&thPredictTarget, &pt, &PredictTarget::PredictionThread, std::ref(out_queue), std::ref(predict_target_queue), std::ref(handle));
    if (rc)
    {
        std::cerr << "predict target pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    // Display Frame or Send HMI Thread
    rc = pthread_create_member(&thDisplayFrame, &fw, &CustomFrameWriter::writeFramesFromQueueToVideo, std::ref(out_queue), writer, js, HMI_server_socket, std::ref(handle));
    if (rc)
    {
        std::cerr << "display frames pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    // Read Joystick Thread
    rc = pthread_create_member(&thReadJoystickCmd, &js, &Joystick::ReadJoystickCmd,  fcsf, std::ref(joystickser), std::ref(handle), std::ref(fcsser));
    if (rc)
    {
        std::cerr << "read joystick pthread_create failed: " << strerror(rc) << "\n";
        return 1;
    }

    // Read PTU Pos and FOV Thread
    if (cam_file_option == 1)
    {
        rc = pthread_create_member(&thPTUCmd, &lock, &LockTarget::PTUCmd, std::ref(handle));
        if (rc)
        {
            std::cerr << "read PTU cmd pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }

        rc = pthread_create_member(&thReadFOVZoom, &lock, &LockTarget::ReadFOVZoom, std::ref(handle));
        if (rc)
        {
            std::cerr << "read FOV Zoom cmd pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }
    }

    // Fire and Read LRF Thread
    if (cam_file_option == 1 && lrf_use)
    {
        rc = pthread_create_member(&thFireLRF, &pt, &PredictTarget::FireLRF, std::ref(handle));
        if (rc)
        {
            std::cerr << "fire lrf pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }

        rc = pthread_create_member(&thReadLRF, &pt, &PredictTarget::ReadLRF, std::ref(handle));

        if (rc)
        {
            std::cerr << "read lrf pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }
    }

    // HMI Threads
    if (with_hmi)
    {
        HMIPacket hmiPacket(1U);

    
        // HMI Thread
        rc = pthread_create_member(&thRecieveHMICmdConfig, &hmi, &HMI::recieve_hmi_command_config, HMI_server_socket_2, js, ini_cfg);
        if (rc)
        {
            std::cerr << "recieve hmi cmd pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }

        // rc = pthread_create_member(&thReadINI, &hmi, &HMI::config_update_thread, ini_cfg);
        // if (rc)
        // {
        //     std::cerr << "recieve hmi cmd pthread_create failed: " << strerror(rc) << "\n";
        //     return 1;
        // }

        rc = pthread_create_member(&thSendFCSHMI, &hmi, &HMI::sendFcsAnglesThread, hmiPacket, std::ref(HMI_server_socket));
        if (rc)
        {
            std::cerr << "send fcs angles pthread_create failed: " << strerror(rc) << "\n";
            return 1;
        }
    }

    if (cam_file_option == 1)
    {
        pthread_join(thHeartbeat, nullptr);
    }

    pthread_join(thFrameGrabber, nullptr);

    pthread_join(thOYolov8tensorrtbjectDetector, nullptr);

    pthread_join(thObjectTrack, nullptr);

    pthread_join(thLockTargetCam, nullptr);

    pthread_join(thPredictTarget, nullptr);

    pthread_join(thDisplayFrame, nullptr);

    if (with_fcs)
    {
        pthread_join(thFCSControl, nullptr);

        pthread_join(thReadFCS, nullptr);
    }

    if (cam_file_option == 1)
    {
        pthread_join(thPTUCmd, nullptr);

        pthread_join(thReadFOVZoom, nullptr);
    }

    if (cam_file_option == 1 && lrf_use)
    {
        pthread_join(thFireLRF, nullptr);

        pthread_join(thReadLRF, nullptr);
    }

    if (with_hmi)
    {
        pthread_join(thRecieveHMICmdConfig, nullptr);

        // pthread_join(thReadINI, nullptr);

        pthread_join(thSendFCSHMI, nullptr);
    }

    cv::destroyAllWindows();

    std::cout << "-------  Done !!  -------" << "\n";

    return 0;
}
