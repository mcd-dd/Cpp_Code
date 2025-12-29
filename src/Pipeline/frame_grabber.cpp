#include "frame_grabber.h"

FrameGrabber::FrameGrabber(std::string device, IPCHandle &handle) //, pthread_t thFrameGrabber_p, MessageQueue<cv::Mat> in_queue_p, IPCHandle handle_p) //, IPCHandle &handle)
{

    pthread_mutex_init(&framegrabmutex, nullptr);
    pthread_cond_init(&_fg_cond, nullptr);

    if (camera_type == 2 && cam_file_option == 1)
    {

        //==================================================================
        // 3. FRAME CAPTURE DEMONSTRATION
        //==================================================================
        printf("3. Frame Capture Demonstration:\n");
        printf("================================\n");

        // Choose which channel to capture from
        int capture_channel = camera_channel; // Change to CHANNEL_THERMAL for thermal camera
        const char *channel_name = (capture_channel == CHANNEL_DAY) ? "Day Camera" : "Thermal Camera";

        printf("Starting frame capture from %s...\n", channel_name);

        // Set frame format (optional - RGB24 is good for saving/processing)
        int result = ipc_set_frame_format(&handle, capture_channel, FRAME_FORMAT_BGR24);
        printf("ipc_set_frame_format() = %d\n", result);

        // Start frame capture with buffer size of 5 frames
        int buffer_size = 5;
        result = ipc_start_frame_capture(&handle, capture_channel, buffer_size);
        printf("ipc_start_frame_capture(&handle, %d, %d) = %d\n", capture_channel, buffer_size, result);

        if (result != IPC_SUCCESS)
        {
            printf("❌ Failed to start frame capture: %s\n", ipc_get_last_error());
            printf("Note: Frame capture requires FFmpeg libraries during compilation\n");
            // goto cleanup;
        }

        printf("✅ Frame capture started successfully!\n");
        printf("📹 Capturing frames for 10 seconds...\n\n");

        // Wait a moment for capture to initialize
        sleep(10);

        // Check if capture is running
        if (!ipc_is_frame_capture_running(&handle, capture_channel))
        {
            printf("❌ Frame capture is not running!\n");
            // goto cleanup;
        }

        FrameData main_cam_frame;
        result = ipc_get_latest_frame(&handle, capture_channel, &main_cam_frame);
        if (result == IPC_SUCCESS)
        {
            printf("Frame captured");
        }
        else
        {
            printf("Frame not captured %d", result);
        }

        if (dual_channel)
        {

            // Start frame capture with buffer size of 5 frames
            buffer_size = 5;
            result = ipc_start_frame_capture(&handle, CHANNEL_THERMAL, buffer_size);
            printf("ipc_start_frame_capture(&handle, %d, %d) = %d\n", CHANNEL_THERMAL, buffer_size, result);

            if (result != IPC_SUCCESS)
            {
                printf("❌ Failed to start frame capture: %s\n", ipc_get_last_error());
                printf("Note: Frame capture requires FFmpeg libraries during compilation\n");
                // goto cleanup;
            }

            printf("✅ Frame capture started successfully!\n");
            printf("📹 Capturing frames for 10 seconds...\n\n");

            // Wait a moment for capture to initialize
            sleep(10);

            // Check if capture is running
            if (!ipc_is_frame_capture_running(&handle, CHANNEL_THERMAL))
            {
                printf("❌ Frame capture is not running!\n");
                // goto cleanup;
            }

            FrameData main_cam_thermal_frame;
            result = ipc_get_latest_frame(&handle, CHANNEL_THERMAL, &main_cam_thermal_frame);
            if (result == IPC_SUCCESS)
            {
                printf("Frame captured");
            }
            else
            {
                printf("Frame not captured %d", result);
            }

            result = ipc_set_thermal_palette(&handle, THERMAL_PALETTE_WHITE_HOT);

            if (result != IPC_SUCCESS)
            {
                printf("❌ Failed to start frame capture: %s\n", ipc_get_last_error());
                printf("Note: Frame capture requires FFmpeg libraries during compilation\n");
                // goto cleanup;
            }
        }
    }
    else
    {
        // // Make unique pointer using filename
        _vcap = std::make_unique<cv::VideoCapture>(device);

        if (!_vcap->isOpened())
        {
            std::cout << "Error: not able to open Camera/Video File/ Video File not Found" << std::endl;
            running = false;
            exit(-1);
        }
        else
        {
            // Load frame Rate of the video
            _frameRate = _vcap->get(cv::CAP_PROP_FPS);

            // Load video file codec format
            _fourCC = _vcap->get(cv::CAP_PROP_FOURCC);

            // Load frame size of the video
            _frameSize = cv::Size(_vcap->get(cv::CAP_PROP_FRAME_WIDTH), _vcap->get(cv::CAP_PROP_FRAME_HEIGHT));

            // Load number of frames in video
            _numFrames = _vcap->get(cv::CAP_PROP_FRAME_COUNT);
        }
    }
}

FrameGrabber::FrameGrabber(std::string device) //, pthread_t thFrameGrabber_p, MessageQueue<cv::Mat> in_queue_p, IPCHandle handle_p) //, IPCHandle &handle)
{

    pthread_mutex_init(&framegrabmutex, nullptr);
    pthread_cond_init(&_fg_cond, nullptr);
    _vcap = std::make_unique<cv::VideoCapture>(device);

    if (!_vcap->isOpened())
    {
        std::cout << "Error: not able to open Camera/Video File/ Video File not Found" << std::endl;
        running = false;
        exit(-1);
    }
    else
    {
        // Load frame Rate of the video
        _frameRate = _vcap->get(cv::CAP_PROP_FPS);

        // Load video file codec format
        _fourCC = _vcap->get(cv::CAP_PROP_FOURCC);

        // Load frame size of the video
        _frameSize = cv::Size(_vcap->get(cv::CAP_PROP_FRAME_WIDTH), _vcap->get(cv::CAP_PROP_FRAME_HEIGHT));

        // Load number of frames in video
        _numFrames = _vcap->get(cv::CAP_PROP_FRAME_COUNT);
    }
}

FrameGrabber::~FrameGrabber()
{
    pthread_mutex_destroy(&framegrabmutex);
    pthread_cond_destroy(&_fg_cond);

    if (camera_type == 2 && cam_file_option == 1)
    {
    }
    else
    {
        // Release the video capture object
        _vcap->release();
    }
}

void FrameGrabber::set_camerahandle(IPCHandle &handle)
{
    camerahandle = handle;
}

void FrameGrabber::grabFramesFromVideo(MessageQueue<cv::Mat> &msgq, IPCHandle &handle)
{
    try
    {
        int count;
        cv::Mat frame;
        cv::Mat img, thermal_img;

        FrameData main_cam_frame, main_cam_thermal_frame;
        int capture_channel = camera_channel;
        std::cout << "Starting Frame Grab Thread" << std::endl;
        while (running)
        {
            if (cam_file_option == 1 && camera_type == 2)
            {
                if (ipc_is_connected(&handle))
                {
                    int result = ipc_get_latest_frame(&handle, capture_channel, &main_cam_frame);
                    if (result == IPC_SUCCESS)
                    {
                        if (!main_cam_frame.is_valid || !main_cam_frame.data)
                        {
                            std::cerr << "Invalid frame!" << std::endl;
                            // return;
                        }
                        else
                        {
                            switch (main_cam_frame.format)
                            {
                            case FRAME_FORMAT_BGR24:
                            {
                                img = cv::Mat(main_cam_frame.height, main_cam_frame.width, CV_8UC3, main_cam_frame.data);
                                cv::resize(img, img, cv::Size(HEIGHT, WIDTH), 0, 0);
                                cv::cvtColor(img, img, cv::COLOR_BGR2RGB);
                                break;
                            }

                            case FRAME_FORMAT_RGB24:
                            {
                                // printf("handle is connected \n");
                                // printf("frame format rgb24 \n");
                                cv::Mat temp(main_cam_frame.height, main_cam_frame.width, CV_8UC3, main_cam_frame.data);
                                cv::cvtColor(temp, img, cv::COLOR_RGB2BGR); // Convert for display
                                cv::resize(img, img, cv::Size(HEIGHT, WIDTH), 0, 0);

                                break;
                            }

                            case FRAME_FORMAT_GRAY8:
                            {
                                img = cv::Mat(main_cam_frame.height, main_cam_frame.width, CV_8UC1, main_cam_frame.data);
                                break;
                            }

                            case FRAME_FORMAT_YUV420P:
                            {
                                // Create YUV image with Y plane, followed by U and V
                                cv::Mat yuv(main_cam_frame.height + main_cam_frame.height / 2, main_cam_frame.width, CV_8UC1, main_cam_frame.data);
                                cv::cvtColor(yuv, img, cv::COLOR_YUV2BGR_I420); // I420 == YUV420P
                                break;
                            }

                            default:
                            {
                                std::cerr << "Unsupported format!" << std::endl;
                                // return;
                            }
                            }
                        }
                        ipc_release_frame(&main_cam_frame);
                    }

                    if (dual_channel)
                    {
                        int thermal_result = ipc_get_latest_frame(&handle, CHANNEL_THERMAL, &main_cam_thermal_frame);

                        if (result == IPC_SUCCESS)
                        {
                            thermal_img = cv::Mat(main_cam_thermal_frame.height, main_cam_thermal_frame.width, CV_8UC3, main_cam_thermal_frame.data);
                            cv::resize(thermal_img, thermal_img, cv::Size(HEIGHT, WIDTH), 0, 0);
                        }

                        ipc_release_frame(&main_cam_frame);
                    }
                }
                else
                {
                    printf("handle is disconnected \n");
                }
            }
            else
            {
                if (_vcap->read(frame))
                {
                    process_time = std::chrono::steady_clock::now();
                    cv::resize(frame, img, cv::Size(HEIGHT, WIDTH), 0, 0);
                }
            }

            pthread_mutex_lock(&framegrabmutex);

            // Drop old frame(s)
            while (!msgq.is_empty())
            {
                msgq.receive(); // remove and discard
            }
            if (camera_channel == CHANNEL_DAY)
            {
                process_time = std::chrono::steady_clock::now();

                msgq.send(std::move(img));
                // latestFrame = img.clone();
            }
            else if (camera_channel == CHANNEL_THERMAL)
            {
                process_time = std::chrono::steady_clock::now();
                msgq.send(std::move(thermal_img));
                // latestFrame = thermal_img.clone();
            }
            pthread_cond_signal(&_fg_cond);
            pthread_mutex_unlock(&framegrabmutex);

            usleep(30000);
        }
    }
    catch (...)
    {
        cout << "Frame Grabber.\n";
        // Log exception
        // Fallback operation
    }
}

void FrameGrabber::heartbeat(IPCHandle &handle)
{
    std::cout << "Starting Heart beat Thread" << std::endl;
    while (running)
    {
        if (cam_file_option == 1 and camera_type == 2)
        {
            if (ipc_is_connected(&handle))
            {
                printf("Sending heartbeat:\n");
                printf("------------------\n");
                int result = ipc_send_heartbeat(&handle);
                printf("ipc_send_heartbeat(&handle) = %d\n", result);
                printf("\n");
            }
        }
        usleep(1000000);
    }
}