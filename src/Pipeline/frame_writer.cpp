#include "frame_writer.h"

CustomFrameWriter::CustomFrameWriter(std::string out_filename, int numFrames, double frameRate, cv::Size frameSize)
{
    //_numFrames = 1;
    // int frameRate =33;
    // cv::Size frameSize = {640,640};
    // Make unique pointer of video writer object using filenama, codec , fps and frame_size
    _vWrite = std::make_unique<cv::VideoWriter>(out_filename, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), frameRate, frameSize);
}

CustomFrameWriter::CustomFrameWriter()
{
}

CustomFrameWriter::~CustomFrameWriter()
{
    // Release the video writer object
    _vWrite->release();
}

void CustomFrameWriter::set_camerahandle(IPCHandle &handle)
{
    camerahandle = handle;
}

static void mouseclick(int event, int x, int y, int flags, void *userdata)
{
    if (event == cv::EVENT_LBUTTONDOWN)
    {
        point_clicked.x = x;
        point_clicked.y = y;
    }
    else if (event == cv::EVENT_RBUTTONDOWN)
    {
        // point_clicked.x = x;
        // point_clicked.y = y;
    }
    else if (event == cv::EVENT_MBUTTONDOWN)
    {
        // point_clicked.x = x;
        // point_clicked.y = y;
    }
    else if (event == cv::EVENT_MOUSEMOVE)
    {
        // point_clicked.x = x;
        // point_clicked.y = y;
    }
}


int CustomFrameWriter::sendAll(int sockfd, const char* data, int size) {
    int totalSent = 0;
    while (totalSent < size) {
        int sent = send(sockfd, data + totalSent, size - totalSent, 0);
        if (sent <= 0) return sent;
        totalSent += sent;
    }
    return totalSent;
}

void CustomFrameWriter::writeFramesFromQueueToVideo(MessageQueue<cv::Mat> &msgq, cv::VideoWriter writer, Joystick js, int HMI_server_socket, IPCHandle &handle)
{
    try
    {
        auto start = std::chrono::high_resolution_clock::now();
        int frame_count = 0;
        int fps = 0;
        int total_frames = 0;
        std::string fps_label_str;
        cv::namedWindow("display", 1);
        cv::setMouseCallback("display", mouseclick, NULL);
        std::cout << "Starting Send HMI/Display Frame Thread" << std::endl;
        while (running)
        {
            
            // std::unique_lock<std::mutex> uLock(displaymutex);
            // while(msgq.is_empty())
            // _di_cond.wait(uLock);
            
            pthread_mutex_lock(&displaymutex);
            while (msgq.is_empty())
            {
                pthread_cond_wait(&_di_cond, &displaymutex);
            }
            pthread_mutex_unlock(&displaymutex);

            cv::Mat frame = msgq.receive();                    
            writer << frame;
            _numFramesDetected++;
            auto end = std::chrono::high_resolution_clock::now();
            fps = 1000 / std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
            start = std::chrono::high_resolution_clock::now();

            if (fps > 0)
            {
                std::ostringstream fps_label;
                fps_label << std::fixed << std::setprecision(2);
                fps_label << "FPS: " << fps;
                fps_label_str = fps_label.str();

                // std::cout << fps_label_str << "\n";

                cv::putText(frame, fps_label_str.c_str(), cv::Point(300, 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 255));

            }

            if (point_clicked.x >= 0 && point_clicked.y >= 0)
            {
                cv::drawMarker(frame, cv::Point(point_clicked.x, point_clicked.y), cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 20, 2);
                std::cout << "Point clicked x:" << point_clicked.x << " y:" << point_clicked.y << "\n";
                lock_nearest_target();
                point_clicked.x = -1;
                point_clicked.y = -1;                        
            }
            
            // if(state == 1)
            // {
            //     auto t = tracking_objects[lockindx];
            //     x_mid_lock = t[0];
            //     y_mid_lock = t[1];
            //     if ((x_mid_lock > 0 && x_mid_lock < WIDTH) || (y_mid_lock > 0 && y_mid_lock < HEIGHT))
            //     {
            //         // cout << "Prediction mid lock x:" << x_mid_lock << endl;
            //         // cout << "Prediction mid lock y:" << y_mid_lock << endl;
            //         cv::drawMarker(frame, cv::Point(x_mid_lock, y_mid_lock), cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 20, 2);
            //     }
            // }

            cv::imshow("display", frame);

            //Send frame to HMI

            if(with_hmi)
            {
                // Encode frame to JPEG format
                // std::vector<uchar> buffer(frame.total() * frame.elemSize());
                // buffer.resize(600*580);
                // imencode(".jpg", frame, buffer);

                // // // Send frame size
                // int size = buffer.size();
                // std::cout << "Size of buffer:" << size << std::endl;
                // send(HMI_server_socket, &size, sizeof(int), 0);

                // // // Send frame data
                // send(HMI_server_socket, buffer.data(), sizeof(buffer), 0);

                // Encode as JPEG
                vector<uchar> buffer;
                imencode(".jpg", frame, buffer);
                int frame_size = static_cast<int>(buffer.size());

                // Send frame size (4 bytes, big-endian)
                uint32_t net_size = htonl(frame_size);
                if (sendAll(HMI_server_socket, reinterpret_cast<char*>(&net_size), sizeof(net_size)) <= 0) {
                    cerr << "Failed to send frame size." << endl;
                    close(HMI_server_socket);
                    // return -1;
                }

                // Send frame data
                if (sendAll(HMI_server_socket, reinterpret_cast<char*>(buffer.data()), frame_size) <= 0) {
                    cerr << "Failed to send frame data." << endl;
                    close(HMI_server_socket);
                    // return -1;
                }

                // cout << "Frame sent successfully." << endl;
            }

            char key = cv::waitKey(1);
            if(key == 'q')
            {
                running=false;
                // frame_running = false;
            }
            else if(key == 's' && auto_mode == 1 && state == 0)// && auto_mode == 1)
            {
                state = 0;
                _camera_id = 1;
                js.ReadNextTarget();
            }
            else if(key == 's' && auto_mode == 1 && (state == 1 || state == 3)) // && auto_mode == 1)
            {
                // state = 0;
                // _camera_id = 1;
                js.ReadNextTarget();
            }
            else if(key == 'f' && auto_mode == 1 && (state == 1 || state == 3)) // && auto_mode == 1)
            {
                // state = 0;
                // _camera_id = 1;
                fire_lrf = true;
            }
            else if(key == 'l' && state == 0 && lockindx != -1 && auto_mode == 1)
            {
                state = 1;
            }
            else if(key == 'h')
            {
                printf("Set Home Position:\n");
                int result = ipc_ptz_set_position(&handle, camera_channel, motor_speed, 0, 0);
            }
            else if(key == 'u' && (state == 0 || state == 1 || state == 3 || state == 4))    //Unlock Target
            {
                if((state == 3 || state == 1) && lrf_fired && (lrf_mode == 2) && lrf_use)
                {
                    // Stop ranging
                    int result = ipc_laser_ranging(&handle, LASER_STOP_RANGING, 0);
                    printf("ipc_laser_ranging(&handle, LASER_STOP_RANGING, 0) = %d\n", result);
                    printf("\n");
                    lrf_fired = false;
                    fire_lrf = false;
                }

                state = 0;
                lockindx = -1;
                cout << "Unlocked Object ----------------------------------" << endl;
            }
            else if(key == 'o' && state == 2 && auto_mode == 1)    //Override Manual Joystick
            {
                state = 0;
                lockindx = -1;
            }
            else if(key == 'p' && (state == 1 || state == 2) && auto_mode == 1)    //Override Manual Joystick
            {
                state = 3;
            }  
            else if(key == 'z')
            {   
                if(_zoom_pos < 79)
                {
                    _zoom_pos += 1;
                    int result = ipc_zoom_set_value(&handle, camera_channel,_zoom_pos * 100);
                }
            }  
            else if(key == 'x')
            {
                if(_zoom_pos > 1)
                {
                    _zoom_pos -= 1;
                    int result = ipc_zoom_set_value(&handle, camera_channel,_zoom_pos * 100);
                }
            }             
        }
        cv::destroyAllWindows();
    }
    catch (...)
    {
        // return false;
    }
}

// computes cost between the two points
inline double computeCost(Point2D p1, Point2D p2)
{																			 //, Point2D vel){
	return (std::sqrt(std::pow(p1.x - p2.x, 2) + std::pow(p1.y - p2.y, 2))); //*(vel - (p2-p1)).norm());
}

void CustomFrameWriter::lock_nearest_target()
{
    if (!tracking_objects.empty())
    {
        map<int, std::array<float, 4>> tracking_objects_copy(tracking_objects);
        float min_distance = -1;
        int min_track_id = -1;
        for (auto t = tracking_objects_copy.cbegin(); t != tracking_objects_copy.cend(); ++t)
        {
            Point2D p,p1;
            p.x = point_clicked.x;
            p.y = point_clicked.y;

            p1.x = t->second[0];
            p1.y = t->second[1];

            float centroid_distance = computeCost(p, p1);

            if(min_distance == -1)
            {
                min_distance = centroid_distance;
                min_track_id = t->first;
            }
            else if(centroid_distance < min_distance)
            {
                min_distance = centroid_distance;
                min_track_id = t->first;
            }
        }

        if(min_track_id != -1)
        {
            lockindx = min_track_id;

            if(state == 0)
            {
                state = 1;            
            }
            
            // std::array<float, 4> track = tracking_objects[lockindx];
        }

        point_clicked.x = -1;
        point_clicked.y = -1;

        
        std::cout << "Min Track ID :" << min_track_id << "\n";
    }
}

