#include "predict_target.h"

// Constructor
PredictTarget::PredictTarget()
{
    std::cout << "Initialised the Predict Target function" << std::endl;
}

// Destructor
PredictTarget::~PredictTarget() {};

void PredictTarget::set_camerahandle(IPCHandle &handle)
{
    camerahandle = handle;
}

void PredictTarget::PredictionThread(MessageQueue<cv::Mat> &outq,
                                     MessageQueue<PredictTargetMsg> &predicttargettrackq,
                                     IPCHandle &handle)
{
    std::cout << "📡 Prediction Thread Started" << std::endl;
    auto last_time = std::chrono::steady_clock::now();

    while (running)
    {
        try
        {

            // Update shared tracking data
            {
                std::lock_guard<std::mutex> lock(tracking_mutex);
                tracking_data.pred_pan_error = 0;
                tracking_data.pred_tilt_error = 0;
            }

            // if (state == 3)
            // {
            // Wait for new target data
            pthread_mutex_lock(&predicttargetmutex);
            while (predicttargettrackq.is_empty())
            {
                pthread_cond_wait(&_pt_cond, &predicttargetmutex);
            }
            pthread_mutex_unlock(&predicttargetmutex);

            PredictTargetMsg msg = predicttargettrackq.receive();

            if ((!tracking_objects.empty() && tracking_objects.find(lockindx) != tracking_objects.end()) && state == 3 && lockindx != -1 && det_found && track_found)
            {
                t = tracking_objects.at(lockindx);
                x_mid_lock = t[0];
                y_mid_lock = t[1];

                Point2D curr_point{x_mid_lock, y_mid_lock};

                CalculatePredictions(_predictedpoint, msg.frame, curr_point);

                if ((_predictedpoint.x > 0 && _predictedpoint.x < WIDTH) &&
                    (_predictedpoint.y > 0 && _predictedpoint.y < HEIGHT))
                {
                    drawMarkerToFrame(_predictedpoint.x, _predictedpoint.y, msg.frame, cv::Scalar(255, 0, 0));

                    double pred_pan_err = ((_predictedpoint.x - (WIDTH / 2.0)) / WIDTH) *
                                          ((1.0 / std::pow(2, (_zoom_pos - 1))) * _h_fov);
                    double pred_tilt_err = -((_predictedpoint.y - (HEIGHT / 2.0)) / HEIGHT) *
                                           ((1.0 / std::pow(2, (_zoom_pos - 1))) * v_fov);

                    {
                        std::lock_guard<std::mutex> lock(tracking_mutex);
                        tracking_data.pred_pan_error = pred_pan_err;
                        tracking_data.pred_tilt_error = pred_tilt_err;
                    }
                }
            }

            // Display frame
            pthread_mutex_lock(&displaymutex);
            if (!outq.is_empty())
                outq.receive();
            outq.send(std::move(msg.frame));
            pthread_cond_signal(&_di_cond);
            pthread_mutex_unlock(&displaymutex);
            // }
        }
        catch (const std::exception &e)
        {
            std::cerr << "[PredictThread] Exception: " << e.what() << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1)); // ~33 FPS
    }

    std::cout << "🛑 Prediction Thread Exited" << std::endl;
}

void PredictTarget::FireLRF(IPCHandle &handle) //,FCS_Frame gsf,
{
    try
    {
        while (running)
        {

            if ((!tracking_objects.empty() && tracking_objects.find(lockindx) != tracking_objects.end()) && (state == 3) && lockindx != -1 && det_found && track_found && fire_lrf && hardware && lrf_use)
            {
                if (ipc_is_connected(&handle))
                {
                    if (lrf_mode == 1)
                    {
                        printf("13. Laser Range Finder:\n");
                        printf("-----------------------\n");

                        // Single ranging
                        int result = ipc_laser_ranging(&handle, LASER_SINGLE_RANGING, 0);
                        printf("ipc_laser_ranging(&handle, LASER_SINGLE_RANGING, 0) = %d\n", result);
                    }
                    else if (lrf_mode == 2)
                    {
                        // Multi ranging for 5 seconds
                        int result = ipc_laser_ranging(&handle, LASER_MULTI_RANGING, 5);
                        printf("ipc_laser_ranging(&handle, LASER_MULTI_RANGING, 5) = %d\n", result);
                        fire_lrf = false;
                        // sleep(6);
                    }

                    lrf_fired = true;
                }
            }

            usleep(1000);
        }
    }
    catch (...)
    {
        cout << "Fire LRF.\n";
    }
}

void PredictTarget::ReadLRF(IPCHandle &handle) //,FCS_Frame gsf,
{
    try
    {

        float lrf_distance = -1;
        bool found;
        char lrfdistance[7];
        uint16_t ulrf_distance;
        int retries = 0;

        while (running)
        {

            if ((!tracking_objects.empty() && tracking_objects.find(lockindx) != tracking_objects.end()) && (state == 3) && lockindx != -1 && det_found && track_found && lrf_fired && hardware && lrf_use)
            {
                if (ipc_is_connected(&handle))
                {
                    // Get result
                    pthread_mutex_lock(&curr_lrf_distance_mutex);
                    LaserRangingResult laser_result;
                    int result = ipc_get_laser_ranging_result(&handle, &laser_result);
                    printf("ipc_get_laser_ranging_result() = %d\n", result);
                    if (result == IPC_SUCCESS)
                    {
                        printf("Status: %d, Result: %d\n", laser_result.status, laser_result.result);
                        printf("Distance 1: %.2f m, Distance 2: %.2f m\n", laser_result.distance1, laser_result.distance2);

                        _LRFDistance = laser_result.distance1;

                        if (lrf_mode == 1)
                        {
                            lrf_fired = false;
                            fire_lrf = false;
                        }
                    }

                    pthread_mutex_unlock(&curr_lrf_distance_mutex);
                }
            }

            usleep(100000);
        }
    }
    catch (...)
    {
        cout << "Read LRF.\n";
    }
}

// Reflects the bit order of `num` over `width` bits
uint16_t PredictTarget::reflect_16(uint16_t num, int width)
{
    uint16_t reflected = 0;
    for (int i = 0; i < width; ++i)
    {
        if ((num >> i) & 1)
        {
            reflected |= 1 << (width - 1 - i);
        }
    }
    return reflected;
}

uint8_t PredictTarget::reflect(uint8_t num, int width)
{
    uint8_t reflected = 0;
    for (int i = 0; i < width; ++i)
    {
        if ((num >> i) & 1)
        {
            reflected |= 1 << (width - 1 - i);
        }
    }
    return reflected;
}

uint16_t PredictTarget::crc16(const std::vector<uint8_t> &data)
{
    const uint16_t xor_in = 0x0000;
    const uint16_t xor_out = 0x0000;
    const uint16_t poly = 0x8005; // Normal form
    uint16_t final_crc;
    uint16_t reg = xor_in;

    for (uint8_t byte : data)
    {
        uint8_t cur_byte = reflect(byte, 8);
        for (int i = 0; i < 8; ++i)
        {
            bool topbit = (reg & 0x8000) != 0;
            if (cur_byte & (0x80 >> i))
            {
                // topbit ^= 0x8000;
                topbit = !topbit;
            }

            reg <<= 1;
            if (topbit)
            {
                reg ^= poly;
            }
        }
        reg &= 0xFFFF; // keep 16-bit
    }

    std::cout << "reg checksum:" << reg << std::endl;
    final_crc = static_cast<uint16_t>(reflect_16(reg ^ xor_out, 16));
    // uint16_t final_crc = reflect_16(reg ^ xor_out, 16);
    // std::cout << "reg checksum: " << final_crc << std::endl;
    return final_crc;
}

// ----- CRC16 (Modbus polynomial 0xA001) -----
uint16_t PredictTarget::crc16_new(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (int j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

// ----- Parse packet -----
void PredictTarget::parsePacket(const std::vector<uint8_t> &packet)
{
    if (packet.size() < 1 + 1 + 9 + 2 + 1)
        return; // minimum check

    uint8_t length = packet[1];
    if (length != 9)
    {
        std::cerr << "Invalid length\n";
        return;
    }

    // Compute CRC
    uint16_t received_crc = packet[11] | (packet[12] << 8);
    uint16_t computed_crc = crc16_new(packet.data(), 1 + 1 + 9); // SOF+Len+Data

    if (received_crc != computed_crc)
    {
        std::cerr << "CRC mismatch\n";
        return;
    }

    if (packet[13] != 0x03)
    {
        std::cerr << "Missing EOF\n";
        return;
    }

    // Extract Pan & Tilt (assuming IEEE754 float, little-endian)
    float pan = 0.0f, tilt = 0.0f;
    std::memcpy(&pan, &packet[2], 4);
    std::memcpy(&tilt, &packet[6], 4);

    fcs_traverse = pan;
    fcs_elevation = tilt;

    std::cout << "Pan=" << fcs_traverse << " Tilt=" << fcs_elevation << std::endl;
}

void PredictTarget::processIncomingByte(uint8_t byte)
{
    static std::vector<uint8_t> buffer;
    static bool inFrame = false;

    if (!inFrame)
    {
        if (byte == 0x02)
        { // SOF found
            buffer.clear();
            buffer.push_back(byte);
            inFrame = true;
        }
    }
    else
    {
        if (byte == 0x02)
        {
            buffer.clear();
            inFrame = true;
        }
        else
        {

            buffer.push_back(byte);

            // If EOF found, try parsing
            if (byte == 0x03)
            {
                parsePacket(buffer);
                buffer.clear();
                inFrame = false;
            }

            // Safety: prevent runaway buffer
            if (buffer.size() > 32)
            {
                buffer.clear();
                inFrame = false;
            }
        }
    }
}

// Mock serial read function (replace with real UART read)
bool PredictTarget::readSerialByte(uint8_t &byte)
{
    static uint8_t demoData[] = {0x02,
                                 9,
                                 /* add full test packet later */};
    static size_t idx = 0;
    if (idx < sizeof(demoData))
    {
        byte = demoData[idx++];
        std::this_thread::sleep_for(std::chrono::milliseconds(10)); // simulate delay
        return true;
    }
    return false; // no more data
}

void PredictTarget::serialReaderTask(Serial &gsfser)
{

    uint8_t byte_rcvd[1];

    while (running)
    {

        if ((!tracking_objects.empty() && tracking_objects.find(lockindx) != tracking_objects.end()) && (state == 3) && lockindx != -1 && det_found && track_found && hardware)
        {

            // std::cout << "Reading Bytes -------------------------------------------------------------------------" << endl;

            if (gsfser._serial_port != -1)
            {
                memset(&byte_rcvd, '\0', sizeof(byte_rcvd));
                // int n = read(device, buffer, sizeof(buffer));

                int n = gsfser.readBytes(byte_rcvd, 1);

                if (n > 0)
                {
                    processIncomingByte(byte_rcvd[0]);
                }
            }
        }
        // else
        // {
        //     std::this_thread::sleep_for(std::chrono::milliseconds(1));
        // }
    }
}

uint16_t PredictTarget::compute_checksum16(const std::vector<uint8_t> &data)
{
    uint16_t checksum = 0;
    for (uint8_t b : data)
        checksum = (checksum + b) & 0xFFFF;
    return checksum;
}

void PredictTarget::decode_fcs_packet(const std::vector<uint8_t> &buffer)
{
    // Example packet layout (MATCH PYTHON):
    // [0]  SOF
    // [1]  DELIM
    // [2]  pan_L
    // [3]  pan_H
    // [4]  tilt_L
    // [5]  tilt_H
    // [6]  DELIM
    // [7]  enc2_L
    // [8]  enc2_H
    // [9]  reserved
    // [10] reserved
    // [11] DELIM
    // [12] checksum_L
    // [13] checksum_H

    int16_t pan_raw = buffer[2] | (buffer[3] << 8);
    int16_t tilt_raw = buffer[4] | (buffer[5] << 8);

    // Convert encoder → angle (example scaling)
    double pan_angle = pan_raw * 2.0;   // PAN_ENCODER_SCALE;
    double tilt_angle = tilt_raw * 2.0; // TILT_ENCODER_SCALE;

    // Thread-safe update
    {
        std::lock_guard<std::mutex> lock(fcs_mutex);
        fcs_pan = pan_angle;
        fcs_tilt = tilt_angle;
    }

    // Optional debug
    // std::cout << "[FCS] pan=" << pan_angle << " tilt=" << tilt_angle << std::endl;
}

void PredictTarget::ReadFCS(Serial &gsfser)
{
    std::vector<uint8_t> buffer;
    buffer.reserve(PACKET_LEN);

    while (running)
    {
        try
        {
            uint8_t byte = 0;
            int n = gsfser.readBytes(reinterpret_cast<char *>(&byte), 1);

            if (n <= 0)
            {
                usleep(1000);
                continue;
            }

            // ---------------------------------
            // Step 1: wait for SOF
            // ---------------------------------
            if (buffer.empty())
            {
                if (byte == SOF_BYTE)
                    buffer.push_back(byte);
                continue;
            }

            buffer.push_back(byte);

            // ---------------------------------
            // Step 2: wait until full packet
            // ---------------------------------
            if (buffer.size() < PACKET_LEN)
                continue;

            if (buffer.size() > PACKET_LEN)
            {
                buffer.clear();
                continue;
            }

            // ---------------------------------
            // Step 3: structure validation
            // ---------------------------------
            if (buffer[0] != SOF_BYTE ||
                buffer[1] != DELIM_BYTE ||
                buffer[6] != DELIM_BYTE ||
                buffer[11] != DELIM_BYTE)
            {
                buffer.clear();
                continue;
            }

            // ---------------------------------
            // Step 4: checksum validation
            // ---------------------------------
            uint16_t rx_checksum =
                buffer[12] | (buffer[13] << 8);

            std::vector<uint8_t> checksum_data(
                buffer.begin(), buffer.begin() + 12);

            uint16_t calc_checksum =
                compute_checksum16(checksum_data);

            if (rx_checksum != calc_checksum)
            {
                buffer.clear();
                continue;
            }

            // ---------------------------------
            // Step 5: decode encoder values
            // ---------------------------------
            decode_fcs_packet(buffer);

            buffer.clear();
        }
        catch (...)
        {
            buffer.clear();
        }

        usleep(1000);
    }
}

float PredictTarget::ReadLRFDistance()
{
    pthread_mutex_lock(&curr_lrf_distance_mutex);
    _LRFDistance = 1000.0;
    pthread_mutex_unlock(&curr_lrf_distance_mutex);

    return _LRFDistance;
}

void PredictTarget::CalculatePredictions(Point2D &predicted_point, cv::Mat &frame_p, Point2D curr_point)
{
    // Get prediction of target based on LRF distance
    // i.e If distance is 3km since speed of projectile is 1000m/s hence it will take 3 sec to read target
    // Therefore calculate predicted position after 3sec

    if (track_found)
    {
        // Read LRF distance
        _LRFDistance = 300; // ReadLRFDistance();

        if (_LRFDistance > 0.0)
        {
            cout << "K: " << K << endl;
            cout << "LRF Distance: " << _LRFDistance << endl;
            cout << "Muzzle Velocity: " << muzzle_velocity << endl;
            float predictiontime = abs((exp(K * _LRFDistance) - 1) / (K * muzzle_velocity));

            // total_time = predictiontime + time_servo_movement + time_shell_till_muzzle;

            cout << "Prediction Time: " << predictiontime << endl;

            float points = predictiontime * (1000 / FPS);

            cout << "No of Points: " << points << endl;

            int pred_count = int(points);

            // Point2D p = input;

            // std::unique_ptr<KalmanTrack> track = std::move(kalman_track_list[lockindx]); //.get();

            // std::vector<Point2D> preds;

            // std::cout << "Locked Kalman Track" << kalman_track_list.at(lockindx)->getPos().x << kalman_track_list.at(lockindx)->getPos().y << std::endl;
            //  t = tracking_objects[lockindx];
            int x_mid_lock = curr_point.x; // t[0];
            int y_mid_lock = curr_point.y; // t[0];

            // std::cout << "X mid lock" << x_mid_lock << endl;
            // std::cout << "Y mid lock" << y_mid_lock << endl;

            // std::vector<Point3D> all_predictions;
            // Point3D curr_pos;
            // curr_pos.x = curr_point.x;
            // curr_pos.y = curr_point.y;
            // curr_pos.z = _LRFDistance;

            // Point3D pred_pos;

            // threed_kalman_track_list.at(lockindx)->predict_n_steps(0.1, pred_count, pred_pos, all_predictions, curr_pos);

            if (kf_type == 1)
            {
                std::vector<Point2D> all_predictions;
                Point2D curr_pos;
                curr_pos.x = curr_point.x;
                curr_pos.y = curr_point.y;
                // curr_pos.z = _LRFDistance;

                if (pixel_angle_kalman == 2)
                {
                    float curr_pan_error_angle = ((curr_pos.x - (WIDTH / 2)) / WIDTH) * (1 / (std::pow(2, (_zoom_pos - 1))) * _h_fov); // #12  #45
                    float curr_tilt_error_angle = -((curr_pos.y - (HEIGHT / 2)) / HEIGHT) * (1 / (std::pow(2, (_zoom_pos - 1))) * v_fov);

                    curr_point.x = _pan_pos + curr_pan_error_angle;
                    curr_point.y = _tilt_pos + curr_tilt_error_angle;
                }

                // Point3D pred_pos;

                std::vector<double> curr_point1 = {curr_point.x, curr_point.y};
                // kalman_track_list.at(lockindx)->predict_n_steps(0.1, pred_count, predicted_point, all_predictions, curr_point);
                std::vector<std::vector<double>> raw_preds = kalman_track_list.at(lockindx)->predict_n_steps(0.1, pred_count, curr_point1);
                std::vector<Point2D> all_predictions_new;
                all_predictions_new.reserve(raw_preds.size());

                for (const auto &p : raw_preds)
                {
                    if (p.size() < 2)
                        continue;

                    Point2D pt;
                    pt.x = p[0];
                    pt.y = p[1];
                    all_predictions_new.push_back(pt);
                }
                // for (int i = 0; i < pred_count - 1; i++)
                for (int i = 0; i < all_predictions_new.size(); i++)
                {
                    // Point2D p = all_predictions.at(i);
                    Point2D p = all_predictions_new[i];

                    // if(centroid_x_error != double(nan) && centroid_y_error != double(nan))
                    // {
                    // predicted_point.x = predicted_point.x + centroid_x_error;
                    // predicted_point.y = predicted_point.y + centroid_y_error;
                    // }
                    // std::cout << "Predicted Point ----- x: " << p.x << " y:" << p.y << " depth:" << p.z << std::endl;

                    if (pixel_angle_kalman == 1)
                    {
                        std::cout << "Predicted Point ----- x: " << p.x << " y:" << p.y << std::endl;
                        drawMarkerToFrame(p.x, p.y, frame_p, cv::Scalar(0, 255, 0));
                    }
                    else
                    {
                        float angle_pred_x = p.x - _pan_pos;
                        float angle_pred_y = p.y - _tilt_pos;

                        std::cout << "Predicted Point ----- x angle: " << p.x << " y angle:" << p.y << std::endl;

                        // Get the pan predict position in terms of pixel
                        int x_mid_pred_angle = int(((angle_pred_x * WIDTH) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * _h_fov)) - (WIDTH / 2));
                        if (x_mid_pred_angle < 0)
                        {
                            x_mid_pred_angle = (WIDTH)-abs(x_mid_pred_angle);
                        }

                        // Get the tilt predict position in terms of pixel
                        int y_mid_pred_angle = int(-((angle_pred_y * HEIGHT) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * v_fov)) + (HEIGHT / 2));

                        std::cout << "Predicted Point ----- x_mid_pred from angle: " << x_mid_pred_angle << " y_mid_pred from angle:" << y_mid_pred_angle << std::endl;

                        drawMarkerToFrame(abs(x_mid_pred_angle), abs(y_mid_pred_angle), frame_p, cv::Scalar(0, 255, 0));
                    }
                }

                // if(centroid_x_error != nan && centroid_y_error != nan)
                // {
                //     preds.x = preds.x + centroid_x_error;
                //     preds.y = preds.y + centroid_y_error;
                // }
                if (!all_predictions_new.empty()) // && all_predictions_new.size() == pred_count)
                {
                    // Point2D p = all_predictions.at(pred_count - 1);
                    Point2D p = all_predictions_new[pred_count - 1];

                    if (pixel_angle_kalman == 1)
                    {
                        std::cout << "Predicted Point ----- x: " << p.x << " y:" << p.y << std::endl;

                        predicted_point.x = p.x;
                        predicted_point.y = p.y;
                    }
                    else
                    {
                        // std::cout << "Predicted Point" << p.x << ' ' << p.y << std::endl;
                        float angle_pred_x = p.x - _pan_pos;
                        float angle_pred_y = p.y - _tilt_pos;

                        std::cout << "Predicted Point ----- x angle: " << p.x << " y angle:" << p.y << std::endl;

                        // Get the pan predict position in terms of pixel
                        int x_mid_pred_angle = int(((angle_pred_x * WIDTH) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * _h_fov)) - (WIDTH / 2));

                        if (x_mid_pred_angle < 0)
                        {
                            x_mid_pred_angle = (WIDTH)-abs(x_mid_pred_angle);
                        }

                        // Get the tilt predict position in terms of pixel
                        int y_mid_pred_angle = int(-((angle_pred_y * HEIGHT) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * v_fov)) + (HEIGHT / 2));

                        std::cout << "Predicted Point ----- x_mid_pred from angle: " << x_mid_pred_angle << " y_mid_pred from angle:" << y_mid_pred_angle << std::endl;

                        predicted_point.x = abs(x_mid_pred_angle);
                        predicted_point.y = abs(y_mid_pred_angle);
                    }
                }
                else
                {
                    predicted_point.x = -1;
                    predicted_point.y = -1;
                }
            }
            else
            {
                //     std::vector<Point3D> all_predictions_3d;
                //     Point3D curr_pos;
                //     curr_pos.x = curr_point.x;
                //     curr_pos.y = curr_point.y;
                //     curr_pos.z = _LRFDistance;

                //     if (pixel_angle_kalman == 2)
                //     {
                //         float curr_pan_error_angle = ((curr_pos.x - (WIDTH / 2)) / WIDTH) * (1 / (std::pow(2, (_zoom_pos - 1))) * _h_fov); // #12  #45
                //         float curr_tilt_error_angle = -((curr_pos.y - (HEIGHT / 2)) / HEIGHT) * (1 / (std::pow(2, (_zoom_pos - 1))) * v_fov);

                //         curr_pos.x = _pan_pos + curr_pan_error_angle;
                //         curr_pos.y = _tilt_pos + curr_tilt_error_angle;
                //         curr_pos.z = _LRFDistance;
                //     }

                //     Point3D pred_pos;

                //     threed_kalman_track_list.at(lockindx)->predict_n_steps(0.1, pred_count, pred_pos, all_predictions_3d, curr_pos);

                //     for (int i = 0; i < pred_count - 1; i++)
                //     {
                //         Point3D p = all_predictions_3d.at(i);

                //         // if(centroid_x_error != double(nan) && centroid_y_error != double(nan))
                //         // {
                //         // predicted_point.x = predicted_point.x + centroid_x_error;
                //         // predicted_point.y = predicted_point.y + centroid_y_error;
                //         // }

                //         // std::cout << "Predicted Point ----- x: " << p.x << " y:" << p.y << std::endl;

                //         if (pixel_angle_kalman == 1)
                //         {
                //             std::cout << "Predicted Point ----- x: " << p.x << " y:" << p.y << " depth:" << p.z << std::endl;
                //             drawMarkerToFrame(p.x, p.y, frame_p, cv::Scalar(0, 255, 0));
                //         }
                //         else
                //         {
                //             std::cout << "Predicted Point ----- x angle: " << p.x << " y angle:" << p.y << " depth:" << p.z << std::endl;
                //             float angle_pred_x = p.x - _pan_pos;
                //             float angle_pred_y = p.y - _tilt_pos;

                //             // Get the pan predict position in terms of pixel
                //             int x_mid_pred_angle = int(((angle_pred_x * WIDTH) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * _h_fov)) - (WIDTH / 2));

                //             if (x_mid_pred_angle < 0)
                //             {
                //                 x_mid_pred_angle = (WIDTH)-abs(x_mid_pred_angle);
                //             }

                //             // Get the tilt predict position in terms of pixel
                //             int y_mid_pred_angle = int(-((angle_pred_y * HEIGHT) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * v_fov)) + (HEIGHT / 2));

                //             std::cout << "Predicted Point ----- x_mid_pred from angle: " << x_mid_pred_angle << " y_mid_pred from angle:" << y_mid_pred_angle << std::endl;

                //             drawMarkerToFrame(abs(x_mid_pred_angle), abs(y_mid_pred_angle), frame_p, cv::Scalar(0, 255, 0));
                //         }

                //         // drawMarkerToFrame(x_mid_pred_angle, y_mid_pred_angle, frame_p, cv::Scalar(0, 255, 0));
                //     }

                //     // if(centroid_x_error != nan && centroid_y_error != nan)
                //     // {
                //     //     preds.x = preds.x + centroid_x_error;
                //     //     preds.y = preds.y + centroid_y_error;
                //     // }
                //     if (!all_predictions_3d.empty() && all_predictions_3d.size() == pred_count)
                //     {
                //         Point3D p = all_predictions_3d.at(pred_count - 1);
                //         // std::cout << "Predicted Point" << p.x << ' ' << p.y << std::endl;

                //         if (pixel_angle_kalman == 1)
                //         {
                //             std::cout << "Predicted Point ----- x: " << p.x << " y:" << p.y << " depth:" << p.z << std::endl;
                //             predicted_point.x = p.x;
                //             predicted_point.y = p.y;
                //         }
                //         else
                //         {
                //             float angle_pred_x = p.x - _pan_pos;
                //             float angle_pred_y = p.y - _tilt_pos;

                //             std::cout << "Predicted Point ----- x angle: " << p.x << " y angle:" << p.y << " depth:" << p.z << std::endl;

                //             // Get the pan predict position in terms of pixel

                //             int x_mid_pred_angle = int(((angle_pred_x * WIDTH) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * _h_fov)) - (WIDTH / 2));

                //             if (x_mid_pred_angle < 0)
                //             {
                //                 x_mid_pred_angle = (WIDTH)-abs(x_mid_pred_angle);
                //             }

                //             // Get the tilt predict position in terms of pixel
                //             int y_mid_pred_angle = int(-((angle_pred_y * HEIGHT) / ((1 / (std::pow(2, (_zoom_pos - 1)))) * v_fov)) + (HEIGHT / 2));

                //             std::cout << "Predicted Point ----- x_mid_pred from angle: " << x_mid_pred_angle << " y_mid_pred from angle:" << y_mid_pred_angle << std::endl;
                //             // std::cout << "Predicted Point ----- x_mid_pred_angle: " << x_mid_pred_angle << " y_mid_pred_angle:" << y_mid_pred_angle << std::endl;

                //             predicted_point.x = abs(x_mid_pred_angle);
                //             predicted_point.y = abs(y_mid_pred_angle);
                //         }
                //     }
                //     else
                //     {
                //         predicted_point.x = -1;
                //         predicted_point.y = -1;
                //     }
            }
        }
    }
}

void PredictTarget::drawMarkerToFrame(int cx, int cy, cv::Mat &frame, cv::Scalar color)
{
    if ((cx > 0 && cx < WIDTH) || (cy > 0 && cy < HEIGHT))
    {
        // Draw a rectangle displaying the bounding box
        cv::drawMarker(frame, cv::Point(cx, cy), color, cv::MARKER_CROSS, 5, 1);
    }
}