#include "lock_target.h"

// Constructor
LockTarget::LockTarget() : trap_pan(50.0, 50.0), trap_tilt(50.0, 50.0)
{
    std::cout << "Initialised the Lock Target function" << std::endl;

    lt_start_time = std::chrono::steady_clock::now();
    last_time = std::chrono::steady_clock::now();
    last_vel_time = last_time;
    last_pos_time = last_time;
}

// Destructor
LockTarget::~LockTarget() {

    // closing socket
};

void LockTarget::set_camerahandle(IPCHandle &handle)
{
    camerahandle = handle;
}

void LockTarget::LockTargetThread(
    MessageQueue<PredictTargetMsg> &predictTargetQueue,
    MessageQueue<LockTargetMsg> &locktargettrackq)
{
    std::cout << "🎯 LOCK TARGET DISPLAY THREAD STARTING..." << std::endl;

    while (running)
    {
        try
        {
            pthread_mutex_lock(&targettrackingmutex);
            while (locktargettrackq.is_empty())
            {
                pthread_cond_wait(&_lt_cond, &targettrackingmutex);
            }
            pthread_mutex_unlock(&targettrackingmutex);

            LockTargetMsg msg = locktargettrackq.receive();

            if (det_found && track_found &&
                (state == 1 || state == 2) &&
                lockindx != -1 &&
                tracking_objects.count(lockindx))
            {
                auto &t = tracking_objects.at(lockindx);
                x_mid_lock = t[0];
                y_mid_lock = t[1];

                if (x_mid_lock > 0 && x_mid_lock < WIDTH &&
                    y_mid_lock > 0 && y_mid_lock < HEIGHT)
                {
                    drawMarkerToFrame(x_mid_lock, y_mid_lock, msg.frame);
                }
            }

            if (state == 1)
            {
                bool lost = (!det_found || !track_found);

                if (lost && lockindx != -1 &&
                    kalman_track_list.find(lockindx) != kalman_track_list.end())
                {

                    if (lost_predict_count < MAX_LOST_PREDICT_FRAMES)
                    {
                        std::shared_ptr<KalmanTrack_IMM> &track =
                            kalman_track_list.at(lockindx);

                        if (!track)
                            continue; // safety guard

                        // ------------------------------------------------
                        // Step 1: Predict current position from IMM
                        // ------------------------------------------------
                        Eigen::VectorXd x_pred = track->predict();

                        double curr_x = x_pred(0);
                        double curr_y = x_pred(1);

                        x_mid_lock = curr_x;
                        y_mid_lock = curr_y;
                        if (x_mid_lock > 0 && x_mid_lock < WIDTH &&
                            y_mid_lock > 0 && y_mid_lock < HEIGHT)
                        {
                            drawMarkerToFrame_kalman(x_mid_lock, y_mid_lock, msg.frame);
                        }

                        lost_predict_count++;
                    }
                    // else
                    // {
                    //     // ------------------------------------------------
                    //     // Too many lost frames → UNLOCK cleanly
                    //     // ------------------------------------------------
                    //     lockindx = -1;
                    //     state = 0; // back to idle/search
                    //     lost_predict_count = 0;

                    //     // ipc_ptz_stop(&handle, CHANNEL_DAY);

                    //     {
                    //         std::lock_guard<std::mutex> lk(mutex_last_cmd);
                    //         last_cmd = "STOP";
                    //     }

                    //     {
                    //         std::lock_guard<std::mutex> lk(mutex_in_position_mode);
                    //         in_position_mode = false;
                    //     }
                    // }
                }
            }

            PredictTargetMsg pred(
                msg.frame,
                msg.p,
                msg.delT,
                msg.objsize,
                msg.objtopleft,
                msg.objMaskscontour,
                msg.objMaskscentroid);

            pthread_mutex_lock(&predicttargetmutex);
            if (!predictTargetQueue.is_empty())
                predictTargetQueue.receive(); // drop stale
            predictTargetQueue.send(std::move(pred));
            pthread_cond_signal(&_pt_cond);
            pthread_mutex_unlock(&predicttargetmutex);
        }
        catch (...)
        {
            std::cerr << "[LOCK_TARGET] Exception\n";
        }
    }

    std::cout << "🛑 LOCK TARGET DISPLAY THREAD EXITED" << std::endl;
}

void LockTarget::auto_target_tracking(IPCHandle &handle)
{
    std::cout << "AUTO TARGET TRACKING THREAD STARTING\n";

    constexpr double TRACK_RATE = 1.0 / 30.0;
    constexpr double VEL_RATE = 1.0 / 60.0;
    constexpr double PTZ_RATE = 1.0 / 30.0;

    constexpr double DEAD_THRESH = 0.005;
    constexpr double POS_EXIT_THRESH = 2.5;
    constexpr double SLOW_THRESH = 3.8;
    constexpr double MID_THRESH = 6.0;

    constexpr double MAX_SPEED = 50.0;
    constexpr double MAX_SPEED_TILT = 50.0;

    constexpr double MIN_PAN_ACCEL = 25.0;
    constexpr double MAX_PAN_ACCEL = 50.0;
    constexpr double MIN_TILT_ACCEL = 20.0;
    constexpr double MAX_TILT_ACCEL = 50.0;

    double pan_err, tilt_err, last_err;

    double pan_err_pred_vel, tilt_err_pred_vel, last_err_pred_vel;
    double pan_err_pred_pos, tilt_err_pred_pos, last_err_pred_pos;

    // Filtering
    bool err_filter;
    double prev_filtered_pan_err = 0.0;
    double prev_filtered_tilt_err = 0.0;
    constexpr double ERR_FILTER_ALPHA = 0.3;

    // Latency constants
    constexpr double PTZ_LATENCY = 0.18;
    constexpr double VEL_LATENCY = 0.12;
    double p_t;

    while (running)
    {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_time).count();
        last_time = now;
        if (dt <= 0.0)
            dt = 0.001;

        try
        {
            // ============================================================
            // STOP camera if target was lost while moving (LOCK state only)
            // ============================================================
            // if (state == 1)
            // {
            //     if (lockindx != -1)   // target was previously locked
            //     {
            //         bool was_moving = false;

            //         {
            //             std::lock_guard<std::mutex> lk(mutex_last_cmd);
            //             was_moving = (last_cmd == "VEL" || last_cmd == "POS");
            //         }

            //         if (was_moving)
            //         {
            //             if (!det_found || !track_found)
            //             {
            //                 // Target lost → STOP cleanly
            //                 ipc_ptz_stop(&handle, CHANNEL_DAY);

            //                 {
            //                     std::lock_guard<std::mutex> lk(mutex_last_cmd);
            //                     last_cmd = "STOP";
            //                 }

            //                 {
            //                     std::lock_guard<std::mutex> lk(mutex_in_position_mode);
            //                     in_position_mode = false;
            //                 }

            //                 usleep(static_cast<int>(TRACK_RATE * 1e6));
            //                 continue;
            //             }
            //         }
            //     }
            // }

            if (state == 1)
            {
                bool lost = (!det_found || !track_found);

                if (lost && lockindx != -1 &&
                    kalman_track_list.find(lockindx) != kalman_track_list.end())
                {
                    if (lost_predict_count < MAX_LOST_PREDICT_FRAMES)
                    {
                        std::shared_ptr<KalmanTrack_IMM> &track =
                            kalman_track_list.at(lockindx);

                        if (!track)
                            continue; // safety guard

                        // ------------------------------------------------
                        // Step 1: Predict current position from IMM
                        // ------------------------------------------------
                        Eigen::VectorXd x_pred = track->predict();

                        double curr_x = x_pred(0);
                        double curr_y = x_pred(1);

                        // ------------------------------------------------
                        // Step 2: Compute error from image center
                        // ------------------------------------------------
                        pan_err =
                            ((curr_x - (WIDTH / 2.0)) / WIDTH) *
                            (_h_fov / std::pow(2.0, (_zoom_pos - 1)));

                        tilt_err =
                            -((curr_y - (HEIGHT / 2.0)) / HEIGHT) *
                            (v_fov / std::pow(2.0, (_zoom_pos - 1)));

                        last_err = std::max(std::abs(pan_err), std::abs(tilt_err));

                        lost_predict_count++;
                    }
                    else
                    {
                        // ------------------------------------------------
                        // Too many lost frames → UNLOCK cleanly
                        // ------------------------------------------------
                        //lockindx = -1;
                        //state = 0; // back to idle/search
                        //lost_predict_count = 0;

                        ipc_ptz_stop(&handle, CHANNEL_DAY);

                        {
                            std::lock_guard<std::mutex> lk(mutex_last_cmd);
                            last_cmd = "STOP";
                        }

                        {
                            std::lock_guard<std::mutex> lk(mutex_in_position_mode);
                            in_position_mode = false;
                        }
                    }
                }
            }

            // ============================================================
            // Detection + Tracking valid
            // ============================================================
            if (det_found && track_found)
            {
                if (state == 1 || state == 3)
                {
                    // Processing latency
                    p_t =
                        std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - process_time)
                            .count();

                    if (lockindx != -1 && !tracking_objects.empty())
                    {
                        lost_predict_count = 0;
                        auto &t = tracking_objects[lockindx];
                        double x = t[0];
                        double y = t[1];

                        if (x > 0 && x < WIDTH && y > 0 && y < HEIGHT)
                        {
                            // ------------------------------------------------
                            // Pixel → angle error
                            // ------------------------------------------------
                            pan_err =
                                ((x - (WIDTH / 2.0)) / WIDTH) *
                                ((1.0 / std::pow(2.0, zoom_pos - 1)) * _h_fov);

                            tilt_err =
                                -((y - (HEIGHT / 2.0)) / HEIGHT) *
                                ((1.0 / std::pow(2.0, zoom_pos - 1)) * v_fov);

                            last_err = std::round(
                                           std::max(std::abs(pan_err), std::abs(tilt_err)) * 100.0) /
                                       100.0;

                            // ------------------------------------------------
                            // Prediction lead
                            // ------------------------------------------------
                            double pos_lead =
                                4.0 * (p_t + PTZ_LATENCY + TRACK_RATE + PTZ_RATE);

                            double vel_lead =
                                p_t + VEL_LATENCY + VEL_RATE;

                            int frames_ahead_pos =
                                std::max(1, static_cast<int>(std::round(pos_lead * FPS)));

                            int frames_ahead_vel =
                                std::max(1, static_cast<int>(std::round(vel_lead * FPS)));

                            auto &track = kalman_track_list[lockindx];

                            Point2D predicted_point;
                            // std::vector<Point2D> all_predictions;
                            std::vector<double> curr_pos = {x, y};
                            std::vector<std::vector<double>> preds_pos =
                                track->predict_n_steps(dt, frames_ahead_pos, curr_pos); // preds_pos, );

                            std::vector<std::vector<double>> preds_vel;             // =
                            track->predict_n_steps(dt, frames_ahead_vel, curr_pos); // preds_vel, );

                            if (!preds_pos.empty())
                            {
                                const std::vector<double> &last = preds_pos.back();

                                double xp = last[0];
                                double yp = last[1];

                                pan_err_pred_pos =
                                    ((xp - (WIDTH / 2.0)) / WIDTH) *
                                    _h_fov / std::pow(2.0, zoom_pos - 1);

                                tilt_err_pred_pos =
                                    -((yp - (HEIGHT / 2.0)) / HEIGHT) *
                                    v_fov / std::pow(2.0, zoom_pos - 1);

                                last_err_pred_pos =
                                    std::max(std::abs(pan_err_pred_pos),
                                             std::abs(tilt_err_pred_pos));
                            }

                            if (!preds_vel.empty())
                            {
                                const std::vector<double> &last = preds_vel.back();

                                double xv = last[0];
                                double yv = last[1];

                                pan_err_pred_vel =
                                    ((xv - (WIDTH / 2.0)) / WIDTH) *
                                    _h_fov / std::pow(2.0, zoom_pos - 1);

                                tilt_err_pred_vel =
                                    -((yv - (HEIGHT / 2.0)) / HEIGHT) *
                                    v_fov / std::pow(2.0, zoom_pos - 1);

                                last_err_pred_vel =
                                    std::max(std::abs(pan_err_pred_vel),
                                             std::abs(tilt_err_pred_vel));
                            }

                            // ------------------------------------------------
                            // Optional low-pass filtering
                            // ------------------------------------------------
                            if (err_filter)
                            {
                                pan_err =
                                    ERR_FILTER_ALPHA * pan_err +
                                    (1.0 - ERR_FILTER_ALPHA) * prev_filtered_pan_err;

                                tilt_err =
                                    ERR_FILTER_ALPHA * tilt_err +
                                    (1.0 - ERR_FILTER_ALPHA) * prev_filtered_tilt_err;

                                prev_filtered_pan_err = pan_err;
                                prev_filtered_tilt_err = tilt_err;
                            }
                        }
                    }
                }
            }

            // std::cout << "Exited Pos Exit Thres from Pos Mode\n"
            //           << "last error: " << last_err << "\n"
            //           << "mutex entered flag: " << just_entered_pos << "\n"
            //           << "entered counter: " << just_entered_pos_counter << "\n"
            //           << "last cmd: " << last_cmd << "\n"
            //           << "in position mode: " << in_position_mode << "\n"
            //           << "start position movement: " << start_movement << "\n";

            // ============================================================
            // No error → stop and skip movement
            // ============================================================
            if (pan_err == 0.0 && tilt_err == 0.0)
            {
                {
                    std::lock_guard<std::mutex> lock(tracking_mutex);
                    tracking_data.pan_error = 0.0;
                    tracking_data.tilt_error = 0.0;
                    tracking_data.timestamp = std::chrono::steady_clock::now();
                }

                {
                    std::lock_guard<std::mutex> lk(mutex_last_cmd);
                    last_cmd = "STOP";
                }

                if (cam_file_option == 1 && camera_type == 2)
                {
                    ipc_ptz_stop(&handle, CHANNEL_DAY);
                }

                usleep(static_cast<int>(TRACK_RATE * 1e6));
                continue;
            }

            // ================= DEAD BAND =================
            if (last_err < DEAD_THRESH)
            {
                if (last_cmd != "STOP")
                {
                    pan_err = 0.0;
                    tilt_err = 0.0;

                    {
                        std::lock_guard<std::mutex> tlock(tracking_mutex);
                        tracking_data.pan_error = 0.0;
                        tracking_data.tilt_error = 0.0;
                        tracking_data.timestamp = std::chrono::steady_clock::now();
                    }

                    std::lock_guard<std::mutex> lk(mutex_last_cmd);
                    last_cmd = "STOP";

                    if (cam_file_option == 1 && camera_type == 2)
                    {
                        ipc_ptz_stop(&handle, CHANNEL_DAY);
                    }

                    std::cout << "Camera Stopped Dead Thres\n";
                }

                usleep(static_cast<int>(TRACK_RATE * 1e6));
                continue;
            }

            // ================= MODE SWITCHING =================
            auto nowt = std::chrono::steady_clock::now();
            double since_switch =
                std::chrono::duration<double>(nowt - last_switch_time).count();

            bool can_switch = since_switch >= switch_dwell;

            if (in_position_mode)
            {
                if (last_err > POS_EXIT_THRESH && last_cmd == "POS" && can_switch)
                {
                    {
                        std::lock_guard<std::mutex> lk(mutex_in_position_mode);
                        in_position_mode = false;
                    }

                    last_switch_time = nowt;

                    {
                        std::lock_guard<std::mutex> lk(mutex_entered_pos);
                        just_entered_pos = false;
                    }
                    {
                        std::lock_guard<std::mutex> lk(mutex_entered_pos_counter);
                        just_entered_pos_counter = 0;
                    }
                    {
                        std::lock_guard<std::mutex> lk(mutex_start_movement);
                        start_movement = false;
                    }

                    std::cout << "Exited Pos Exit Thres from Pos Mode\n";
                }
            }
            else
            {
                if (last_err < POS_EXIT_THRESH && last_cmd != "POS" && can_switch)
                {
                    std::cout << "Entered Pos Exit Thres from Vel Mode\n";

                    trap_pan.reset();
                    trap_tilt.reset();

                    {
                        std::lock_guard<std::mutex> lk(mutex_in_position_mode);
                        in_position_mode = true;
                    }
                    {
                        std::lock_guard<std::mutex> lk(mutex_start_movement);
                        start_movement = true;
                    }
                }
            }

            // ================= POSITION MODE =================
            auto pos_elapsed =
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - last_pos_time)
                    .count();

            if (pos_elapsed > PTZ_RATE)
            {
                if (in_position_mode && start_movement)
                {
                    if (last_cmd != "POS")
                    {
                        {
                            std::lock_guard<std::mutex> lk(mutex_last_cmd);
                            last_cmd = "POS";
                        }

                        trap_pan.reset();
                        trap_tilt.reset();

                        {
                            std::lock_guard<std::mutex> lk(mutex_entered_pos);
                            just_entered_pos = true;
                        }
                        {
                            std::lock_guard<std::mutex> lk(mutex_entered_pos_counter);
                            just_entered_pos_counter = 0;
                        }

                        std::cout << "Entered Near band\n";
                    }

                    double pan_err_used = pan_err;
                    double tilt_err_used = tilt_err;

                    if (cam_pan_found && cam_tilt_found)
                    {
                        double new_pan = _pan_pos + pan_err_used;
                        double new_tilt = _tilt_pos + tilt_err_used;

                        cam_pan_found = false;
                        cam_tilt_found = false;

                        // prev_cam_pan_pos  = new_pan;
                        // prev_cam_tilt_pos = new_tilt;

                        try
                        {
                            if (cam_file_option == 1 && camera_type == 2)
                            {
                                ipc_ptz_set_position(&handle, CHANNEL_DAY, 50, new_pan, new_tilt);

                                last_pos_time = std::chrono::steady_clock::now();
                            }

                            {
                                std::lock_guard<std::mutex> tlock(tracking_mutex);
                                tracking_data.pan_error = pan_err_used;
                                tracking_data.tilt_error = tilt_err_used;
                                tracking_data.cur_cam_pan_speed = -1;
                                tracking_data.cur_cam_tilt_speed = -1;
                                tracking_data.timestamp = std::chrono::steady_clock::now();
                            }
                        }
                        catch (...)
                        {
                            std::cerr << "[PTZ] Movement failed\n";
                        }
                    }

                    // Clear just_entered_pos after 3 cycles
                    if (just_entered_pos_counter >= 3)
                    {
                        std::lock_guard<std::mutex> lk(mutex_entered_pos);
                        just_entered_pos = false;
                    }
                    else
                    {
                        std::lock_guard<std::mutex> lk(mutex_entered_pos_counter);
                        just_entered_pos_counter++;
                    }

                    usleep(static_cast<int>(PTZ_RATE * 1e6));
                    continue;
                }
            }

            // ===== Velocity Mode =====
            auto vel_elapsed =
                std::chrono::duration<double>(now - last_vel_time).count();

            if (vel_elapsed > VEL_RATE && last_err > POS_EXIT_THRESH)
            {
                double desired_pan_speed =
                    std::copysign(
                        std::min(MAX_SPEED,
                                 std::sqrt(2.0 * MAX_PAN_ACCEL * std::abs(pan_err))),
                        pan_err);

                double desired_tilt_speed =
                    std::copysign(
                        std::min(MAX_SPEED_TILT,
                                 std::sqrt(2.0 * MAX_TILT_ACCEL * std::abs(tilt_err))),
                        tilt_err);

                double cmd_pan_speed = trap_pan.update_dynamic(
                    desired_pan_speed, dt, pan_err,
                    SLOW_THRESH, MID_THRESH,
                    MIN_PAN_ACCEL, MAX_PAN_ACCEL);

                double cmd_tilt_speed = trap_tilt.update_dynamic(
                    desired_tilt_speed, dt, tilt_err,
                    SLOW_THRESH, MID_THRESH,
                    MIN_TILT_ACCEL, MAX_TILT_ACCEL);

                int pan_speed = static_cast<int>(std::abs(cmd_pan_speed));
                int tilt_speed = static_cast<int>(std::abs(cmd_tilt_speed));

                if (cam_file_option == 1 && camera_type == 2)
                {
                    if (cmd_pan_speed > 0)
                        ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_RIGHT, pan_speed);
                    else if (cmd_pan_speed < 0)
                        ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_LEFT, pan_speed);

                    if (cmd_tilt_speed > 0)
                        ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_UP, tilt_speed);
                    else if (cmd_tilt_speed < 0)
                        ipc_ptz_move(&handle, CHANNEL_DAY, MOVE_DOWN, tilt_speed);
                }

                {
                    std::lock_guard<std::mutex> lock(tracking_mutex);
                    tracking_data.pan_error = pan_err;
                    tracking_data.tilt_error = tilt_err;
                    tracking_data.cur_cam_pan_speed = pan_speed;
                    tracking_data.cur_cam_tilt_speed = tilt_speed;
                    tracking_data.timestamp = now;
                }

                last_vel_time = now;
            }
        }
        catch (const std::exception &e)
        {
            std::cerr << "[auto_target_tracking] " << e.what() << std::endl;
        }

        usleep(static_cast<int>(TRACK_RATE * 1e6));
    }

    std::cout << "🛑 AUTO TARGET TRACKING EXITED\n";
}

void LockTarget::FCSControlThread(FCS_Frame gsf, Serial &gsfser)
{
    std::cout << "🎯 FCS Control Thread Starting..." << std::endl;
    double pan_error_fcs, tilt_error_fcs;
    double pan_speed, tilt_speed;
    double fcs_cmd_pan, fcs_cmd_tilt;
    double T_GUN = 0.08; // # 80 ms
    while (running)
    {
        try
        {
            // if (!with_fcs || !hardware)
            //     continue;

            TrackingData local;
            {
                std::lock_guard<std::mutex> lock(tracking_mutex);
                local = tracking_data;
            }

            if (state == 1)
            {
                pan_error_fcs = local.pan_error;
                tilt_error_fcs = local.tilt_error;
                pan_speed = local.cur_cam_pan_speed;
                tilt_speed = local.cur_cam_tilt_speed;
            }
            else if (state == 3)
            {
                pan_error_fcs = local.pred_pan_error;
                tilt_error_fcs = local.pred_tilt_error;
                pan_speed = local.cur_cam_pan_speed;
                tilt_speed = local.cur_cam_tilt_speed;
            }
            else
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }

            std::cout << "FCS Thread\n"
                      << "pan error: " << pan_error_fcs << "\n"
                      << "tilt error: " << tilt_error_fcs << "\n"
                      << "pan speed: " << pan_speed << "\n"
                      << "pan error: " << tilt_speed << "\n";

            auto now = std::chrono::steady_clock::now();
            auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - local.timestamp).count();
            if (age > 200)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }

            if(in_position_mode)
            {
                fcs_cmd_pan = pan_error_fcs;
                fcs_cmd_tilt = tilt_error_fcs;
            }
            else
            {
                fcs_cmd_pan = pan_error_fcs + (T_GUN * pan_speed);
                fcs_cmd_tilt = tilt_error_fcs  + (T_GUN * tilt_speed);
            }
            

            if (with_fcs || hardware)
            {
                CalSendGunServoMovement(fcs_cmd_pan, fcs_cmd_tilt, gsf, gsfser);

                std::lock_guard<std::mutex> lock(tracking_mutex);
                tracking_data.pan_error = 0.0;
                tracking_data.tilt_error = 0.0;
                tracking_data.pred_pan_error = 0.0;
                tracking_data.pred_tilt_error = 0.0;
                tracking_data.cur_cam_pan_speed = -1;
                tracking_data.cur_cam_tilt_speed = -1;
                tracking_data.timestamp = now;
            }
        }
        catch (const std::exception &e)
        {
            std::cerr << "[FCS] Exception: " << e.what() << std::endl;
        }

        // std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 10 Hz
        usleep(20000);
    }

    std::cout << "🛑 FCS Control Thread Exited" << std::endl;
}

void LockTarget::CalSendGunServoMovement(
    double pan_abs,
    double tilt_abs,
    FCS_Frame gsf,
    Serial &gsfser)
{
    std::vector<uint8_t> gsf_f;

    /* Compose Gun Servo (Pan–Tilt) Command
       pack_type = 1 (Gun Servo Movement) */
    gsf_f = gsf.compose(
        5U,
        std::to_string(pan_abs),
        std::to_string(tilt_abs));

    std::cout << "Gun Servo Frame bytes: ";
    for (const auto b : gsf_f)
    {
        std::cout
            << std::hex
            << std::setfill('0')
            << std::setw(2)
            << static_cast<int>(b)
            << " ";
    }
    std::cout << std::dec << std::endl;

    /* Convert frame to raw byte string */
    std::string gun_packet;
    gun_packet.assign(
        reinterpret_cast<const char *>(gsf_f.data()),
        gsf_f.size());

    /* Send packet to FCS */
    gsfser.send_packet(gun_packet);
}


// Draws detected object bounding boxes on supplied video frame
void LockTarget::drawMarkerToFrame(int cx, int cy, cv::Mat &frame)
{
    // Draw a rectangle displaying the bounding box
    cv::drawMarker(frame, cv::Point(cx, cy), cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 20, 2);
}
void LockTarget::drawMarkerToFrame_kalman(int cx, int cy, cv::Mat &frame)
{
    // Draw a rectangle displaying the bounding box
    cv::drawMarker(frame, cv::Point(cx, cy), cv::Scalar(0, 255, 0), cv::MARKER_CROSS, 20, 2);
}

void LockTarget::PTUCmd(IPCHandle &handle) //,FCS_Frame gsf,
{
    try
    {

        while (running)
        {

            // printf("Outside PTU Cmd ---------------------------------------------------------------------------------------------------------\n");
            // if ((!tracking_objects.empty() && tracking_objects.find(lockindx) != tracking_objects.end()) && (state == 3 || state == 1 || state == 0) && lockindx != -1 && det_found && track_found && hardware)
            // {
            // if (ipc_is_connected(&handle))
            // {
            // printf("Inside PTU Cmd ---------------------------------------------------------------------------------------------------------\n");
            // printf("2. Get Pan Tilt Values:\n");
            printf("-----------------------\n");
            PTZStatus status;
            pthread_mutex_lock(&curr_pos_mutex);
            int result = ipc_get_ptz_status(&handle, &status);
            // printf("ipc_get_ptz_status() = %d\n", result);
            if (result == IPC_SUCCESS && status.state == 100)
            {
                _pan_pos = status.pan;
                _tilt_pos = status.tilt;

                cam_pan_found = true;
                cam_tilt_found = true;
                printf("Current Pan Position: %.2f degrees\n", status.pan);
                printf("Current Tilt Position: %.2f degrees\n", status.tilt);
                printf("State/Ack: %d\n", status.state);
            }

            pthread_mutex_unlock(&curr_pos_mutex);

            usleep(1000);
        }
    }
    catch (...)
    {
        cout << "Read PTU Cmd Exception.\n";
    }
}

void LockTarget::ReadFOVZoom(IPCHandle &handle)
{
    try
    {

        while (running)
        {

            if ((!tracking_objects.empty() && tracking_objects.find(lockindx) != tracking_objects.end()) && (state == 3 || state == 1) && lockindx != -1 && det_found && track_found && hardware)
            {
                pthread_mutex_lock(&zoom_fov_mutex);

                if (camera_channel == CHANNEL_DAY)
                {
                    // Day Camera (Channel 0)
                    float day_min_focal, day_max_focal, day_cur_focal, day_cur_zoom;
                    int result = ipc_get_day_focal_info(&handle, &day_min_focal, &day_max_focal, &day_cur_focal, &day_cur_zoom);
                    printf("ipc_get_day_focal_info() = %d\n", result);
                    if (result == IPC_SUCCESS)
                    {
                        _zoom_pos = day_cur_zoom;
                    }

                    float day_fov;
                    result = ipc_get_fov(&handle, CHANNEL_DAY, &day_fov);
                    printf("ipc_get_fov(&handle, CHANNEL_DAY, &fov) = %d, FOV: %.2f\n", result, day_fov);
                    if (result == IPC_SUCCESS)
                    {
                        _h_fov = day_fov;
                        v_fov = _h_fov * CAMERA_HEIGHT / CAMERA_WIDTH;
                    }
                }
                else
                {
                    // Thermal Camera (Channel 1)
                    float thermal_max_zoom, thermal_cur_zoom;
                    int result = ipc_get_thermal_zoom_info(&handle, &thermal_max_zoom, &thermal_cur_zoom);
                    printf("ipc_get_thermal_zoom_info() = %d\n", result);
                    if (result == IPC_SUCCESS)
                    {
                        _zoom_pos = thermal_cur_zoom;
                    }

                    float thermal_fov;
                    result = ipc_get_fov(&handle, CHANNEL_THERMAL, &thermal_fov);
                    printf("ipc_get_fov(&handle, CHANNEL_THERMAL, &fov) = %d, FOV: %.2f\n", result, thermal_fov);
                    if (result == IPC_SUCCESS)
                    {
                        _h_fov = thermal_fov;
                        v_fov = _h_fov * CAMERA_HEIGHT / CAMERA_WIDTH;
                    }
                }

                printf("\n");

                pthread_mutex_unlock(&zoom_fov_mutex);
            }

            usleep(1000000);
        }
    }
    catch (...)
    {
        cout << "Read FOV Zoom Cmd Exception.\n";
    }
}