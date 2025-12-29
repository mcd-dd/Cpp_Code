#include <object_tracker.h>

// Constructor
ObjectTracker::ObjectTracker()
{
    std::cout << "Initialised the tracker" << std::endl;
    _numFramesTracked = 0;

    // Initialize the object tracker
    tracker.init();

    // threed_tracker.init();

    ot_start_time = std::chrono::steady_clock::now();

    kt_start_time = clock();
}

// Destructor
ObjectTracker::~ObjectTracker() {};

// TrackObject based on the measured location of the objects
void ObjectTracker::trackObject(std::vector<Point2D> &input, float &delT, std::vector<cv::Size2f> objsize, std::vector<Point2D> topleft, std::vector<int> classid) //,IPCHandle& handle)
{
    // Update the tracker
    if(kf_type == 1)
    {
        tracker.updateTracks_v1(input, delT, objsize, topleft, classid); //,handle);
    }
    else
    {
        // threed_tracker.updateTracks_v1(input, delT, objsize, topleft, classid);
    }
}

// Track Objects in the queue of Detected frames
void ObjectTracker::trackObjectInQueue(MessageQueue<TrackingMsg> &trackq, MessageQueue<LockTargetMsg> &locktargettrackq) //,IPCHandle& handle)
{
    try
    {
        kt_start_time = clock();
        float delT = 0.0;
        std::cout << "Starting Track Object Thread" << std::endl;
        while (running)
        {
            
            pthread_mutex_lock(&trackingmutex);
            while (trackq.is_empty())
            {
                pthread_cond_wait(&_ot_cond, &trackingmutex);
            }
            pthread_mutex_unlock(&trackingmutex);

            TrackingMsg tracking_msg = trackq.receive();            

            track_found = false;
            if (det_found)
            {

                // kt_end_time = clock();
                // delT = ((float)(kt_end_time - kt_start_time) / CLOCKS_PER_SEC * 1000) * 0.001;
                // kt_start_time = clock();

                auto now = std::chrono::steady_clock::now();
                std::chrono::duration<float> elapsed = now - ot_start_time;
                float delT = elapsed.count(); // seconds
                ot_start_time = now;

                // Track object
                trackObject(tracking_msg.p, delT, tracking_msg.objsize, tracking_msg.objtopleft, tracking_msg.classid); //,handle);

                if(kf_type == 1)
                {
                    // Get the predicted tracks of the tracked objects
                    std::vector<Point2D> tracked_points = tracker.getTracks_v1();

                    if (!kalman_track_list.empty())
                    {
                        if (kalman_track_list.size() > 0)
                        {
                            track_found = true;
                            displayTrackID(tracking_msg.frame, tracking_msg.p, tracking_msg.objsize);
                        }
                    }
                }
                else
                {
                    // Get the predicted tracks of the tracked objects
                    // std::vector<Point3D> tracked_points = threed_tracker.getTracks_v1();

                    // if (!threed_kalman_track_list.empty())
                    // {
                    //     if (threed_kalman_track_list.size() > 0)
                    //     {
                    //         track_found = true;
                    //         displayTrackID(tracking_msg.frame, tracking_msg.p, tracking_msg.objsize);
                    //     }
                    // }
                }
            }

            cv::putText(tracking_msg.frame, "State: " + std::to_string(state), cv::Point(0, 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 255));

            cv::putText(tracking_msg.frame, "Lock Indx: " + std::to_string(lockindx), cv::Point(70, 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 255));
            
            if (!tracking_objects.empty())
            {
                cv::putText(tracking_msg.frame, "Tracks: " + std::to_string(tracking_objects.size()), cv::Point(200, 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 255));
            }

            LockTargetMsg locktargetmsg(tracking_msg.frame, tracking_msg.p, tracking_msg.delT, tracking_msg.objsize, tracking_msg.objtopleft, tracking_msg.objMaskscontour, tracking_msg.objMaskscentroid);
            // std::lock_guard<std::mutex> guard3(targettrackingmutex);
            // locktargettrackq.send(std::move(locktargetmsg));
            // _lt_cond.notify_one();

            pthread_mutex_lock(&targettrackingmutex);
            // Instead of trackq.send(...)
            if (!locktargettrackq.is_empty()) {
                locktargettrackq.receive();   // drop old result
            }
            locktargettrackq.send(std::move(locktargetmsg));
            pthread_cond_signal(&_lt_cond);
            pthread_mutex_unlock(&targettrackingmutex);

            _numFramesTracked++;

            if (_numFramesTracked % 10 == 0)
            {
                // std::cout << "Tracked " << _numFramesTracked << " frames" << std::endl;
            }
        }
    }
    catch (...)
    {
        cout << "Object Tracker.\n";
    }
}

void ObjectTracker::addTrackingInfoToFrame(cv::Mat &frame, std::vector<Point2D> &measured, std::vector<Point2D> &tracked)
{
    // Add red circle to the Tracked location
    for (auto &p : tracked)
    {
        cv::circle(frame, cv::Point(p.x, p.y), 6, cv::Scalar(0, 0, 255), -1);
    }

    // Add green circle to the detected location
    for (auto &p : measured)
    {
        cv::circle(frame, cv::Point(p.x, p.y), 3, cv::Scalar(0, 255, 0), -1);
    }
}

void ObjectTracker::displayTrackID(cv::Mat &frame, std::vector<Point2D> &input, std::vector<cv::Size2f> objsize)
{
    int indx = 0;
    // cout << "Inside Display Track ID" << endl;
    if (!tracking_objects.empty())
    {
        //cout << "No of tracks:" << tracking_objects.size() << endl;
    }

    float *curr_t_tlwh = new float[4];

    if (!tracking_objects.empty())
    {
        if (tracking_objects.size() > 0)
        {

            // cout << "tracking objects size > 0" << endl;

            for (auto t = tracking_objects.cbegin(); t != tracking_objects.cend(); ++t)
            {

                // cout << "Inside iterator tracking objects" << endl;
                if (!tracking_objects_not_found.empty())
                {
                    if (tracking_objects_not_found.size() > 0)
                    {
                        // cout << "tracking objects not found size > 0" << endl;
                        if ((tracking_objects_not_found.find(t->first) == tracking_objects_not_found.end()))
                        {
                            // cout << "tracking objects not found does not contain t->first" << endl;
                            std::string trcklabel = "Track: " + std::to_string(t->first);
                            // cout << trcklabel << endl;

                            curr_t_tlwh[0] = tracking_objects.at(t->first)[0];
                            curr_t_tlwh[1] = tracking_objects.at(t->first)[1];
                            curr_t_tlwh[2] = tracking_objects.at(t->first)[2];
                            curr_t_tlwh[3] = tracking_objects.at(t->first)[3];

                            // Add the label at the top of the bounding box
                            int baseLine;
                            int left;
                            int top;
                            int right;
                            int bottom;

                            //std::cout << "track array size 1" << curr_t_tlwh[0] << endl;
                            //std::cout << "track array size 1" << curr_t_tlwh[1] << endl;
                            //std::cout << "track array size 1" << curr_t_tlwh[2] << endl;
                            //std::cout << "track array size 1" << curr_t_tlwh[4] << endl;

                            left = int(curr_t_tlwh[0] - (curr_t_tlwh[2] / 2));
                            top = int(curr_t_tlwh[1] - (curr_t_tlwh[3] / 2));

                            right = int(curr_t_tlwh[0] + (curr_t_tlwh[2] / 2));
                            bottom = int(curr_t_tlwh[1] + (curr_t_tlwh[3] / 2));

                            cv::Size labelSize = getTextSize(trcklabel, cv::FONT_HERSHEY_SIMPLEX, 0.4, 1, &baseLine);

                            top = std::max(top, labelSize.height);
                            cv::putText(frame, trcklabel, cv::Point(left, top - 25), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255));

                            if (t->first == lockindx)
                            {
                                float x_error;
                                float y_error;
                                std::ostringstream fps_label;
                                std::ostringstream fps_label1;

                                x_error = (((curr_t_tlwh[0] - (WIDTH / 2)) / WIDTH) * 45);
                                y_error = (((curr_t_tlwh[1] - (HEIGHT / 2)) / HEIGHT) * 35);

                                fps_label << std::fixed << std::setprecision(2) << x_error;
                                fps_label1 << std::fixed << std::setprecision(2) << y_error;

                                std::string trckerrorlabel = fps_label.str() + "," + fps_label1.str();

                                cv::putText(frame, trckerrorlabel, cv::Point(left, top - 5), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255));
                            }
                        }
                        else
                        {
                        }

                        indx++;
                    }
                }
                else
                {
                    // cout << "tracking objects not found size < 0" << endl;

                    std::string trcklabel = "Track: " + std::to_string(t->first);
                    // cout << trcklabel << endl;

                    curr_t_tlwh[0] = tracking_objects.at(t->first)[0];
                    curr_t_tlwh[1] = tracking_objects.at(t->first)[1];
                    curr_t_tlwh[2] = tracking_objects.at(t->first)[2];
                    curr_t_tlwh[3] = tracking_objects.at(t->first)[3];

                    // Add the label at the top of the bounding box
                    int baseLine;
                    int left;
                    int top;
                    int right;
                    int bottom;
                    //std::cout << "track array size 2" << curr_t_tlwh[0] << endl;
                    //std::cout << "track array size 2" << curr_t_tlwh[1] << endl;
                    //std::cout << "track array size 2" << curr_t_tlwh[2] << endl;
                    //std::cout << "track array size 2" << curr_t_tlwh[3] << endl;

                    left = int(curr_t_tlwh[0] - (curr_t_tlwh[2] / 2));
                    top = int(curr_t_tlwh[1] - (curr_t_tlwh[3] / 2));

                    right = int(curr_t_tlwh[0] + (curr_t_tlwh[2] / 2));
                    bottom = int(curr_t_tlwh[1] + (curr_t_tlwh[3] / 2));

                    cv::Size labelSize = getTextSize(trcklabel, cv::FONT_HERSHEY_SIMPLEX, 0.4, 1, &baseLine);

                    top = std::max(top, labelSize.height);
                    cv::putText(frame, trcklabel, cv::Point(left, top - 25), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255));

                    if (t->first == lockindx)
                    {
                        float x_error;
                        float y_error;
                        std::ostringstream fps_label;
                        std::ostringstream fps_label1;

                        x_error = (((curr_t_tlwh[0] - (WIDTH / 2)) / WIDTH) * 45);
                        y_error = (((curr_t_tlwh[1] - (HEIGHT / 2)) / HEIGHT) * 35);

                        fps_label << std::fixed << std::setprecision(2) << x_error;
                        fps_label1 << std::fixed << std::setprecision(2) << y_error;

                        std::string trckerrorlabel = fps_label.str() + "," + fps_label1.str();
                        cv::putText(frame, trckerrorlabel, cv::Point(left, top - 5), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255));
                    }

                    indx++;
                }
            }
        }
    }

    if (curr_t_tlwh != NULL)
    {
        delete curr_t_tlwh;
        curr_t_tlwh = NULL;
    }

    // cout << "display track id ends" << endl;
}
