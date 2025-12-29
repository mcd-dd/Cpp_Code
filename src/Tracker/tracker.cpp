#include <tracker.h>

// Initialize the tracker
void Tracker::init()
{
	_numTracks = 0;
	_maxAssociationDist = 0.5;
}

// computes cost between the two points
inline double computeCost(Point2D p1, Point2D p2)
{																			 //, Point2D vel){
	return (std::sqrt(std::pow(p1.x - p2.x, 2) + std::pow(p1.y - p2.y, 2))); //*(vel - (p2-p1)).norm());
}

// computes cost between the two points
double Tracker::computeIOUCost(float *t_tlwh, float *o_tlwh)
{
	float br_t_1 = t_tlwh[0] + t_tlwh[2];
	float br_t_2 = t_tlwh[1] + t_tlwh[3];
	float br_o_1 = o_tlwh[0] + o_tlwh[2];
	float br_o_2 = o_tlwh[1] + o_tlwh[3];

	float tl_1 = max(t_tlwh[0], o_tlwh[0]);
	float tl_2 = max(t_tlwh[1], o_tlwh[1]);

	float br_1 = min(br_t_1, br_o_1);
	float br_2 = min(br_t_2, br_o_2);

	float w = br_1 - tl_1;
	w = (w < 0) ? 0 : w;

	float h = br_2 - tl_2;
	h = (h < 0) ? 0 : h;

	float area_intersection = w * h;

	float area_obj = o_tlwh[2] * o_tlwh[3];

	float area_track = t_tlwh[2] * t_tlwh[3];

	return (area_intersection / (area_track + area_obj - area_intersection));
}

// Find the distance of point p to the track
std::vector<double> Tracker::findDistToTracks(const Point2D &p)
{
	std::vector<double> out;
	for (auto &t : tracks)
	{
		out.push_back(computeCost(t->getPos(), p)); //, t->getVel()));
	}
	return out;
}

// Update the tracker with the new input
void Tracker::updateTracks_v1(std::vector<Point2D> &input, float delT, std::vector<cv::Size2f> objsize, std::vector<Point2D> topleft, std::vector<int> classid) //, IPCHandle& handle)
{

	try
	{
		assign_tracks = true;

		// Run predition on available Tracks
		if (!kalman_track_list.empty())
		{
			for (auto const &t : kalman_track_list)
			{
				(t.second)->predict(); //(delT);
			}
		}

		// Clear previous points
		if (!prev_points.empty())
		{
			for (auto pr : prev_points)
			{
				// cout << "previous x:" << pr.x << endl;
				// cout << "previous y:" << pr.y << endl;
			}
		}

		// Print Tracking Data
		if (!tracking_objects.empty())
		{
			for (auto t = tracking_objects.cbegin(); t != tracking_objects.cend(); ++t)
			{
				// cout << "track x:" << t->second[0] << endl;
				// cout << "track y:" << t->second[1] << endl;
				// cout << "track width:" << t->second[2] << endl;
				// cout << "track height:" << t->second[3] << endl;
			}
		}

		copy_input.clear();
		copy_input1.clear();
		if (!input.empty())
		{
			// Copy input points
			copy_input = input;
			copy_input1 = input;
		}
		int i_d_x_1 = 0;

		if (!input.empty())
		{
			b_t_tlwh = new float[4];
			b_i_tlwh = new float[4];
			b_oe_tlwh = new float[4];
			to_t_tlwh = new float[4];
			a_t_tlwh = new float[4];
			curr_t_tlwh = new float[4];
			up_t_tlwh = new float[4];
			pt = new float[4];

			indx_found_list.clear();

			// First 2 frames
			if (gtrack_counter < 2)
			{
				for (auto p : prev_points)
				{
					int indx = 0;
					float min_distance = max_Centroid_distance;
					float max_IOU_Cost = min_IOU_Cost;
					bool object_exists = false;
					int indxfound = 0;
					for (auto i : input)
					{

						// cout << "p.x" << p.x << endl;
						// cout << "p.y" << p.y << endl;
						// cout << "i.x" << i.x << endl;
						// cout << "i.y" << i.y << endl;

						float centroid_distance = computeCost(p, i);

						// cout << "Centroid distance" << centroid_distance << endl;

						b_t_tlwh[0] = input.at(indx).x;
						b_t_tlwh[1] = input.at(indx).y;
						b_t_tlwh[2] = objsize.at(indx).width;
						b_t_tlwh[3] = objsize.at(indx).height;

						b_i_tlwh[0] = p.x;
						b_i_tlwh[1] = p.y;
						b_i_tlwh[2] = objsize.at(indx).width;
						b_i_tlwh[3] = objsize.at(indx).height;

						float IOU_Cost = computeIOUCost(b_t_tlwh, b_i_tlwh);
						// cout << "IOU Cost" << IOU_Cost << endl;

						if (centroid_distance < min_distance && IOU_Cost > max_IOU_Cost)
						{
							indxfound = indx;

							min_distance = centroid_distance;
							max_IOU_Cost = IOU_Cost;

							object_exists = true;
						}

						indx++;
					}

					if (object_exists)
					{
						// cout << "Found Object" << endl;

						b_oe_tlwh[0] = input.at(indxfound).x;
						b_oe_tlwh[1] = input.at(indxfound).y;
						b_oe_tlwh[2] = 0; // objsize.at(indxfound).width;
						b_oe_tlwh[3] = 0; // objsize.at(indxfound).height;

						// Kalman Track Initialize and assign the values
						std::shared_ptr<KalmanTrack_IMM> kt;
						if (pixel_angle_kalman == 1)
						{
							// kt->init(input.at(indxfound), delT, gtrack_id, objsize.at(indxfound), classid.at(indxfound));
							std::vector<double> p = {input.at(indxfound).x, input.at(indxfound).y};
							kt = std::make_shared<KalmanTrack_IMM>(p, delT, 1.0, 1.0, gtrack_id);
						}
						else
						{
							// float curr_pan_error_angle = ((p.x - (WIDTH / 2)) / WIDTH) * (1/(std::pow(2,(zoom_pos-1))) * hfov); // #12  #45
							// float curr_tilt_error_angle = -((p.y - (HEIGHT / 2)) / HEIGHT) * (1/(std::pow(2,(zoom_pos-1))) * vfov);

							float curr_pan_error_angle = ((p.x - (WIDTH / 2)) / WIDTH) * (1 / (std::pow(2, (_zoom_pos - 1))) * _h_fov); // #12  #45
							float curr_tilt_error_angle = -((p.y - (HEIGHT / 2)) / HEIGHT) * (1 / (std::pow(2, (_zoom_pos - 1))) * v_fov);

							float total_pan_abs_angle = _pan_pos + curr_pan_error_angle;
							float total_tilt_abs_angle = _tilt_pos + curr_tilt_error_angle;

							// std::cout << "Total angle for kalman ----- x: " << total_pan_abs_angle << " y:" << total_tilt_abs_angle << std::endl;

							Point2D angle_pt;
							angle_pt.x = total_pan_abs_angle;
							angle_pt.y = total_tilt_abs_angle;

							// std::shared_ptr<KalmanTrack> kt = std::make_shared<KalmanTrack>();

							// kt->init(angle_pt, delT, gtrack_id, objsize.at(indxfound), classid.at(indxfound));
						}

						kalman_track_list[gtrack_id] = std::move(kt);

						tracking_objects[gtrack_id] = std::array<float, 4>{b_oe_tlwh[0], b_oe_tlwh[1], b_oe_tlwh[2], b_oe_tlwh[3]};
						track_id_detection_no[gtrack_id] = indxfound;

						gtrack_id += 1;
					}
					else
					{
					}
				}

				gtrack_counter += 1;
			}
			else
			{
				// cout << "Next iteration for tracking object" << endl;
				if (!tracking_objects.empty())
				{
					map<int, int> tracking_objects_not_found_copy(tracking_objects_not_found);
					map<int, std::array<float, 4>> tracking_objects_copy(tracking_objects);

					// std::cout << "Before track loop ------------------------" << std::endl;
					for (auto t = tracking_objects_copy.cbegin(); t != tracking_objects_copy.cend(); ++t)
					{
						to_t_tlwh[0] = t->second[0];
						to_t_tlwh[1] = t->second[1];
						to_t_tlwh[2] = t->second[2];
						to_t_tlwh[3] = t->second[3];
						// cout << "Inside track loop" << endl;
						int indx = 0;
						float min_distance = max_Centroid_distance;
						float max_IOU_Cost = min_IOU_Cost;
						int indxfound = 0;
						bool object_exists = false;

						// std::cout << "Before loop ------------------------" << std::endl;
						int i_dx_ = 0;
						if (!indx_found_list.empty())
						{
							for (auto pi : copy_input)
							{

								auto fit = std::find(indx_found_list.begin(), indx_found_list.end(), i_dx_);

								if (fit == indx_found_list.end())
								{
									// std::cout << "Point-" << "x:" << pi.x << ' ' << "y:" << pi.y << std::endl;
								}

								i_dx_++;
							}
						}

						for (auto it = copy_input.cbegin(); it != copy_input.cend(); ++it)
						{
							Point2D i;
							i.x = it->x;
							i.y = it->y;
							bool i_dx_f = false;
							if (!indx_found_list.empty())
							{
								auto fit = std::find(indx_found_list.begin(), indx_found_list.end(), indx);

								if (fit == indx_found_list.end())
								{
									i_dx_f = false;
								}
								else
								{
									i_dx_f = true;
								}
							}
							else
							{
								i_dx_f = false;
							}

							if (!i_dx_f)
							{
								p.x = t->second[0];
								p.y = t->second[1];

								// cout << "p.x" << p.x << endl;
								// cout << "p.y" << p.y << endl;
								// cout << "i.x" << i.x << endl;
								// cout << "i.y" << i.y << endl;

								float centroid_distance = computeCost(p, i);
								// cout << "Centroid distance" << centroid_distance << endl;

								a_t_tlwh[0] = i.x;
								a_t_tlwh[1] = i.y;
								a_t_tlwh[2] = objsize.at(indx).width;
								a_t_tlwh[3] = objsize.at(indx).height;

								if (centroid_distance <= min_distance)
								{
									curr_t_tlwh[0] = tracking_objects.at(t->first)[0];
									curr_t_tlwh[1] = tracking_objects.at(t->first)[1];
									curr_t_tlwh[2] = tracking_objects.at(t->first)[2];
									curr_t_tlwh[3] = tracking_objects.at(t->first)[3];

									float IOU_Cost_1 = computeIOUCost(to_t_tlwh, a_t_tlwh);
									// cout << "IOU Cost 1:" << IOU_Cost_1 << endl;

									float IOU_Cost_2 = computeIOUCost(to_t_tlwh, curr_t_tlwh);
									// cout << "IOU Cost 2:" << IOU_Cost_2 << endl;

									if (centroid_distance == min_distance)
									{
										if (IOU_Cost_1 >= max_IOU_Cost && IOU_Cost_2 >= max_IOU_Cost)
										{
											if (IOU_Cost_1 >= IOU_Cost_2)
											{
												max_IOU_Cost = IOU_Cost_1;

												up_t_tlwh[0] = a_t_tlwh[0];
												up_t_tlwh[1] = a_t_tlwh[1];
												up_t_tlwh[2] = a_t_tlwh[2];
												up_t_tlwh[3] = a_t_tlwh[3];

												tracking_objects[t->first] = std::array<float, 4>{up_t_tlwh[0], up_t_tlwh[1], up_t_tlwh[2], up_t_tlwh[3]};
												indxfound = indx;
												object_exists = true;
											}
										}
									}
									else if (centroid_distance < min_distance)
									{
										up_t_tlwh[0] = a_t_tlwh[0];
										up_t_tlwh[1] = a_t_tlwh[1];
										up_t_tlwh[2] = a_t_tlwh[2];
										up_t_tlwh[3] = a_t_tlwh[3];

										tracking_objects[t->first] = std::array<float, 4>{up_t_tlwh[0], up_t_tlwh[1], up_t_tlwh[2], up_t_tlwh[3]};

										min_distance = centroid_distance;
										indxfound = indx;
										object_exists = true;
									}
								}
							}

							indx++;
						}

						if (object_exists)
						{
							// cout << "Found Object gtrack counter > 2" << endl;

							// std::cout << "Tracking object ------------------" << std::endl;
							Point2D p;
							if (!tracking_objects.empty())
							{
								p.x = tracking_objects.at(t->first)[0];
								p.y = tracking_objects.at(t->first)[1];
								// std::cout << "t.x" << std::to_string(p.x) << "t.y" << std::to_string(p.y) << std::endl;
							}
							// std::cout << "indxfound:" << std::to_string(indxfound) << std::endl;
							int ind = 0;

							indx_found_list.push_back(indxfound);

							// std::cout << "value at indxfound x:" << std::to_string(copy_input.at(indxfound).x) << " y:" << std::to_string(copy_input.at(indxfound).y) << std::endl;

							if (!tracking_objects_not_found.empty() && (tracking_objects_not_found.find(t->first) != tracking_objects_not_found.end()))
							{
								tracking_objects_not_found.erase(t->first);
							}

							// Update Kalman Track list with new points
							if (!kalman_track_list.empty() && (kalman_track_list.find(t->first) != kalman_track_list.end()))
							{
								Point2D p;
								p.x = tracking_objects.at(t->first)[0];
								p.y = tracking_objects.at(t->first)[1];

								cv::Size2f size_obj;
								size_obj.width = objsize.at(indxfound).width;
								size_obj.height = objsize.at(indxfound).height;

								std::shared_ptr<KalmanTrack_IMM> kt = std::move(kalman_track_list.at(t->first));
								if (pixel_angle_kalman == 1)
								{
									// (*kt).update(p, size_obj);
									(*kt).update({p.x, p.y});
								}
								else
								{

									// float curr_pan_error_angle = ((p.x - (WIDTH / 2)) / WIDTH) * (1/(std::pow(2,(zoom_pos-1))) * hfov); // #12  #45
									// float curr_tilt_error_angle = -((p.y - (HEIGHT / 2)) / HEIGHT) * (1/(std::pow(2,(zoom_pos-1))) * vfov);

									float curr_pan_error_angle = ((p.x - (WIDTH / 2)) / WIDTH) * (1 / (std::pow(2, (_zoom_pos - 1))) * _h_fov); // #12  #45
									float curr_tilt_error_angle = -((p.y - (HEIGHT / 2)) / HEIGHT) * (1 / (std::pow(2, (_zoom_pos - 1))) * v_fov);

									float total_pan_abs_angle = _pan_pos + curr_pan_error_angle;
									float total_tilt_abs_angle = _tilt_pos + curr_tilt_error_angle;

									Point2D angle_pt;
									angle_pt.x = total_pan_abs_angle;
									angle_pt.y = total_tilt_abs_angle;

									// std::cout << "Total angle for kalman ----- x: " << total_pan_abs_angle << " y:" << total_tilt_abs_angle << std::endl;
									std::vector<double> pt1 = {angle_pt.x, angle_pt.y};
									(*kt).update(pt1); //, size_obj);
								}

								kalman_track_list[t->first] = std::move(kt);

								// std::cout << "Kalman Track updated with Points x: " << p.x << " y: " << p.y << " width: " << objsize.at(indxfound).width << " height: " << objsize.at(indxfound).height << std::endl;
							}

							if (!track_id_detection_no.empty())
							{
								if ((track_id_detection_no.find(t->first) != track_id_detection_no.end()))
								{
									track_id_detection_no[t->first] = indxfound;
								}
							}

							if (t->first == lockindx)
							{
								track_found = true;
							}
						}
						else
						{

							if (!tracking_objects_not_found.empty())
							{
								// cout << "Not Found Object" << endl;

								if ((tracking_objects_not_found.find(t->first)) != tracking_objects_not_found.end())
								{

									// cout << "After If condition" << endl;
									int count = tracking_objects_not_found.at(t->first);
									// cout << "After count" << endl;
									if (count > Max_Track_NF_Counter)
									{
										// Erase from Kalman track list
										if (!kalman_track_list.empty() && (kalman_track_list.find(t->first) != kalman_track_list.end()))
											kalman_track_list.erase(t->first);

										if (t->first == lockindx)
										{
											state = 0;
											lockindx = -1;
											track_found = false;

											// Clear x_mid_lock and y_mid_lock
											tracking_objects[t->first] = std::array<float, 4>{-1, -1, 0, 0};
										}

										int t_id = t->first;

										// Erase from tracking objects not found
										if (!tracking_objects_not_found.empty() && (tracking_objects_not_found.find(t->first) != tracking_objects_not_found.end()))
											tracking_objects_not_found.erase(t->first);

										// Erase from tracking id detection no
										if (!track_id_detection_no.empty() && (track_id_detection_no.find(t->first) != track_id_detection_no.end()))
											track_id_detection_no.erase(t->first);

										// Erase from tracking objects
										if (!tracking_objects.empty() && (tracking_objects.find(t->first) != tracking_objects.end()))
											tracking_objects.erase(t->first);

										// cout << "After erase" << endl;
									}
									else
									{
										if (!tracking_objects_not_found.empty() && (tracking_objects_not_found.find(t->first) != tracking_objects_not_found.end()))
										{
											tracking_objects_not_found[t->first] = count + 1;
										}

										if (t->first == lockindx)
										{
											track_found = false;
											// tracking_objects[t->first] = std::array<float, 4>{-640, -640, 0, 0};
										}
									}
								}
								else
								{
									tracking_objects_not_found[t->first] = 1;

									if (t->first == lockindx)
									{
										track_found = false;
										// tracking_objects[t->first] = std::array<float, 4>{-640, -640, 0, 0};
									}
								}
							}
							else
							{
								tracking_objects_not_found[t->first] = 1;

								if (t->first == lockindx)
								{
									track_found = false;
									// tracking_objects[t->first] = std::array<float, 4>{-640, -640, 0, 0};
								}
							}
						}
					}
				}

				// cout << "before Erase object" << endl;
				int to_len, tonf_len;

				// Erase from tracking objects not found if not present in tracking objects
				if (!tracking_objects.empty() && !tracking_objects_not_found.empty())
				{
					to_len = tracking_objects.size();
					tonf_len = tracking_objects_not_found.size();

					if (to_len > 0 && tonf_len > 0)
					{
						map<int, int> tracking_objects_not_found_copy(tracking_objects_not_found);
						map<int, std::array<float, 4>> tracking_objects_copy(tracking_objects);

						// cout << "Erase object" << endl;

						for (auto t = tracking_objects_not_found.cbegin(); t != tracking_objects_not_found.cend();)
						{
							if (tracking_objects.find(t->first) == tracking_objects.end())
							{
								tracking_objects_not_found.erase(t++);
							}
							else
							{
								++t;
							}
						}
					}
				}

				// Erase from Kalman Track list when its not found in tracking_objects and tracking_objects_not_found
				if (!kalman_track_list.empty() && !tracking_objects.empty() && !tracking_objects_not_found.empty())
				{
					if (kalman_track_list.size() > 0 && to_len > 0 && tonf_len > 0)
					{
						for (auto t = kalman_track_list.cbegin(); t != kalman_track_list.cend();)
						{
							if (((tracking_objects.find(t->first)) == tracking_objects.end()) && ((tracking_objects_not_found.find(t->first)) == tracking_objects_not_found.end()))
							{
								kalman_track_list.erase(t++);
							}
							else
							{
								++t;
							}
						}
					}
				}

				int i = 0;
				int indx_f = 0;
				// cout << "Assign object" << endl;

				// Create new tracks for remaining points
				if (!copy_input.empty())
				{
					for (auto it = copy_input.begin(); it != copy_input.end(); it++)
					{
						Point2D p;
						p.x = it->x;
						p.y = it->y;

						bool i_dx_f = false;
						if (!indx_found_list.empty())
						{
							auto fit = std::find(indx_found_list.begin(), indx_found_list.end(), indx_f);

							if (fit == indx_found_list.end())
							{
								i_dx_f = false;
							}
							else
							{
								i_dx_f = true;
							}
						}
						else
						{
							i_dx_f = false;
						}

						if (!i_dx_f)
						{
							pt[0] = p.x;
							pt[1] = p.y;
							pt[2] = 0; // objsize.at(i).width;
							pt[3] = 0; // objsize.at(i).height;

							// Kalman Track Initialize and assign the values
							std::shared_ptr<KalmanTrack_IMM> kt;
							if (pixel_angle_kalman == 1)
							{
								// kt->init(p, delT, gtrack_id, objsize.at(i), classid.at(i));
								std::vector<double> p1 = {p.x, p.y};
								kt = std::make_shared<KalmanTrack_IMM>(p1, delT, 1.0, 1.0, gtrack_id);
							}
							else
							{
								// float curr_pan_error_angle = ((p.x - (WIDTH / 2)) / WIDTH) * (1/(std::pow(2,(zoom_pos-1))) * hfov); // #12  #45
								// float curr_tilt_error_angle = -((p.y - (HEIGHT / 2)) / HEIGHT) * (1/(std::pow(2,(zoom_pos-1))) * vfov);

								float curr_pan_error_angle = ((p.x - (WIDTH / 2)) / WIDTH) * (1 / (std::pow(2, (_zoom_pos - 1))) * _h_fov); // #12  #45
								float curr_tilt_error_angle = -((p.y - (HEIGHT / 2)) / HEIGHT) * (1 / (std::pow(2, (_zoom_pos - 1))) * v_fov);

								float total_pan_abs_angle = _pan_pos + curr_pan_error_angle;
								float total_tilt_abs_angle = _tilt_pos + curr_tilt_error_angle;

								Point2D angle_pt;
								angle_pt.x = total_pan_abs_angle;
								angle_pt.y = total_tilt_abs_angle;

								// std::cout << "Total angle for kalman ----- x: " << total_pan_abs_angle << " y:" << total_tilt_abs_angle << std::endl;
								// std::shared_ptr<KalmanTrack> kt = std::make_shared<KalmanTrack>();

								// kt->init(angle_pt, delT, gtrack_id, objsize.at(i), classid.at(i));
							}

							kalman_track_list[gtrack_id] = std::move(kt);

							tracking_objects[gtrack_id] = std::array<float, 4>{pt[0], pt[1], pt[2], pt[3]};
							track_id_detection_no[gtrack_id] = i;
							gtrack_id += 1;
						}

						indx_f++;
						i++;
					}
				}
			}

			prev_points = input;

			// pt={};
			// b_t_tlwh={};
			// b_i_tlwh={};
			// b_oe_tlwh={};
			// to_t_tlwh={};
			// a_t_tlwh={};
			// curr_t_tlwh={};
			// up_t_tlwh={};

			if (b_t_tlwh != NULL)
			{
				delete b_t_tlwh;
				b_t_tlwh = NULL;
			}

			if (b_i_tlwh != NULL)
			{
				delete b_i_tlwh;
				b_i_tlwh = NULL;
			}

			if (b_oe_tlwh != NULL)
			{
				delete b_oe_tlwh;
				b_oe_tlwh = NULL;
			}

			if (to_t_tlwh != NULL)
			{
				delete to_t_tlwh;
				to_t_tlwh = NULL;
			}

			if (a_t_tlwh != NULL)
			{
				delete a_t_tlwh;
				a_t_tlwh = NULL;
			}

			if (curr_t_tlwh != NULL)
			{
				delete curr_t_tlwh;
				curr_t_tlwh = NULL;
			}

			if (up_t_tlwh != NULL)
			{
				delete up_t_tlwh;
				up_t_tlwh = NULL;
			}

			if (pt != NULL)
			{
				delete pt;
				pt = NULL;
			}
		}

		assign_tracks = false;
	}
	catch (...)
	{
		cout << "Object Tracker.\n";
	}
}

// Remove tracks from the tracker
void Tracker::removeTracks()
{
	for (int t = 0; t < tracks.size();)
	{
		if (!tracks[t]->isSane())
		{
			tracks.erase(tracks.begin() + t);
			t--;
			_numTracks--;
		}
		t++;
	}
}

// Return the tracked pos of all the available tracker
std::vector<Point2D> Tracker::getTracks_v1()
{
	std::vector<Point2D> out;
	int c = 0;
	for (auto &t : kalman_track_list)
	{
		// //std::cout<< "demanding track pose" << c << std::endl;
		// Point2D p = t.second->getPos();
		Point2D p;
		out.push_back(p);
		// //std::cout<< "got track pose" << p.x << "  " << p.y << std::endl;
		c++;
	}
	return out;
}

//  Return the tracked pos and vel of all the available tracker
std::vector<Point2D> Tracker::getTracks(std::vector<Point2D> &vels)
{
	std::vector<Point2D> out;
	for (auto &t : tracks)
	{
		Point2D p = t->getPos();
		Point2D v = t->getVel();
		out.push_back(p);
		vels.push_back(v);
	}
	return out;
}