
#include <plan_manage/ego_replan_fsm.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include <geometry_msgs/PointStamped.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace ego_planner
{

  void EGOReplanFSM::init(ros::NodeHandle &nh)
  {
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;
    flag_escape_emergency_ = true;
    mandatory_stop_ = false;
    segment_start_wp_ = 0;
    segment_end_wp_ = -1;
    waiting_at_stop_wp_ = false;
    yaw_turn_sent_at_stop_wp_ = false;

    /*  fsm param  */
    nh.param("fsm/flight_type", target_type_, -1);
    nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);
    nh.param("fsm/thresh_no_replan_meter", no_replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizen_, -1.0);
    nh.param("fsm/emergency_time", emergency_time_, 1.0);
    nh.param("fsm/emergency_replan_vel_thresh", emergency_replan_vel_thresh_, 0.3);
    nh.param("fsm/emergency_replan_timeout", emergency_replan_timeout_, 1.0);
    nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    nh.param("fsm/ground_height_measurement", enable_ground_height_measurement_, false);
    nh.param("fsm/use_waypoint_file", use_waypoint_file_, false);
    nh.param("fsm/waypoint_file", waypoint_file_, std::string(""));
    nh.param("fsm/waypoint_input_frame", waypoint_input_frame_, std::string("map"));
    nh.param("fsm/planner_frame", planner_frame_, std::string("camera_init"));
    nh.param("fsm/waypoint_tf_timeout", waypoint_tf_timeout_, 0.05);
    nh.param("fsm/hold_waypoint_index", hold_waypoint_index_, -1);
    nh.param("fsm/hold_waypoint_wait_time", hold_waypoint_wait_time_, 0.0);
    nh.param("fsm/stop_waypoint_index", stop_waypoint_index_, 69);
    nh.param("fsm/stop_waypoint_wait_time", stop_waypoint_wait_time_, 5.0);
    nh.param("fsm/stop_yaw_position_tolerance", stop_yaw_position_tolerance_, 1.0);
    nh.param("fsm/stop_yaw_velocity_tolerance", stop_yaw_velocity_tolerance_, 0.25);

    tf_buffer_.reset(new tf2_ros::Buffer());
    tf_listener_.reset(new tf2_ros::TransformListener(*tf_buffer_));

    nh.param("fsm/waypoint_num", waypoint_num_, -1);
    waypoints_.clear();
    raw_waypoint_wait_times_.clear();
    if (waypoint_num_ > 0)
    {
      waypoints_.reserve(waypoint_num_);
      raw_waypoint_wait_times_.reserve(waypoint_num_);
    }
    for (int i = 0; i < waypoint_num_; i++)
    {
      Eigen::Vector3d wp;
      nh.param("fsm/waypoint" + to_string(i) + "_x", wp[0], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_y", wp[1], -1.0);
      nh.param("fsm/waypoint" + to_string(i) + "_z", wp[2], -1.0);
      waypoints_.push_back(wp);
      raw_waypoint_wait_times_.push_back(0.0);
    }


    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new EGOPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);

    have_trigger_ = !flag_realworld_experiment_;
    if (no_replan_thresh_ <= 0.0)
      no_replan_thresh_ = 0.5 * emergency_time_ * planner_manager_->pp_.max_vel_;

    /* callback */
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &EGOReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &EGOReplanFSM::checkCollisionCallback, this);

    odom_sub_ = nh.subscribe("odom_world", 1, &EGOReplanFSM::odometryCallback, this);
    mandatory_stop_sub_ = nh.subscribe("mandatory_stop", 1, &EGOReplanFSM::mandatoryStopCallback, this);

    /* Use MINCO trajectory to minimize the message size in wireless communication */
    broadcast_ploytraj_pub_ = nh.advertise<traj_utils::MINCOTraj>("planning/broadcast_traj_send", 10);
    broadcast_ploytraj_sub_ = nh.subscribe<traj_utils::MINCOTraj>("planning/broadcast_traj_recv", 100,
                                                                  &EGOReplanFSM::RecvBroadcastMINCOTrajCallback,
                                                                  this,
                                                                  ros::TransportHints().tcpNoDelay());

    poly_traj_pub_ = nh.advertise<traj_utils::PolyTraj>("planning/trajectory", 10);
    data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("planning/data_display", 100);
    heartbeat_pub_ = nh.advertise<std_msgs::Empty>("planning/heartbeat", 10);
    ground_height_pub_ = nh.advertise<std_msgs::Float64>("/ground_height_measurement", 10);
    yaw_turn_pub_ = nh.advertise<std_msgs::Empty>("planning/yaw_turn_180", 1);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      waypoint_sub_ = nh.subscribe("/goal", 1, &EGOReplanFSM::waypointCallback, this);
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &EGOReplanFSM::triggerCallback, this);

      ROS_INFO("Wait for 1 second.");
      int count = 0;
      while (ros::ok() && count++ < 1000)
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      ROS_WARN("Waiting for trigger from [n3ctrl] from RC");
      while (ros::ok() && (!have_odom_ || !have_trigger_))
      {
        ros::spinOnce();
        ros::Duration(0.001).sleep();
      }

      start_state_sub_ = nh.subscribe("control_start", 1, &EGOReplanFSM::startStateCallback, this);

      // Wait for controller start, then delay 2 seconds before reading waypoints and planning.
      while (ros::ok())
      {
        ros::spinOnce();
        if (have_start_state_)
        {
          const double elapsed = (ros::Time::now() - start_state_time_).toSec();
          if (elapsed >= 2.0)
          {
            ROS_INFO("Received start state message. Starting to read waypoints and plan...");
            ROS_INFO("Time since start state message: %f seconds.", elapsed);
            break;
          }
        }
        ros::Duration(0.001).sleep();
      }

      ROS_WARN("planner wait done: ros_now=%.6f, start_state_time=%.6f, elapsed=%.3f",
               ros::Time::now().toSec(), start_state_time_.toSec(),
               (ros::Time::now() - start_state_time_).toSec());

      if (use_waypoint_file_ && !loadWaypointsFromFile())
      {
        ROS_ERROR("Failed to load waypoint file: %s", waypoint_file_.c_str());
        return;
      }

      readGivenWpsAndPlan();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void EGOReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    exec_timer_.stop(); // To avoid blockage
    std_msgs::Empty heartbeat_msg;
    heartbeat_pub_.publish(heartbeat_msg);

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 500)
    {
      fsm_num = 0;
      printFSMExecState();
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return; // return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return; // return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm or single drone with drone_id = 0
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        bool success = planFromGlobalTraj(10); // zx-todo
        if (success)
        {
          changeFSMExecState(EXEC_TRAJ, "FSM");
        }
        else
        {
          ROS_WARN("Failed to generate the first trajectory, keep trying");
          changeFSMExecState(SEQUENTIAL_START, "FSM"); // "changeFSMExecState" must be called each time planned
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {

      bool success = planFromGlobalTraj(10); // zx-todo
      if (success)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM"); // "changeFSMExecState" must be called each time planned
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromLocalTraj(1))
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->traj_.local_traj;
      double t_cur = ros::Time::now().toSec() - info->start_time;
      t_cur = min(info->duration, t_cur);
      Eigen::Vector3d pos = info->traj.getPos(t_cur);
      bool touch_the_goal = ((local_target_pt_ - final_goal_).norm() < 1e-2);

      const PtsChk_t* chk_ptr = &planner_manager_->traj_.local_traj.pts_chk;
      bool close_to_current_traj_end = (chk_ptr->size() >= 1 && chk_ptr->back().size() >= 1) ? chk_ptr->back().back().first - t_cur < emergency_time_ : 0; // In case of empty vector

      if (mondifyInCollisionFinalGoal()) // case 1: find that current goal is in obstacles
      {
        // pass
      }
      else if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
               (segment_end_wp_ < waypoint_num_ - 1) &&
               (final_goal_ - pos).norm() < no_replan_thresh_) // case 2: assign the next waypoint
      {
        const double wait_time = segment_end_wp_ < static_cast<int>(waypoint_wait_times_.size()) ? waypoint_wait_times_[segment_end_wp_] : 0.0;
        const bool yaw_turn_required =
            segment_end_wp_ < static_cast<int>(waypoint_yaw_turns_.size()) && waypoint_yaw_turns_[segment_end_wp_];
        if (wait_time > 1e-3)
        {
          if (!waiting_at_stop_wp_)
          {
            waiting_at_stop_wp_ = true;
            yaw_turn_sent_at_stop_wp_ = false;
            break;
          }

          if (!yaw_turn_sent_at_stop_wp_)
          {
            const double stop_pos_error = (odom_pos_ - final_goal_).norm();
            const double stop_vel = odom_vel_.norm();
            if (stop_pos_error > stop_yaw_position_tolerance_ || stop_vel > stop_yaw_velocity_tolerance_)
            {
              ROS_INFO_THROTTLE(0.5,
                                "Wait for stop before waypoint hold: pos_error=%.3f/%.3f, vel=%.3f/%.3f",
                                stop_pos_error, stop_yaw_position_tolerance_, stop_vel, stop_yaw_velocity_tolerance_);
              break;
            }

            stop_wait_start_time_ = ros::Time::now();
            callEmergencyStop(final_goal_);
            if (yaw_turn_required)
              yaw_turn_pub_.publish(std_msgs::Empty());
            yaw_turn_sent_at_stop_wp_ = true;
            ROS_INFO("Start waypoint[%d] %.2fs hold%s.",
                     segment_end_wp_, wait_time, yaw_turn_required ? " with yaw turn" : "");
            break;
          }

          if ((ros::Time::now() - stop_wait_start_time_).toSec() < wait_time)
            break;
        }

        waiting_at_stop_wp_ = false;
        yaw_turn_sent_at_stop_wp_ = false;
        segment_start_wp_ = segment_end_wp_ + 1;
        if (planNextWaypointSegment())
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        else
          changeFSMExecState(WAIT_TARGET, "FSM");
      }
      else if ((t_cur > info->duration - 1e-2) && touch_the_goal) // case 3: the final waypoint reached
      {
        have_target_ = false;
        have_trigger_ = false;
        waiting_at_stop_wp_ = false;
        yaw_turn_sent_at_stop_wp_ = false;
        segment_start_wp_ = 0;
        segment_end_wp_ = -1;

        /* The navigation task completed */
        changeFSMExecState(WAIT_TARGET, "FSM");
      }
      else if (t_cur > replan_thresh_ || (!touch_the_goal && close_to_current_traj_end)) // case 3: time to perform next replan
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      // ROS_ERROR("AAAA");

      break;
    }

    case EMERGENCY_STOP:
    {
      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        const double emergency_stop_duration = (ros::Time::now() - emergency_stop_start_time_).toSec();
        const bool slow_enough = odom_vel_.norm() < emergency_replan_vel_thresh_;
        const bool timeout_reached = emergency_replan_timeout_ > 0.0 &&
                                     emergency_stop_duration >= emergency_replan_timeout_;
        if (enable_fail_safe_ && (slow_enough || timeout_reached))
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);

  force_return:;
    exec_timer_.start();
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    if (new_state == EMERGENCY_STOP && new_state != exec_state_)
      emergency_stop_start_time_ = ros::Time::now();
    exec_state_ = new_state;
    cout << "[" + pos_call + "]"
         << "Drone:" << planner_manager_->pp_.drone_id << ", from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "\r[FSM]: state: " + state_str[int(exec_state_)] << ", Drone:" << planner_manager_->pp_.drone_id;

    // some warnings
    if (!have_odom_ || !have_target_ || !have_trigger_ || (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_))
    {
      cout << ". Waiting for ";
    }
    if (!have_odom_)
    {
      cout << "odom,";
    }
    if (!have_target_)
    {
      cout << "target,";
    }
    if (!have_trigger_)
    {
      cout << "trigger,";
    }
    if (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_)
    {
      cout << "prev traj,";
    }

    cout << endl;
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {
    // check ground height by the way
    if (enable_ground_height_measurement_)
    {
      double height;
      measureGroundHeight(height);
    }

    /* --------- collision check data ---------- */
    LocalTrajData *info = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    const double t_cur = ros::Time::now().toSec() - info->start_time;
    PtsChk_t pts_chk = info->pts_chk;

    if (exec_state_ == WAIT_TARGET || info->traj_id <= 0)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      ROS_ERROR("Depth Lost! EMERGENCY_STOP");
      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    double t_temp = t_cur; // t_temp will be changed in the next function!
    int i_start = info->traj.locatePieceIdx(t_temp);

    if (i_start >= (int)pts_chk.size())
    {
      return;
    }
    size_t j_start = 0;
    for (; i_start < (int)pts_chk.size(); ++i_start)
    {
      for (j_start = 0; j_start < pts_chk[i_start].size(); ++j_start)
      {
        if (pts_chk[i_start][j_start].first > t_cur)
        {
          goto find_ij_start;
        }
      }
    }
  find_ij_start:;

    const bool touch_the_end = ((local_target_pt_ - final_goal_).norm() < 1e-2);
    size_t i_end = touch_the_end ? pts_chk.size() : pts_chk.size() * 3 / 4;
    for (size_t i = i_start; i < i_end; ++i)
    {
      for (size_t j = j_start; j < pts_chk[i].size(); ++j)
      {

        double t = pts_chk[i][j].first;
        Eigen::Vector3d p = pts_chk[i][j].second;

        bool dangerous = false;
        dangerous |= map->getInflateOccupancy(p);

        for (size_t id = 0; id < planner_manager_->traj_.swarm_traj.size(); id++)
        {
          if ((planner_manager_->traj_.swarm_traj.at(id).drone_id != (int)id) ||
              (planner_manager_->traj_.swarm_traj.at(id).drone_id == planner_manager_->pp_.drone_id))
          {
            continue;
          }

          double t_X = t + (info->start_time - planner_manager_->traj_.swarm_traj.at(id).start_time);
          if (t_X > 0 && t_X < planner_manager_->traj_.swarm_traj.at(id).duration)
          {
            Eigen::Vector3d swarm_pridicted = planner_manager_->traj_.swarm_traj.at(id).traj.getPos(t_X);
            double dist = (p - swarm_pridicted).norm();
            double allowed_dist = planner_manager_->getSwarmClearance() + planner_manager_->traj_.swarm_traj.at(id).des_clearance;
            if (dist < allowed_dist)
            {
              ROS_WARN("swarm distance between drone %d and drone %d is %f, too close!",
                       planner_manager_->pp_.drone_id, (int)id, dist);
              dangerous = true;
              break;
            }
          }
        }

        if (dangerous)
        {
          /* Handle the collided case immediately */
          if (planFromLocalTraj()) // Make a chance
          {
            ROS_INFO("Plan success when detect collision. %f", t / info->duration);
            changeFSMExecState(EXEC_TRAJ, "SAFETY");
            return;
          }
          else
          {
            if (t - t_cur < emergency_time_) // 0.8s of emergency time
            {
              ROS_WARN("Emergency stop! time=%f", t - t_cur);
              changeFSMExecState(EMERGENCY_STOP, "SAFETY");
            }
            else
            {
              ROS_WARN("current traj in collision, replan.");
              changeFSMExecState(REPLAN_TRAJ, "SAFETY");
            }
            return;
          }
          break;
        }
      }
      j_start = 0;
    }
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    traj_utils::PolyTraj poly_msg;
    traj_utils::MINCOTraj MINCO_msg;
    polyTraj2ROSMsg(poly_msg, MINCO_msg);
    poly_traj_pub_.publish(poly_msg);
    broadcast_ploytraj_pub_.publish(MINCO_msg);

    return true;
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    planner_manager_->getLocalTarget(
        planning_horizen_, start_pt_, final_goal_,
        local_target_pt_, local_target_vel_,
        touch_goal_);

    bool plan_success = planner_manager_->reboundReplan(
        start_pt_, start_vel_, start_acc_,
        local_target_pt_, local_target_vel_,
        (have_new_target_ || flag_use_poly_init),
        flag_randomPolyTraj, touch_goal_);

    have_new_target_ = false;

    if (plan_success)
    {

      traj_utils::PolyTraj poly_msg;
      traj_utils::MINCOTraj MINCO_msg;
      polyTraj2ROSMsg(poly_msg, MINCO_msg);
      poly_traj_pub_.publish(poly_msg);
      broadcast_ploytraj_pub_.publish(MINCO_msg);
    }

    return plan_success;
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) //zx-todo
  {

    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromLocalTraj(const int trial_times /*=1*/)
  {

    LocalTrajData *info = &planner_manager_->traj_.local_traj;
    double t_cur = ros::Time::now().toSec() - info->start_time;

    start_pt_ = info->traj.getPos(t_cur);
    start_vel_ = info->traj.getVel(t_cur);
    start_acc_ = info->traj.getAcc(t_cur);

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  bool EGOReplanFSM::loadWaypointsFromFile()
  {
    if (waypoint_file_.empty())
    {
      ROS_ERROR("Parameter fsm/waypoint_file is empty.");
      return false;
    }

    std::ifstream file(waypoint_file_);
    if (!file.is_open())
    {
      ROS_ERROR("Cannot open waypoint file: %s", waypoint_file_.c_str());
      return false;
    }

    waypoints_.clear();
    raw_waypoint_wait_times_.clear();

    string line;
    int line_no = 0;
    while (std::getline(file, line))
    {
      line_no++;
      const size_t first_char = line.find_first_not_of(" \t\r\n");
      if (first_char == string::npos || line[first_char] == '#')
        continue;

      std::replace(line.begin(), line.end(), ',', ' ');
      std::stringstream ss(line);
      double x, y, z;
      if (!(ss >> x >> y >> z))
      {
        ROS_WARN("Skip malformed waypoint line %d in %s", line_no, waypoint_file_.c_str());
        continue;
      }

      waypoints_.push_back(Eigen::Vector3d(x, y, z));
      raw_waypoint_wait_times_.push_back(0.0);
    }

    if (waypoints_.empty())
    {
      ROS_ERROR("No valid waypoint is parsed from file: %s", waypoint_file_.c_str());
      return false;
    }

    waypoint_num_ = static_cast<int>(waypoints_.size());
    ROS_INFO("Loaded %d waypoint(s) from %s", waypoint_num_, waypoint_file_.c_str());
    return true;
  }

  bool EGOReplanFSM::transformWaypointToPlannerFrame(const Eigen::Vector3d &pt_in, const string &source_frame, Eigen::Vector3d &pt_out)
  {
    if (source_frame.empty() || planner_frame_.empty())
    {
      ROS_ERROR("Invalid source/planner frame. source_frame='%s', planner_frame='%s'",
                source_frame.c_str(), planner_frame_.c_str());
      return false;
    }

    if (source_frame == planner_frame_)
    {
      pt_out = pt_in;
      return true;
    }

    geometry_msgs::PointStamped src_pt;
    src_pt.header.stamp = ros::Time(0);
    src_pt.header.frame_id = source_frame;
    src_pt.point.x = pt_in.x();
    src_pt.point.y = pt_in.y();
    src_pt.point.z = pt_in.z();

    try
    {
      geometry_msgs::TransformStamped tf_to_planner =
          tf_buffer_->lookupTransform(planner_frame_, source_frame, ros::Time(0), ros::Duration(waypoint_tf_timeout_));
      geometry_msgs::PointStamped transformed_pt;
      tf2::doTransform(src_pt, transformed_pt, tf_to_planner);

      pt_out(0) = transformed_pt.point.x;
      pt_out(1) = transformed_pt.point.y;
      pt_out(2) = transformed_pt.point.z;
      return true;
    }
    catch (const tf2::TransformException &ex)
    {
      ROS_WARN("Failed waypoint transform from %s to %s: %s",
               source_frame.c_str(), planner_frame_.c_str(), ex.what());
      return false;
    }
  }

  bool EGOReplanFSM::planNextWaypointSegment()
  {
    if (segment_start_wp_ < 0 || segment_start_wp_ >= waypoint_num_)
      return false;

    segment_end_wp_ = waypoint_num_ - 1;
    for (int i = segment_start_wp_; i < waypoint_num_; ++i)
    {
      if (i < static_cast<int>(waypoint_wait_times_.size()) && waypoint_wait_times_[i] > 1e-3)
      {
        segment_end_wp_ = i;
        break;
      }
    }

    std::vector<Eigen::Vector3d> segment_wps;
    segment_wps.reserve(segment_end_wp_ - segment_start_wp_ + 1);
    for (int i = segment_start_wp_; i <= segment_end_wp_; ++i)
      segment_wps.push_back(wps_[i]);

    bool success = planner_manager_->planGlobalTrajWaypoints(
        odom_pos_, odom_vel_, Eigen::Vector3d::Zero(),
        segment_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (!success)
    {
      ROS_ERROR("Unable to generate waypoint segment trajectory: [%d, %d]", segment_start_wp_, segment_end_wp_);
      return false;
    }

    final_goal_ = segment_wps.back();
    wpt_id_ = segment_end_wp_;
    have_target_ = true;
    have_new_target_ = true;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->traj_.global_traj.duration / step_size_t);
    vector<Eigen::Vector3d> global_traj(i_end);
    for (int i = 0; i < i_end; i++)
      global_traj[i] = planner_manager_->traj_.global_traj.traj.getPos(i * step_size_t);

    visualization_->displayGlobalPathList(global_traj, 0.1, 0);
    ROS_INFO("Plan waypoint segment [%d, %d], stop wait %.2fs",
             segment_start_wp_, segment_end_wp_,
             segment_end_wp_ < static_cast<int>(waypoint_wait_times_.size()) ? waypoint_wait_times_[segment_end_wp_] : 0.0);
    return true;
  }

  bool EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
  {
    bool success = false;
    std::vector<Eigen::Vector3d> one_pt_wps;
    one_pt_wps.push_back(next_wp);
    success = planner_manager_->planGlobalTrajWaypoints(
        odom_pos_, odom_vel_, Eigen::Vector3d::Zero(),
        one_pt_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    // visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {
      final_goal_ = next_wp;

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->traj_.global_traj.duration / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->traj_.global_traj.traj.getPos(i * step_size_t);
      }

      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      if (exec_state_ != WAIT_TARGET)
      {
        while (exec_state_ != EXEC_TRAJ)
        {
          ros::spinOnce();
          ros::Duration(0.001).sleep();
        }
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      // visualization_->displayGoalPoint(final_goal_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }

    return success;
  }

  bool EGOReplanFSM::mondifyInCollisionFinalGoal()
  {
    if (planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
    {
      Eigen::Vector3d orig_goal = final_goal_;
      double t_step = planner_manager_->grid_map_->getResolution() / planner_manager_->pp_.max_vel_;
      for (double t = planner_manager_->traj_.global_traj.duration; t > 0; t -= t_step)
      {
        Eigen::Vector3d pt = planner_manager_->traj_.global_traj.traj.getPos(t);
        if (!planner_manager_->grid_map_->getInflateOccupancy(pt))
        {
          if (planNextWaypoint(pt)) // final_goal_=pt inside if success
          {
            ROS_INFO("Current in-collision waypoint (%.3f, %.3f %.3f) has been modified to (%.3f, %.3f %.3f)",
                     orig_goal(0), orig_goal(1), orig_goal(2), final_goal_(0), final_goal_(1), final_goal_(2));
            return true;
          }
        }

        if (t <= t_step)
        {
          ROS_ERROR("Can't find any collision-free point on global traj.");
        }
      }
    }

    return false;
  }

  void EGOReplanFSM::waypointCallback(const quadrotor_msgs::GoalSetPtr &msg)
  {
    if (msg->drone_id != planner_manager_->pp_.drone_id || msg->goal[2] < -0.1)
      return;

    ROS_INFO("Received goal: %f, %f, %f", msg->goal[0], msg->goal[1], msg->goal[2]);

    Eigen::Vector3d end_wp(msg->goal[0], msg->goal[1], msg->goal[2]);
    if (planNextWaypoint(end_wp))
    {
      have_trigger_ = true;
    }
  }

  void EGOReplanFSM::readGivenWpsAndPlan()
  {
    if (waypoint_num_ <= 0)
    {
      ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.clear();
    waypoint_wait_times_.clear();
    waypoint_yaw_turns_.clear();
    wps_.reserve(waypoint_num_);
    waypoint_wait_times_.reserve(waypoint_num_);
    waypoint_yaw_turns_.reserve(waypoint_num_);
    for (size_t i = 0; i < waypoints_.size(); i++)
    {
      Eigen::Vector3d wp_in_planner;
      if (!transformWaypointToPlannerFrame(waypoints_[i], waypoint_input_frame_, wp_in_planner))
      {
        ROS_WARN("Drop waypoint[%zu] due to transform failure.", i);
        continue;
      }
      wps_.push_back(wp_in_planner);
      waypoint_wait_times_.push_back(i < raw_waypoint_wait_times_.size() ? raw_waypoint_wait_times_[i] : 0.0);
      waypoint_yaw_turns_.push_back(false);
    }

    waypoint_num_ = static_cast<int>(wps_.size());
    if (waypoint_num_ <= 0)
    {
      ROS_ERROR("No valid waypoint after frame transform.");
      return;
    }

    if (hold_waypoint_index_ >= 0 && hold_waypoint_index_ < waypoint_num_ && hold_waypoint_wait_time_ > 1e-3)
    {
      waypoint_wait_times_[hold_waypoint_index_] = hold_waypoint_wait_time_;
      waypoint_yaw_turns_[hold_waypoint_index_] = false;
      ROS_INFO("Use waypoint[%d] as %.2fs hold point without yaw turn.", hold_waypoint_index_, hold_waypoint_wait_time_);
    }

    if (stop_waypoint_index_ >= 0 && stop_waypoint_index_ < waypoint_num_ && stop_waypoint_wait_time_ > 1e-3)
    {
      waypoint_wait_times_[stop_waypoint_index_] = stop_waypoint_wait_time_;
      waypoint_yaw_turns_[stop_waypoint_index_] = true;
      ROS_INFO("Use waypoint[%d] as %.2fs stop point with yaw turn.", stop_waypoint_index_, stop_waypoint_wait_time_);
    }

    ROS_INFO("Converted %d waypoint(s) into planner frame '%s'", waypoint_num_, planner_frame_.c_str());

    for (size_t i = 0; i < wps_.size(); i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    segment_start_wp_ = 0;
    segment_end_wp_ = -1;
    waiting_at_stop_wp_ = false;
    yaw_turn_sent_at_stop_wp_ = false;
    if (!planNextWaypointSegment())
      ROS_ERROR("Unable to generate first waypoint segment trajectory!");
  }

  void EGOReplanFSM::mandatoryStopCallback(const std_msgs::Empty &msg)
  {
    mandatory_stop_ = true;
    ROS_ERROR("Received a mandatory stop command!");
    changeFSMExecState(EMERGENCY_STOP, "Mandatory Stop");
    enable_fail_safe_ = false;
  }

  void EGOReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    have_odom_ = true;
  }

  void EGOReplanFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << endl;
  }

  void EGOReplanFSM::startStateCallback(const std_msgs::Header::ConstPtr &msg)
  {
    if (have_start_state_ == false)
    {
      have_start_state_ = true;
      start_state_time_ = msg->stamp.isZero() ? ros::Time::now() : msg->stamp;
      ROS_INFO("Received start state signal.");
    }
  }

  void EGOReplanFSM::RecvBroadcastMINCOTrajCallback(const traj_utils::MINCOTrajConstPtr &msg)
  {
    const size_t recv_id = (size_t)msg->drone_id;
    if ((int)recv_id == planner_manager_->pp_.drone_id) // myself
      return;

    if (msg->drone_id < 0)
    {
      ROS_ERROR("drone_id < 0 is not allowed in a swarm system!");
      return;
    }
    if (msg->order != 5)
    {
      ROS_ERROR("Only support trajectory order equals 5 now!");
      return;
    }
    if (msg->duration.size() != (msg->inner_x.size() + 1))
    {
      ROS_ERROR("WRONG trajectory parameters.");
      return;
    }
    if (planner_manager_->traj_.swarm_traj.size() > recv_id &&
        planner_manager_->traj_.swarm_traj[recv_id].drone_id == (int)recv_id &&
        msg->start_time.toSec() - planner_manager_->traj_.swarm_traj[recv_id].start_time <= 0)
    {
      ROS_WARN("Received drone %d's trajectory out of order or duplicated, abandon it.", (int)recv_id);
      return;
    }

    ros::Time t_now = ros::Time::now();
    if (abs((t_now - msg->start_time).toSec()) > 0.25)
    {

      if (abs((t_now - msg->start_time).toSec()) < 10.0) // 10 seconds offset, more likely to be caused by unsynced system time.
      {
        ROS_WARN("Time stamp diff: Local - Remote Agent %d = %fs",
                 msg->drone_id, (t_now - msg->start_time).toSec());
      }
      else
      {
        ROS_ERROR("Time stamp diff: Local - Remote Agent %d = %fs, swarm time seems not synchronized, abandon!",
                  msg->drone_id, (t_now - msg->start_time).toSec());
        return;
      }
    }

    /* Fill up the buffer */
    if (planner_manager_->traj_.swarm_traj.size() <= recv_id)
    {
      for (size_t i = planner_manager_->traj_.swarm_traj.size(); i <= recv_id; i++)
      {
        LocalTrajData blank;
        blank.drone_id = -1;
        blank.start_time = 0.0;
        planner_manager_->traj_.swarm_traj.push_back(blank);
      }
    }

    if ( msg->start_time.toSec() <= planner_manager_->traj_.swarm_traj[recv_id].start_time ) // This must be called after buffer fill-up
    {
      ROS_WARN("Old traj received, ignored.");
      return;
    }

    /* Parse and store data */

    int piece_nums = msg->duration.size();
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << msg->start_p[0], msg->start_v[0], msg->start_a[0],
        msg->start_p[1], msg->start_v[1], msg->start_a[1],
        msg->start_p[2], msg->start_v[2], msg->start_a[2];
    tailState << msg->end_p[0], msg->end_v[0], msg->end_a[0],
        msg->end_p[1], msg->end_v[1], msg->end_a[1],
        msg->end_p[2], msg->end_v[2], msg->end_a[2];
    Eigen::MatrixXd innerPts(3, piece_nums - 1);
    Eigen::VectorXd durations(piece_nums);
    for (int i = 0; i < piece_nums - 1; i++)
      innerPts.col(i) << msg->inner_x[i], msg->inner_y[i], msg->inner_z[i];
    for (int i = 0; i < piece_nums; i++)
      durations(i) = msg->duration[i];
    poly_traj::MinJerkOpt MJO;
    MJO.reset(headState, tailState, piece_nums);
    MJO.generate(innerPts, durations);

    /* Ignore the trajectories that are far away */
    Eigen::MatrixXd cps_chk = MJO.getInitConstraintPoints(5); // K = 5, such accuracy is sufficient
    bool far_away = true;
    for (int i = 0; i < cps_chk.cols(); ++i)
    {
      if ((cps_chk.col(i) - odom_pos_).norm() < planner_manager_->pp_.planning_horizen_ * 4 / 3) // close to me that can not be ignored
      {
        far_away = false;
        break;
      }
    }
    if (!far_away || !have_recv_pre_agent_) // Accept a far traj if no previous agent received
    {
      poly_traj::Trajectory trajectory = MJO.getTraj();
      planner_manager_->traj_.swarm_traj[recv_id].traj = trajectory;
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = recv_id;
      planner_manager_->traj_.swarm_traj[recv_id].traj_id = msg->traj_id;
      planner_manager_->traj_.swarm_traj[recv_id].start_time = msg->start_time.toSec();
      planner_manager_->traj_.swarm_traj[recv_id].duration = trajectory.getTotalDuration();
      planner_manager_->traj_.swarm_traj[recv_id].start_pos = trajectory.getPos(0.0);
      planner_manager_->traj_.swarm_traj[recv_id].des_clearance = msg->des_clearance;

      /* Check Collision */
      if (planner_manager_->checkCollision(recv_id))
      {
        changeFSMExecState(REPLAN_TRAJ, "SWARM_CHECK");
      }

      /* Check if receive agents have lower drone id */
      if (!have_recv_pre_agent_)
      {
        if ((int)planner_manager_->traj_.swarm_traj.size() >= planner_manager_->pp_.drone_id)
        {
          for (int i = 0; i < planner_manager_->pp_.drone_id; ++i)
          {
            if (planner_manager_->traj_.swarm_traj[i].drone_id != i)
            {
              break;
            }

            have_recv_pre_agent_ = true;
          }
        }
      }
    }
    else
    {
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = -1; // Means this trajectory is invalid
    }
  }

  void EGOReplanFSM::polyTraj2ROSMsg(traj_utils::PolyTraj &poly_msg, traj_utils::MINCOTraj &MINCO_msg)
  {

    auto data = &planner_manager_->traj_.local_traj;
    Eigen::VectorXd durs = data->traj.getDurations();
    int piece_num = data->traj.getPieceNum();

    poly_msg.drone_id = planner_manager_->pp_.drone_id;
    poly_msg.traj_id = data->traj_id;
    poly_msg.start_time = ros::Time(data->start_time);
    poly_msg.order = 5; // todo, only support order = 5 now.
    poly_msg.duration.resize(piece_num);
    poly_msg.coef_x.resize(6 * piece_num);
    poly_msg.coef_y.resize(6 * piece_num);
    poly_msg.coef_z.resize(6 * piece_num);
    for (int i = 0; i < piece_num; ++i)
    {
      poly_msg.duration[i] = durs(i);

      poly_traj::CoefficientMat cMat = data->traj.getPiece(i).getCoeffMat();
      int i6 = i * 6;
      for (int j = 0; j < 6; j++)
      {
        poly_msg.coef_x[i6 + j] = cMat(0, j);
        poly_msg.coef_y[i6 + j] = cMat(1, j);
        poly_msg.coef_z[i6 + j] = cMat(2, j);
      }
    }

    MINCO_msg.drone_id = planner_manager_->pp_.drone_id;
    MINCO_msg.traj_id = data->traj_id;
    MINCO_msg.start_time = ros::Time(data->start_time);
    MINCO_msg.order = 5; // todo, only support order = 5 now.
    MINCO_msg.duration.resize(piece_num);
    MINCO_msg.des_clearance = planner_manager_->getSwarmClearance();
    Eigen::Vector3d vec;
    vec = data->traj.getPos(0);
    MINCO_msg.start_p[0] = vec(0), MINCO_msg.start_p[1] = vec(1), MINCO_msg.start_p[2] = vec(2);
    vec = data->traj.getVel(0);
    MINCO_msg.start_v[0] = vec(0), MINCO_msg.start_v[1] = vec(1), MINCO_msg.start_v[2] = vec(2);
    vec = data->traj.getAcc(0);
    MINCO_msg.start_a[0] = vec(0), MINCO_msg.start_a[1] = vec(1), MINCO_msg.start_a[2] = vec(2);
    vec = data->traj.getPos(data->duration);
    MINCO_msg.end_p[0] = vec(0), MINCO_msg.end_p[1] = vec(1), MINCO_msg.end_p[2] = vec(2);
    vec = data->traj.getVel(data->duration);
    MINCO_msg.end_v[0] = vec(0), MINCO_msg.end_v[1] = vec(1), MINCO_msg.end_v[2] = vec(2);
    vec = data->traj.getAcc(data->duration);
    MINCO_msg.end_a[0] = vec(0), MINCO_msg.end_a[1] = vec(1), MINCO_msg.end_a[2] = vec(2);
    MINCO_msg.inner_x.resize(piece_num - 1);
    MINCO_msg.inner_y.resize(piece_num - 1);
    MINCO_msg.inner_z.resize(piece_num - 1);
    Eigen::MatrixXd pos = data->traj.getPositions();
    for (int i = 0; i < piece_num - 1; i++)
    {
      MINCO_msg.inner_x[i] = pos(0, i + 1);
      MINCO_msg.inner_y[i] = pos(1, i + 1);
      MINCO_msg.inner_z[i] = pos(2, i + 1);
    }
    for (int i = 0; i < piece_num; i++)
      MINCO_msg.duration[i] = durs[i];
  }

  bool EGOReplanFSM::measureGroundHeight(double &height)
  {
    if (planner_manager_->traj_.local_traj.pts_chk.size() < 3) // means planning have not started
    {
      return false;
    }

    auto traj = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    ros::Time t_now = ros::Time::now();

    double forward_t = 2.0 / planner_manager_->pp_.max_vel_; //2.0m
    double traj_t = (t_now.toSec() - traj->start_time) + forward_t;
    if (traj_t <= traj->duration)
    {
      Eigen::Vector3d forward_p = traj->traj.getPos(traj_t);

      double reso = map->getResolution();
      for (;; forward_p(2) -= reso)
      {
        int ret = map->getOccupancy(forward_p);
        if (ret == -1) // reach map bottom
        {
          return false;
        }
        if (ret == 1) // reach the ground
        {
          height = forward_p(2);

          std_msgs::Float64 height_msg;
          height_msg.data = height;
          ground_height_pub_.publish(height_msg);

          return true;
        }
      }
    }

    return false;
  }
} // namespace ego_planner
