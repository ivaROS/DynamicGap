#pragma once

#include <vector>
#include <Eigen/Core>
#include <geometry_msgs/PoseArray.h>
#include <tf/tf.h>
#include <ros/ros.h>
#include <dynamic_gap/utils/Gap.h>

struct dwa_Trajectory
{
    // --- Core geometry ---
    std::vector<Eigen::Vector2f> positions;   // sampled x,y positions (robot frame)s
    std::vector<float> yaws;                  // heading angles at each step
    std::vector<float> times;                 // timestamps (s)

    // --- Commanded velocities used to generate rollout --- 
    float v_cmd = 0.0f;  // linear velocity
    float w_cmd = 0.0f;  // angular velocity
    // float H_left = 0.0f;  // h for the CBF

    // --- Cost terms (for later DWA scoring) ---
    float mean_h_cost = 0.0f;
    float weighted_speed_cost = 0.0f;
    float obs_cost = 0.0f;
    float goal_cost = 0.0f;
    float speed_cost = 0.0f;
    float path_cost = 0.0f;
    float total_cost = 0.0f;
    float totalTrajCost = 0.0f; 
    int leftGapPtID = -1; 
    int rightGapPtID = -1; 
    dynamic_gap::Gap* gap = nullptr;// it's in void TrajectoryEvaluator::update_human_info() when comparing functions

    // -- Info needed for cbf 
    Eigen::Vector2f humanVelLeft  = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());
    Eigen::Vector2f gapPosLeft    = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());
    Eigen::Vector2f trajPosLeft   = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());
    Eigen::Vector2f robotVel   = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());

    Eigen::Vector2f humanVelRight  = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());
    Eigen::Vector2f gapPosRight    = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());
    Eigen::Vector2f trajPosRight   = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());
    Eigen::Vector2f robotVelRight  = Eigen::Vector2f::Constant(std::numeric_limits<float>::quiet_NaN());


    geometry_msgs::PoseArray pose_array;
     std::vector<float> PoseCosts;// IMPORTANT NOTE: dwa_PoseCosts is only the distance-related cost not other costs like path cost 
     std::vector<float> PathCosts; 
     std::vector<float> RelVelPoseCosts; //relative velocity cost applied to each pose 
     float TerminalPoseCost= 0.0f; 
     // Per-pose h debug values (filled by dwa_evaluateTrajectory when use_h_cost is on).
     // HLeft/HRight are raw barrier values (NaN when that gap side is not dynamic);
     // HCosts is the weighted penalty added to PoseCosts at that pose.
     std::vector<float> HLeft;
     std::vector<float> HRight;
     std::vector<float> HCosts;

    // --- Convert to ROS PoseArray for visualization ---
    geometry_msgs::PoseArray toPoseArray(const std::string& frame_id) const
    {
        geometry_msgs::PoseArray msg;
        msg.header.frame_id = frame_id;
        msg.header.stamp = ros::Time::now();

        for (size_t i = 0; i < positions.size(); ++i)
        {
            geometry_msgs::Pose pose;
            pose.position.x = positions[i].x();
            pose.position.y = positions[i].y();
            pose.position.z = 0.0;
            pose.orientation = tf::createQuaternionMsgFromYaw(yaws[i]);
            msg.poses.push_back(pose);
        }
        return msg;
    }
};
