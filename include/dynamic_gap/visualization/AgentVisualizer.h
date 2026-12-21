
#pragma once

#include <dynamic_gap/visualization/Visualizer.h>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <sensor_msgs/LaserScan.h>
#include <boost/shared_ptr.hpp>

namespace dynamic_gap 
{
    /**
    * \brief Class for visualizing goal-related objects
    */
    class AgentVisualizer : public Visualizer
    {
        // using Visualizer::Visualizer;

        public: 
            AgentVisualizer(ros::NodeHandle& nh, const DynamicGapConfig& cfg);

            /**
            * \brief Draw pedestrian histories
            * \param currentTrueAgentPoses set of current true agent poses
            * \param currentTrueAgentVels set of current true agent velocities
            * \param scan latest laser scan (robot frame); with /viz_visible_peds_only set, only
            *        pedestrians it sees are drawn (null: all are drawn)
            */
            void drawPedestrianHistories(const std::map<std::string, geometry_msgs::Pose> & currentTrueAgentPoses,
                                         const std::map<std::string, geometry_msgs::Vector3Stamped> & currentTrueAgentVels,
                                         const std::string & robot_frame,
                                         const boost::shared_ptr<sensor_msgs::LaserScan const> & scan = nullptr);

            void drawEgoRobot(const geometry_msgs::PoseStamped & poseStamped);

        private: 

            std_msgs::ColorRGBA pedColors; /**< Color of pedestrians */

            std_msgs::ColorRGBA egoRobotColor; /**< Color of ego robot */

            ros::Publisher pedHistoryPublisher; /**< Publisher for agent histories */

            ros::Publisher egoRobotMarkerPublisher; /**< Publisher for ego robot */

            bool visiblePedsOnly_ = false; /**< draw only pedestrians the scan sees (param /viz_visible_peds_only) */

    };
}