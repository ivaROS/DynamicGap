#pragma once

#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <boost/shared_ptr.hpp>

#include <dynamic_gap/utils/Utils.h>    

namespace dynamic_gap 
{
    /**
    * Hyperparameter list for dynamic_gap planner
    */
    class DynamicGapConfig 
    {
        // DEFAULT VALUES, CAN BE OVERRIDEN THROUGH ROS PARAMETERS
        public:
            std::string map_frame_id = "map"; /**< Map frame ID */
            std::string odom_frame_id = "TBD"; /**< Odometry frame ID */
            std::string robot_frame_id = "TBD"; /**< Robot frame ID */
            std::string sensor_frame_id = "TBD"; /**< Sensor frame ID */
            std::string odom_topic = "TBD"; /**< Odometry ROS topic */
            std::string acc_topic = "TBD"; /**< IMU ROS topic */
            std::string scan_topic = "TBD"; /**< Laser scan ROS topic */
            std::string ped_topic = "/pedsim_simulator/simulated_agents"; /**< Topic for pedestrian states (cheat mode only) */

            /**
            * \brief Hyperparameters for ego-robot
            */
            struct Robot 
            {
                float r_inscr = 0.2; /**< Inscribed radius of robot */
                float vx_absmax = 1.0; /**< THIS IS OVERWRITTEN IN THE ARENA PARAMETER FILE! Maximum linear speed in x-direction for robot */
                float vy_absmax = 1.0; /**< THIS IS OVERWRITTEN IN THE ARENA PARAMETER FILE!Maximum linear speed in y-direction for robot */
                float vang_absmax = 2.0; /**< in the bezier curve code I just defined v ang max manully. todo: update this value i just randomly picked it. Maximum angular speed for robot */            
                
                float cbf_vx_absmax = 2.5; /**< Maximum linear speed in x-direction for robot */
                float cbf_vy_absmax = 0.5; // unused 
                float cbf_vang_absmax = 3.0;
            
            } rbt;

            /**
            * \brief Hyperparameters for laser scan
            */
            struct Scan
            {
                // will get overriden in updateParamFromScan
                float angle_min = -M_PI; /**< minimum angle value in scan */
                float angle_max = M_PI; /**< maximum angle value in scan */
                int half_scan = 256; /**< Half of total rays in scan (integer) */
                float half_scan_f = 256.; /**< Half of total rays in scan (float) */
                int full_scan = 512; /**< Total ray count in scan (integer) */
                float full_scan_f = 512.; /**< Total ray count in scan (float) */
                float angle_increment = (2 * M_PI) / (full_scan_f - 1); /**< Angular increment between consecutive scan indices */
                float range_min = 0.03; /**< Minimum detectable range in scan */
                float range_max = -1e10; /**< Maximum detectable range in scan */
            } scan;

            /**
            * \brief Hyperparameters for planning mode
            */
            struct PlanningMode 
            {
                int gap_prop = 1; /**< 0 - old, 1 - new */
                int pursuit_guidance_method = 1; /**< 0 - pure pursuit, 1 - parallel navigation */
                // bool heading = false; /**< Boolean for if robot tracks path headings or not */
                bool holonomic = false; /**< Boolean for if robot is holonomic or not */
                bool future_scan_propagation = true; /**< Flag for enacting future scan propagation */
                bool egocircle_prop_cheat = false; /**< Flag for enacting future scan propagation through cheating */
                bool projection_operator = true; /**< Boolean for if planner should apply projection operator */
                bool cbf_enabled = false; /**< Flag for applying CBF constraints in DWA feedback control */
                bool gap_feasibility_check = true; /**< Flag for enacting gap feasibility checking */
                bool perfect_gap_models = false; /**< Flag for using perfect gap models */
                bool dwa_method = true; /**< Flag for using dwa to generate trajectories instead of pursuit guidance */
                bool social_cost_function = false;
                bool FMM_global_cost = false; /** Flag for using FMM global cost/progress score instead of using global planner related score (which uses the Qf constant) */
                // float social_cost_weight = 1.0; 
            } planning;

            // Optional control-space replacement for the three Bezier candidates.
            // dt is deliberately shared with the existing future-scan predictions.
            struct Mppi
            {
                bool log_scores = true;
                std::string score_log_dir; // Empty uses the ROS run log directory.
                bool enabled = true;
                bool warm_start = true;
                double warm_start_max_age = 1.0; // simulation seconds
                std::string mode = "gap_guided"; // or "standard" (one forward nominal)
                int total_samples = 96;         // shared across gaps, per iteration
                int horizon = 10;               // controls; rollout has horizon + 1 poses
                int iterations = 1;
                double temperature = 1.0;
                double sigma_v = 0.20;
                double sigma_w = 0.40;
                double update_fraction = 1.0;
                int seed = 7;
                bool visualize = true;
                int max_visualized_samples_per_gap = 0; // 0 draws every sample
                int visualization_point_stride = 1;
            } mppi;

            // Terminal controller for MPPI: independent of gap availability.
            struct GoalApproach
            {
                bool enabled = true;
                double activation_distance = 4.0;
                double max_speed = 0.5;
                double clearance = 0.10;
                double prediction_horizon = 2.0;
                double max_scan_age = 0.25;
            } goal_approach;

            /**
            * \brief Hyperparameters for manual teleoperation control
            */
            struct Control 
            {
                // only ONE of these should be true
                bool man_ctrl = false; /**< Flag for enacting manual teleoperation control */
                bool mpc_ctrl = false; /**< Flag for enacting MPC control */
                bool feedback_ctrl = true; /**< Flag for enacting feedback control */
                int ctrl_ahead_pose = 2; /**< Number of poses ahead of closest pose in current trajectory to track */
                bool obstacle_avoidance_fallback = true; /**< Use the reactive obstacle avoidance law when no trajectory is selected; false commands zero velocity instead */
            } ctrl;

            /**
            * \brief Hyperparameters for navigation goal
            */
            struct Goal 
            {
                float xy_global_goal_tolerance = 0.2; /**< Distance threshold for global goal */
                float yaw_global_goal_tolerance = M_PI; /**< Angular distance threshold for global goal */
                float xy_waypoint_tolerance = 0.1; /**< Distance threshold for global path local waypoint */
            } goal;

            /**
            * \brief Hyperparameters for gap association
            */
            struct GapAssociation 
            {
                float assoc_thresh = 1.0; /**< Distance threshold for gap association */
            } gap_assoc;           

            /**
            * \brief Hyperparameters for gap manipulation
            */
            struct GapManipulation 
            {
                float rgc_angle = 1.0; /**< Rotation amount (radians) for RGC step  */              
                // bool radial_extend = true; /**< Flag for if gap manipulator should apply radial extension */
            } gap_manip;

            /**
            * \brief Hyperparameters for trajectory generation
            */
            struct Trajectory 
            {
                float integrate_maxt = 10.0; /**< Trajectory generation time horizon (in seconds) */
                float integrate_stept = 0.5; /**< Trajectory generation time step (in seconds) */
                float max_pose_to_scan_dist = 0.5; /**< Minimum robot to environment distance for which we should penalize in trajectory scoring */
                float Q = 1.0; /**< Scaling hyperparameter for trajectory pose-wise cost */
                float pen_exp_weight = 5.0; /**< Standard deviation hyperparameter in exponential term of trajectory pose-wise cost */
                float inf_ratio = 1.5; /**< Inflation ratio for planner */
                float Q_f = 1.0; /**< Scaling hyperparamter for terminal pose cost based on distance from global plan local waypoint */
                // float w_obs = 1.5; // no longer used, I'm just using the original Q see 20260303 commit. 
                float w_path = 0.0; //NOTE: do not add back until you add path costs to dwa_evaluateTrajectory_outside
                // float w_goal = 0.0; // no longer used,  I'm just using the original Q_f. see 20260303 commit. 
                float w_speed = 0.0; // NOTE: speed cost is not added anywhere. If you want to use it you have 
                // to add it to eiether terminal cost once, or you can somehow add it to every pose.  
                float w_relvel = 1.0;  /** weight for relative velocity cost (aka social cost) */
                bool use_h_cost = false; /** Flag for using the CBF h-based trajectory scoring cost */
                float w_h = 1.0; /** weight for using the cbf's h to compute a cost for scoring */
            } traj;            
            
            /**
            * \brief Hyperparameters for projection operator
            */
            struct ProjectionParam 
            {
                float k_po_x = 1.0; /**< Proportional gain in x-direction for projection operator */
                float r_unity = 0.5; /**< Robot to environment distance at which projection operator takes on a value of 1 */
                float r_zero = 1.0; /**< Robot to environment distance at which projection operator takes on a value of 0 */
            } projection;

            /**
            * \brief Load in planner hyperparameters from node handle (specified in launch file and yamls)
            */
            void loadRosParamFromNodeHandle(const std::string & name);

            /**
            * \brief Load in hyperparameters from current laser scan
            */
            void updateParamFromScan(boost::shared_ptr<sensor_msgs::LaserScan const> scanPtr);
    };
}
