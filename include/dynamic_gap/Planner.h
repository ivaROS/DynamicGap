#pragma once

#include <ros/ros.h>
#include <ros/console.h>

#include <boost/shared_ptr.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <numeric>
#include <iostream>
#include <chrono>
// #include <map>

#include <math.h>

#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/LaserScan.h>
// #include <std_msgs/Header.h>
#include <nav_msgs/Odometry.h>

#include <dynamic_gap/utils/Ungap.h>
#include <dynamic_gap/utils/Gap.h>
#include <dynamic_gap/utils/Trajectory.h>
#include <dynamic_gap/utils/Utils.h>
#include <dynamic_gap/utils/ManualSelection.h>
#include <dynamic_gap/learned_selection/LearnedGapScorer.h>
#include <dynamic_gap/gap_association/GapPointAssociator.h>
#include <dynamic_gap/gap_detection/GapDetector.h>
#include <dynamic_gap/gap_propagation/GapPropagator.h>
#include <dynamic_gap/config/DynamicGapConfig.h>
#include <dynamic_gap/visualization/GapVisualizer.h>
#include <dynamic_gap/visualization/GoalVisualizer.h>
#include <dynamic_gap/visualization/AgentVisualizer.h>
#include <dynamic_gap/visualization/TrajectoryVisualizer.h>
#include <dynamic_gap/global_plan_management/GlobalPlanManager.h>
#include <dynamic_gap/scan_processing/DynamicScanPropagator.h>
#include <dynamic_gap/trajectory_evaluation/TrajectoryEvaluator.h>
#include <dynamic_gap/trajectory_generation/GapManipulator.h>
#include <dynamic_gap/trajectory_generation/GapGoalPlacer.h>
#include <dynamic_gap/trajectory_generation/GapTrajectoryGenerator.h>
#include <dynamic_gap/trajectory_generation/UngapTrajectoryGenerator.h>
#include <dynamic_gap/trajectory_tracking/TrajectoryController.h>
#include <dynamic_gap/gap_feasibility/GapFeasibilityChecker.h>
#include <dynamic_gap/ungap_feasibility/UngapFeasibilityChecker.h>
#include <dynamic_gap/TimeKeeper.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <boost/thread/mutex.hpp>
#include <boost/circular_buffer.hpp>

#include <pedsim_msgs/AgentStates.h>
#include <pedsim_msgs/AgentState.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <std_msgs/Int16.h>
#include <std_msgs/Int32.h>
#include <visualization_msgs/MarkerArray.h>

#include <manual_gap_msgs/CursorState.h>
#include <manual_gap_msgs/ManualGapSample.h>
#include <manual_gap_msgs/ManualGapScanGaps.h>

namespace dynamic_gap
{
    /**
    * \brief Class responsible for the core planning loop of dynamic gap.
    */
    class Planner
    {

        public:
            Planner() {}

            ~Planner();

            /**
            * \brief initialize Planner class
            * 
            * \param name planner name (used for ROS namespaces) 
            * \return initialization success / failure
            */
            bool initialize(const std::string & name);

            /**
            * \brief Indicator for if planner has been initialized
            * \return boolean for if planner has been initialized 
            */
            int initialized() { return initialized_; } 

            void setParams(const EstimationParameters & estParams, const ControlParameters & ctrlParams);

            /**
            * \brief Check if global goal has been reached by robot
            * \return boolean for if global goal has been reached or not
            */
            bool isGoalReached();

            /**
            * \brief Function for core planning loop of dynamic gap
            * \param chosenTraj trajectory that is synthesized during planning loop
            * \param trajFlag flag for if robot is idling or moving
            * \return selected trajectory in odometry frame to track
            */
            void runPlanningLoop(Trajectory & chosenTraj, int & trajFlag);        

            /**
            * \brief Generate command velocity based on trajectory tracking and safety modules
            * \param localTrajectory selected local trajectory in odometry frame to track
            * \param trajFlag flag for if robot is idling or moving
            * \return command velocity to send to robot
            */
            geometry_msgs::Twist ctrlGeneration(const geometry_msgs::PoseArray & localTrajectory,
                                                int & trajFlag);

            /**
            * \brief Final command velocity pre-processing to check if robot is stuck
            * and planning has failed
            * \param cmdVel most recent command velocity
            * \return boolean for if planner is functioning and command velocity is fine
            */
            bool recordAndCheckVel(const geometry_msgs::Twist & cmdVel, const int & trajFlag);

            /**
            * \brief Interface function for receiving incoming global plan and updating
            * the global plan local waypoint
            * \param globalPlanMapFrame incoming global plan in map frame
            * \return boolean type on whether planner successfully registered goal
            */
            bool setPlan(const std::vector<geometry_msgs::PoseStamped> & globalPlanMapFrame);

            /**
            * \brief Apply hard reset to planner to empty command velocity buffer
            * and wipe currently tracking trajectory
            */
            void reset();

            /**
            * \brief Function to check if global goal has been reached
            * \param status whether or not global goal has been reached 
            */
            void setReachedGlobalGoal(const bool & status) { reachedGlobalGoal_ = status; }

        private:
            friend class PlannerTestAccess; /**< Unit-test access to internal state (test/) */

            struct ManualCandidate
            {
                int display_id;  // number shown to the operator; -1 if not shown
                int traj_flag;   // GAP, UNGAP, IDLING, 
                int local_idx;   // index into the tick's gap tubes / trajectories
                int left_model_id;
                int right_model_id;
                bool feasible;   // non-empty trajectory
                geometry_msgs::PoseArray path_odom_frame; // full trajectory path in odom frame
            };

            ros::Subscriber manualTrajSelectionSub_;
            ros::Publisher manualCandidateMarkerPub_;
            ros::Subscriber cursorSub_; /**< Cursor of the RViz gap selection tool */
            ros::Subscriber trajCreationPointSub_; //for manuel_traj_creation click to point

            ros::Subscriber scenarioResetSub_; /**< Subscriber to episode resets of the task generator */
            ros::Subscriber scenarioResetBeginSub_; /**< Subscriber to the start of episode resets */
            ros::Publisher manualSamplePub_; /**< Per-tick imitation learning sample (manual mode) */
            ros::Publisher manualScanGapsPub_; /**< Per-scan raw and simplified gaps (manual and learned mode) */

            manual_gap_msgs::CursorState lastCursorMsg_; /**< Last cursor message, verbatim */
            ros::WallTime cursorRxWall_; /**< Wall-clock receipt time of lastCursorMsg_ */
            bool hasCursorMsg_ = false;
            bool cursorTfOk_ = false; /**< The last picked cursor point could be transformed to odom */

            int episodeId_ = -1; /**< Last /scenario_reset id */
            int resetBeginId_ = -1; /**< Last /scenario_reset_begin id */
            ros::WallTime lastResetWall_; /**< Wall-clock time of the last /scenario_reset */
            const double resetWindow_ = 1.0; /**< Wall-clock seconds after a reset flagged in the sample */
            uint32_t manualTickSeq_ = 0;

            bool manualHoldStill_ = false; /**< Manual mode: command zero velocity this tick */
            bool manualResetPending_ = false; /**< Manual mode: an episode reset to apply at the next tick */
            int selectedLeftModelID_ = -1; /**< Identity of the cursor-selected gap */
            int selectedRightModelID_ = -1;
            double manualMaxBearingDiff_ = M_PI / 3.0; /**< Selectable gaps: terminal within this bearing (rad) of the cursor, from the robot */
            double manualSwitchRatio_ = 0.7; /**< Another gap replaces the followed one only if its cursor distance is below this fraction */

            int selectedManualCandidateId_ = -1;
            bool manualSelectionMode_ = false;

            bool learnedSelectionMode_ = false; /**< /learned_gap_scorer: the learned scorer selects the gap */
            bool hgDaggerMode_ = false; /**< /learned_gap_scorer and /man_gap: the scorer drives, the operator takes over with the tool on */
            bool hgOperatorDrove_ = false; /**< HG-DAgger: the operator selected on the last tick */
            LearnedGapScorer learnedGapScorer_;
            std::string learnedGapScorerError_; /**< why the scorer did not load */
            bool sampleObservationFilled_ = false; /**< this tick's sample already has its robot state */

            /**
            * \brief Whether the operator (manual mode) or the learned scorer selects
            * the gap instead of DynamicGap: the tick is recorded, and with nothing
            * selected the robot holds still
            */
            bool externalSelectionMode() const { return manualSelectionMode_ || learnedSelectionMode_; }
            geometry_msgs::PointStamped cursorPosOdomFrame_;
            bool hasCursorPos_ = false;
            geometry_msgs::PointStamped trajCreationPointOdomFrame_;
            bool hasTrajCreationPoint_ = false;
            bool isTrackingCreatedTraj_ = false;
            ros::Duration createdTrajEstimatedTime_; /**< Estimated time to reach the clicked point */

            std::vector<ManualCandidate> currentManualCandidates_;
            boost::mutex manualSelectionMutex_;

            void manualTrajSelectionCB(const std_msgs::Int32::ConstPtr& msg);

            /**
            * \brief Call back function for the cursor of the RViz gap selection tool
            * \param msg cursor state
            */
            void cursorCB(const manual_gap_msgs::CursorState::ConstPtr& msg);

            /**
            * \brief Whether the cursor can be used for selection: a point was
            * received, the tool is active and still publishing
            */
            bool isCursorUsable();

            /**
            * \brief HG-DAgger: whether the operator has control this tick (the gap
            * selection tool is on and its cursor message is recent)
            */
            bool hgTakeover();

            void trajCreationPointCB(const geometry_msgs::PointStamped::ConstPtr& msg);

            /**
            * \brief Call back function for episode resets of the task generator
            * \param msg id of the new episode
            */
            void scenarioResetCB(const std_msgs::Int16::ConstPtr& msg);

            /**
            * \brief Call back function for the start of episode resets
            * \param msg id of the episode about to start
            */
            void scenarioResetBeginCB(const std_msgs::Int16::ConstPtr& msg);
            bool tryHandleTrajCreationPoint(int & trajFlag);

            /**
            * \brief Draw the candidate numbers, highlighting the selected candidate
            * \param selectedIdx index into currentManualCandidates_ of the selection, -1 if none
            */
            void publishManualCandidateMarkers(const int & selectedIdx);

            /**
            * \brief Manual mode: build the tick's candidate list, select from the
            * cursor (or click-to-move) and record both in the sample
            * \param trajFlag GAP if a trajectory was selected, NONE otherwise
            * \param gapTubes gap tubes of this tick
            * \param gapTrajs trajectory per gap tube (empty if infeasible)
            * \param gapTrajPoseCosts pose-wise costs per gap trajectory (recorded, not used to select)
            * \param gapTrajTerminalPoseCosts terminal cost per gap trajectory (recorded, not used to select)
            * \param sample per-tick sample to fill
            * \param chosenTraj trajectory to track (copied under the selection lock)
            * \return index into currentManualCandidates_ of the selection, -1 if none
            */
            int selectManualTrajectory(int & trajFlag,
                                       const std::vector<GapTube *> & gapTubes,
                                       const std::vector<Trajectory> & gapTrajs,
                                       const std::vector<std::vector<float>> & gapTrajPoseCosts,
                                       const std::vector<float> & gapTrajTerminalPoseCosts,
                                       manual_gap_msgs::ManualGapSample & sample,
                                       Trajectory & chosenTraj);

            /**
            * \brief Manual and learned mode: after an episode reset, drop the previous
            * episode's choice (caller holds manualSelectionMutex_)
            */
            void applyPendingSelectionReset();

            /**
            * \brief Manual and learned mode: no gap followed; the next selection starts
            * a new tracked trajectory (caller holds manualSelectionMutex_)
            */
            void clearFollowedGap();

            /**
            * \brief Manual and learned mode: follow the selected gap's trajectory; a gap
            * with other model ids than the one followed starts a new tracked trajectory
            * (caller holds manualSelectionMutex_)
            * \param selectedIdx index into gapTubes / gapTrajs of the selection
            * \param leftModelID left model id of the selection
            * \param rightModelID right model id of the selection
            * \param trajFlag set to GAP
            * \param chosenTraj set to the selected trajectory
            */
            void followSelectedGap(const int & selectedIdx,
                                   const int & leftModelID,
                                   const int & rightModelID,
                                   const std::vector<GapTube *> & gapTubes,
                                   const std::vector<Trajectory> & gapTrajs,
                                   int & trajFlag,
                                   Trajectory & chosenTraj);

            /**
            * \brief One candidate of the tick as recorded and as the learned scorer reads it
            * \param i index into the tick's gap tubes / trajectories
            * \param displayId number drawn next to the candidate, -1 if not shown
            */
            manual_gap_msgs::ManualGapCandidate buildCandidateMsg(const size_t & i,
                                                                  const std::vector<GapTube *> & gapTubes,
                                                                  const std::vector<Trajectory> & gapTrajs,
                                                                  const std::vector<std::vector<float>> & gapTrajPoseCosts,
                                                                  const std::vector<float> & gapTrajTerminalPoseCosts,
                                                                  const int & displayId);

            /**
            * \brief The tick's scene edges in the sample: both points of every raw gap,
            * in scan order, with their estimator states and neighbours (linkEdges)
            */
            void fillSampleEdges(const std::vector<Gap *> & rawGaps, manual_gap_msgs::ManualGapSample & sample);

            /**
            * \brief Both points of every gap, in scan order (right point, then left point),
            * with their estimator ids, states and covariances, and their neighbours (linkEdges)
            */
            void fillEdges(const std::vector<Gap *> & gaps, std::vector<manual_gap_msgs::ManualGapEdge> & edges);

            /**
            * \brief Publish this scan's raw and simplified gaps (laserScanCB, gapMutex_ held)
            * \param colliding gap detection was skipped: no gaps
            */
            void publishScanGaps(const sensor_msgs::LaserScan & scan, const bool & colliding,
                                 const std::vector<geometry_msgs::TwistStamped> & intermediateRbtVels);

            /**
            * \brief Learned mode: build the tick's candidates in the sample, score them
            * with the learned scorer and follow the highest-scoring selectable gap
            * (infinite DynamicGap cost included). A different gap is taken as soon as it
            * scores higher. No usable choice: trajFlag NONE (the robot holds still)
            * \return position in sample.candidates of the choice, -1 if none
            */
            int selectLearnedTrajectory(int & trajFlag,
                                        const std::vector<GapTube *> & gapTubes,
                                        const std::vector<Trajectory> & gapTrajs,
                                        const std::vector<std::vector<float>> & gapTrajPoseCosts,
                                        const std::vector<float> & gapTrajTerminalPoseCosts,
                                        manual_gap_msgs::ManualGapSample & sample,
                                        Trajectory & chosenTraj);

            /**
            * \brief Robot pose, velocity, goal and local waypoint of the sample, now
            */
            void fillSampleObservation(manual_gap_msgs::ManualGapSample & sample);

            /**
            * \brief Record the cursor state in the sample (caller holds manualSelectionMutex_)
            * \param cursorUsable whether the cursor was usable for selection this tick
            */
            void fillSampleCursor(manual_gap_msgs::ManualGapSample & sample, const bool & cursorUsable);

            /**
            * \brief Fill the per-tick fields of the sample and publish it
            */
            void publishManualSample(manual_gap_msgs::ManualGapSample & sample);

            bool getHumanSelectedTrajectory(int& trajFlag,
                                            int& lowestCostTrajIdx,
                                            const std::vector<Trajectory>& gapTrajs,
                                            const std::vector<Trajectory>& ungapTrajs,
                                            const std::vector<Trajectory>& idlingTrajs);
            

            void attachUngapIDs(const std::vector<Gap *> & planningGaps,
                                        std::vector<Ungap *> & ungaps);

            bool isUngap(const Eigen::Vector4f & ptIState, const Eigen::Vector4f & ptJState);

            std::vector<Ungap *> pruneApproachingUngaps(const std::vector<Ungap *> & ungaps);

            /**
            * \brief Function for updating the gap models
            * \param gaps set of gaps whose models we are updating
            * \param intermediateRbtVels intermediate robot velocity values between last model update and current model update
            * \param intermediateRbtAccs intermediate robot acceleration values between last model update and current model update
            * \param tCurrentFilterUpdate time step for current estimator update
            */
            void updateModels(std::vector<Gap *> & gaps, 
                                const std::vector<geometry_msgs::TwistStamped> & intermediateRbtVels,
                                const std::vector<geometry_msgs::TwistStamped> & intermediateRbtAccs,
                                const ros::Time & tCurrentFilterUpdate);

            /**
            * \brief Function for updating a single gap's models
            * \param idx index of gap whose models we must update
            * \param gaps set of gaps whose models we are updating
            * \param intermediateRbtVels intermediate robot velocity values between last model update and current model update
            * \param intermediateRbtAccs intermediate robot acceleration values between last model update and current model update
            * \param tCurrentFilterUpdate time step for current estimator update
            */
            void updateModel(const int & idx, 
                                std::vector<Gap *> & gaps, 
                                const std::vector<geometry_msgs::TwistStamped> & intermediateRbtVels,
                                const std::vector<geometry_msgs::TwistStamped> & intermediateRbtAccs,
                                const ros::Time & tCurrentFilterUpdate);

            /**
            * \brief Call back function for other agent odometry messages
            * \param agentOdomMsg incoming agent odometry message
            */
            void pedOdomCB(const pedsim_msgs::AgentStatesConstPtr& agentOdomMsg);

            // /**
            // * \brief Call back function for MPC output
            // * \param mpcOutput output decision variables for MPC
            // */
            // void mpcOutputCB(boost::shared_ptr<geometry_msgs::PoseArray> mpcOutput);

            /**
            * \brief Call back function to robot laser scan
            * \param scan incoming laser scan msg
            */
            void laserScanCB(boost::shared_ptr<sensor_msgs::LaserScan> scan);

            /**
            * \brief Joint call back function for robot pose (position + velocity) and robot acceleration messages
            * \param rbtOdomMsg incoming robot odometry message
            * \param rbtAccelMsg incoming robot acceleration message
            */
            void jointPoseAccCB(const nav_msgs::Odometry::ConstPtr & rbtOdomMsg, 
                                const geometry_msgs::TwistStamped::ConstPtr & rbtAccelMsg);

            /**
            * \brief Function for updating all tf transform at the beginning of every planning cycle
            * \param msg incoming agent odometry message
            */
            void tfCB(const tf2_msgs::TFMessage& msg);

            /**
            * \brief Function for all member objects updating their current egocircles
            */
            void updateEgoCircle();

            // /**
            // * \brief Function for evaluating the feasibility of a set of gaps
            // * \param manipulatedGaps set of manipulated gaps which we will evaluate for feasibility
            // * \param isCurrentGapFeasible boolean for if the gap the robot is currently traveling through is feasible
            // * \return set of feasible gaps
            // */
            // std::vector<Gap *> gapSetFeasibilityCheck(const std::vector<Gap *> & manipulatedGaps, 
            //                                             bool & isCurrentGapFeasible);

            std::vector<GapTube *> gapSetFeasibilityCheckV2(const std::vector<GapTube *> & gapTubes, 
                                                            bool & isCurrentGapFeasible);         

            void ungapSetFeasibilityCheck(const std::vector<Ungap *> & recedingUngaps);

            // /**
            // * \brief Function for propagating current gap points/models forward in time
            // * \param planningGaps set of gaps we will use to plan 
            // * \return set of propagated gaps we will use to plan
            // */
            // void propagateGapPoints(const std::vector<Gap *> & planningGaps);            
            
            /**
            * \brief Function for propagating current gap points/models forward in time (v2)
            * \param planningGaps set of gaps we will use to plan
            * \return set of propagated gaps we will use to plan
            */
            void propagateGapPointsV2(const std::vector<Gap *> & planningGaps,
                                        std::vector<GapTube *> & gapTubes);

            /**
            * \brief Function for performing gap manipulation steps
            * \param planningGaps set of gaps we will use to plan 
            * \return manipulated set of gaps
            */
            std::vector<Gap *> manipulateGaps(const std::vector<Gap *> & planningGaps);

            // /**
            // * \brief Function for generating candidate trajectories through the current set of gaps
            // * \param gaps incoming set of gaps through which we want to generate trajectories
            // * \param generatedTrajs set of generated trajectories
            // * \param pathPoseScores set of posewise scores for all paths
            // * \param pathTerminalPoseScores set of terminal pose scores for all paths
            // * \param futureScans set of propagated scans to use during scoring
            // * \return Vector of pose-wise scores for the generated trajectories
            // */
            // void generateGapTrajs(std::vector<Gap *> & gaps, 
            //                         std::vector<Trajectory> & generatedTrajs,
            //                         std::vector<std::vector<float>> & pathPoseScores,
            //                         std::vector<float> & pathTerminalPoseScores,
            //                         const std::vector<sensor_msgs::LaserScan> & futureScans);

            // void generateIdlingTraj(std::vector<Trajectory> & generatedTrajs,
            //                         std::vector<std::vector<float>> & pathPoseCosts,
            //                         std::vector<float> & pathTerminalPoseCosts,
            //                         const std::vector<sensor_msgs::LaserScan> & futureScans);

            /**
            * \brief Function for generating candidate trajectories through the current set of gaps
            * \param gaps incoming set of gaps through which we want to generate trajectories
            * \param generatedTrajs set of generated trajectories
            * \param pathPoseScores set of posewise scores for all paths
            * \param pathTerminalPoseScores set of terminal pose scores for all paths
            * \param futureScans set of propagated scans to use during scoring
            * \return Vector of pose-wise scores for the generated trajectories
            */
            void generateUngapTrajs(std::vector<Ungap *> & ungaps, 
                                    std::vector<Trajectory> & generatedTrajs,
                                    std::vector<std::vector<float>> & pathPoseScores,
                                    std::vector<float> & pathTerminalPoseScores,
                                    const std::vector<sensor_msgs::LaserScan> & futureScans);

            /**
            * \brief Function for generating candidate trajectories through the current set of gaps
            * \param gaps incoming set of gaps through which we want to generate trajectories
            * \param generatedTrajs set of generated trajectories
            * \param pathPoseScores set of posewise scores for all paths
            * \param pathTerminalPoseScores set of terminal pose scores for all paths
            * \param futureScans set of propagated scans to use during scoring
            * \return Vector of pose-wise scores for the generated trajectories
            */
            void generateGapTrajsV2(std::vector<GapTube *> & gapTubes, 
                                    std::vector<Trajectory> & generatedTrajs,
                                    std::vector<std::vector<float>> & pathPoseScores,
                                    std::vector<float> & pathTerminalPoseScores,
                                    const std::vector<sensor_msgs::LaserScan> & futureScans);

            void gapGoalPlacementV2(std::vector<GapTube *> & gapTubes);

            void ungapGoalPlacement(const std::vector<Ungap *> & recedingUngaps);

            /**
            * \brief Function for selecting the best trajectory out of the set of recently generated trajectories
            * \param trajs set of recently generated trajectories
            * \param pathPoseScores vector of pose-wise scores for the generated trajectories
            * \param pathTerminalPoseScores set of terminal pose scores for all paths
            * \return index of the highest score trajectory
            */
            void pickTraj(int & trajFlag,
                            int & lowestCostTrajIdx,
                            const std::vector<Trajectory> & gapTrajs, 
                            const std::vector<std::vector<float>> & gapTrajPoseCosts, 
                            const std::vector<float> & gapTrajTerminalPoseCosts,
                            const std::vector<Trajectory> & ungapTrajs, 
                            const std::vector<std::vector<float>> & ungapTrajPoseCosts, 
                            const std::vector<float> & ungapTrajTerminalPoseCosts,                          
                            const std::vector<Trajectory> & idlingTrajs, 
                            const std::vector<std::vector<float>> & idlingTrajPoseCosts, 
                            const std::vector<float> & idlingTrajTerminalPoseCosts);

            /**
            * \brief Helper function for switching to a new trajectory
            * \param incomingGap incoming gap to switch to
            * \param incomingTraj incoming trajectory to switch to
            * \param switchToIncoming boolean for if planner is to switch to the incoming trajectory
            * \return trajectory that planner will switch to
            */
            Trajectory changeTrajectoryHelper(const Trajectory & incomingTraj, 
                                                const bool & switchToIncoming,
                                                const int & trajFlag,
                                                Gap * incomingGap);

            // Gap * incomingGap,
            /**
            * \brief Compare incoming highest scoring trajectory to the trajectory that the
            * robot is currently following to determine if robot should switch to the incoming trajectory
            * \param feasibleGaps set of feasible gaps which we are manipulating
            * \param trajs set of trajectories to compare against current trajectory
            * \param lowestCostTrajIdx index of lowest cost trajectory
            * \param trajFlag flag for if robot is idling or moving
            * \param isIncomingGapFeasible boolean for if the incoming gap is feasible 
            * \param futureScans set of propagated scans to use during scoring
            * \return the trajectory that the robot will track
            */
            Trajectory compareToCurrentTraj(const Trajectory & incomingTraj,
                                            // const std::vector<Gap *> & feasibleGaps, 
                                            // const std::vector<Trajectory> & trajs,
                                            // const int & lowestCostTrajIdx,
                                            // const bool & isIncomingGapFeasible,
                                            const std::vector<sensor_msgs::LaserScan> & futureScans,
                                            const int & trajFlag,
                                            Gap * incomingGap,
                                            const bool & isIncomingGapFeasible);

            /**
            * \brief Function for getting index of closest pose in trajectory
            * \param currTrajRbtFrame current trajectory in robot frame
            * \return index of closest pose in trajectory
            */
            int getClosestTrajectoryPoseIdx(const geometry_msgs::PoseArray & currTrajRbtFrame);

            /**
            * \brief Function for deep copying simplified gaps
            * \param scanCopy if given, receives a copy of the scan the gaps were computed from
            * \param rawCopy if given, receives deep copies of the raw gaps of that scan
            * \return Deep copied simplified gaps
            */
            std::vector<Gap *> deepCopyCurrentSimplifiedGaps(sensor_msgs::LaserScan * scanCopy = nullptr,
                                                             std::vector<Gap *> * rawCopy = nullptr);

            /**
            * \brief Function for deep copying raw gaps
            * \return Deep copied raw gaps
            */
            std::vector<Gap *> deepCopyCurrentRawGaps();

            /**
            * \brief Setter for current trajectory
            * \param currentTraj incoming trajectory that robot is going to start tracking
            */
            void setCurrentTraj(const Trajectory & currentTraj) { currentTraj_ = currentTraj; }

            void setCurrentTrajTrackingStartTime(const ros::Time & startTime) { currentTrajTrackingStartTime_ = startTime; }

            void setCurrentTrajLifespan(const ros::Duration & lifespan) { currentTrajLifespan_ = lifespan; }

            /**
            * \brief Getter for current trajectory
            * \return trajectory that robot is currently tracking
            */
            Trajectory getCurrentTraj() { return currentTraj_; }

            /**
            * \brief Setter for estimator of current gap's left point
            * \param leftModel estimator of current gap's left point
            */
            void setCurrentLeftGapPtModelID(Estimator * leftModel);

            /**
            * \brief Setter for estimator of current gap's left point
            * \param rightModel estimator of current gap's right point
            */            
            void setCurrentRightGapPtModelID(Estimator * rightModel);

            /**
            * \brief Getter for ID of model for current gap's left point
            * \return ID of model for current gap's left point
            */
            int getCurrentLeftGapPtModelID();

            /**
            * \brief Getter for ID of model for current gap's left point
            * \return ID of model for current gap's right point
            */            
            int getCurrentRightGapPtModelID();

            /**
            * \brief Helper function for pretty printing estimator states 
            * the left and right points of the current set of gaps
            * \param gaps current set of gaps
            */
            void printGapModels(const std::vector<Gap *> & gaps);
            
            /**
            * \brief Helper function for validating estimator states 
            * the left and right points of the current set of gaps
            * \param gaps current set of gaps
            */
            void checkGapModels(const std::vector<Gap *> & gaps);

            boost::mutex gapMutex_; /**< Current set of gaps mutex */
            DynamicGapConfig cfg_; /**< Planner hyperparameter config list */

            ros::NodeHandle nh_; /**< ROS node handle for local path planner */

            ros::Publisher mpcInputPublisher_; /**< ROS publisher for mpc input terms */
            ros::Subscriber mpcOutputSubscriber_; /**< ROS subscriber for mpc output */

            ros::Subscriber tfSub_; /**< Subscriber to TF tree */
            ros::Subscriber laserSub_; /**< Subscriber to incoming laser scan */

            std::vector<ros::Subscriber> agentPoseSubs_; /**< Subscribers for agent poses */

            message_filters::Subscriber<nav_msgs::Odometry> rbtPoseSub_; /**< Subscriber to incoming robot pose */
            message_filters::Subscriber<geometry_msgs::TwistStamped> rbtAccSub_; /**< Subscriber to incoming robot acceleration */

            typedef message_filters::sync_policies::ApproximateTime<nav_msgs::Odometry, geometry_msgs::TwistStamped> rbtPoseAndAccSyncPolicy; /**< Custom synchronization policy for robot pose and acceleration messages */
            typedef message_filters::Synchronizer<rbtPoseAndAccSyncPolicy> CustomSynchronizer; /**< Custom synchronizer for robot pose and acceleration messages */
            boost::shared_ptr<CustomSynchronizer> sync_; /**< Shared pointer to custom synchronizer */

            ros::Subscriber pedOdomSub_; /**< Subscriber to incoming robot acceleration */

            geometry_msgs::TransformStamped map2rbt_; /**< Transformation from map frame to robot frame */
            geometry_msgs::TransformStamped odom2rbt_; /**< Transformation from odometry frame to robot frame */
            geometry_msgs::TransformStamped rbt2odom_; /**< Transformation from robot frame to odometry frame */
            geometry_msgs::TransformStamped map2odom_; /**< Transformation from map frame to odometry frame */
            // geometry_msgs::TransformStamped cam2odom_; /**< Transformation from camera frame to odometry frame */
            // geometry_msgs::TransformStamped rbt2cam_; /**< Transformation from robot frame to camera frame */

            geometry_msgs::PoseStamped rbtPoseInRbtFrame_; /**< Robot pose in robot frame */
            geometry_msgs::PoseStamped rbtPoseInSensorFrame_; /**< Robot pose in sensor frame */
            geometry_msgs::PoseStamped rbtPoseInOdomFrame_; /**< Robot pose in odometry frame */

            tf2_ros::Buffer tfBuffer_; /**< ROS transform buffer */
            tf2_ros::TransformListener * tfListener_ = NULL; /**< ROS transform listener */

            std::vector<int> rawAssocation_; /**< Association vector for current set of raw gaps */
            std::vector<int> simpAssociation_; /**< Association vector for current set of simplified gaps */
            std::vector<std::vector<float>> rawDistMatrix_; /**< Distance matrix for current set of raw gaps */
            std::vector<std::vector<float>> simpDistMatrix_; /**< Distance matrix for current set of raw gaps */

            // Goals and stuff
            geometry_msgs::PoseStamped globalGoalOdomFrame_; /**< Global goal in odometry frame */
            geometry_msgs::PoseStamped globalGoalRobotFrame_; /**< Global goal in robot frame */
            geometry_msgs::PoseStamped globalPathLocalWaypointOdomFrame_; /**< Global path local waypoint in odometry frame */

            // Gaps
            std::vector<Gap *> currRawGaps_; /**< Current set of raw gaps */
            std::vector<Gap *> currSimplifiedGaps_; /**< Current set of simplified gaps */
            std::vector<Gap *> prevRawGaps_; /**< Previous set of raw gaps */
            std::vector<Gap *> prevSimplifiedGaps_; /**< Previous set of simplified gaps */

            int currentLeftGapPtModelID = -1; /**< Model ID for estimator of current gap's left point */
            int currentRightGapPtModelID = -1; /**< Model ID for estimator of current gap's right point */

            // Eigen::Vector4f currentLeftGapPtState; /**< State for estimator of current gap's left point */
            // Eigen::Vector4f currentRightGapPtState; /**< State for estimator of current gap's right point */

            // float currentInterceptTime_ = 0.0; /**< Intercept time for current gap */
            // float currentMinSafeDist_ = 0.0; /**< Minimum safe distance for current gap */

            // bool publishToMpc_ = false; /**< Flag for publishing trajectory to trigger MPC */

            // std::chrono::steady_clock::time_point prevTrajSwitchTime_; /**< Time step of previous trajectory switch */
            // std::chrono::steady_clock::time_point prevIdlingTime_; 
            // int prevTrajFlag_ = -1; /**< Previous trajectory flag */

            int currentModelIdx_ = 0; /**< Counter for instantiated models throughout planner's existence */

            ros::Time tPreviousModelUpdate_; /**< ROS time step of previous gap point model update */

            // Trajectories
            Trajectory currentTraj_; /**< Trajectory that robot is currently tracking */
            ros::Time currentTrajTrackingStartTime_; /**< Time step of when robot started tracking current trajectory */
            ros::Duration currentTrajLifespan_; /**< Duration of time that robot has been tracking current trajectory */

            int targetTrajectoryPoseIdx_ = 0; /**< Index of closest pose along the robot's current trajectory */

            int trajectoryChangeCount_ = 0; /**< Counter for times that planner has switched local trajectories */

            // Scans
            boost::shared_ptr<sensor_msgs::LaserScan const> scan_; /**< Current laser scan */

            // geometry_msgs::Twist mpcTwist_; /**< Command velocity output for MPC */

            bool haveTFs_ = false; /**< Flag for if transforms have been received */

            std::map<std::string, geometry_msgs::Pose> currentTrueAgentPoses_; /**< Ground truth poses of agents currently in local environment */
            std::map<std::string, geometry_msgs::Vector3Stamped> currentTrueAgentVels_; /**< Ground truth velocities of agents currently in local environment */

            GapDetector * gapDetector_ = NULL; /**< Gap detector */
            GapVisualizer * gapVisualizer_ = NULL; /**< Gap visualizer */
            AgentVisualizer * agentVisualizer_ = NULL; /**< Pedestrian visualizer */
            GlobalPlanManager * globalPlanManager_ = NULL; /**< Goal selector */
            TrajectoryVisualizer * trajVisualizer_ = NULL; /**< Trajectory visualizer */
            GoalVisualizer * goalVisualizer_ = NULL; /**< Goal visualizer */
            TrajectoryEvaluator * trajEvaluator_ = NULL; /**< Trajectory scorer */
            DynamicScanPropagator * dynamicScanPropagator_ = NULL; /**< Dynamic scan propagator */
            GapGoalPlacer * gapGoalPlacer_ = NULL; /**< Gap goal placer */
            GapTrajectoryGenerator * gapTrajGenerator_ = NULL; /**< Gap trajectory generator */
            UngapTrajectoryGenerator * ungapTrajGenerator_ = NULL; /**< Ungap trajectory generator */
            GapManipulator * gapManipulator_ = NULL; /**< Gap manipulator */
            TrajectoryController * trajController_ = NULL; /**< Trajectory controller */
            GapPointAssociator * gapPointAssociator_ = NULL; /**< Gap associator */
            GapFeasibilityChecker * gapFeasibilityChecker_ = NULL; /**< Gap feasibility checker */
            GapPropagator * gapPropagator_ = NULL; /**< Gap propagator */

            UngapFeasibilityChecker * ungapFeasibilityChecker_ = NULL; /**< Ungap feasibility checker */

            TimeKeeper * timeKeeper_ = NULL; /**< Time keeper */

            // Status
            bool hasGlobalGoal_ = false; /**< Indicator for if planner's global goal has been set */
            bool initialized_ = false; /**< Indicator for if planner has been initialized */
            bool hasLaserScan_ = false; /**< Indicator for if planner has read in a laser scan */
            bool reachedGlobalGoal_ = false; /**< Flag for if global goal has been reached */
            bool colliding_ = false; /**< Flag for if robot is currently in collision */

            // Velocities
            boost::circular_buffer<float> cmdVelBuffer_; /**< Buffer of prior command velocities */

            geometry_msgs::TwistStamped currentRbtVel_; /**< Current robot velocity */
            geometry_msgs::TwistStamped currentRbtAcc_; /**< Current robot acceleration */

            std::vector<geometry_msgs::TwistStamped> intermediateRbtVels_; /**< Intermediate robot velocities between last model update and upcoming model update */
            std::vector<geometry_msgs::TwistStamped> intermediateRbtAccs_; /**< Intermediate robot accelerations between last model update and upcoming model update */

            float ungapRbtSpeed_ = 0.0; /**< Speed of robot when traversing through ungap */
                
    };
}