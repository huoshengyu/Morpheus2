// ---------------------------------------------------------------------------
// Morpheus2: ROS2 control and feedback for manual teleoperation research
// Copyright (C) 2026 Brian Huo
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
// ---------------------------------------------------------------------------

// General Imports
#include <rclcpp/rclcpp.hpp>
// ROS Messages
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
// Moveit
#include <moveit/moveit_cpp/moveit_cpp.hpp>
#include <moveit/moveit_cpp/planning_component.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/collision_detection_bullet/collision_env_bullet.hpp>
#include <moveit/collision_detection_bullet/collision_detector_allocator_bullet.hpp>
#include <moveit/collision_detection/collision_tools.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
// Geometry
#include <algorithm>
#include <chrono>
#include <limits>
#include <sstream>
// Local Imports
#include "morpheus_teleop/button_mappings.hpp"

static const std::string ROBOT_DESCRIPTION =
    "robot_description";  // name of the robot description (a param name, so it can be changed externally)

// Names of groups in srdf which encompass the robot itself (and not the environment)
static const std::string ARM_GROUP_DEFAULT = "arm";
static const std::string GRIPPER_GROUP_DEFAULT = "gripper";

static const std::vector<std::string> GOAL_NAME_VECTOR_DEFAULT
{
    "trossen_home",
    "hera_ceiling",
};

class TrajectoryNode : public rclcpp::Node
{
    public:
        // Planning Scene Monitor
        std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor> planning_scene_monitor_;

        // Subscriptions
        rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscription_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gello_subscription_;

        // Publishers
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_publisher_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr trajectory_publisher_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr nearest_distance_publisher_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr nearest_direction_publisher_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr forward_distance_publisher_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr forward_direction_publisher_;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr goal_distance_publisher_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr goal_direction_publisher_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr goal_vector_publisher_; //For the directional distance
        visualization_msgs::msg::MarkerArray trajectory_marker_array_;

        // Move group names
        std::string arm_group_;
        std::string gripper_group_;
        std::string planning_frame_{"world"};
        std::string default_ee_link_{"tool0"};
        double cartesian_speed_mps_{0.1};

        // Planning interfaces
        // std::shared_ptr<moveit_cpp::PlanningComponent> planning_components_;
        // std::shared_ptr<moveit_cpp::PlanningComponent::PlanRequestParameters> plan_request_parameters_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface_;
        // moveit::planning_interface::MoveGroupInterface::Plan plan_;

        // Planning parameters
        std::vector<robot_trajectory::RobotTrajectory> trajectory_vector_;
        std::vector<geometry_msgs::msg::PoseStamped> target_vector_;
        std::vector<geometry_msgs::msg::PoseStamped> weight_vector_;
        std::vector<moveit_msgs::msg::OrientationConstraint> constraint_vector_;
        std::vector<double> velocity_vector_;
        std::vector<std::string> goal_name_vector_;
        std::string mode_; // Cartesian or Joint trajectory

        // Guidance parameters
        Eigen::Affine3d nearest_;
        Eigen::Affine3d forward_;
        Eigen::Affine3d goal_;
        std::size_t segment_index_{0};
        morpheus_teleop::ControllerMapping cntlr_;                    // Holds the controller button and axis mappings
        bool segment_swapped_{false};
        bool initialized_{false};
        int init_retry_ticks_{0};
        rclcpp::TimerBase::SharedPtr timer_;

        explicit TrajectoryNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions()) 
            : Node("morpheus_trajectory", options)
        {
            auto declare_if_not_declared = [this](const std::string& name, const std::string& default_val) {
                if (!this->has_parameter(name))
                {
                    this->declare_parameter(name, default_val);
                }
            };
            declare_if_not_declared("arm_group", ARM_GROUP_DEFAULT);
            declare_if_not_declared("gripper_group", GRIPPER_GROUP_DEFAULT);
            declare_if_not_declared("mode", "cartesian");
            declare_if_not_declared("controller", "gamepad");
            declare_if_not_declared("planning_frame", "world");
            declare_if_not_declared("ee_link", "tool0");
            if (!this->has_parameter("cartesian_speed_mps"))
            {
                this->declare_parameter("cartesian_speed_mps", 0.1);
            }
            declare_if_not_declared("goal/trajectory_name", "");
            declare_if_not_declared("goal/name_vector", "");

            arm_group_ = this->get_parameter("arm_group").as_string();
            gripper_group_ = this->get_parameter("gripper_group").as_string();
            mode_ = this->get_parameter("mode").as_string();
            planning_frame_ = this->get_parameter("planning_frame").as_string();
            default_ee_link_ = this->get_parameter("ee_link").as_string();
            cartesian_speed_mps_ = this->get_parameter("cartesian_speed_mps").as_double();

            // Create trajectory msg publisher
            trajectory_publisher_ = this->create_publisher<std_msgs::msg::String>("trajectory/msg", 1);

            // Create guidance vector publishers
            nearest_distance_publisher_ = this->create_publisher<std_msgs::msg::Float64>("trajectory/nearest/distance", 1);
            nearest_direction_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("trajectory/nearest/direction", 1);
            forward_distance_publisher_ = this->create_publisher<std_msgs::msg::Float64>("trajectory/forward/distance", 1);
            forward_direction_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("trajectory/forward/direction", 1);
            goal_distance_publisher_ = this->create_publisher<std_msgs::msg::Float64>("trajectory/goal/distance", 1);
            goal_direction_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("trajectory/goal/direction", 1);
            goal_vector_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("trajectory/goal/vector", 1);
            // Create a marker array publisher for publishing shapes to Rviz
            marker_array_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker_array", 10);
        }

        template <typename T>
        bool getParamFlexible(const std::string& slash_name, T& out) const
        {
            std::string dot_name = slash_name;
            std::replace(dot_name.begin(), dot_name.end(), '/', '.');
            if (this->get_parameter(dot_name, out))
            {
                return true;
            }
            return this->get_parameter(slash_name, out);
        }

        std::shared_ptr<rclcpp::Node> initialize()
        {
            if (initialized_)
            {
                return shared_from_this();
            }
            if (!timer_)
            {
                using namespace std::chrono_literals;
                timer_ = this->create_wall_timer(100ms, std::bind(&TrajectoryNode::timerCallback, this));
            }
            // Instantiate PlanningSceneMonitor so existing PlanningScene can be found
            if (!planning_scene_monitor_)
            {
                planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
                    shared_from_this(), ROBOT_DESCRIPTION);
            }

            if (!planning_scene_monitor_->getRobotModel())
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "Robot model not yet loaded in PlanningSceneMonitor; resetting for retry.");
                planning_scene_monitor_.reset();
                return shared_from_this();
            }

            // Start the PlanningSceneMonitor monitors before querying/copying state
            planning_scene_monitor_->startSceneMonitor("monitored_planning_scene");
            planning_scene_monitor_->startWorldGeometryMonitor();
            planning_scene_monitor_->startStateMonitor("joint_states");
            if (planning_scene_monitor_->requestPlanningSceneState("get_planning_scene"))
            {
                RCLCPP_INFO(this->get_logger(), "Planning Scene Monitor is active and ready.");
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Failed to fetch initial planning scene state; using current state.");
            }

            // Instantiate a move group interface so a trajectory can be generated
            try
            {
                move_group_interface_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), arm_group_);
            }
            catch (const std::exception& e)
            {
                RCLCPP_ERROR(this->get_logger(), "Failed to construct MoveGroupInterface: %s", e.what());
                move_group_interface_.reset();
                return shared_from_this();
            }

            try
            {
                planning_scene_monitor::LockedPlanningSceneRW(planning_scene_monitor_)->allocateCollisionDetector(
                    collision_detection::CollisionDetectorAllocatorBullet::create());

                if (planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getCollisionDetectorName() == "Bullet")
                {
                    RCLCPP_INFO(this->get_logger(), "Planning Scene is active and ready.");
                }
                else
                {
                    RCLCPP_WARN(this->get_logger(), "Collision detector is '%s' instead of Bullet",
                        planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getCollisionDetectorName().c_str());
                }
            }
            catch (const std::exception& e)
            {
                RCLCPP_ERROR(this->get_logger(), "Failed to configure PlanningScene: %s", e.what());
            }

            // Get robot model from the current planning scene
            const moveit::core::RobotModelConstPtr robot_model = planning_scene_monitor_->getRobotModel();
            if (!robot_model || !robot_model->hasJointModelGroup(arm_group_))
            {
                RCLCPP_ERROR(this->get_logger(), "JointModelGroup '%s' not found in robot model.", arm_group_.c_str());
                return shared_from_this();
            }

            moveit::core::RobotStatePtr robot_state(
                new moveit::core::RobotState(planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getCurrentState()));

            const moveit::core::JointModelGroup* joint_model_group =
                robot_state->getJointModelGroup(arm_group_);
            std::vector<std::string> joint_names = joint_model_group->getActiveJointModelNames();

            // Get target preset from parameter server, if possible
            std::string goal_preset_param = this->get_parameter("goal/trajectory_name").as_string();
            std::string goal_name_vector_param = this->get_parameter("goal/name_vector").as_string();
            std::string preset_value;
            if (!goal_preset_param.empty() &&
                getParamFlexible("trajectory_presets/" + goal_preset_param, preset_value))
            {
                goal_name_vector_ = splitString(preset_value, ' ');
                RCLCPP_INFO(this->get_logger(), "Using goal/trajectory_name from parameter server");
            }
            else if (!goal_name_vector_param.empty())
            {
                goal_name_vector_ = splitString(goal_name_vector_param, ' ');
                RCLCPP_INFO(this->get_logger(), "Using goal/name_vector from parameter server");
            }
            else
            {
                goal_name_vector_ = GOAL_NAME_VECTOR_DEFAULT;
                RCLCPP_INFO(this->get_logger(), "Using GOAL_NAME_VECTOR_DEFAULT");
            }

            // Clear planning vectors so retries do not accumulate duplicates
            target_vector_.clear();
            weight_vector_.clear();
            constraint_vector_.clear();
            velocity_vector_.clear();
            trajectory_vector_.clear();

            // Get goal transforms and associated parameters from parameter server
            trajectory_msgs::msg::JointTrajectory preset_trajectory;
            preset_trajectory.header.stamp = this->get_clock()->now();
            preset_trajectory.header.frame_id = planning_frame_;
            preset_trajectory.joint_names = joint_names;
            for (const std::string& goal_name : goal_name_vector_)
            {
                geometry_msgs::msg::PoseStamped target;
                target.header.stamp = this->get_clock()->now();
                target.header.frame_id = planning_frame_;
                bool goal_ok = true;
                goal_ok &= getParamFlexible("goal/" + goal_name + "/goal_pose/position/x", target.pose.position.x);
                goal_ok &= getParamFlexible("goal/" + goal_name + "/goal_pose/position/y", target.pose.position.y);
                goal_ok &= getParamFlexible("goal/" + goal_name + "/goal_pose/position/z", target.pose.position.z);
                goal_ok &= getParamFlexible("goal/" + goal_name + "/goal_pose/orientation/x", target.pose.orientation.x);
                goal_ok &= getParamFlexible("goal/" + goal_name + "/goal_pose/orientation/y", target.pose.orientation.y);
                goal_ok &= getParamFlexible("goal/" + goal_name + "/goal_pose/orientation/z", target.pose.orientation.z);
                goal_ok &= getParamFlexible("goal/" + goal_name + "/goal_pose/orientation/w", target.pose.orientation.w);
                if (!goal_ok)
                {
                    RCLCPP_WARN(this->get_logger(), "Missing goal_pose parameters for goal '%s'", goal_name.c_str());
                }
                target_vector_.push_back(target);

                trajectory_msgs::msg::JointTrajectoryPoint joint_target;
                std::vector<double> joint_positions(joint_names.size(), 0.0);
                for (std::size_t i = 0; i < joint_names.size(); i++)
                {
                    if (!getParamFlexible("goal/" + goal_name + "/goal_state/" + joint_names[i], joint_positions[i]))
                    {
                        RCLCPP_DEBUG(this->get_logger(), "No preset goal_state for '%s/%s'",
                            goal_name.c_str(), joint_names[i].c_str());
                    }
                }
                joint_target.positions = joint_positions;
                preset_trajectory.points.push_back(joint_target);

                geometry_msgs::msg::PoseStamped weights;
                weights.header.stamp = this->get_clock()->now();
                weights.header.frame_id = planning_frame_;
                bool weights_ok = true;
                weights_ok &= getParamFlexible("goal/" + goal_name + "/position_weights/x", weights.pose.position.x);
                weights_ok &= getParamFlexible("goal/" + goal_name + "/position_weights/y", weights.pose.position.y);
                weights_ok &= getParamFlexible("goal/" + goal_name + "/position_weights/z", weights.pose.position.z);
                weights_ok &= getParamFlexible("goal/" + goal_name + "/orientation_weights/x", weights.pose.orientation.x);
                weights_ok &= getParamFlexible("goal/" + goal_name + "/orientation_weights/y", weights.pose.orientation.y);
                weights_ok &= getParamFlexible("goal/" + goal_name + "/orientation_weights/z", weights.pose.orientation.z);
                weights_ok &= getParamFlexible("goal/" + goal_name + "/orientation_weights/w", weights.pose.orientation.w);
                if (!weights_ok)
                {
                    RCLCPP_WARN(this->get_logger(), "Missing weight parameters for goal '%s'", goal_name.c_str());
                }
                weight_vector_.push_back(weights);

                double velocity = 0.1;
                getParamFlexible("goal/" + goal_name + "/max_velocity_scaling_factor", velocity);
                velocity_vector_.push_back(velocity);

                RCLCPP_INFO_STREAM(this->get_logger(), "Retrieved goal " << goal_name << " from parameter server");
            }
            if (target_vector_.empty())
            {
                geometry_msgs::msg::PoseStamped target;
                target.header.stamp = this->get_clock()->now();
                target.header.frame_id = planning_frame_;
                target.pose.position.x = 0.4;
                target.pose.position.y = -0.2;
                target.pose.position.z = 1.0;
                target.pose.orientation.x = 0.5;
                target.pose.orientation.y = -0.5;
                target.pose.orientation.z = -0.5;
                target.pose.orientation.w = -0.5;
                target_vector_.push_back(target);
                RCLCPP_INFO_STREAM(this->get_logger(), "Target vector empty, using default goal pose");
            }
            if (weight_vector_.empty())
            {
                geometry_msgs::msg::PoseStamped weights;
                weights.header.stamp = this->get_clock()->now();
                weights.header.frame_id = planning_frame_;
                weights.pose.position.y = 1.0;
                weight_vector_.push_back(weights);
                RCLCPP_INFO_STREAM(this->get_logger(), "Weight vector empty, using default goal weights");
            }
            if (constraint_vector_.empty())
            {
                moveit_msgs::msg::OrientationConstraint constraint;
                std::string ee_link = move_group_interface_->getEndEffectorLink();
                if (ee_link.empty())
                {
                    ee_link = default_ee_link_;
                }
                constraint.link_name = ee_link;
                constraint.header.frame_id = planning_frame_;
                constraint.orientation.w = 1.0;
                constraint.absolute_x_axis_tolerance = 0.1;
                constraint.absolute_y_axis_tolerance = 0.1;
                constraint.absolute_z_axis_tolerance = 0.1;
                constraint.weight = 1.0;
                constraint_vector_.push_back(constraint);
                RCLCPP_INFO_STREAM(this->get_logger(), "Constraint vector empty, using default goal constraints");
            }
            if (velocity_vector_.empty())
            {
                velocity_vector_.push_back(0.1);
                RCLCPP_INFO_STREAM(this->get_logger(), "Velocity vector empty, using default velocity scaling factor");
            }

            if (mode_ == "preset" || mode_.empty())
            {
                RCLCPP_INFO_STREAM(this->get_logger(), "Using preset path");
                for (std::size_t i = 0; i + 1 < preset_trajectory.points.size(); i++)
                {
                    trajectory_msgs::msg::JointTrajectory preset_segment;
                    preset_segment.header.stamp = this->get_clock()->now();
                    preset_segment.header.frame_id = planning_frame_;
                    preset_segment.joint_names = joint_names;
                    preset_segment.points = {preset_trajectory.points[i], preset_trajectory.points[i+1]};
                    moveit_msgs::msg::RobotTrajectory msg;
                    msg.joint_trajectory = preset_segment;
                    robot_trajectory::RobotTrajectory trajectory(robot_model, joint_model_group);
                    trajectory.setRobotTrajectoryMsg(*robot_state, msg);
                    trajectory_vector_.push_back(trajectory);
                }
            }
            else if (mode_ == "cartesian")
            {
                RCLCPP_INFO_STREAM(this->get_logger(), "Starting path computation");
                std::vector<geometry_msgs::msg::Pose> waypoints;
                for (const auto& t : target_vector_)
                {
                    waypoints.push_back(t.pose);
                }
                double step = 0.05;
                moveit::core::RobotState next_start_state = *robot_state;
                for (std::size_t i = 0; i + 1 < waypoints.size(); i++)
                {
                    move_group_interface_->setStartState(next_start_state);
                    moveit_msgs::msg::RobotTrajectory msg;
                    std::vector<geometry_msgs::msg::Pose> segment = {waypoints[i], waypoints[i+1]};
                    double fraction = move_group_interface_->computeCartesianPath(segment, step, msg);
                    if (fraction <= 0.0 || msg.joint_trajectory.points.empty())
                    {
                        RCLCPP_WARN(this->get_logger(), "Failed to compute cartesian path for segment %zu (fraction=%.3f)", i, fraction);
                        continue;
                    }
                    robot_trajectory::RobotTrajectory trajectory(robot_model, joint_model_group);
                    trajectory.setRobotTrajectoryMsg(next_start_state, msg);
                    if (trajectory.getWayPointCount() > 0)
                    {
                        next_start_state = trajectory.getLastWayPoint();
                    }
                    trajectory_vector_.push_back(trajectory);
                }
            }
            else if (mode_ == "joint")
            {
                RCLCPP_INFO_STREAM(this->get_logger(), "Starting path computation");
                moveit::core::RobotState next_start_state = *robot_state;
                for (std::size_t i = 0; i < target_vector_.size(); i++)
                {
                    move_group_interface_->setPlanningTime(60);
                    std::string ee_link = move_group_interface_->getEndEffectorLink();
                    if (ee_link.empty())
                    {
                        ee_link = default_ee_link_;
                    }
                    move_group_interface_->setPoseTarget(target_vector_[i], ee_link);
                    move_group_interface_->setStartState(next_start_state);
                    move_group_interface_->setMaxVelocityScalingFactor(velocity_vector_[std::min(i, velocity_vector_.size() - 1)]);

                    moveit::planning_interface::MoveGroupInterface::Plan plan;
                    auto plan_result = move_group_interface_->plan(plan);
                    if (plan_result != moveit::core::MoveItErrorCode::SUCCESS || plan.trajectory.joint_trajectory.points.empty())
                    {
                        RCLCPP_WARN(this->get_logger(), "Failed to plan joint trajectory for target %zu (code=%d)", i, plan_result.val);
                        continue;
                    }
                    robot_trajectory::RobotTrajectory trajectory(robot_model, joint_model_group);
                    trajectory.setRobotTrajectoryMsg(*robot_state, plan.start_state, plan.trajectory);
                    trajectory_vector_.push_back(trajectory);
                    if (trajectory.getWayPointCount() > 0)
                    {
                        next_start_state = trajectory.getLastWayPoint();
                    }
                }
            }
            else
            {
                RCLCPP_ERROR(this->get_logger(), "Morpheus Trajectory node requires one of the following modes: (preset, cartesian, joint)");
                return shared_from_this();
            }

            segment_index_ = 0;
            segment_swapped_ = false;

            std::string controller_type = this->get_parameter("controller").as_string();
            bool use_joy = false;
            bool use_gello = false;
            if (controller_type == "gello")
            {
                RCLCPP_INFO_STREAM(this->get_logger(), "Controller type is gello.");
                use_gello = true;
            }
            else
            {
                try
                {
                    const auto button_mappings = morpheus_teleop::load_button_mappings();
                    const auto it = button_mappings.find(controller_type);
                    if (it != button_mappings.end())
                    {
                        RCLCPP_INFO_STREAM(this->get_logger(), "Controller type is " << controller_type << ". Joystick commands enabled.");
                        cntlr_ = it->second;
                        use_joy = true;
                    }
                    else if (button_mappings.find("gamepad") != button_mappings.end())
                    {
                        RCLCPP_INFO_STREAM(this->get_logger(), "Controller type '" << controller_type << "' not recognized. Defaulting to gamepad.");
                        cntlr_ = button_mappings.at("gamepad");
                        use_joy = true;
                    }
                    else
                    {
                        RCLCPP_ERROR(this->get_logger(), "No 'gamepad' profile in button_mappings.yaml; joystick controls disabled.");
                    }
                }
                catch (const std::exception& e)
                {
                    RCLCPP_ERROR(this->get_logger(), "Failed to load button mappings: %s; joystick controls disabled.", e.what());
                }
            }

            if (use_joy)
            {
                joy_subscription_ = this->create_subscription<sensor_msgs::msg::Joy>(
                    "joy", 10, std::bind(&TrajectoryNode::joyCallback, this, std::placeholders::_1));
            }
            if (use_gello)
            {
                gello_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
                    "gello/joint_states", 10, std::bind(&TrajectoryNode::gelloCallback, this, std::placeholders::_1));
            }

            initialized_ = true;
            return shared_from_this();
        }

        void timerCallback()
        {
            if (!initialized_)
            {
                if ((++init_retry_ticks_ % 10) == 0)
                {
                    initialize();
                }
                return;
            }
            if (!move_group_interface_ || trajectory_vector_.empty())
            {
                return;
            }

            std::string ee_link = move_group_interface_->getEndEffectorLink();
            if (ee_link.empty())
            {
                ee_link = default_ee_link_;
            }

            auto current_state = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getCurrentState();
            current_state.updateLinkTransforms();

            std::vector<moveit::core::RobotState> waypoints;
            for (const robot_trajectory::RobotTrajectory& trajectory : trajectory_vector_)
            {
                std::vector<moveit::core::RobotState> traj_waypoints = getWaypoints(trajectory);
                waypoints.insert(waypoints.end(), traj_waypoints.begin(), traj_waypoints.end());
            }
            if (waypoints.empty())
            {
                return;
            }
            auto transform_deque = getTransforms(waypoints, ee_link);
            if (transform_deque.empty())
            {
                return;
            }

            if (segment_index_ >= trajectory_vector_.size())
            {
                segment_index_ = 0;
            }
            robot_trajectory::RobotTrajectory trajectory_segment = trajectory_vector_[segment_index_];
            std::vector<moveit::core::RobotState> waypoints_segment = getWaypoints(trajectory_segment);
            if (waypoints_segment.empty())
            {
                return;
            }
            auto transform_deque_segment = getTransforms(waypoints_segment, ee_link);
            if (transform_deque_segment.empty())
            {
                return;
            }

            Eigen::Affine3d tcp_transform = current_state.getGlobalLinkTransform(ee_link);
            std::vector<Eigen::Affine3d> transform_vector = getNearestTransform(transform_deque_segment, tcp_transform);
            nearest_ = transform_vector[0];
            forward_ = transform_vector[1];

            Eigen::Affine3d target_transform = waypoints_segment.back().getGlobalLinkTransform(ee_link);
            goal_ = getRelativeTransform(tcp_transform, target_transform);

            publishVectors(nearest_.translation(), forward_.translation(), goal_.translation());
            publishTrajectory(transform_deque);
            visualizeTrajectory(transform_deque, current_state);
        }

        // Generate target poses for planning
        geometry_msgs::msg::PoseStamped getPose(double x=0, double y=0, double z=0, 
                                double w=0, double rx=0, double ry=0, double rz=0)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = "world";
            pose.pose.position.x = x;
            pose.pose.position.y = y;
            pose.pose.position.z = z;
            pose.pose.orientation.w = w;
            pose.pose.orientation.x = rx;
            pose.pose.orientation.y = ry;
            pose.pose.orientation.z = rz;

            return pose;
        }

        // Get waypoints from plan
        std::vector<moveit::core::RobotState> getWaypoints(planning_interface::MotionPlanResponse& plan) // returns a std::deque< robot_state::RobotStatePtr >
        {
            std::vector<moveit::core::RobotState> waypoints;
            for (std::size_t i = 0; i < plan.trajectory->getWayPointCount(); i++)
            {
                waypoints.push_back(plan.trajectory->getWayPoint(i));
            }
            return waypoints;
        }

        // Get waypoints from trajectory
        std::vector<moveit::core::RobotState> getWaypoints(robot_trajectory::RobotTrajectory trajectory) // returns a std::deque< robot_state::RobotStatePtr >
        {   
            std::vector<moveit::core::RobotState> waypoints;
            for (std::size_t i = 0; i < trajectory.getWayPointCount(); i++)
            {
                waypoints.push_back(trajectory.getWayPoint(i));
            }
            return waypoints;
        }

        // Get global transforms of target link from plan
        std::deque<Eigen::Affine3d> getTransforms(std::vector<moveit::core::RobotState> waypoints, std::string link = "tcp_link")
        {
            std::deque<Eigen::Affine3d> transform_deque;
            for (auto& robot_state : waypoints) // robot_state::RobotStatePtr
            {
                if (!robot_state.getRobotModel() || !robot_state.getRobotModel()->hasLinkModel(link))
                {
                    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                          "Link '%s' not found in robot model", link.c_str());
                    return {};
                }
                try
                {
                    robot_state.updateLinkTransforms();
                    transform_deque.push_back(robot_state.getGlobalLinkTransform(link));
                }
                catch (const std::exception& e)
                {
                    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                          "Failed to get global transform for link '%s': %s", link.c_str(), e.what());
                    return {};
                }
            }
            return transform_deque;
        }

        // Get global transforms of target link from plan
        std::deque<Eigen::Affine3d> getTransforms(planning_interface::MotionPlanResponse plan, std::string link = "tcp_link")
        {
            auto waypoints = getWaypoints(plan); // std::deque< robot_state::RobotStatePtr >

            std::deque<Eigen::Affine3d> transform_deque;
            for (auto robot_state : waypoints) // robot_state::RobotStatePtr
            {
                Eigen::Affine3d transform = robot_state.getGlobalLinkTransform(link); // moveit::core::RobotState
                transform_deque.push_back(transform);
            }
            return transform_deque;
        }

        // Calculate transform on trajectory transform_deque nearest to a transform P
        // Return a pair of the transform and its translational distance from P
        std::vector<Eigen::Affine3d> getNearestTransform(std::deque<Eigen::Affine3d> transform_deque, Eigen::Affine3d P)
        {
            if (transform_deque.empty())
            {
                return {Eigen::Affine3d::Identity(), Eigen::Affine3d::Identity()};
            }

            // Instantiate loop variables
            std::size_t best_index = 0;
            double min_distance = std::numeric_limits<double>::infinity();
            double interpolation_param_nearest = 0.0;
            Eigen::Affine3d A_nearest = transform_deque.front();
            Eigen::Affine3d B_nearest = transform_deque.front();
            // Loop over transform_deque to find where the trajectory is nearest to P
            for (std::size_t i = 0; i < transform_deque.size(); i++)
            {
                // Use loop to walk through the deque, trying every consecutive segment AB
                Eigen::Affine3d A_loop = transform_deque[i];
                // Account for size == 0
                if (i > 0)
                {
                    A_loop = transform_deque[i-1];
                }
                Eigen::Affine3d B_loop = transform_deque[i];

                // Find where this segment AB is nearest to P
                std::pair<Eigen::Vector3d, double> pair = getNearestTranslation(A_loop, B_loop, P);
                double this_distance = pair.first.norm();
                // If closest segment yet, replace best
                if (this_distance < min_distance)
                {
                    best_index = i;
                    min_distance = this_distance;
                    interpolation_param_nearest = pair.second;
                    A_nearest = A_loop;
                    B_nearest = B_loop;
                }
            }

            // Interpolate nearest_global, i.e. the global transform between A and B which comes closest to P (including rotations)
            Eigen::Affine3d nearest_global = getInterpolatedTransform(A_nearest, B_nearest, interpolation_param_nearest);
            // Find the relative translation from P to nearest_global
            Eigen::Affine3d nearest_relative = getRelativeTransform(P, nearest_global);

            // Loop over the trajectory waypoints until a point far enough forward is found
            double dt = 1.0; // 1 second lookahead
            double velocity = cartesian_speed_mps_;
            if (segment_index_ < velocity_vector_.size() && velocity_vector_[segment_index_] > 0.0)
            {
                velocity = cartesian_speed_mps_ * velocity_vector_[segment_index_];
            }
            double target_displacement = (A_nearest.inverse() * B_nearest).translation().norm() * interpolation_param_nearest; // Include an offset to match the nearest point's interpolated displacement along the trajectory
            target_displacement += dt * velocity; // Add on the desired forward motion
            double displacement = 0; // Count cumulative displacement
            double interpolation_param_forward = 0.0;
            Eigen::Affine3d A_forward = B_nearest;
            Eigen::Affine3d B_forward = B_nearest;
            for (std::size_t i = best_index; i < transform_deque.size(); i++)
            {
                // Use loop to walk through the deque, trying every consecutive segment AB starting from A_nearest
                Eigen::Affine3d A_loop = transform_deque[i];
                // Account for size == 0
                if (i > 0)
                {
                    A_loop = transform_deque[i-1];
                }
                Eigen::Affine3d B_loop = transform_deque[i];

                // Check if this segment adds enough displacement or not
                double AB_displacement = (A_loop.inverse() * B_loop).translation().norm(); // Get norm between pos A and pos B
                AB_displacement = std::max(AB_displacement, 0.000001); // Prevent divide by 0
                interpolation_param_forward = (target_displacement - displacement) / AB_displacement;
                // Set (A_forward, B_forward) since they will always be the last (A_loop, B_loop) touched. They are only separate variables for consistency with (A_nearest, B_nearest) and to persist outside the loop.
                A_forward = A_loop;
                B_forward = B_loop;
                if (interpolation_param_forward <= 1) // Exit condition: interpolation param <= 1, target displacement reached
                {
                    break;
                }
                else // Continue condition: interpolation param > 1, set it to 1 in case loop ends here
                {
                    interpolation_param_forward = 1;
                }
                displacement += AB_displacement; // Add this segment to total displacement for next loop
            }

            // Interpolate forward_global, i.e. the global transform further along the trajectory from nearest_global by a distance (dt * v) 
            Eigen::Affine3d forward_global = getInterpolatedTransform(A_forward, B_forward, interpolation_param_forward);
            // Find the relative translation from P to forward_global
            Eigen::Affine3d forward_relative = getRelativeTransform(P, forward_global);

            // Package result into vector
            std::vector<Eigen::Affine3d> out;
            out.push_back(nearest_relative);
            out.push_back(forward_relative);
            return out;
        }

        std::pair<Eigen::Vector3d, double> getNearestTranslation(Eigen::Affine3d A, Eigen::Affine3d B, Eigen::Affine3d P)
        {
            // Use translations for calculating nearest point
            Eigen::Vector3d At = A.translation();
            Eigen::Vector3d Bt = B.translation();
            Eigen::Vector3d Pt = P.translation();
            // Calculate relative translations
            Eigen::Vector3d ABt = Bt - At;
            Eigen::Vector3d APt = Pt - At;
            double denom = ABt.squaredNorm();
            double interpolation_param = (denom > 1e-12) ? (APt.dot(ABt) / denom) : 0.0;
            // Clamp interpolation to the bounds of the line segment
            if (interpolation_param < 0)
            {
                interpolation_param = 0;
            }
            else if (interpolation_param > 1)
            {
                interpolation_param = 1;
            }

            Eigen::Vector3d translation = (interpolation_param * ABt + At) - Pt;
            std::pair<Eigen::Vector3d, double> out;
            out.first = translation;
            out.second = interpolation_param;
            return out;
        }

        Eigen::Affine3d getInterpolatedTransform(Eigen::Affine3d A, Eigen::Affine3d B, double interpolation_param)
        {
            Eigen::Affine3d interp = Eigen::Affine3d::Identity();
            // Use translations for calculating the interpolated translation
            Eigen::Vector3d At(A.translation());
            Eigen::Vector3d Bt(B.translation());
            interp.translation() = interpolation_param * Bt + (1 - interpolation_param) * At;
            // Use Eigen's slerp for calculating the interpolated rotation
            Eigen::Quaterniond Ar(A.linear());
            Eigen::Quaterniond Br(B.linear());
            interp.linear() = Ar.slerp(interpolation_param, Br).toRotationMatrix();
            return interp;
        }

        Eigen::Affine3d getRelativeTransform(Eigen::Affine3d A, Eigen::Affine3d B)
        {
            Eigen::Affine3d R = Eigen::Affine3d::Identity();
            // Use translations for calculating difference of translations
            Eigen::Vector3d At(A.translation());
            Eigen::Vector3d Bt(B.translation());
            R.translation() = Bt - At;
            // Invert to calculate relative rotation, since RA = B --> R = B(A^-1)
            Eigen::Quaterniond Ar(A.linear());
            Eigen::Quaterniond Br(B.linear());
            R.linear() = (Br * (Ar.inverse())).toRotationMatrix();
            return R;
        }

        void publishVectors(Eigen::Vector3d nearest, Eigen::Vector3d forward, Eigen::Vector3d goal)
        {
            double nearest_distance = nearest.norm();
            std_msgs::msg::Float64 nearest_distance_msg;
            nearest_distance_msg.data = nearest_distance;
            geometry_msgs::msg::Vector3 nearest_direction_msg;
            if (nearest_distance > 1e-9)
            {
                nearest_direction_msg.x = nearest[0] / nearest_distance;
                nearest_direction_msg.y = nearest[1] / nearest_distance;
                nearest_direction_msg.z = nearest[2] / nearest_distance;
            }

            double forward_distance = forward.norm();
            std_msgs::msg::Float64 forward_distance_msg;
            forward_distance_msg.data = forward_distance;
            geometry_msgs::msg::Vector3 forward_direction_msg;
            if (forward_distance > 1e-9)
            {
                forward_direction_msg.x = forward[0] / forward_distance;
                forward_direction_msg.y = forward[1] / forward_distance;
                forward_direction_msg.z = forward[2] / forward_distance;
            }

            double goal_distance = goal.norm();
            std_msgs::msg::Float64 goal_distance_msg;
            goal_distance_msg.data = goal_distance;
            geometry_msgs::msg::Vector3 goal_direction_msg;
            if (goal_distance > 1e-9)
            {
                goal_direction_msg.x = goal[0] / goal_distance;
                goal_direction_msg.y = goal[1] / goal_distance;
                goal_direction_msg.z = goal[2] / goal_distance;
            }
            geometry_msgs::msg::Vector3 goal_vector_msg;
            goal_vector_msg.x = goal[0];
            goal_vector_msg.y = goal[1];
            goal_vector_msg.z = goal[2];
            nearest_distance_publisher_->publish(nearest_distance_msg);
            nearest_direction_publisher_->publish(nearest_direction_msg);
            forward_distance_publisher_->publish(forward_distance_msg);
            forward_direction_publisher_->publish(forward_direction_msg);
            goal_distance_publisher_->publish(goal_distance_msg);
            goal_direction_publisher_->publish(goal_direction_msg);
            goal_vector_publisher_->publish(goal_vector_msg);
        }

        void publishTrajectory(std::deque<Eigen::Affine3d> transform_deque)
        {
            // Convert transform deque to string
            std::stringstream ss;
            for (Eigen::Affine3d transform : transform_deque)
            {
                Eigen::Vector3d translation = transform.translation();
                ss << '[';
                ss << translation[0] << ", ";
                ss << translation[1] << ", ";
                ss << translation[2];
                ss << ']';
            }
            std_msgs::msg::String trajectory_msg;
            trajectory_msg.data = ss.str();

            // Publish
            trajectory_publisher_->publish(trajectory_msg);
        }

        void publishMarkers(visualization_msgs::msg::MarkerArray& markers)
        {
            visualization_msgs::msg::MarkerArray batch;
            std::set<std::pair<std::string, int>> new_keys;
            for (const auto& marker : markers.markers)
            {
                new_keys.emplace(marker.ns, marker.id);
            }
            for (auto marker : trajectory_marker_array_.markers)
            {
                if (new_keys.find({marker.ns, marker.id}) == new_keys.end())
                {
                    marker.action = visualization_msgs::msg::Marker::DELETE;
                    batch.markers.push_back(std::move(marker));
                }
            }
            batch.markers.insert(batch.markers.end(), markers.markers.begin(), markers.markers.end());

            std::swap(trajectory_marker_array_.markers, markers.markers);

            if (!batch.markers.empty())
            {
                marker_array_publisher_->publish(batch);
            }
        }

        void visualizeTrajectory(std::deque<Eigen::Affine3d> transform_deque, moveit::core::RobotState robot_state)
        {
            //// Visualize the Trajectory itself /////

            // Set a color for the visualization markers
            std_msgs::msg::ColorRGBA traj_color;
            traj_color.r = 0.0;
            traj_color.g = 1.0;
            traj_color.b = 0.0;
            traj_color.a = 0.5;

            // Instantiate marker array for holding the markers to be visualized
            visualization_msgs::msg::MarkerArray markers;
            std::map<std::string, unsigned> ns_counts;

            // Loop over transform_deque to visualize each segment on the trajectory
            for (std::size_t i = 1; i < transform_deque.size(); i++)
            {
                // Visualize consecutive segments (i - 1 -> i), skipping i=0 zero-length arrow
                Eigen::Affine3d transform_A = transform_deque[i - 1];
                Eigen::Vector3d translation_A = transform_A.translation();
                geometry_msgs::msg::Point point_A;
                point_A.x = translation_A[0];
                point_A.y = translation_A[1];
                point_A.z = translation_A[2];
                Eigen::Affine3d transform_B = transform_deque[i];
                Eigen::Vector3d translation_B = transform_B.translation();
                geometry_msgs::msg::Point point_B;
                point_B.x = translation_B[0];
                point_B.y = translation_B[1];
                point_B.z = translation_B[2];

                traj_color.a = 0.5;

                // Create a marker for this segment AB
                std::vector<geometry_msgs::msg::Point> points; // Put points in the array type accepted by Marker
                points.push_back(point_A);
                points.push_back(point_B);
                
                std::stringstream ss;
                ss << (i > 0 ? i - 1 : 0) << "=" << i;
                std::string ns_name = ss.str(); // String name
                if (ns_counts.find(ns_name) == ns_counts.end())
                    ns_counts[ns_name] = 0;
                else
                    ns_counts[ns_name]++;
                visualization_msgs::msg::Marker mk_traj; // Instantiate marker
                mk_traj.header.stamp = this->get_clock()->now(); // Timestamp
                mk_traj.header.frame_id = "world"; // Reference frame id
                mk_traj.ns = ns_name; // String name
                mk_traj.id = ns_counts[ns_name]; // Unique number id
                mk_traj.type = visualization_msgs::msg::Marker::ARROW; // Arrow marker shape
                mk_traj.action = visualization_msgs::msg::Marker::ADD; // Add shape to Rviz
                mk_traj.points = points; // Start and end points of arrow
                mk_traj.scale.x = 0.005; // Arrow shaft diameter
                mk_traj.scale.y = 0.015; // Arrow head diameter
                mk_traj.scale.z = 0.015; // Arrow head length
                mk_traj.color = traj_color; // Color specified above
                mk_traj.lifetime = rclcpp::Duration(1,0); // Remain for 1 second and 0 nanoseconds or until updated
                markers.markers.push_back(mk_traj); // Add to MarkerArray markers
            }

            //// Visualize the tcp -> Trajectory transform
            
            // Set a different color for the tcp -> Trajectory transform
            std_msgs::msg::ColorRGBA tcp_color;
            tcp_color.r = 0.0;
            tcp_color.g = 0.0;
            tcp_color.b = 1.0;
            tcp_color.a = 0.5;

            // Add a marker for the tcp -> nearest transform
            std::string ee_link = move_group_interface_->getEndEffectorLink();
            if (ee_link.empty())
            {
                ee_link = default_ee_link_;
            }
            Eigen::Vector3d tcp_translation = robot_state.getGlobalLinkTransform(ee_link).translation();
            Eigen::Vector3d nearest_translation = nearest_.translation();
            geometry_msgs::msg::Point tcp_point;
            tcp_point.x = tcp_translation[0];
            tcp_point.y = tcp_translation[1];
            tcp_point.z = tcp_translation[2];
            geometry_msgs::msg::Point nearest_point;
            nearest_point.x = tcp_translation[0] + nearest_translation[0];
            nearest_point.y = tcp_translation[1] + nearest_translation[1];
            nearest_point.z = tcp_translation[2] + nearest_translation[2];

            std::vector<geometry_msgs::msg::Point> points;
            points.push_back(tcp_point);
            points.push_back(nearest_point);

            std::string ns_name = "nearest_marker"; // String name
            if (ns_counts.find(ns_name) == ns_counts.end())
                ns_counts[ns_name] = 0;
            else
                ns_counts[ns_name]++;
            visualization_msgs::msg::Marker mk_nearest; // Instantiate marker
            mk_nearest.header.stamp = this->get_clock()->now(); // Timestamp
            mk_nearest.header.frame_id = "world"; // Reference frame id
            mk_nearest.ns = ns_name; // String name
            mk_nearest.id = ns_counts[ns_name]; // Unique number id
            mk_nearest.type = visualization_msgs::msg::Marker::ARROW; // Arrow marker shape
            mk_nearest.action = visualization_msgs::msg::Marker::ADD; // Add shape to Rviz
            mk_nearest.points = points; // Start and end points of arrow
            mk_nearest.scale.x = 0.01; // Arrow shaft diameter
            mk_nearest.scale.y = 0.015; // Arrow head diameter
            mk_nearest.scale.z = 0.015; // Arrow head length
            mk_nearest.color = tcp_color; // Color specified above
            mk_nearest.lifetime = rclcpp::Duration(1,0); // Remain for 1 second and 0 nanoseconds or until updated
            markers.markers.push_back(mk_nearest); // Add to MarkerArray markers

            //// Visualize the tcp --> forward transform
            
            // Set a different color for the tcp --> forward transform
            std_msgs::msg::ColorRGBA forward_color;
            forward_color.r = 1.0;
            forward_color.g = 0.0;
            forward_color.b = 0.0;
            forward_color.a = 0.5;

            // Add a marker for the tcp --> forward transform
            Eigen::Vector3d forward_translation = forward_.translation();
            geometry_msgs::msg::Point forward_point;
            forward_point.x = tcp_translation[0] + forward_translation[0];
            forward_point.y = tcp_translation[1] + forward_translation[1];
            forward_point.z = tcp_translation[2] + forward_translation[2];

            std::vector<geometry_msgs::msg::Point> points_forward;
            points_forward.push_back(tcp_point);
            points_forward.push_back(forward_point);

            std::string ns_name_forward = "forward_marker"; // String name
            if (ns_counts.find(ns_name_forward) == ns_counts.end())
                ns_counts[ns_name_forward] = 0;
            else
                ns_counts[ns_name_forward]++;
            visualization_msgs::msg::Marker mk_forward; // Instantiate marker
            mk_forward.header.stamp = this->get_clock()->now(); // Timestamp
            mk_forward.header.frame_id = "world"; // Reference frame id
            mk_forward.ns = ns_name_forward; // String name
            mk_forward.id = ns_counts[ns_name_forward]; // Unique number id
            mk_forward.type = visualization_msgs::msg::Marker::ARROW; // Arrow marker shape
            mk_forward.action = visualization_msgs::msg::Marker::ADD; // Add shape to Rviz
            mk_forward.points = points_forward; // Start and end points of arrow
            mk_forward.scale.x = 0.01; // Arrow shaft diameter
            mk_forward.scale.y = 0.015; // Arrow head diameter
            mk_forward.scale.z = 0.015; // Arrow head length
            mk_forward.color = forward_color; // Color specified above
            mk_forward.lifetime = rclcpp::Duration(1,0); // Remain for 1 second and 0 nanoseconds or until updated
            markers.markers.push_back(mk_forward); // Add to MarkerArray markers

            //// Visualize the tcp --> goal transform
            
            // Set a different color for the tcp --> goal transform
            std_msgs::msg::ColorRGBA goal_color;
            goal_color.r = 1.0;
            goal_color.g = 1.0;
            goal_color.b = 1.0;
            goal_color.a = 0.5;

            // Add a marker for the tcp --> goal transform
            Eigen::Vector3d goal_translation = goal_.translation();
            geometry_msgs::msg::Point goal_point;
            goal_point.x = tcp_translation[0] + goal_translation[0];
            goal_point.y = tcp_translation[1] + goal_translation[1];
            goal_point.z = tcp_translation[2] + goal_translation[2];

            std::vector<geometry_msgs::msg::Point> points_goal;
            points_goal.push_back(tcp_point);
            points_goal.push_back(goal_point);

            std::string ns_name_goal = "goal_marker"; // String name
            if (ns_counts.find(ns_name_goal) == ns_counts.end())
                ns_counts[ns_name_goal] = 0;
            else
                ns_counts[ns_name_goal]++;
            visualization_msgs::msg::Marker mk_goal; // Instantiate marker
            mk_goal.header.stamp = this->get_clock()->now(); // Timestamp
            mk_goal.header.frame_id = "world"; // Reference frame id
            mk_goal.ns = ns_name_goal; // String name
            mk_goal.id = ns_counts[ns_name_goal]; // Unique number id
            mk_goal.type = visualization_msgs::msg::Marker::ARROW; // Arrow marker shape
            mk_goal.action = visualization_msgs::msg::Marker::ADD; // Add shape to Rviz
            mk_goal.points = points_goal; // Start and end points of arrow
            mk_goal.scale.x = 0.01; // Arrow shaft diameter
            mk_goal.scale.y = 0.015; // Arrow head diameter
            mk_goal.scale.z = 0.015; // Arrow head length
            mk_goal.color = goal_color; // Color specified above
            mk_goal.lifetime = rclcpp::Duration(1,0); // Remain for 1 second and 0 nanoseconds or until updated
            markers.markers.push_back(mk_goal); // Add to MarkerArray markers

            //// Update markers to be published ////
            publishMarkers(markers);
        }

        std::vector<std::string> splitString(std::string string, char delimiter=' ')
        {
            // Split string into string vector by delimiter
            std::vector<std::string> tokens;
            std::stringstream ss;
            ss << string;
            std::string token;
            while (std::getline(ss, token, delimiter)) {
                if (!token.empty())
                {
                    tokens.push_back(token);
                }
            }
            return tokens;
        }
        
    private:
        // Define a callback to use joystick inputs to control trajectory segment selection
        void joyCallback(const sensor_msgs::msg::Joy& msg)
        {
            if (trajectory_vector_.empty())
            {
                return;
            }
            const auto it_prev = cntlr_.buttons.find("FLIP_EE_X");
            const auto it_next = cntlr_.buttons.find("FLIP_EE_ROLL");
            if (it_prev == cntlr_.buttons.end() || it_next == cntlr_.buttons.end())
            {
                return;
            }
            if (it_prev->second < 0 || it_next->second < 0)
            {
                return;
            }
            const std::size_t idx_prev = static_cast<std::size_t>(it_prev->second);
            const std::size_t idx_next = static_cast<std::size_t>(it_next->second);
            if (idx_prev >= msg.buttons.size() || idx_next >= msg.buttons.size())
            {
                return;
            }

            if (msg.buttons.at(idx_prev) == 1 && !segment_swapped_)
            {
                segment_index_ = (segment_index_ + trajectory_vector_.size() - 1) % trajectory_vector_.size();
                segment_swapped_ = true;
            }
            else if (msg.buttons.at(idx_next) == 1 && !segment_swapped_)
            {
                segment_index_ = (segment_index_ + 1) % trajectory_vector_.size();
                segment_swapped_ = true;
            }
            else if (msg.buttons.at(idx_prev) == 0 && msg.buttons.at(idx_next) == 0 && segment_swapped_)
            {
                segment_swapped_ = false;
            }
        }

        // Define a callback to use GELLO controller inputs to control trajectory segment selection
        void gelloCallback(const sensor_msgs::msg::JointState& msg)
        {
            if (trajectory_vector_.empty() || msg.position.empty())
            {
                return;
            }
            if (msg.position.back() > 0.95 && !segment_swapped_)
            {
                segment_index_ = (segment_index_ + 1) % trajectory_vector_.size();
                segment_swapped_ = true;
            }
            else if (msg.position.back() <= 0.95 && segment_swapped_)
            {
                segment_swapped_ = false;
            }
        }


};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<TrajectoryNode>(options);
    node->initialize();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}