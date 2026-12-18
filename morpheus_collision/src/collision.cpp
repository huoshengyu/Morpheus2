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

// General
#include <algorithm>
#include <chrono>

// ROS
#include <rclcpp/rclcpp.hpp>

// Moveit
#include <moveit/moveit_cpp/moveit_cpp.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/collision_detection_bullet/collision_env_bullet.hpp>
#include <moveit/collision_detection_bullet/collision_detector_allocator_bullet.hpp>
#include <moveit/collision_distance_field/collision_env_hybrid.hpp>
#include <moveit/collision_distance_field/collision_detector_allocator_hybrid.hpp>
#include <moveit/collision_distance_field/collision_env_distance_field.hpp>
#include <moveit/collision_distance_field/collision_detector_allocator_distance_field.hpp>
#include <moveit/collision_distance_field/collision_common_distance_field.hpp>
#include <moveit/collision_detection/collision_detector_allocator.hpp>
#include <moveit/collision_detection/collision_env.hpp>
#include <moveit/collision_detection/collision_tools.hpp>
#include <morpheus_collision/collision_detector_allocator_hybrid.hpp>
#include <morpheus_collision/marker_utils.hpp>

// Messages
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <morpheus_msgs/msg/contact_map.hpp>

// Shapes
#include <geometric_shapes/shapes.h>
#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shape_operations.h>
#include <moveit/robot_state/attached_body.hpp>

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

namespace morpheus_collision
{
class CollisionNode : public rclcpp::Node
{
public:
    // Declare timer
    rclcpp::TimerBase::SharedPtr timer_;

    // Declare interfaces for interacting with the planning scene
    std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor> planning_scene_monitor_;
    std::string joint_states_topic_;
    std::string attached_collision_object_topic_;
    std::string collision_object_topic_;
    std::string planning_scene_world_topic_;
    std::string planning_scene_topic_;
    std::string planning_scene_service_;

    // Declare publishers
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr contactmap_string_publisher_;
    rclcpp::Publisher<morpheus_msgs::msg::ContactMap>::SharedPtr contactmap_msg_publisher_;
    rclcpp::Publisher<moveit_msgs::msg::ContactInformation>::SharedPtr nearest_contact_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr nearest_distance_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr nearest_direction_publisher_;
    rclcpp::Publisher<morpheus_msgs::msg::ContactMap>::SharedPtr yaw_contactmap_msg_publisher_;
    rclcpp::Publisher<moveit_msgs::msg::ContactInformation>::SharedPtr yaw_contact_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_distance_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr yaw_direction_publisher_;
    rclcpp::Publisher<morpheus_msgs::msg::ContactMap>::SharedPtr relative_contactmap_msg_publisher_;
    rclcpp::Publisher<moveit_msgs::msg::ContactInformation>::SharedPtr relative_contact_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr relative_distance_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr relative_direction_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr directional_distance_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr yaw_directional_distance_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr collision_avoidance_torque_publisher_;

    // Declare collision info variables
    collision_detection::CollisionRequest c_req_;
    collision_detection::CollisionResult c_res_;
    const collision_detection::CollisionEnvHybrid* collision_env_hybrid_{nullptr};
    const collision_detection::CollisionEnvDistanceField* collision_env_distance_field_{nullptr};
    collision_detection::GroupStateRepresentationPtr gsr_;
    std::vector<collision_detection::Contact> sorted_contacts_;
    std::vector<collision_detection::Contact> yaw_contacts_;
    std::vector<collision_detection::Contact> relative_contacts_;
    std::vector<std::string> proximity_link_names_;
    EigenSTL::vector_Isometry3d proximity_poses_;
    EigenSTL::vector_Vector3d proximity_forces_;
    EigenSTL::vector_Vector3d proximity_moments_;
    Eigen::VectorXd proximity_torques_;

    // Declare collision visualization variables
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_publisher_;
    visualization_msgs::msg::MarkerArray marker_array_msg_;
    std::vector<collision_detection::Contact>::size_type max_markers_ = 20;

    // Declare variables for identifying robot vs environment
    std::vector<std::string> robot_link_vector_;
    std::string arm_group_;
    std::string gripper_group_;
    std::string robot_description_topic_;
    std::string planning_frame_{"world"};
    std::string yaw_joint_;

    // Initialization state & retry throttle
    bool initialized_ = false;
    int init_retry_ticks_ = 0;

    // Initialize ROS node
    explicit CollisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions()) 
        : Node("collision", options)
    {
        // Declare parameters safely (if not already declared via options overrides)
        auto declare_if_not_declared = [this](const std::string& name, const std::string& default_val) {
            if (!this->has_parameter(name))
            {
                this->declare_parameter(name, default_val);
            }
        };

        declare_if_not_declared("arm_group", "arm");
        declare_if_not_declared("gripper_group", "gripper");
        declare_if_not_declared("robot_description_topic", "robot_description");
        declare_if_not_declared("joint_states_topic", "joint_states");
        declare_if_not_declared("attached_collision_object_topic", "attached_collision_object");
        declare_if_not_declared("collision_object_topic", "collision_object");
        declare_if_not_declared("planning_scene_world_topic", "planning_scene_world");
        declare_if_not_declared("planning_scene_topic", "planning_scene");
        declare_if_not_declared("planning_scene_service", "get_planning_scene");
        declare_if_not_declared("robot_description", "");
        declare_if_not_declared("robot_description_semantic", "");
        declare_if_not_declared("planning_frame", "world");

        // Get parameters from ros server, if possible
        arm_group_ = this->get_parameter("arm_group").as_string();
        gripper_group_ = this->get_parameter("gripper_group").as_string();
        planning_frame_ = this->get_parameter("planning_frame").as_string();
        robot_description_topic_ = this->get_parameter("robot_description_topic").as_string();
        joint_states_topic_ = this->get_parameter("joint_states_topic").as_string();
        attached_collision_object_topic_ = this->get_parameter("attached_collision_object_topic").as_string();
        collision_object_topic_ = this->get_parameter("collision_object_topic").as_string();
        planning_scene_world_topic_ = this->get_parameter("planning_scene_world_topic").as_string();
        planning_scene_topic_ = this->get_parameter("planning_scene_topic").as_string();
        planning_scene_service_ = this->get_parameter("planning_scene_service").as_string();

        // Create collision publishers
        contactmap_string_publisher_ = this->create_publisher<std_msgs::msg::String>("collision/contactmap/string", 1);
        contactmap_msg_publisher_ = this->create_publisher<morpheus_msgs::msg::ContactMap>("collision/contactmap/msg", 1);
        nearest_contact_publisher_ = this->create_publisher<moveit_msgs::msg::ContactInformation>("collision/nearest/contact", 1);
        nearest_distance_publisher_ = this->create_publisher<std_msgs::msg::Float64>("collision/nearest/distance", 1);
        nearest_direction_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("collision/nearest/direction", 1);
        yaw_contactmap_msg_publisher_ = this->create_publisher<morpheus_msgs::msg::ContactMap>("collision/yaw/contactmap/msg", 1);
        yaw_contact_publisher_ = this->create_publisher<moveit_msgs::msg::ContactInformation>("collision/yaw/contact", 1);
        yaw_distance_publisher_ = this->create_publisher<std_msgs::msg::Float64>("collision/yaw/distance", 1);
        yaw_direction_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("collision/yaw/direction", 1);
        relative_contactmap_msg_publisher_ = this->create_publisher<morpheus_msgs::msg::ContactMap>("collision/relative/contactmap/msg", 1);
        relative_contact_publisher_ = this->create_publisher<moveit_msgs::msg::ContactInformation>("collision/relative/contact", 1);
        relative_distance_publisher_ = this->create_publisher<std_msgs::msg::Float64>("collision/relative/distance", 1);
        relative_direction_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("collision/relative/direction", 1);
        directional_distance_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("collision/nearest/directional_distance", 1);
        yaw_directional_distance_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3>("collision/yaw/yaw_distance", 1);
        collision_avoidance_torque_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("collision/torques", 1);

        // Create a marker array publisher for publishing shapes to Rviz
        marker_array_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker_array", 1);

        // Prepare collision result and request objects
        c_res_.clear();
        c_req_.group_name = arm_group_;
        c_req_.pad_environment_collisions = true;
        c_req_.pad_self_collisions = false;
        c_req_.distance = true;
        c_req_.cost = true;
        c_req_.contacts = true;
        c_req_.max_contacts = 25;
        c_req_.max_contacts_per_pair = 5;
        c_req_.max_cost_sources = 5;

        // Start timer to perform collision checking and visualization at a fixed rate
        // Note collision checking can be computationally expensive, so the rate should be chosen carefully based on the use case and robot speed
        using namespace std::chrono_literals;
        timer_ = this->create_wall_timer(50ms, std::bind(&CollisionNode::timerCallback, this));
    }

    // Initialize components which rely on shared_from_this() and thus cannot be called in the node's constructor
    std::shared_ptr<rclcpp::Node> initialize()
    {
        RCLCPP_INFO(this->get_logger(), "Initializing collision node...");

        if (!planning_scene_monitor_)
        {
            planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
                shared_from_this(), robot_description_topic_, "planning_scene_monitor");
            planning_scene_monitor_->startStateMonitor(joint_states_topic_, attached_collision_object_topic_);
            planning_scene_monitor_->startWorldGeometryMonitor(collision_object_topic_, planning_scene_world_topic_, false);
            planning_scene_monitor_->startSceneMonitor(planning_scene_topic_);
        }
        // Ensure the PlanningSceneMonitor is ready
        planning_scene_monitor_->requestPlanningSceneState(planning_scene_service_);

        // Query robot link models and yaw joint directly from planning_scene_monitor's RobotModel
        auto robot_model = planning_scene_monitor_->getRobotModel();
        if (!robot_model)
        {
            RCLCPP_ERROR(this->get_logger(),
                "Robot model not loaded in PlanningSceneMonitor for description '%s'. "
                "Resetting monitor for retry; collision checking will remain inactive.",
                robot_description_topic_.c_str());
            planning_scene_monitor_.reset();
            return shared_from_this();
        }

        robot_link_vector_.clear();
        if (robot_model->hasJointModelGroup(arm_group_))
        {
            const auto* arm_group_model = robot_model->getJointModelGroup(arm_group_);
            std::vector<std::string> arm_links = arm_group_model->getLinkModelNames();
            robot_link_vector_.insert(robot_link_vector_.end(), arm_links.begin(), arm_links.end());
            const auto& active_joints = arm_group_model->getActiveJointModelNames();
            if (!active_joints.empty())
            {
                yaw_joint_ = active_joints[0];
                RCLCPP_INFO(this->get_logger(), "Arm group '%s' yaw joint: %s", arm_group_.c_str(), yaw_joint_.c_str());
            }
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Arm group '%s' not found in robot model.", arm_group_.c_str());
        }

        if (!gripper_group_.empty() && robot_model->hasJointModelGroup(gripper_group_))
        {
            const auto* gripper_group_model = robot_model->getJointModelGroup(gripper_group_);
            if (gripper_group_model)
            {
                std::vector<std::string> gripper_links = gripper_group_model->getLinkModelNames();
                robot_link_vector_.insert(robot_link_vector_.end(), gripper_links.begin(), gripper_links.end());
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Gripper group '%s' not found in robot model.", gripper_group_.c_str());
            }
        }

        try
        {   
            // Change the PlanningScene's collision detector to hybrid
            // Hybrid supports distance fields, which can provide proximity gradient information
            collision_detection::CollisionDetectorAllocatorPtr allocator = collision_detection::MorpheusCollisionDetectorAllocatorHybrid::create();
            planning_scene_monitor::LockedPlanningSceneRW(planning_scene_monitor_)->allocateCollisionDetector(allocator);
            
            if (strcmp((planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getCollisionDetectorName()).c_str(), "HYBRID") == 0)
            {
                RCLCPP_INFO(this->get_logger(), "Collision detector set to HYBRID.");
                auto planning_scene = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_);
                collision_env_distance_field_ =
                    dynamic_cast<const collision_detection::CollisionEnvDistanceField*>(
                    planning_scene->getCollisionEnv(planning_scene->getCollisionDetectorName()).get());
                collision_env_hybrid_ =
                    dynamic_cast<const collision_detection::CollisionEnvHybrid*>(
                    planning_scene->getCollisionEnv(planning_scene->getCollisionDetectorName()).get());
                if (collision_env_hybrid_)
                {
                    initialized_ = true;
                    RCLCPP_INFO(this->get_logger(), "Collision detector initialized successfully.");
                }
                else
                {
                    RCLCPP_ERROR(this->get_logger(), "Failed to cast collision environment to CollisionEnvHybrid.");
                }
            }    
            else
            {
                std::string collision_detector_name = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getCollisionDetectorName();
                RCLCPP_ERROR(this->get_logger(), "Collision detector name mismatch: expected HYBRID, got '%s'", collision_detector_name.c_str());
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Exception while setting collision detector to HYBRID: %s", e.what());
        }
        catch (...)
        {
            RCLCPP_ERROR(this->get_logger(), "Unknown exception while setting collision detector to HYBRID.");
        }
        
        return shared_from_this();
    }

    // Load collision gradients into the GroupStateRepresentationPtr
    void getCollisionGradients(const collision_detection::CollisionRequest& req, 
                               collision_detection::CollisionResult& res, 
                               const moveit::core::RobotState& state,
                               const collision_detection::AllowedCollisionMatrix* acm, 
                               collision_detection::GroupStateRepresentationPtr& gsr)
    {
        // Check if the collision environment is a distance field or hybrid, and if so, get the collision gradients
        if (collision_env_distance_field_ != nullptr)
        {
            collision_env_distance_field_->getCollisionGradients(req, res, state, acm, gsr);
        }
        else if (collision_env_hybrid_ != nullptr)
        {
            collision_env_hybrid_->getCollisionGradients(req, res, state, acm, gsr);
        }
    }

    // Get the proximity gradient markers
    void getProximityGradientMarkers(const collision_detection::GroupStateRepresentationConstPtr& gsr, visualization_msgs::msg::MarkerArray& arr)
    {
        collision_detection::getProximityGradientMarkers(
            planning_frame_,
            arm_group_,
            rclcpp::Duration(1,0),
            gsr->link_body_decompositions_,
            gsr->attached_body_decompositions_,
            gsr->gradients_,
            arr);
    }

    // Calculate resultant wrench from forces and application points
    void getResultant(const EigenSTL::vector_Vector3d& forces,
                      const EigenSTL::vector_Vector3d& points,
                      const Eigen::Vector3d& reference_point,
                      Eigen::Vector3d& resultant_force,
                      Eigen::Vector3d& resultant_moment) 
    {
        resultant_force = Eigen::Vector3d::Zero();
        resultant_moment = Eigen::Vector3d::Zero();
        const size_t count = std::min(forces.size(), points.size());
        if (forces.size() != points.size())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Mismatch between forces (%zu) and points (%zu) in getResultant; clamping to %zu.",
                forces.size(), points.size(), count);
        }
        for (size_t i = 0; i < count; ++i) {
            Eigen::Vector3d offset_point = points[i] - reference_point; // Vector from reference point to application point
            resultant_force += forces[i]; // Sum of forces
            resultant_moment += offset_point.cross(forces[i]).real(); // Sum of moments (r × F)
        }
    }

    void getLinkNameByIndex(const collision_detection::GroupStateRepresentationConstPtr& gsr, const std::size_t& index, std::string& link_name)
    {
        if (!gsr || !gsr->dfce_)
        {
            link_name.clear();
            return;
        }
        try
        {
            if (index < gsr->dfce_->link_names_.size())
            {
                // For robot links, use the link name and posed decomposition points
                link_name = gsr->dfce_->link_names_[index]; 
            }
            else
            {
                // For attached objects, get the parent link name and use the posed vector decomposition points
                const std::size_t attached_index = index - gsr->dfce_->link_names_.size();
                if (attached_index < gsr->dfce_->attached_body_names_.size() && gsr->dfce_->state_)
                {
                    const auto* parent_link = gsr->dfce_->state_->getRigidlyConnectedParentLinkModel(
                        gsr->dfce_->attached_body_names_[attached_index]);
                    link_name = parent_link ? parent_link->getName() : "";
                }
                else
                {
                    link_name.clear();
                }
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Exception in getLinkNameByIndex: %s", e.what());
        }
    }

    void getGradientPointsByIndex(const collision_detection::GroupStateRepresentationConstPtr& gsr,
                                  const std::size_t& index,
                                  EigenSTL::vector_Vector3d& gradient_points)
    {
        if (!gsr || !gsr->dfce_)
        {
            gradient_points.clear();
            return;
        }
        try
        {
            if (index < gsr->dfce_->link_names_.size())
            {
                // For robot links, use the link name and posed decomposition points
                if (index < gsr->link_body_decompositions_.size() && gsr->link_body_decompositions_[index])
                {
                    gradient_points = gsr->link_body_decompositions_[index]->getSphereCenters();
                }
                else
                {
                    gradient_points.clear();
                }
            }
            else
            {
                // For attached objects, get the parent link and use the posed vector decomposition points
                const std::size_t attached_index = index - gsr->dfce_->link_names_.size();
                if (attached_index < gsr->attached_body_decompositions_.size() &&
                    gsr->attached_body_decompositions_[attached_index])
                {
                    gradient_points = gsr->attached_body_decompositions_[attached_index]->getSphereCenters();
                }
                else
                {
                    gradient_points.clear();
                }
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Exception in getGradientPointsByIndex: %s", e.what());
        }
    }

    void getGradientForcesByIndex(const collision_detection::GroupStateRepresentationConstPtr& gsr,
                                  const std::size_t& index, 
                                  EigenSTL::vector_Vector3d& gradient_forces)
    {
        try
        {
            if (!gsr || index >= gsr->gradients_.size())
            {
                gradient_forces.clear();
                return;
            }
            const double gain = 1.0;
            const double safe_distance = 0.25;
            const auto& grad_link = gsr->gradients_[index];
            const std::size_t count = std::min(grad_link.gradients.size(), grad_link.distances.size());
            gradient_forces.resize(count);
            for (std::size_t j = 0; j < count; ++j)
            {
                // Force is proportional to negative gradient (moving away from obstacle)
                // Here we use a simple linear factor, decreasing as distance increases
                double distance_factor = std::min(1.0, std::max(0.0, 1 - (grad_link.distances[j] / safe_distance))); // Stronger force if nearer to collision
                Eigen::Vector3d force = gain * grad_link.gradients[j] * distance_factor; // Scale force by distance factor
                gradient_forces[j] = force;
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Exception in getGradientForcesByIndex: %s", e.what());
            gradient_forces = EigenSTL::vector_Vector3d();
        }
    }

    void getProximityTorquesByLink(const collision_detection::GroupStateRepresentationConstPtr& gsr,
                                   const std::string& link_name,
                                   const Eigen::Vector3d& offset,
                                   const Eigen::Vector3d& resultant_force,
                                   const Eigen::Vector3d& resultant_moment,
                                   Eigen::VectorXd& joint_torques)
    {
        Eigen::VectorXd wrench(6);
        wrench << resultant_force, resultant_moment;
        if (wrench.norm() > 1e-6 && gsr && gsr->dfce_ && gsr->dfce_->state_ && !link_name.empty())
        {
            const auto* arm_jmg = gsr->dfce_->state_->getJointModelGroup(arm_group_);
            const auto* link_model = gsr->dfce_->state_->getLinkModel(link_name);
            if (!arm_jmg || !link_model)
            {
                return;
            }
            // Get Jacobian for this link's tip point. An offset could be added if necessary.
            Eigen::MatrixXd jacobian;
            gsr->dfce_->state_->getJacobian(arm_jmg, link_model, offset, jacobian);

            // tau = J^T * wrench (6-DOF resultant force and moment)
            if (jacobian.rows() == 6 && jacobian.cols() == joint_torques.size())
            {
                joint_torques += jacobian.transpose() * wrench;
            }
        }
    }

    void getProximityLinkNames(const collision_detection::GroupStateRepresentationConstPtr& gsr,
                               std::vector<std::string>& link_names)
    {
        if (!gsr)
        {
            return;
        }
        
        // Preallocate output vector
        link_names = std::vector<std::string>(gsr->gradients_.size());

        // The gsr_ (GroupStateRepresentation) contains gradients for each link and each attached object
        for (std::size_t i = 0; i < gsr->gradients_.size(); ++i)
        {
            std::string link_name = "";
            getLinkNameByIndex(gsr, i, link_name);
            link_names[i] = link_name;
        }
    }

    void getProximityPoses(const planning_scene::PlanningScene& scene,
                           const collision_detection::GroupStateRepresentationConstPtr& gsr,
                           const std::vector<std::string>& link_names,
                           EigenSTL::vector_Isometry3d& poses)
    {
        if (!gsr || !collision_env_hybrid_)
        {
            return;
        }

        const moveit::core::RobotState& robot_state = scene.getCurrentState();
        const std::size_t count = std::min(gsr->gradients_.size(), link_names.size());

        // Preallocate output vector
        poses = EigenSTL::vector_Isometry3d(count);

        // The gsr_ (GroupStateRepresentation) contains gradients for each link and each attached object
        // Gradients are in the planning (world) frame, so link poses must also be in global frame.
        for (std::size_t i = 0; i < count; ++i)
        {
            const moveit::core::LinkModel* link = robot_state.getLinkModel(link_names[i]);
            poses[i] = link ? robot_state.getGlobalLinkTransform(link) : Eigen::Isometry3d::Identity();
        }
    }

    void getProximityForces(const collision_detection::GroupStateRepresentationConstPtr& gsr,
                            const EigenSTL::vector_Vector3d& points,
                            EigenSTL::vector_Vector3d& resultant_forces,
                            EigenSTL::vector_Vector3d& resultant_moments)
    {
        if (!gsr || !collision_env_hybrid_)
        {
            return;
        }

        const std::size_t count = std::min(gsr->gradients_.size(), points.size());
        // Preallocate output vectors
        resultant_forces = EigenSTL::vector_Vector3d(count);
        resultant_moments = EigenSTL::vector_Vector3d(count);

        // The gsr_ (GroupStateRepresentation) contains gradients for each link and each attached object
        // Gradients are in world frame. We map them to joint torques using the Jacobian: tau = J^T * F
        for (std::size_t i = 0; i < count; ++i)
        {
            EigenSTL::vector_Vector3d gradient_points;
            getGradientPointsByIndex(gsr, i, gradient_points);
            EigenSTL::vector_Vector3d gradient_forces;
            getGradientForcesByIndex(gsr, i, gradient_forces); // Get the gradient forces for this link

            Eigen::Vector3d resultant_force;
            Eigen::Vector3d resultant_moment;
            getResultant(gradient_forces, gradient_points, points[i], resultant_force, resultant_moment);
            resultant_forces[i] = resultant_force;
            resultant_moments[i] = resultant_moment;
        }
    }

    void getProximityTorques(const collision_detection::GroupStateRepresentationConstPtr& gsr,
                             const std::vector<std::string>& link_names,
                             const EigenSTL::vector_Vector3d& resultant_forces,
                             const EigenSTL::vector_Vector3d& resultant_moments,
                             Eigen::VectorXd& joint_torques)
    {
        if (!gsr || !collision_env_hybrid_ || !gsr->dfce_ || !gsr->dfce_->state_)
        {
            joint_torques.resize(0);
            return;
        }

        const auto* arm_jmg = gsr->dfce_->state_->getJointModelGroup(arm_group_);
        if (!arm_jmg)
        {
            joint_torques.resize(0);
            return;
        }
        joint_torques = Eigen::VectorXd::Zero(arm_jmg->getActiveVariableCount());

        const std::size_t count = std::min(
            std::min(gsr->gradients_.size(), link_names.size()),
            std::min(resultant_forces.size(), resultant_moments.size()));
        // The gsr_ (GroupStateRepresentation) contains gradients for each link and each attached object
        // Gradients are in world frame. We map them to joint torques using the Jacobian: tau = J^T * F
        for (std::size_t i = 0; i < count; ++i)
        {
            getProximityTorquesByLink(gsr, link_names[i], Eigen::Vector3d::Zero(), resultant_forces[i], resultant_moments[i], joint_torques);
        }
    }

    void getProximityForceMarkers(const std::string& frame_id, const std::string& ns, const rclcpp::Duration& lifetime,
                                  const EigenSTL::vector_Vector3d& forces,
                                  const EigenSTL::vector_Vector3d& points,
                                  visualization_msgs::msg::MarkerArray& arr)
    {
        rclcpp::Time now = shared_from_this()->get_clock()->now();
        const std::size_t count = std::min(forces.size(), points.size());
        // For each proximity force, create an arrow marker in Rviz
        for (std::size_t i = 0; i < count; ++i)
        {
            visualization_msgs::msg::Marker marker;
            marker.type = visualization_msgs::msg::Marker::ARROW;
            if (forces[i].norm() < 1e-6)
            {
                marker.action = visualization_msgs::msg::Marker::DELETE; // Remove negligible forces
            }
            else
            {
                marker.action = visualization_msgs::msg::Marker::ADD;
            }
            marker.header.frame_id = frame_id;
            marker.header.stamp = now;
            if (ns.empty())
            {
                marker.ns = "forces";
            }
            else
            {
                marker.ns = ns;
            }
            marker.id = i;
            marker.points.resize(2);
            marker.points[1] = tf2::toMsg(points[i]);
            marker.points[0] = tf2::toMsg((points[i] - forces[i]).eval());
            marker.scale.x = 0.01;
            marker.scale.y = 0.03;
            marker.color.a = 1.0;
            marker.color.r = 1.0;
            marker.color.g = 0.5;
            marker.color.b = 0.2;
            marker.lifetime = lifetime;
            marker.frame_locked = true;
            arr.markers.push_back(marker);
        }
    }

    void loop_once()
    {
        // Perform one cycle of collision checking and visualization
        update();
        publish();
        visualize();
    }

    void update()
    {
        // Acquire a single read lock for the entire update cycle to prevent planning-scene tearing.
        auto locked_scene = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_);
        const planning_scene::PlanningSceneConstPtr& scene = locked_scene;
        if (!scene)
        {
            return;
        }

        // Update the collision result for arm and optional gripper group.
        c_res_.clear();
        scene->checkCollision(c_req_, c_res_);
        const auto robot_model = scene->getRobotModel();
        if (!gripper_group_.empty() && robot_model && robot_model->hasJointModelGroup(gripper_group_))
        {
            collision_detection::CollisionRequest gripper_req = c_req_;
            gripper_req.group_name = gripper_group_;
            collision_detection::CollisionResult gripper_res;
            scene->checkCollision(gripper_req, gripper_res);
            for (const auto& kv : gripper_res.contacts)
            {
                auto& dst = c_res_.contacts[kv.first];
                dst.insert(dst.end(), kv.second.begin(), kv.second.end());
            }
            if (gripper_res.collision)
            {
                c_res_.collision = true;
            }
            if (gripper_res.distance < c_res_.distance)
            {
                c_res_.distance = gripper_res.distance;
            }
            c_res_.contact_count += gripper_res.contact_count;
        }

        // Get sorted contacts so that the top N can be selected
        sorted_contacts_ = get_sorted_contacts(c_res_, *scene);
        // Transform contacts based on yaw, which is assumed to be the first joint of the robot
        yaw_contacts_.clear();
        if (yaw_joint_.empty() && robot_model && robot_model->hasJointModelGroup(arm_group_))
        {
            const auto& active_joints = robot_model->getJointModelGroup(arm_group_)->getActiveJointModelNames();
            if (!active_joints.empty())
            {
                yaw_joint_ = active_joints[0];
                RCLCPP_INFO(this->get_logger(), "Arm group '%s' yaw joint initialized: %s", arm_group_.c_str(), yaw_joint_.c_str());
            }
        }

        if (!yaw_joint_.empty())
        {
            const double* yaw = scene->getCurrentState().getJointPositions(yaw_joint_);
            if (yaw)
            {
                Eigen::Affine3d yaw_tf;
                yaw_tf = Eigen::AngleAxisd(-*yaw, Eigen::Vector3d(0.0, 0.0, 1.0));
                for (auto contact : sorted_contacts_)
                {
                    yaw_contacts_.push_back(transformContact(contact, yaw_tf));
                }
            }
        }
        // Transform contacts to the frame of the link they are associated with
        relative_contacts_.clear();
        for (auto contact : sorted_contacts_)
        {
            relative_contacts_.push_back(contactToRelativeContact(contact, *scene));
        }

        // Convert PlanningScene to CollisionEnvDistanceField
        collision_detection::CollisionRequest grad_req = c_req_;
        grad_req.contacts = true;
        if (!gripper_group_.empty() && robot_model && robot_model->hasJointModelGroup(gripper_group_))
        {
            grad_req.group_name.clear();
        }
        getCollisionGradients(
            grad_req,
            c_res_,
            scene->getCurrentState(),
            &scene->getAllowedCollisionMatrix(),
            gsr_
        );
        if (!gsr_)
        {
            RCLCPP_WARN(this->get_logger(), "Failed to get group state representation.");
            proximity_link_names_.clear();
            proximity_poses_.clear();
            proximity_forces_.clear();
            proximity_moments_.clear();
            proximity_torques_.resize(0);
            return;
        }
        getProximityLinkNames(gsr_, proximity_link_names_);
        getProximityPoses(*scene, gsr_, proximity_link_names_, proximity_poses_);
        // Get the translation part of the poses
        EigenSTL::vector_Vector3d proximity_points;
        for (const auto& pose : proximity_poses_)
        {
            proximity_points.push_back(pose.translation());
        }
        getProximityForces(gsr_, proximity_points, proximity_forces_, proximity_moments_);
        getProximityTorques(gsr_, proximity_link_names_, proximity_forces_, proximity_moments_, proximity_torques_);
    }

    void publish()
    {
        // Publish contact map as text string
        std_msgs::msg::String contacts_msg;
        contacts_msg.data = contactMapToString(c_res_.contacts);
        contactmap_string_publisher_->publish(contacts_msg);

        // Publish contact map (sorted and reduced) as custom msg type
        morpheus_msgs::msg::ContactMap contactmap_msg;
        for (auto const& contact : sorted_contacts_)
        {
            morpheus_msgs::msg::StringPair msg_key;
            msg_key.first = contact.body_name_1;
            msg_key.second = contact.body_name_2;

            moveit_msgs::msg::ContactInformation msg_value;
            collision_detection::contactToMsg(contact, msg_value);

            contactmap_msg.keys.push_back(msg_key);
            contactmap_msg.values.push_back(msg_value);
        }
        contactmap_msg_publisher_->publish(contactmap_msg);

        // Publish link contact map just like regular contact map
        morpheus_msgs::msg::ContactMap yaw_contactmap_msg;
        for (auto const& contact : yaw_contacts_)
        {
            morpheus_msgs::msg::StringPair msg_key;
            msg_key.first = contact.body_name_1;
            msg_key.second = contact.body_name_2;

            moveit_msgs::msg::ContactInformation msg_value;
            collision_detection::contactToMsg(contact, msg_value);

            yaw_contactmap_msg.keys.push_back(msg_key);
            yaw_contactmap_msg.values.push_back(msg_value);
        }
        yaw_contactmap_msg_publisher_->publish(yaw_contactmap_msg);

        // Publish link contact map just like regular contact map
        morpheus_msgs::msg::ContactMap relative_contactmap_msg;
        for (auto const& contact : relative_contacts_)
        {
            morpheus_msgs::msg::StringPair msg_key;
            msg_key.first = contact.body_name_1;
            msg_key.second = contact.body_name_2;

            moveit_msgs::msg::ContactInformation msg_value;
            collision_detection::contactToMsg(contact, msg_value);

            relative_contactmap_msg.keys.push_back(msg_key);
            relative_contactmap_msg.values.push_back(msg_value);
        }
        relative_contactmap_msg_publisher_->publish(relative_contactmap_msg);

        // Get nearest contact, break if none exist
        if (sorted_contacts_.size() > 0)
        {
            collision_detection::Contact nearest_contact = sorted_contacts_[0];

            // Publish contact object associated with nearest collision
            moveit_msgs::msg::ContactInformation nearest_msg;
            collision_detection::contactToMsg(nearest_contact, nearest_msg);
            nearest_contact_publisher_->publish(nearest_msg);

            // Publish distance associated with nearest contact
            std_msgs::msg::Float64 distance_msg;
            distance_msg.data = nearest_contact.depth;
            nearest_distance_publisher_->publish(distance_msg);

            // Publish direction associated with nearest contact
            geometry_msgs::msg::Vector3 direction_msg;
            direction_msg.x = nearest_contact.normal[0];
            direction_msg.y = nearest_contact.normal[1];
            direction_msg.z = nearest_contact.normal[2];
            nearest_direction_publisher_->publish(direction_msg);
            geometry_msgs::msg::Point vec_point = contactToPoint(nearest_contact); //testing before full integration with arduino

            geometry_msgs::msg::Vector3 directional_distance_msg;//testing before full integration with arduino
            directional_distance_msg.x = vec_point.x;//testing before full integration with arduino
            directional_distance_msg.y = vec_point.y;//testing before full integration with arduino
            directional_distance_msg.z = vec_point.z;//testing before full integration with arduino
            directional_distance_publisher_->publish(directional_distance_msg);//testing before full integration with arduino
        }

        // Get nearest yaw contact, break if none exist
        if (yaw_contacts_.size() > 0)
        {
            collision_detection::Contact yaw_contact = yaw_contacts_[0];

            // Publish contact object associated with yaw collision
            moveit_msgs::msg::ContactInformation yaw_msg;
            collision_detection::contactToMsg(yaw_contact, yaw_msg);
            yaw_contact_publisher_->publish(yaw_msg);

            // Publish distance associated with yaw contact
            std_msgs::msg::Float64 distance_msg;
            distance_msg.data = yaw_contact.depth;
            yaw_distance_publisher_->publish(distance_msg);

            // Publish direction associated with yaw contact
            geometry_msgs::msg::Vector3 direction_msg;
            direction_msg.x = yaw_contact.normal[0];
            direction_msg.y = yaw_contact.normal[1];
            direction_msg.z = yaw_contact.normal[2];
            yaw_direction_publisher_->publish(direction_msg);
            geometry_msgs::msg::Point yaw_vec_point = contactToPoint(yaw_contact); //testing before full integration with arduino

            geometry_msgs::msg::Vector3 yaw_distance_msg;//testing before full integration with arduino
            yaw_distance_msg.x = yaw_vec_point.x;//testing before full integration with arduino
            yaw_distance_msg.y = yaw_vec_point.y;//testing before full integration with arduino
            yaw_distance_msg.z = yaw_vec_point.z;//testing before full integration with arduino
            yaw_directional_distance_publisher_->publish(yaw_distance_msg);//testing before full integration with arduino
        }

        // Get nearest relative contact, break if none exist
        if (relative_contacts_.size() > 0)
        {
            collision_detection::Contact relative_contact = relative_contacts_[0];

            // Publish contact object associated with relative collision
            moveit_msgs::msg::ContactInformation relative_msg;
            collision_detection::contactToMsg(relative_contact, relative_msg);
            relative_contact_publisher_->publish(relative_msg);

            // Publish distance associated with relative contact
            std_msgs::msg::Float64 distance_msg;
            distance_msg.data = relative_contact.depth;
            relative_distance_publisher_->publish(distance_msg);

            // Publish direction associated with relative contact
            geometry_msgs::msg::Vector3 direction_msg;
            direction_msg.x = relative_contact.normal[0];
            direction_msg.y = relative_contact.normal[1];
            direction_msg.z = relative_contact.normal[2];
            relative_direction_publisher_->publish(direction_msg);
        }

        // Publish joint torques associated with proximity gradients
        if (proximity_torques_.size() > 0)
        {
            auto locked_scene = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_);
            const auto* arm_jmg = locked_scene ? locked_scene->getCurrentState().getJointModelGroup(arm_group_) : nullptr;
            if (arm_jmg)
            {
                sensor_msgs::msg::JointState torque_msg;
                torque_msg.name = arm_jmg->getActiveJointModelNames();
                torque_msg.effort = std::vector<double>(proximity_torques_.data(), proximity_torques_.data() + proximity_torques_.size());
                collision_avoidance_torque_publisher_->publish(torque_msg);
            }
        }
    }

    void visualize()
    {
        // Visualize the collision result by publishing markers
        visualization_msgs::msg::MarkerArray arr;
        getCollisionMarkers(arr);
        RCLCPP_DEBUG(this->get_logger(), "Number of collision markers: %s", std::to_string(arr.markers.size()).c_str());
        if (gsr_)
        {
            getProximityGradientMarkers(gsr_, arr);
        }
        // Get the translation part of the poses
        EigenSTL::vector_Vector3d proximity_points;
        for (const auto& pose : proximity_poses_)
        {
            proximity_points.push_back(pose.translation());
        }
        getProximityForceMarkers(planning_frame_, "forces", rclcpp::Duration(1,0), proximity_forces_, proximity_points, arr);
        publishMarkers(arr);
    }

    std::vector<collision_detection::Contact> get_sorted_contacts(
        const collision_detection::CollisionResult& res,
        const planning_scene::PlanningScene& scene)
    {
        std::vector<collision_detection::Contact> sorted_contacts;
        for (auto const& key_value : res.contacts)
        {
            if (key_value.second.empty())
            {
                continue;
            }
            const auto min_it = std::min_element(
                key_value.second.begin(), key_value.second.end(), compareContacts);
            auto contact = *min_it;

            // Enforce condition
            if (isRobotObstacleContact(contact, scene))
            {
                // Add nearest contact between pair of links
                sorted_contacts.push_back(setContactDirection(contact));
            }
        }
        std::sort(sorted_contacts.begin(), sorted_contacts.end(), compareContacts);
        return sorted_contacts;
    }

    bool isRobotLink(std::string link)
    {
        if (robot_link_vector_.empty() && planning_scene_monitor_)
        {
            auto robot_model = planning_scene_monitor_->getRobotModel();
            if (robot_model)
            {
                robot_link_vector_.clear();
        if (robot_model->hasJointModelGroup(arm_group_))
                {
                    const auto* arm_group_model = robot_model->getJointModelGroup(arm_group_);
                    std::vector<std::string> arm_links = arm_group_model->getLinkModelNames();
                    robot_link_vector_.insert(robot_link_vector_.end(), arm_links.begin(), arm_links.end());
                }
                if (!gripper_group_.empty() && robot_model->hasJointModelGroup(gripper_group_))
                {
                    const auto* gripper_group_model = robot_model->getJointModelGroup(gripper_group_);
                    std::vector<std::string> gripper_links = gripper_group_model->getLinkModelNames();
                    robot_link_vector_.insert(robot_link_vector_.end(), gripper_links.begin(), gripper_links.end());
                }
            }
        }
        return (std::find(robot_link_vector_.begin(), robot_link_vector_.end(), link) != robot_link_vector_.end());
    }

    bool isRobotAttached(collision_detection::BodyTypes::Type type)
    {
        return (type == collision_detection::BodyTypes::ROBOT_ATTACHED);
    }
    
    bool isRobotObstacleContact(
        const collision_detection::Contact& contact,
        const planning_scene::PlanningScene& scene)
    {
        // Query already-locked planning scene's allowed collision matrix to see if contact objects can collide
        collision_detection::AllowedCollision::Type allowed_collision_type;
        bool has_entry = false;
        try
        {
            has_entry = scene.getAllowedCollisionMatrix().getEntry(contact.body_name_1, contact.body_name_2, allowed_collision_type);
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR_STREAM(this->get_logger(), e.what());
        }
        
        // If objects can collide and exactly one is a world object (i.e. not robot link or robot attached), return true. 
        // Else, return false.
        if 
        (
            (
                !(has_entry) or
                (allowed_collision_type == collision_detection::AllowedCollision::NEVER)
            ) and
            (
                (
                    (isRobotAttached(contact.body_type_1)) or
                    (isRobotLink(contact.body_name_1))
                ) !=
                (
                    (isRobotAttached(contact.body_type_2)) or 
                    (isRobotLink(contact.body_name_2))
                )
            )
        )
        {
            return true;
        }
        else
        {
            return false;
        }
    }

    bool isRobotObstacleContact(const collision_detection::Contact& contact)
    {
        auto locked_scene = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_);
        const planning_scene::PlanningSceneConstPtr& scene = locked_scene;
        return scene ? isRobotObstacleContact(contact, *scene) : false;
    }

        std::string contactMapToString(const collision_detection::CollisionResult::ContactMap& contact_map)
    {
        auto locked_scene = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_);
        const planning_scene::PlanningSceneConstPtr& scene = locked_scene;
        // Convert the key list to a string
        std::stringstream key_value_list_str;
        // Iterate over key-value pairs of contact_map
        for (const auto& key_value : contact_map)
        {
            if (key_value.second.empty())
            {
                continue;
            }
            // Separate keys from values for readability
            const std::pair<std::string, std::string>& key = key_value.first;
            const auto min_it = std::min_element(
                key_value.second.begin(), key_value.second.end(), compareContacts);
            const auto& contact = *min_it;

            // Enforce condition
            if (scene && isRobotObstacleContact(contact, *scene))
            {
                // First add the keys, each of which is a pair of link names, for links in contact
                key_value_list_str << "Contact: (" << key.first << ", " << key.second << "), Vector: [";
                // Optionally add the depth, normal, and position associated of the Contact object, i.e. a distance vector
                // for (const collision_detection::Contact& contact : value) 
                // {
                //     key_value_list_str << "{depth: " << contact.depth << ", normal: " << contact.normal << ", pos: " << contact.pos << "}, ";
                // }
                // Just publish the first (smallest) depth so we can see the pairwise nearest distances
                key_value_list_str << contact.depth;
                // End entry
                key_value_list_str << "]" << '\n';
            }
        }

        // Convert result to string type
        std::string result = key_value_list_str.str();

        return result;
    }

    // If contact points from Obstacle to Robot, flip it
    collision_detection::Contact setContactDirection(collision_detection::Contact contact)
    {
        if (
            !(
                (isRobotAttached(contact.body_type_1)) or 
                (isRobotLink(contact.body_name_1))
            ) 
            and
            (
                (isRobotAttached(contact.body_type_2)) or 
                (isRobotLink(contact.body_name_2))
            )
        )
        {
            std::swap(contact.body_name_1, contact.body_name_2);
            std::swap(contact.body_type_1, contact.body_type_2);
            contact.pos = contact.pos + (contact.normal * contact.depth);
            contact.normal = contact.normal * (-1);
        }
        return contact;
    }

    geometry_msgs::msg::Point contactToPoint(collision_detection::Contact contact)
    {
        Eigen::Vector3d vector = contact.normal * contact.depth;
        geometry_msgs::msg::Point point;
        point.x = vector[0];
        point.y = vector[1];
        point.z = vector[2];
        return point;
    }

    collision_detection::Contact transformContact(collision_detection::Contact contact, Eigen::Affine3d tf)
    {
        // Returns a copy of contact where:
        // contact.pos is given in the transformed reference frame
        // contact.normal is given in the transformed reference frame
        // contact.depth is the depth of collision as usual

        // Transform the contact position and normal to the link frame
        Eigen::Vector3d contact_pos_tf_frame = tf * contact.pos;
        Eigen::Vector3d contact_normal_tf_frame = tf.linear() * contact.normal;

        // Create a new contact object to be returned
        collision_detection::Contact out;
        out.body_name_1 = contact.body_name_1;
        out.body_name_2 = contact.body_name_2;
        out.body_type_1 = contact.body_type_1;
        out.body_type_2 = contact.body_type_2;
        out.depth = contact.depth;
        out.pos = contact_pos_tf_frame;
        out.normal = contact_normal_tf_frame;

        return out;
    }

    collision_detection::Contact contactToRelativeContact(
        collision_detection::Contact contact,
        const planning_scene::PlanningScene& scene)
    {
        // Returns a copy of contact where:
        // contact.pos is given in the link's reference frame
        // contact.normal is given in the link's reference frame
        // contact.depth is the position of the contact relative to the height of the link model's bounding box

        // Get transformation matrix from world frame to link frame (or parent link for attached bodies)
        Eigen::Affine3d link_tf = Eigen::Affine3d::Identity();
        {
            const auto& state = scene.getCurrentState();
            const moveit::core::LinkModel* link_model = state.getLinkModel(contact.body_name_1);
            if (!link_model && isRobotAttached(contact.body_type_1))
            {
                link_model = state.getRigidlyConnectedParentLinkModel(contact.body_name_1);
            }
            if (link_model)
            {
                link_tf = state.getGlobalLinkTransform(link_model).inverse();
            }
        }

        // Transform the contact position and normal to the link frame
        Eigen::Vector3d contact_pos_link_frame = link_tf * contact.pos;
        Eigen::Vector3d contact_normal_link_frame = link_tf.linear() * contact.normal;

        // Get the length of the link by finding the z_distance of the transform of the next link
        // float z_extent = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_)->getRobotModel()->getLinkModel(contact.body_name_1)->getShapeExtentsAtOrigin()[2];

        // Create a new contact object to be returned
        collision_detection::Contact out;
        out.body_name_1 = contact.body_name_1;
        out.body_name_2 = contact.body_name_2;
        out.body_type_1 = contact.body_type_1;
        out.body_type_2 = contact.body_type_2;
        out.depth = contact.depth; // This is where z_extent goes if wanted instead of depth
        out.pos = contact_pos_link_frame;
        out.normal = contact_normal_link_frame;

        return out;
    }

    void getCollisionMarkers(visualization_msgs::msg::MarkerArray& markers)
    {
        // The function below works for any contact map, but can only create sphere markers. The implementation further below is very similar.
        /* 
        collision_detection::getCollisionMarkersFromContacts(markers, "world", contact_map, color,
                                                            rclcpp::Duration(),  // remain until deleted
                                                            0.01);            // radius
        */

        // Iterate over key-value pairs of contact_map
        std::map<std::string, unsigned> ns_counts;
        // Record the lowest (max_markers) distance values and return only the nearest (max_markers) collisions

        // Select nearest n contacts
        std::vector<collision_detection::Contact>::size_type num_markers = std::min(max_markers_, sorted_contacts_.size());
        std::vector<collision_detection::Contact> nearest_n_contacts(sorted_contacts_.begin(), sorted_contacts_.begin() + num_markers);
        // std::vector<collision_detection::Contact> nearest_n_relative(relative_contacts_.begin(), relative_contacts_.begin() + num_markers);

        // Define colors for visualization
        std_msgs::msg::ColorRGBA color_near;
        color_near.r = 1.0;
        color_near.g = 0.0;
        color_near.b = 0.0;
        color_near.a = 0.5;
        std_msgs::msg::ColorRGBA color_far;
        color_far.r = 0.0;
        color_far.g = 1.0;
        color_far.b = 0.0;
        color_far.a = 0.5;
        std::vector<std_msgs::msg::ColorRGBA> colors = {color_near, color_far};
        // Visualize nearest n contacts
        contactVectorToMarkerArray(nearest_n_contacts, markers, planning_frame_, colors, ns_counts);

        /*
        // Visualize nearest n relative contacts (for validation, should output same as above)
        std_msgs::msg::ColorRGBA color_near_rel;
        color_near_rel.r = 1.0;
        color_near_rel.g = 0.0;
        color_near_rel.b = 1.0;
        color_near_rel.a = 0.5;
        std_msgs::msg::ColorRGBA color_far;
        color_far_rel.r = 1.0;
        color_far_rel.g = 1.0;
        color_far_rel.b = 0.0;
        color_far_rel.a = 0.5;
        std::vector<std_msgs::msg::ColorRGBA> colors_rel = {color_near_rel, color_far_rel};
        contactVectorToMarkerArray(nearest_n_relative, markers, "", colors_rel, ns_counts); // Empty frame_id means use link frames
        */
    }

    visualization_msgs::msg::Marker contactToMarker(collision_detection::Contact& contact, std::string& frame_id, std_msgs::msg::ColorRGBA& color, rclcpp::Duration& lifetime, std::map<std::string, unsigned>& ns_counts)
    {
        Eigen::Vector3d p0 = contact.pos; // p0 is the position reported by the Contact
        Eigen::Vector3d p1; // p1 is p0 + depth * normal
        Eigen::Vector3d n = contact.normal; // get normal vector for readability
        double d = contact.depth; // get depth value for readibility
        for (int i = 0; i < p0.size(); i++) // p1 is p0 + depth * normal
        {
            p1[i] = p0[i] + d * n[i];
        }

        std::vector<Eigen::Vector3d> vec;
        vec.push_back(p0);
        vec.push_back(p1);
        
        std::vector<geometry_msgs::msg::Point> points; // Put points in the array type accepted by Marker
        for (long unsigned int i = 0; i < vec.size(); i++)
        {
            geometry_msgs::msg::Point point;
            point.x = vec[i][0];
            point.y = vec[i][1];
            point.z = vec[i][2];
            points.push_back(point);
        }

        std::string ns_name = contact.body_name_1 + "=" + contact.body_name_2; // String name
        if (ns_counts.find(ns_name) == ns_counts.end())
            ns_counts[ns_name] = 0;
        else
            ns_counts[ns_name]++;
        visualization_msgs::msg::Marker mk; // Instantiate marker
        mk.header.stamp = this->get_clock()->now(); // Timestamp
        mk.header.frame_id = frame_id; // Reference frame id
        mk.ns = ns_name; // String name
        mk.id = ns_counts[ns_name]; // Unique number id
        mk.type = visualization_msgs::msg::Marker::ARROW; // Arrow marker shape
        mk.action = visualization_msgs::msg::Marker::ADD; // Add shape to Rviz
        mk.points = points; // Start and end points of arrow
        mk.scale.x = 0.01; // Arrow shaft diameter
        mk.scale.y = 0.02; // Arrow head diameter
        mk.scale.z = 0.02; // Arrow head length
        mk.color = color; // Color specified above
        mk.lifetime = lifetime; // Remain for n seconds and m nanoseconds, or until replaced
        return mk;
    }

    void contactVectorToMarkerArray(std::vector<collision_detection::Contact>& contact_vector, visualization_msgs::msg::MarkerArray& markers, std::string frame_id, std::vector<std_msgs::msg::ColorRGBA>& colors, std::map<std::string, unsigned>& ns_counts)
    {
        for (auto contact : contact_vector)
        {
            // Set the reference frame per link if given empty
            std::string marker_frame = frame_id;
            if (marker_frame == "")
            {
                marker_frame = contact.body_name_1;
            }

            double d = contact.depth; // get depth value for readibility
            if (std::abs(d) < 1e-6)
            {
                continue;
            }
            std_msgs::msg::ColorRGBA color = interpolateContactColor(d, colors);

            rclcpp::Duration lifetime(1,0); // Remain for n seconds and m nanoseconds, or until replaced
            
            visualization_msgs::msg::Marker mk = contactToMarker(contact, marker_frame, color, lifetime, ns_counts);
            markers.markers.push_back(mk); // Add to MarkerArray markers
        }
    }

    void publishMarkers(visualization_msgs::msg::MarkerArray& markers)
    {
        visualization_msgs::msg::MarkerArray batch;
        std::set<std::pair<std::string, int>> new_keys;
        for (const auto& marker : markers.markers)
        {
            new_keys.emplace(marker.ns, marker.id);
        }
        for (auto marker : marker_array_msg_.markers)
        {
            if (new_keys.find({marker.ns, marker.id}) == new_keys.end())
            {
                marker.action = visualization_msgs::msg::Marker::DELETE;
                batch.markers.push_back(std::move(marker));
            }
        }
        batch.markers.insert(batch.markers.end(), markers.markers.begin(), markers.markers.end());

        // Move new active markers into marker_array_msg_
        std::swap(marker_array_msg_.markers, markers.markers);

        if (!batch.markers.empty())
        {
            marker_array_publisher_->publish(batch);
        }
    }
    
private:
    // Define a comparator for sorting contacts by depth
    static bool compareContacts (const collision_detection::Contact a, const collision_detection::Contact b)
    {
        return a.depth < b.depth;
    }

    // Callback function for timer to perform collision checking and visualization at a fixed rate
    void timerCallback()
    {
        if (!initialized_)
        {
            if ((++init_retry_ticks_ % 20) == 0)
            {
                initialize();
            }
            return;
        }
        rclcpp::Time start = this->get_clock()->now();
        loop_once();
        rclcpp::Time end = this->get_clock()->now();
        rclcpp::Duration duration = end - start;
        RCLCPP_DEBUG(this->get_logger(), "Collision check duration: %f seconds", duration.seconds());
    }
}; // class CollisionNode
} // namespace morpheus_collision

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto collision_node = std::make_shared<morpheus_collision::CollisionNode>(options);
    collision_node->initialize();
    rclcpp::spin(collision_node);
    rclcpp::shutdown();
    collision_node = nullptr;
    return 0;
}
