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

// ROS
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int32.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

// MoveIt
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

// TF2
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Shapes
#include <geometric_shapes/shapes.h>
#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shape_operations.h>

// Eigen
#include <tf2_eigen/tf2_eigen.hpp>

// Import other files from module
#include "morpheus_msgs/srv/spawner_msg_service.hpp"
#include "morpheus_msgs/srv/spawner_preset_service.hpp"
#include "morpheus_msgs/srv/attacher_msg_service.hpp"
#include "morpheus_msgs/srv/attacher_index_service.hpp"

#include "morpheus_spawner/spawner.hpp"

// Name of the robot description (a param name, so it can be changed externally)
static const std::string ROBOT_DESCRIPTION =
  "robot_description";

SpawnerNode::SpawnerNode(const rclcpp::NodeOptions & options)
: Node("morpheus_spawner", options)
{
  // Declare parameters
  this->declare_parameter("arm_group", "arm");

  // PlanningSceneInterface is initialized in initialize() so construction does not block waiting on MoveGroup

  // Initialize planning scene diff publisher
  planning_scene_fake_publisher_ =
    this->create_publisher<moveit_msgs::msg::PlanningScene>("planning_scene_fake", 1);

  // Initialize a subscription to receive collision object messages to spawn
  spawner_msg_subscription_ =
    this->create_subscription<moveit_msgs::msg::CollisionObject>("spawner/spawner_msg_queue", 1,
    std::bind(&SpawnerNode::spawner_msg_subscription_callback, this, std::placeholders::_1));

  // Initialize a subscription to receive names of object presets to spawn
  spawner_preset_subscription_ =
    this->create_subscription<std_msgs::msg::String>("spawner/spawner_preset_queue", 1,
    std::bind(&SpawnerNode::spawner_preset_subscription_callback, this, std::placeholders::_1));

  // Initialize a subscription to receive indices of collision objects to attach/detach
  attacher_msg_subscription_ =
    this->create_subscription<moveit_msgs::msg::AttachedCollisionObject>(
    "spawner/attacher_msg_queue", 1,
    std::bind(&SpawnerNode::attacher_msg_subscription_callback, this, std::placeholders::_1));

  // Initialize a subscription to receive indices of collision objects to attach/detach
  attacher_index_subscription_ =
    this->create_subscription<moveit_msgs::msg::CollisionObject>("spawner/attacher_index_queue", 1,
    std::bind(&SpawnerNode::attacher_index_subscription_callback, this, std::placeholders::_1));

  // Initialize collision object message spawner service
  spawner_msg_service_ = this->create_service<morpheus_msgs::srv::SpawnerMsgService>("spawner_msg",
    std::bind(&SpawnerNode::spawner_msg_service_callback, this, std::placeholders::_1,
    std::placeholders::_2));

  // Initialize collision object preset spawner service
  spawner_preset_service_ =
    this->create_service<morpheus_msgs::srv::SpawnerPresetService>("spawner_preset",
    std::bind(&SpawnerNode::spawner_preset_service_callback, this, std::placeholders::_1,
    std::placeholders::_2));

  // Initialize collision object message attacher service
  attacher_msg_service_ =
    this->create_service<morpheus_msgs::srv::AttacherMsgService>("attacher_msg",
    std::bind(&SpawnerNode::attacher_msg_service_callback, this, std::placeholders::_1,
    std::placeholders::_2));

  // Initialize collision object index attacher service
  attacher_index_service_ =
    this->create_service<morpheus_msgs::srv::AttacherIndexService>("attacher_index",
    std::bind(&SpawnerNode::attacher_index_service_callback, this, std::placeholders::_1,
    std::placeholders::_2));

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "SpawnerNode ready");
}

SpawnerNode::~SpawnerNode() = default;

// Initialize components which rely on shared_from_this() and thus cannot be called in the node's constructor
std::shared_ptr<rclcpp::Node> SpawnerNode::initialize()
{
  if (initialized_) {
    return shared_from_this();
  }
  if (!init_timer_) {
    init_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(200),
      std::bind(&SpawnerNode::retryInitTimerCallback, this));
  }

  // Initialize PlanningSceneMonitor and PlanningSceneInterface
  if (!planning_scene_interface_) {
    planning_scene_interface_ =
      std::make_shared<moveit::planning_interface::PlanningSceneInterface>(std::string(
      this->get_namespace()));
  }
  if (!planning_scene_monitor_) {
    planning_scene_monitor_ =
      std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(shared_from_this(),
      ROBOT_DESCRIPTION);
  }
  if (!planning_scene_monitor_->getRobotModel()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Robot model not yet loaded in SpawnerNode PlanningSceneMonitor; retrying.");
    planning_scene_monitor_.reset();
    return shared_from_this();
  }
  if (!planning_scene_fake_monitor_) {
    planning_scene_fake_monitor_ =
      std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(shared_from_this(),
      ROBOT_DESCRIPTION);
  }

  // Start the PlanningSceneMonitor
  planning_scene_monitor_->startStateMonitor("joint_states", "attached_collision_object");
  planning_scene_monitor_->startWorldGeometryMonitor(
    "collision_object", "planning_scene_world", false);
  planning_scene_monitor_->startSceneMonitor("monitored_planning_scene");
  planning_scene_monitor_->requestPlanningSceneState();

  // Get parameters from ros server, if possible
  arm_group_ = this->get_parameter("arm_group").as_string();

  // Initialize a move group interface so objects can be attached
  try {
    move_group_interface_ =
      std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(),
      arm_group_);
    if (move_group_interface_ && !move_group_interface_->getEndEffectorLink().empty()) {
      attach_link_ = move_group_interface_->getEndEffectorLink();
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      this->get_logger(), "Failed to construct MoveGroupInterface in SpawnerNode: %s", e.what());
    move_group_interface_.reset();
    return shared_from_this();
  }

  // Periodically update fake-attached collision object poses at 10 Hz
  if (!update_timer_) {
    update_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&SpawnerNode::update, this));
  }

  initialized_ = true;
  if (init_timer_) {
    init_timer_->cancel();
  }
  return shared_from_this();
}

void SpawnerNode::retryInitTimerCallback()
{
  if (!initialized_ && (++init_retry_ticks_ % 5) == 0) {
    initialize();
  }
}

bool SpawnerNode::isInitialized() const
{
  return initialized_ && planning_scene_interface_ && planning_scene_fake_monitor_;
}

moveit_msgs::msg::CollisionObject SpawnerNode::create(
  const std::string & mesh_path,
  const Eigen::Vector3d & scale,
  const Eigen::Vector3d & position,
  const Eigen::Quaterniond & quaternion)
{
  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Creating object");
  std::stringstream position_ss;
  position_ss << "Position:";
  for (double val : position) {
    position_ss << " ";
    position_ss << std::to_string(val);
  }
  RCLCPP_INFO_STREAM(this->get_logger(), position_ss.str());
  std::stringstream quaternion_ss;
  quaternion_ss << "Quaternion:";
  for (double val : quaternion.coeffs()) {
    quaternion_ss << " ";
    quaternion_ss << std::to_string(val);
  }
  RCLCPP_INFO_STREAM(this->get_logger(), quaternion_ss.str());

  // Create collision object
  moveit_msgs::msg::CollisionObject collision_object;
  collision_object.header.frame_id =
    move_group_interface_ ? move_group_interface_->getPlanningFrame() : "world";
  collision_object.header.stamp = this->now();
  collision_object.id = "collision_object_" + std::to_string(next_object_id_++);

  shapes::Mesh * mesh = shapes::createMeshFromResource(mesh_path, scale);
  if (!mesh) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load mesh resource: %s", mesh_path.c_str());
    return collision_object;
  }
  shapes::ShapeMsg shape_msg;
  shapes::constructMsgFromShape(mesh, shape_msg);
  delete mesh;
  shape_msgs::msg::Mesh mesh_msg = boost::get<shape_msgs::msg::Mesh>(shape_msg);
  collision_object.meshes.push_back(mesh_msg);

  geometry_msgs::msg::Pose identity_mesh_pose;
  identity_mesh_pose.orientation.w = 1.0;
  collision_object.mesh_poses.push_back(identity_mesh_pose);

  collision_object.pose.position = tf2::toMsg(position);
  collision_object.pose.orientation = tf2::toMsg(quaternion);

  collision_object.operation = collision_object.ADD;

  RCLCPP_INFO_STREAM(this->get_logger(), "Creating object complete");

  return collision_object;
}

void SpawnerNode::save(const moveit_msgs::msg::CollisionObject::SharedPtr & collision_object)
{
  // Create attached collision object to be saved
  moveit_msgs::msg::AttachedCollisionObject attached_collision_object;
  attached_collision_object.object.header = collision_object->header;
  attached_collision_object.object = *collision_object;
  attached_collision_object.link_name = attach_link_;
  attached_collision_object.object.operation = collision_object->ADD;

  // Save both versions of object to vector (attached object contains collision object)
  attached_collision_object_vector_.push_back(attached_collision_object);
}

void SpawnerNode::spawn(const moveit_msgs::msg::CollisionObject::SharedPtr collision_object)
{
  if (!planning_scene_interface_ || !collision_object) {
    RCLCPP_WARN(this->get_logger(), "spawn called before PlanningSceneInterface initialization");
    return;
  }
  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Spawning object");

  // Publish planning scene diff
  planning_scene_interface_->addCollisionObjects({*collision_object});

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Spawning object complete");
}

void SpawnerNode::spawn(const int & index)
{
  if (index < 0 || static_cast<size_t>(index) >= attached_collision_object_vector_.size()) {
    RCLCPP_WARN(this->get_logger(), "spawn: index %d out of range", index);
    return;
  }
  // Select collision object to spawn
  moveit_msgs::msg::CollisionObject collision_object =
    attached_collision_object_vector_[index].object;

  // Call version of spawn() that uses specific collision object
  SpawnerNode::spawn(std::make_shared<moveit_msgs::msg::CollisionObject>(collision_object));
}

void SpawnerNode::despawn(const moveit_msgs::msg::CollisionObject::SharedPtr collision_object)
{
  if (!planning_scene_interface_ || !collision_object) {
    RCLCPP_WARN(this->get_logger(), "despawn called before PlanningSceneInterface initialization");
    return;
  }
  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Despawning object");

  // Publish planning scene diff
  planning_scene_interface_->removeCollisionObjects({collision_object->id});

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Despawning object complete");
}

void SpawnerNode::despawn(const int & index)
{
  if (index < 0 || static_cast<size_t>(index) >= attached_collision_object_vector_.size()) {
    RCLCPP_WARN(this->get_logger(), "despawn: index %d out of range", index);
    return;
  }
  // Select collision object to despawn
  moveit_msgs::msg::CollisionObject collision_object =
    attached_collision_object_vector_[index].object;

  // Call version of despawn() that uses specific collision object
  SpawnerNode::despawn(std::make_shared<moveit_msgs::msg::CollisionObject>(collision_object));
}

void SpawnerNode::attach(
  const moveit_msgs::msg::AttachedCollisionObject::SharedPtr & attached_collision_object,
  const std::string & link_name)
{
  if (!planning_scene_interface_ || !attached_collision_object) {
    RCLCPP_WARN(this->get_logger(), "attach called before PlanningSceneInterface initialization");
    return;
  }
  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Attaching object");

  if (!planning_scene_interface_ || !attached_collision_object) {
    RCLCPP_WARN(this->get_logger(), "detach called before PlanningSceneInterface initialization");
    return;
  }
  // Initialize new message to avoid altering the original
  moveit_msgs::msg::AttachedCollisionObject attach_object(*attached_collision_object);
  attach_object.object.header.stamp = this->now();
  const std::string resolved_link = (link_name == "tool0" &&
    !attach_link_.empty()) ? attach_link_ : link_name;
  attach_object.link_name = resolved_link;
  attach_object.object.operation = attached_collision_object->object.ADD;

  // Publish planning scene diff
  planning_scene_interface_->applyAttachedCollisionObject(attach_object);

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Attaching object complete");
}

void SpawnerNode::attach(const int & index, const std::string & link_name)
{
  if (index < 0 || static_cast<size_t>(index) >= attached_collision_object_vector_.size()) {
    RCLCPP_WARN(this->get_logger(), "attach: index %d out of range", index);
    return;
  }
  // Select attached collision object
  moveit_msgs::msg::AttachedCollisionObject attached_collision_object =
    attached_collision_object_vector_[index];

  // Call version of attach() that uses specific collision object
  attach(std::make_shared<moveit_msgs::msg::AttachedCollisionObject>(attached_collision_object),
    link_name);
}

void SpawnerNode::attach_fake(
  const moveit_msgs::msg::AttachedCollisionObject::SharedPtr & attached_collision_object,
  const std::string & link_name)
{
  // Stopgap solution for attached collision object geometry being ignored by collision engine
  // Marks collision object for continuous position updating
  // Publishes objects so that collision node can track whether they are in robot or not
  if (!planning_scene_monitor_ || !planning_scene_fake_monitor_) {
    RCLCPP_WARN(this->get_logger(), "attach_fake skipped: planning scene monitors not initialized");
    return;
  }
  const std::string resolved_link = (link_name == "tool0" &&
    !attach_link_.empty()) ? attach_link_ : link_name;

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Attaching object");

  // Find relative transformation from link name to collision object (requires up to date planning scene state)
  moveit_msgs::msg::CollisionObject object;
  Eigen::Affine3d link_transform = Eigen::Affine3d::Identity();
  {
    auto locked_scene = planning_scene_monitor::LockedPlanningSceneRO(planning_scene_monitor_);
    if (!locked_scene->getCollisionObjectMsg(object, attached_collision_object->object.id)) {
      RCLCPP_WARN(this->get_logger(),
        "attach_fake: collision object '%s' not found in planning scene",
                  attached_collision_object->object.id.c_str());
      return;
    }
    const auto & state = locked_scene->getCurrentState();
    const moveit::core::LinkModel * link_model = state.getLinkModel(resolved_link);
    if (!link_model) {
      RCLCPP_WARN(this->get_logger(), "attach_fake: link '%s' not found in robot model",
        resolved_link.c_str());
      return;
    }
    link_transform = state.getGlobalLinkTransform(link_model);
  }
  Eigen::Affine3d object_transform;
  tf2::fromMsg(object.pose, object_transform);
  Eigen::Affine3d relative_transform = link_transform.inverse() * object_transform; // Concatenate inverse to get relative transform

  // Convert eigen pose back to geometry_msgs::msg::Pose
  geometry_msgs::msg::Pose relative_pose;
  relative_pose = tf2::toMsg(relative_transform);

  // Modify object to be in frame of attach link
  moveit_msgs::msg::AttachedCollisionObject attached_collision_object_fake(
    *attached_collision_object);
  attached_collision_object_fake.object.header.stamp = this->now();
  attached_collision_object_fake.link_name = resolved_link;
  attached_collision_object_fake.object.header.frame_id = resolved_link;
  attached_collision_object_fake.object.pose = relative_pose;
  attached_collision_object_fake.object.operation = attached_collision_object_fake.object.ADD;

  // Update planning scene
  planning_scene_monitor::LockedPlanningSceneRW(
    planning_scene_fake_monitor_)->processAttachedCollisionObjectMsg(
    attached_collision_object_fake);

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Attaching object complete");
}

void SpawnerNode::attach_fake(const int & index, const std::string & link_name)
{
  if (index < 0 || static_cast<size_t>(index) >= attached_collision_object_vector_.size()) {
    RCLCPP_WARN(this->get_logger(), "attach_fake: index %d out of range", index);
    return;
  }
  // Select attached collision object
  moveit_msgs::msg::AttachedCollisionObject attached_collision_object =
    attached_collision_object_vector_[index];

  // Call version of attach() that uses specific collision object
  SpawnerNode::attach_fake(std::make_shared<moveit_msgs::msg::AttachedCollisionObject>(
    attached_collision_object), link_name);
}

void SpawnerNode::detach(
  const moveit_msgs::msg::AttachedCollisionObject::SharedPtr & attached_collision_object)
{
  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Detaching object");

  if (!planning_scene_interface_ || !attached_collision_object) {
    RCLCPP_WARN(this->get_logger(), "detach called before PlanningSceneInterface initialization");
    return;
  }
  // Initialize new message to avoid altering the original
  moveit_msgs::msg::AttachedCollisionObject detach_object(*attached_collision_object);
  detach_object.object.header.stamp = this->now();
  detach_object.object.operation = attached_collision_object->object.REMOVE;

  // Publish planning scene diff
  planning_scene_interface_->applyAttachedCollisionObject(detach_object);

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Detaching object complete");
}

void SpawnerNode::detach(const int & index)
{
  if (index < 0 || static_cast<size_t>(index) >= attached_collision_object_vector_.size()) {
    RCLCPP_WARN(this->get_logger(), "detach: index %d out of range", index);
    return;
  }
  // Select attached collision object
  moveit_msgs::msg::AttachedCollisionObject attached_collision_object =
    attached_collision_object_vector_[index];

  // Call version of detach() that uses specific collision object
  detach(std::make_shared<moveit_msgs::msg::AttachedCollisionObject>(attached_collision_object));
}

void SpawnerNode::detach_fake(
  const moveit_msgs::msg::AttachedCollisionObject::SharedPtr & attached_collision_object)
{
  if (!planning_scene_fake_monitor_) {
    RCLCPP_WARN(this->get_logger(),
      "detach_fake called before planning_scene_fake_monitor_ initialization");
    return;
  }
  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Detaching object");

  if (!planning_scene_interface_ || !attached_collision_object) {
    RCLCPP_WARN(this->get_logger(), "detach called before PlanningSceneInterface initialization");
    return;
  }
  // Initialize new message to avoid altering the original
  moveit_msgs::msg::AttachedCollisionObject detach_object(*attached_collision_object);
  detach_object.object.header.stamp = this->now();
  detach_object.object.operation = attached_collision_object->object.REMOVE;

  // Update planning scene
  planning_scene_monitor::LockedPlanningSceneRW(
    planning_scene_fake_monitor_)->processAttachedCollisionObjectMsg(detach_object);

  // Debug printouts
  RCLCPP_INFO_STREAM(this->get_logger(), "Detaching object complete");
}

void SpawnerNode::detach_fake(const int & index)
{
  if (index < 0 || static_cast<size_t>(index) >= attached_collision_object_vector_.size()) {
    RCLCPP_WARN(this->get_logger(), "detach_fake: index %d out of range", index);
    return;
  }
  // Select attached collision object
  moveit_msgs::msg::AttachedCollisionObject attached_collision_object =
    attached_collision_object_vector_[index];

  // Call version of detach() that uses specific collision object
  SpawnerNode::detach_fake(std::make_shared<moveit_msgs::msg::AttachedCollisionObject>(
    attached_collision_object));
}

// Publish an incoming collision object message without edits
void SpawnerNode::publish(const moveit_msgs::msg::CollisionObject::SharedPtr & collision_object)
{
  if (!planning_scene_interface_ || !collision_object) {
    RCLCPP_WARN(this->get_logger(), "publish called before PlanningSceneInterface initialization");
    return;
  }
  // Publish planning scene diff
  moveit_msgs::msg::PlanningScene planning_scene;
  planning_scene.world.collision_objects.push_back(*collision_object);
  planning_scene.is_diff = true;
  planning_scene.robot_state.is_diff = true;
  planning_scene_interface_->applyPlanningScene(planning_scene);
}

void SpawnerNode::publish(
  const moveit_msgs::msg::CollisionObject::SharedPtr & collision_object,
  const moveit_msgs::msg::AttachedCollisionObject::SharedPtr & attached_collision_object)
{
  if (!planning_scene_interface_ || !collision_object || !attached_collision_object) {
    RCLCPP_WARN(this->get_logger(), "publish called before PlanningSceneInterface initialization");
    return;
  }
  // Publish planning scene diff
  moveit_msgs::msg::PlanningScene planning_scene;
  planning_scene.world.collision_objects.push_back(*collision_object);
  planning_scene.robot_state.attached_collision_objects.push_back(*attached_collision_object);
  planning_scene.is_diff = true;
  planning_scene.robot_state.is_diff = true;
  planning_scene_interface_->applyPlanningScene(planning_scene);
}

void SpawnerNode::publish(
  const moveit_msgs::msg::AttachedCollisionObject::SharedPtr & attached_collision_object)
{
  if (!planning_scene_interface_ || !attached_collision_object) {
    RCLCPP_WARN(this->get_logger(), "publish called before PlanningSceneInterface initialization");
    return;
  }
  // Publish planning scene diff
  moveit_msgs::msg::PlanningScene planning_scene;
  planning_scene.robot_state.attached_collision_objects.push_back(*attached_collision_object);
  planning_scene.is_diff = true;
  planning_scene.robot_state.is_diff = true;
  planning_scene_interface_->applyPlanningScene(planning_scene);
}

void SpawnerNode::update()
{
  if (!planning_scene_fake_monitor_ || !planning_scene_interface_) {
    return;
  }
  // Construct PlanningScene message from PlanningScene
  moveit_msgs::msg::PlanningScene planning_scene_fake_msg;
  planning_scene_monitor::LockedPlanningSceneRO(planning_scene_fake_monitor_)->getPlanningSceneMsg(
    planning_scene_fake_msg);

  // Repeatedly update positions of fake attached objects
  const rclcpp::Time stamp = this->now();
  for (moveit_msgs::msg::AttachedCollisionObject attached_object :
    planning_scene_fake_msg.robot_state.attached_collision_objects)
  {
    // Respawn object to reset its position
    attached_object.object.header.stamp = stamp;
    std::vector<moveit_msgs::msg::CollisionObject> collision_object_vector;
    collision_object_vector.push_back(attached_object.object);
    planning_scene_interface_->addCollisionObjects(collision_object_vector);
  }

  // Send planning scene message with list of fake attached objects
  planning_scene_fake_publisher_->publish(planning_scene_fake_msg);
}

// Define function to retrieve a set of rosparams from under a preset name
bool SpawnerNode::get_params_from_preset(
  const std::string & preset_name,
  std::string & mesh_path,
  Eigen::Vector3d & scale,
  Eigen::Vector3d & position,
  Eigen::Quaterniond & quaternion)
{
  // Namespace containing collision object preset params (ROS 2 dot-separated)
  const std::string preset_path = "collision_object_presets." + preset_name;
  const std::string mesh_id = preset_path + ".mesh_path";
  const std::string scale_id = preset_path + ".scale";
  const std::string position_id = preset_path + ".position";
  const std::string quaternion_id = preset_path + ".quaternion";

  if (!this->has_parameter(mesh_id) || !this->has_parameter(scale_id) ||
    !this->has_parameter(position_id) || !this->has_parameter(quaternion_id))
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown or incomplete collision object preset: '%s'",
      preset_name.c_str());
    return false;
  }

  try {
    mesh_path = this->get_parameter(mesh_id).as_string();
    if (mesh_path.rfind("file://", 0) != 0 && mesh_path.rfind("package://", 0) != 0) {
      if (!mesh_path.empty() && mesh_path[0] == '/') {
        mesh_path = "file://" + ament_index_cpp::get_package_share_directory(
          "morpheus_description") + mesh_path;
      } else {
        mesh_path = "file://" + ament_index_cpp::get_package_share_directory(
          "morpheus_description") + "/" + mesh_path;
      }
    }

    auto scale_vec = this->get_parameter(scale_id).as_double_array();
    if (scale_vec.size() != 3) {
      RCLCPP_ERROR(this->get_logger(), "Expected 3 elements for %s", scale_id.c_str());
      return false;
    }
    scale = Eigen::Vector3d(scale_vec.data());

    auto pos_vec = this->get_parameter(position_id).as_double_array();
    if (pos_vec.size() != 3) {
      RCLCPP_ERROR(this->get_logger(), "Expected 3 elements for %s", position_id.c_str());
      return false;
    }
    position = Eigen::Vector3d(pos_vec.data());

    auto quat_vec = this->get_parameter(quaternion_id).as_double_array();
    if (quat_vec.size() != 4) {
      RCLCPP_ERROR(this->get_logger(), "Expected 4 elements for %s", quaternion_id.c_str());
      return false;
    }
    quaternion = Eigen::Map<const Eigen::Quaternion<double>, 0>(quat_vec.data());
    return true;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Failed reading preset '%s': %s", preset_name.c_str(),
      e.what());
    return false;
  }
}

bool SpawnerNode::spawn_from_preset(const std::string & preset_name)
{
  // Initialize variables to hold the retrieved params
  std::string mesh_path = "";
  Eigen::Vector3d scale, position;
  Eigen::Quaterniond quaternion;
  if (!SpawnerNode::get_params_from_preset(preset_name, mesh_path, scale, position, quaternion)) {
    return false;
  }

  // Create the collision object
  moveit_msgs::msg::CollisionObject collision_object = SpawnerNode::create(mesh_path, scale,
    position, quaternion);
  if (collision_object.meshes.empty() && collision_object.primitives.empty()) {
    return false;
  }

  // Save the object so the node has a persistent object to recall by index
  SpawnerNode::save(std::make_shared<moveit_msgs::msg::CollisionObject>(collision_object));

  // Spawn the created object
  SpawnerNode::spawn(static_cast<int>(attached_collision_object_vector_.size() - 1));
  return true;
}

// Define the callback for spawning whole collision object messages
void SpawnerNode::spawner_msg_subscription_callback(
  const moveit_msgs::msg::CollisionObject::SharedPtr msg)
{
  // Save the incoming collision object to attached_collision_object_vector_
  SpawnerNode::save(msg);

  // Spawn the received object
  SpawnerNode::spawn(static_cast<int>(attached_collision_object_vector_.size() - 1));
}

// Define the callback for spawning preset objects by name
void SpawnerNode::spawner_preset_subscription_callback(const std_msgs::msg::String::SharedPtr msg)
{
  SpawnerNode::spawn_from_preset(msg->data);
}

// Define the callback for processing whole attached collision object messages
void SpawnerNode::attacher_msg_subscription_callback(
  const moveit_msgs::msg::AttachedCollisionObject::SharedPtr msg)
{
  // Just publish the message
  SpawnerNode::publish(msg);
}

// Define the callback for attaching/detaching objects by index
void SpawnerNode::attacher_index_subscription_callback(
  const moveit_msgs::msg::CollisionObject::SharedPtr msg)
{
  int idx = -1;
  try {
    idx = std::stoi(msg->id);
  } catch (const std::exception & e) {
    RCLCPP_WARN(this->get_logger(), "Invalid object id '%s' in attacher_index_queue: %s",
      msg->id.c_str(), e.what());
    return;
  }

  // If req->operation == collision_object.ADD, then attach
  if (msg->operation == 0) {
    SpawnerNode::attach_fake(idx);
  }
  // If req->operation == collision_object.REMOVE, then detach
  else if (msg->operation == 1) {
    SpawnerNode::detach_fake(idx);
  }
}

// Define the service call function
bool SpawnerNode::spawner_msg_service_callback(
  std::shared_ptr<morpheus_msgs::srv::SpawnerMsgService::Request> req,
  std::shared_ptr<morpheus_msgs::srv::SpawnerMsgService::Response> res)
{
  // Save the incoming collision object to attached_collision_object_vector_
  SpawnerNode::save(std::make_shared<moveit_msgs::msg::CollisionObject>(req->data));

  // Spawn the created object
  SpawnerNode::spawn(static_cast<int>(attached_collision_object_vector_.size() - 1));

  // Return the processed attached collision object
  res->data = attached_collision_object_vector_.back();
  return true;
}

// Define the service call function
bool SpawnerNode::spawner_preset_service_callback(
  std::shared_ptr<morpheus_msgs::srv::SpawnerPresetService::Request> req,
  std::shared_ptr<morpheus_msgs::srv::SpawnerPresetService::Response> res)
{
  if (!SpawnerNode::spawn_from_preset(req->preset_name)) {
    return false;
  }

  // Return the processed attached collision object
  res->data = attached_collision_object_vector_.back();
  return true;
}

// Define the service call function
bool SpawnerNode::attacher_msg_service_callback(
  std::shared_ptr<morpheus_msgs::srv::AttacherMsgService::Request> req,
  std::shared_ptr<morpheus_msgs::srv::AttacherMsgService::Response> res)
{
  SpawnerNode::publish(std::make_shared<moveit_msgs::msg::AttachedCollisionObject>(req->data));
  res->data = req->data;
  return true;
}

// Define the service call function
bool SpawnerNode::attacher_index_service_callback(
  std::shared_ptr<morpheus_msgs::srv::AttacherIndexService::Request> req,
  std::shared_ptr<morpheus_msgs::srv::AttacherIndexService::Response> res)
{
  if (req->index < 0 ||
    static_cast<size_t>(req->index) >= attached_collision_object_vector_.size())
  {
    RCLCPP_WARN(this->get_logger(), "attacher_index: index %d out of range", req->index);
    return false;
  }
  // If req->operation == collision_object.ADD, then attach
  if (req->operation == 0) {
    SpawnerNode::attach_fake(req->index);
  }
  // If req->operation == collision_object.REMOVE, then detach
  else if (req->operation == 1) {
    SpawnerNode::detach_fake(req->index);
  }
  res->data = attached_collision_object_vector_[req->index];
  return true;
}
