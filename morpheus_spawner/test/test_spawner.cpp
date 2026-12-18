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


#include "morpheus_spawner/spawner.hpp"

int main(int argc, char ** argv)
{
  // Start ROS node
  rclcpp::init(argc, argv);
  auto spawner_node = std::make_shared<SpawnerNode>();
  spawner_node->initialize();
  //rclcpp::spin(spawner_node);
  //rclcpp::shutdown();
  //return 0;

  // Parse arguments
  std::vector<std::string> arguments(argv, argv + argc);
  std::string mesh_path;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d euler = Eigen::Vector3d::Zero();
  std::string mode = "none";
  for (std::size_t i = 0; i + 1 < arguments.size(); i++) {
    std::string s = arguments[i];
    if (s == "-mesh_path") {
      mesh_path = arguments[++i];
    } else if (s == "-x") {
      position[0] = std::stod(arguments[++i]);
    } else if (s == "-y") {
      position[1] = std::stod(arguments[++i]);
    } else if (s == "-z") {
      position[2] = std::stod(arguments[++i]);
    } else if (s == "-R") {
      euler[0] = std::stod(arguments[++i]);
    } else if (s == "-P") {
      euler[1] = std::stod(arguments[++i]);
    } else if (s == "-Y") {
      euler[2] = std::stod(arguments[++i]);
    } else if (s == "-mode") {
      mode = arguments[++i];
    }
  }

  Eigen::Quaterniond quaternion;
  quaternion = Eigen::AngleAxisd(euler[0], Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxisd(euler[1], Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(euler[2], Eigen::Vector3d::UnitZ());


  Eigen::Vector3d scale = {0.0254, 0.0254, 0.0254};

  if (mode == "spawn") {
    moveit_msgs::msg::CollisionObject collision_object = spawner_node->create(mesh_path, scale,
      position, quaternion);
    spawner_node->save(std::make_shared<moveit_msgs::msg::CollisionObject>(collision_object));
    spawner_node->spawn(static_cast<int>(spawner_node->attached_collision_object_vector_.size() -
      1));
  }
  if (mode == "despawn" && !spawner_node->attached_collision_object_vector_.empty()) {
    spawner_node->despawn(static_cast<int>(spawner_node->attached_collision_object_vector_.size() -
      1));
  }
  if (mode == "attach" && !spawner_node->attached_collision_object_vector_.empty()) {
    spawner_node->attach(static_cast<int>(spawner_node->attached_collision_object_vector_.size() -
      1));
  }
  if (mode == "detach" && !spawner_node->attached_collision_object_vector_.empty()) {
    spawner_node->detach(static_cast<int>(spawner_node->attached_collision_object_vector_.size() -
      1));
  }

  if (!spawner_node->move_group_interface_) {
    RCLCPP_ERROR(spawner_node->get_logger(), "MoveGroupInterface is not initialized.");
    rclcpp::shutdown();
    return 1;
  }

  moveit_msgs::msg::CollisionObject::SharedPtr sphere_object = std::make_shared<moveit_msgs::msg::CollisionObject>();
  sphere_object->header.frame_id = spawner_node->move_group_interface_->getPlanningFrame();
  sphere_object->id = "test_sphere";
  shape_msgs::msg::SolidPrimitive sphere_primitive;
  sphere_primitive.type = sphere_primitive.SPHERE;
  sphere_primitive.dimensions.resize(1);
  sphere_primitive.dimensions[0] = 0.2;
  sphere_object->primitives.resize(1);
  sphere_object->primitives[0] = sphere_primitive;
  sphere_object->pose.position.x = 0.0;
  sphere_object->pose.position.y = 0.85;
  sphere_object->pose.position.z = 0.95;
  sphere_object->pose.orientation.w = 1.0;
  sphere_object->operation = sphere_object->ADD;
  //spawner_node->save(sphere_object);
  //spawner_node->spawn(sphere_object);

  moveit_msgs::msg::CollisionObject::SharedPtr mesh_object = std::make_shared<moveit_msgs::msg::CollisionObject>();
  mesh_object->header.frame_id = spawner_node->move_group_interface_->getPlanningFrame();
  mesh_object->id = "test_mesh";
  std::string test_mesh_path = "file://" +
    ament_index_cpp::get_package_share_directory("morpheus_description") +
    "/meshes/collision/teapot.obj";
  const Eigen::Vector3d scale_eigen(0.05, 0.05, 0.05); // mm/inch
  shapes::Mesh * m = shapes::createMeshFromResource(test_mesh_path, scale_eigen);
  if (!m) {
    RCLCPP_ERROR(spawner_node->get_logger(), "Failed to load mesh: %s", test_mesh_path.c_str());
    rclcpp::shutdown();
    return 1;
  }
  shape_msgs::msg::Mesh mesh_msg;
  shapes::ShapeMsg shape_msg;
  shapes::constructMsgFromShape(m, shape_msg);
  delete m;
  mesh_msg = boost::get<shape_msgs::msg::Mesh>(shape_msg);

  mesh_object->meshes.resize(2);
  mesh_object->meshes[0] = mesh_msg;
  mesh_object->meshes[1] = mesh_msg;

  //mesh_object->primitives.resize(1);
  //mesh_object->primitives[0] = sphere_primitive;

  mesh_object->pose.position.x = 0.3;
  mesh_object->pose.position.y = 0.35;
  mesh_object->pose.position.z = 0.95;
  mesh_object->pose.orientation.w = 1.0;

  mesh_object->mesh_poses.resize(2);
  mesh_object->mesh_poses[0].position.z = 0.2;
  mesh_object->mesh_poses[0].orientation.w = 1;
  mesh_object->mesh_poses[1].position.z = -0.2;
  mesh_object->mesh_poses[1].orientation.w = 1;

  //mesh_object->primitive_poses.resize(1);
  //mesh_object->primitive_poses[0].position.z = -0.2;
  //mesh_object->primitive_poses[0].orientation.w = 1;

  mesh_object->operation = mesh_object->ADD;
  RCLCPP_INFO_STREAM(spawner_node->get_logger(), "Test spawning object");
  spawner_node->save(mesh_object);
  spawner_node->spawn(0);
  //spawner_node->attach(0);

  //RCLCPP_INFO_STREAM(spawner_node->get_logger(), "Spawner Node spinning");

  rclcpp::spin(spawner_node);
  rclcpp::shutdown();
  return 0;
}
