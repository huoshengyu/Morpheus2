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

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "morpheus_spawner/spawner.hpp"

class SpawnerUnitTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(SpawnerUnitTest, UnknownPresetReturnsFalse)
{
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<SpawnerNode>(options);

  std::string mesh_path;
  Eigen::Vector3d scale;
  Eigen::Vector3d position;
  Eigen::Quaterniond quat;
  EXPECT_FALSE(node->get_params_from_preset("nonexistent", mesh_path, scale, position, quat));
  EXPECT_FALSE(node->spawn_from_preset("nonexistent"));
}

TEST_F(SpawnerUnitTest, LoadsValidDescriptionMeshAndRejectsMissingMesh)
{
  auto node = std::make_shared<SpawnerNode>();
  const std::string valid_mesh =
    "file://" + ament_index_cpp::get_package_share_directory("morpheus_description") +
    "/meshes/collision/teapot.obj";
  auto obj = node->create(
    valid_mesh,
    Eigen::Vector3d(0.0254, 0.0254, 0.0254),
    Eigen::Vector3d::Zero(),
    Eigen::Quaterniond::Identity());
  EXPECT_FALSE(obj.meshes.empty());
  ASSERT_EQ(obj.mesh_poses.size(), obj.meshes.size());
  EXPECT_DOUBLE_EQ(obj.mesh_poses[0].orientation.w, 1.0);

  auto missing_obj = node->create(
    "file:///nonexistent_mesh_path.obj",
    Eigen::Vector3d::Ones(),
    Eigen::Vector3d::Zero(),
    Eigen::Quaterniond::Identity());
  EXPECT_TRUE(missing_obj.meshes.empty());
}

TEST_F(SpawnerUnitTest, InvalidAttacherQueueIdDoesNotThrow)
{
  auto node = std::make_shared<SpawnerNode>();
  auto msg = std::make_shared<moveit_msgs::msg::CollisionObject>();
  msg->id = "not_an_integer";
  msg->operation = 0;
  EXPECT_NO_THROW(node->attacher_index_subscription_callback(msg));
}

TEST_F(SpawnerUnitTest, UninitializedCallbacksAreSafe)
{
  auto node = std::make_shared<SpawnerNode>();
  auto obj = std::make_shared<moveit_msgs::msg::CollisionObject>();
  auto attached = std::make_shared<moveit_msgs::msg::AttachedCollisionObject>();
  EXPECT_FALSE(node->isInitialized());
  EXPECT_NO_THROW(node->spawn(obj));
  EXPECT_NO_THROW(node->despawn(obj));
  EXPECT_NO_THROW(node->attach(attached, "tool0"));
  EXPECT_NO_THROW(node->detach(attached));
  EXPECT_NO_THROW(node->publish(obj));
  EXPECT_NO_THROW(node->publish(attached));
  EXPECT_NO_THROW(node->publish(obj, attached));
  EXPECT_NO_THROW(node->update());
}
