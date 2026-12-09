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

#pragma once

#include <moveit/collision_detection/collision_detector_allocator.hpp>
#include <moveit/collision_distance_field/collision_env_distance_field.hpp>

namespace collision_detection
{

/** \brief Custom collision detector allocator for distance field-based collision detection with custom parameters */
class MorpheusCollisionDetectorAllocatorDistanceField   
  : public collision_detection::CollisionDetectorAllocatorTemplate<  
      collision_detection::CollisionEnvDistanceField,   
      MorpheusCollisionDetectorAllocatorDistanceField>  
{  
public:  
  static const std::string NAME;
  double size_x_;
  double size_y_;
  double size_z_;
  Eigen::Vector3d origin_;
  bool use_signed_distance_field_;
  double resolution_;
  double collision_tolerance_;
  double max_propagation_distance_;
  double padding_;
  double scale_;

  MorpheusCollisionDetectorAllocatorDistanceField(
    double size_x = 3.0,
    double size_y = 3.0,
    double size_z = 4.0,
    const Eigen::Vector3d& origin = Eigen::Vector3d(0, 0, 0),
    bool use_signed_distance_field = false,
    double resolution = 0.02,
    double collision_tolerance = 0.0,
    double max_propogation_distance = 1.0, 
    double padding = 0.0,
    double scale = 1.0)  
  {
    size_x_ = size_x;
    size_y_ = size_y;
    size_z_ = size_z;
    origin_ = origin;
    use_signed_distance_field_ = use_signed_distance_field;
    resolution_ = resolution;
    collision_tolerance_ = collision_tolerance;
    max_propagation_distance_ = max_propogation_distance;
    padding_ = padding;
    scale_ = scale;
  } 

  collision_detection::CollisionEnvPtr allocateEnv(  
    const moveit::core::RobotModelConstPtr& robot_model) const override  
  {  
    return std::make_shared<collision_detection::CollisionEnvDistanceField>(  
        robot_model,   
        std::map<std::string, std::vector<collision_detection::CollisionSphere>>(),  
        size_x_, size_y_, size_z_,  
        origin_,  
        use_signed_distance_field_,  
        resolution_,  
        collision_tolerance_,  
        max_propagation_distance_,
        padding_,
        scale_);  
  } 
  
  CollisionEnvPtr allocateEnv(
    const WorldPtr& world, 
    const moveit::core::RobotModelConstPtr& robot_model) const override
  {
    return std::make_shared<CollisionEnvDistanceField>(
      robot_model, 
      world,
      std::map<std::string, std::vector<collision_detection::CollisionSphere>>(),  
      size_x_, size_y_, size_z_,  
      origin_,  
      use_signed_distance_field_,  
      resolution_,  
      collision_tolerance_,  
      max_propagation_distance_,
      padding_,
      scale_);  
  }

  CollisionEnvPtr allocateEnv(
    const CollisionEnvConstPtr& orig, 
    const WorldPtr& world) const override
  {
    return std::make_shared<CollisionEnvDistanceField>(
      dynamic_cast<const CollisionEnvDistanceField&>(*orig), 
      world);
  }
};

inline const std::string collision_detection::MorpheusCollisionDetectorAllocatorDistanceField::NAME("DISTANCE_FIELD");
}  // namespace collision_detection