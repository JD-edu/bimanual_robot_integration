#include <array>
#include <cmath>
#include <string>
#include <vector>

#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace {
struct Desk {
  const char* name;
  double x;
  double y;
  double yaw;
};

moveit_msgs::msg::CollisionObject box(const Desk& desk, const std::string& part,
                                      double local_y, double z,
                                      const std::array<double, 3>& size) {
  moveit_msgs::msg::CollisionObject object;
  object.header.frame_id = "base_footprint";
  object.id = std::string(desk.name) + "_" + part;
  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
  primitive.dimensions.assign(size.begin(), size.end());
  geometry_msgs::msg::Pose pose;
  pose.position.x = desk.x - local_y * std::sin(desk.yaw);
  pose.position.y = desk.y + local_y * std::cos(desk.yaw);
  pose.position.z = z;
  pose.orientation.z = std::sin(desk.yaw / 2.0);
  pose.orientation.w = std::cos(desk.yaw / 2.0);
  object.primitives.push_back(primitive);
  object.primitive_poses.push_back(pose);
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  return object;
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // Unit 5 holds the mobile base at its Gazebo spawn pose (0, 0, 0).
  // These dimensions and poses mirror unit_1.sdf's desk collision geometry.
  const std::array<Desk, 3> desks{{
      {"desk_1", 1.7, 1.2, 0.0},
      {"desk_2", -1.7, 1.2, 1.57},
      {"desk_3", 1.4, -1.5, 0.5},
  }};
  std::vector<moveit_msgs::msg::CollisionObject> objects;
  for (const auto& desk : desks) {
    objects.push_back(box(desk, "top", 0.0, 0.72, {1.1, 0.7, 0.05}));
    objects.push_back(box(desk, "left_support", 0.26, 0.35,
                          {0.9, 0.06, 0.7}));
    objects.push_back(box(desk, "right_support", -0.26, 0.35,
                          {0.9, 0.06, 0.7}));
  }
  moveit::planning_interface::PlanningSceneInterface scene;
  const bool applied = scene.applyCollisionObjects(objects);
  if (applied) {
    RCLCPP_INFO(rclcpp::get_logger("so101_world_obstacles"),
                "Added %zu desk collision objects to MoveIt", objects.size());
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("so101_world_obstacles"),
                 "Could not add desk collision objects");
  }
  rclcpp::shutdown();
  return applied ? 0 : 1;
}
