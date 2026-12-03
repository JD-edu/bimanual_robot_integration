#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {
constexpr const char* kArmGroup = "arm";
constexpr const char* kTip = "gripper_frame_link";

bool plan_and_run(moveit::planning_interface::MoveGroupInterface& arm,
                  const char* label) {
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const auto planned = arm.plan(plan);
  if (planned != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(rclcpp::get_logger("so101_plan_and_execute"),
                 "%s: planning failed", label);
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("so101_plan_and_execute"),
              "%s: plan has %zu points", label,
              plan.trajectory.joint_trajectory.points.size());
  const auto executed = arm.execute(plan);
  if (executed != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(rclcpp::get_logger("so101_plan_and_execute"),
                 "%s: execution failed", label);
    return false;
  }
  return true;
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("so101_plan_and_execute",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });
  int result = 1;
  try {
    moveit::planning_interface::MoveGroupInterface arm(node, kArmGroup);
    arm.setPoseReferenceFrame("base_footprint");
    arm.setEndEffectorLink(kTip);
    arm.setPlanningTime(10.0);
    arm.setNumPlanningAttempts(10);
    arm.setMaxVelocityScalingFactor(0.2);
    arm.setMaxAccelerationScalingFactor(0.2);

    // First verify joint-space planning and the existing trajectory action.
    arm.setStartStateToCurrentState();
    if (!arm.setNamedTarget("ready") || !plan_and_run(arm, "ready")) {
      throw std::runtime_error("ready pose failed");
    }

    // FK creates a known-reachable nearby target. The IK plugin then has to
    // recover a collision-free joint solution from its Cartesian position.
    auto state = arm.getCurrentState(10.0);
    if (!state) {
      throw std::runtime_error("joint state unavailable");
    }
    const auto* group = state->getJointModelGroup(kArmGroup);
    if (!group) {
      throw std::runtime_error("arm group unavailable");
    }
    state->setJointGroupPositions(group,
        std::vector<double>{0.10, -0.40, 0.72, -0.32, 0.0});
    state->update();
    const auto& target = state->getGlobalLinkTransform(kTip).translation();
    arm.setStartStateToCurrentState();
    if (!arm.setPositionTarget(target.x(), target.y(), target.z(), kTip) ||
        !plan_and_run(arm, "Cartesian position via IK")) {
      throw std::runtime_error("Cartesian target failed");
    }
    RCLCPP_INFO(node->get_logger(), "IK, planning, and execution succeeded");
    result = 0;
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
  }
  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return result;
}
