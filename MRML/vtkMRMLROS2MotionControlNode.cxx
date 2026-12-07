#include <vtkMRMLROS2MotionControlNode.h>

#include <vtkMRMLROS2NodeNode.h>
#include <vtkMRMLROS2NodeInternals.h>
#include <vtkMRMLROS2RobotNode.h>

#include <vtkMoveitMsgsRobotTrajectory.h>
#include <vtkROS2ToSlicer.h>
#include <vtkSlicerToROS2.h>

#include <vtkCollection.h>
#include <vtkMatrix4x4.h>
#include <vtkObjectFactory.h>
#include <vtkSmartPointer.h>

#include <vtkSlicerROS2Config.h>

#if SlicerROS2_LINK_MOVEIT
#include <moveit/move_group_interface/move_group_interface.hpp>
#else
#include <rclcpp_action/rclcpp_action.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#endif
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <sstream>
#include <thread>

// ── Internals ────────────────────────────────────────────────────────────────

struct vtkMRMLROS2MotionControlNodeInternals
{
  moveit_msgs::msg::RobotTrajectory CachedTrajectory;
  double LastCartesianPathFraction = 0.0;
};

// ── vtkStandardNewMacro ──────────────────────────────────────────────────────

vtkStandardNewMacro(vtkMRMLROS2MotionControlNode);

// ── Constructor / destructor ─────────────────────────────────────────────────

vtkMRMLROS2MotionControlNode::vtkMRMLROS2MotionControlNode()
  : mInternals(std::make_unique<vtkMRMLROS2MotionControlNodeInternals>())
{}

vtkMRMLROS2MotionControlNode::~vtkMRMLROS2MotionControlNode() = default;

// ── vtkMRMLNode boilerplate ──────────────────────────────────────────────────

vtkMRMLNode * vtkMRMLROS2MotionControlNode::CreateNodeInstance(void)
{
  return SelfType::New();
}

const char * vtkMRMLROS2MotionControlNode::GetNodeTagName(void)
{
  return "ROS2MotionControl";
}

void vtkMRMLROS2MotionControlNode::PrintSelf(std::ostream & os, vtkIndent indent)
{
  Superclass::PrintSelf(os, indent);
}

void vtkMRMLROS2MotionControlNode::ReadXMLAttributes(const char** atts)
{
  Superclass::ReadXMLAttributes(atts);
}

void vtkMRMLROS2MotionControlNode::WriteXML(std::ostream & of, int indent)
{
  Superclass::WriteXML(of, indent);
}

// ── Private helper ───────────────────────────────────────────────────────────

std::shared_ptr<rclcpp::Node> vtkMRMLROS2MotionControlNode::GetROSNodePointer()
{
  auto * nodeRef = vtkMRMLROS2NodeNode::SafeDownCast(GetNodeReference("node"));
  if (!nodeRef || !nodeRef->mInternals || !nodeRef->mInternals->mNodePointer) {
    vtkErrorMacro(<< "GetROSNodePointer: \"node\" reference is not set or not initialized");
    return nullptr;
  }
  return nodeRef->mInternals->mNodePointer;
}

// ── Planning / execution ─────────────────────────────────────────────────────

vtkMoveitMsgsRobotTrajectory* vtkMRMLROS2MotionControlNode::PlanMoveItTrajectory(
    const std::string & groupName,
    const std::vector<double> & goalJointValues,
    double velocityScaling,
    double accelerationScaling,
    double planningTimeSec)
{
  vtkMoveitMsgsRobotTrajectory* traj = vtkMoveitMsgsRobotTrajectory::New();

#if SlicerROS2_LINK_MOVEIT
  auto node = GetROSNodePointer();
  if (!node) { return traj; }

  if (groupName.empty()) {
    vtkErrorMacro(<< "PlanMoveItTrajectory: groupName is empty");
    return traj;
  }

  moveit::planning_interface::MoveGroupInterface moveGroup(node, groupName);

  const auto jointNames = moveGroup.getJointNames();
  if (jointNames.size() != goalJointValues.size()) {
    vtkErrorMacro(<< "PlanMoveItTrajectory: expected " << jointNames.size()
                  << " joint values for group '" << groupName
                  << "' but got " << goalJointValues.size());
    return traj;
  }

  const double velScale = std::clamp(velocityScaling,     0.0, 1.0);
  const double accScale = std::clamp(accelerationScaling, 0.0, 1.0);
  moveGroup.setMaxVelocityScalingFactor(velScale);
  moveGroup.setMaxAccelerationScalingFactor(accScale);
  moveGroup.setPlanningTime(planningTimeSec > 0.0 ? planningTimeSec : 5.0);
  moveGroup.setStartStateToCurrentState();

  std::map<std::string, double> targets;
  for (size_t i = 0; i < jointNames.size(); ++i) {
    targets[jointNames[i]] = goalJointValues[i];
  }
  moveGroup.setJointValueTarget(targets);

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  auto result = moveGroup.plan(plan);
  if (result == moveit::core::MoveItErrorCode::SUCCESS) {
    // Cache the ROS trajectory for ExecuteCachedMoveItTrajectory
    mInternals->CachedTrajectory = plan.trajectory;
    vtkROS2ToSlicer(plan.trajectory, vtkSmartPointer<vtkMoveitMsgsRobotTrajectory>(traj));
  } else {
    vtkErrorMacro(<< "PlanMoveItTrajectory: planning failed for group '" << groupName
                  << "' with MoveItErrorCode=" << result.val);
  }

  return traj;
#else
  auto * robotRef = vtkMRMLROS2RobotNode::SafeDownCast(GetNodeReference("robot"));
  if (!robotRef) {
    vtkErrorMacro(<< "PlanMoveItTrajectory: \"robot\" reference is not set; "
                  << "call SetRobotNodeID() or use PlanMoveItTrajectoryWithJointNames().");
    return traj;
  }
  const auto jointNames = robotRef->GetJoints();
  traj->Delete();
  return PlanMoveItTrajectoryWithJointNames(
      groupName, jointNames, goalJointValues,
      velocityScaling, accelerationScaling, planningTimeSec);
#endif
}

vtkMoveitMsgsRobotTrajectory* vtkMRMLROS2MotionControlNode::PlanMoveItTrajectoryWithJointNames(
    const std::string & groupName,
    const std::vector<std::string> & jointNames,
    const std::vector<double> & goalJointValues,
    double velocityScaling,
    double accelerationScaling,
    double planningTimeSec)
{
#if SlicerROS2_LINK_MOVEIT
  (void)jointNames;
  return PlanMoveItTrajectory(groupName, goalJointValues,
                              velocityScaling, accelerationScaling, planningTimeSec);
#else
  vtkMoveitMsgsRobotTrajectory* traj = vtkMoveitMsgsRobotTrajectory::New();
  auto node = GetROSNodePointer();
  if (!node) { return traj; }

  if (groupName.empty()) {
    vtkErrorMacro(<< "PlanMoveItTrajectory: groupName is empty");
    return traj;
  }
  if (jointNames.empty() || jointNames.size() != goalJointValues.size()) {
    vtkErrorMacro(<< "PlanMoveItTrajectory: expected " << jointNames.size()
                  << " joint values for group '" << groupName
                  << "' but got " << goalJointValues.size());
    return traj;
  }

  using MoveGroupAction = moveit_msgs::action::MoveGroup;
  auto client = rclcpp_action::create_client<MoveGroupAction>(node, "move_action");
  const double planSec = planningTimeSec > 0.0 ? planningTimeSec : 5.0;
  const auto waitTimeout = std::chrono::duration<double>(std::min(planSec, 5.0));
  if (!client->wait_for_action_server(waitTimeout)) {
    vtkErrorMacro(<< "PlanMoveItTrajectory: /move_action server is not available");
    return traj;
  }

  MoveGroupAction::Goal goal;
  goal.request.group_name = groupName;
  goal.request.num_planning_attempts = 1;
  goal.request.allowed_planning_time = planSec;
  goal.request.max_velocity_scaling_factor = std::clamp(velocityScaling, 0.0, 1.0);
  goal.request.max_acceleration_scaling_factor = std::clamp(accelerationScaling, 0.0, 1.0);
  goal.request.start_state.is_diff = true;

  moveit_msgs::msg::Constraints goalConstraints;
  goalConstraints.joint_constraints.reserve(jointNames.size());
  for (size_t i = 0; i < jointNames.size(); ++i) {
    moveit_msgs::msg::JointConstraint jc;
    jc.joint_name = jointNames[i];
    jc.position = goalJointValues[i];
    jc.tolerance_above = 1e-4;
    jc.tolerance_below = 1e-4;
    jc.weight = 1.0;
    goalConstraints.joint_constraints.push_back(jc);
  }
  goal.request.goal_constraints.push_back(goalConstraints);
  goal.planning_options.plan_only = true;
  goal.planning_options.planning_scene_diff.is_diff = true;
  goal.planning_options.planning_scene_diff.robot_state.is_diff = true;

  auto goalFuture = client->async_send_goal(goal);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(planSec + 5.0));
  while (goalFuture.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
    rclcpp::spin_some(node);
    if (std::chrono::steady_clock::now() > deadline) {
      vtkErrorMacro(<< "PlanMoveItTrajectory: timed out waiting for /move_action goal acceptance");
      return traj;
    }
  }

  auto goalHandle = goalFuture.get();
  if (!goalHandle) {
    vtkErrorMacro(<< "PlanMoveItTrajectory: /move_action goal was rejected");
    return traj;
  }

  auto resultFuture = client->async_get_result(goalHandle);
  while (resultFuture.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
    rclcpp::spin_some(node);
    if (std::chrono::steady_clock::now() > deadline) {
      vtkErrorMacro(<< "PlanMoveItTrajectory: timed out waiting for /move_action result");
      return traj;
    }
  }

  auto wrappedResult = resultFuture.get();
  if (wrappedResult.code == rclcpp_action::ResultCode::SUCCEEDED &&
      wrappedResult.result &&
      wrappedResult.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    mInternals->CachedTrajectory = wrappedResult.result->planned_trajectory;
    vtkROS2ToSlicer(wrappedResult.result->planned_trajectory,
                    vtkSmartPointer<vtkMoveitMsgsRobotTrajectory>(traj));
  } else {
    int32_t errVal = wrappedResult.result ? wrappedResult.result->error_code.val : -1;
    vtkErrorMacro(<< "PlanMoveItTrajectory: planning failed for group '" << groupName
                  << "' with MoveItErrorCode=" << errVal);
  }
  return traj;
#endif
}

vtkMoveitMsgsRobotTrajectory* vtkMRMLROS2MotionControlNode::PlanMoveItCartesianTrajectory(
    const std::string & groupName,
    vtkCollection* targetPoses,
    const std::vector<std::string> & startJointNames,
    const std::vector<double> & startJointValues,
    double eefStepMeters,
    double jumpThreshold,
    bool avoidCollisions,
    double velocityScaling,
    double accelerationScaling,
    double planningTimeSec,
    const std::string & linkName)
{
  vtkMoveitMsgsRobotTrajectory* traj = vtkMoveitMsgsRobotTrajectory::New();
  mInternals->LastCartesianPathFraction = 0.0;

  auto node = GetROSNodePointer();
  if (!node) { return traj; }

  if (groupName.empty()) {
    vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: groupName is empty");
    return traj;
  }

  if (!targetPoses || targetPoses->GetNumberOfItems() == 0) {
    vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: no target poses provided");
    return traj;
  }

  const double velScale = std::clamp(velocityScaling,     0.0, 1.0);
  const double accScale = std::clamp(accelerationScaling, 0.0, 1.0);
  if (!startJointNames.empty() || !startJointValues.empty()) {
    if (startJointNames.size() != startJointValues.size()) {
      vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: startJointNames has "
                    << startJointNames.size() << " entries but startJointValues has "
                    << startJointValues.size());
      return traj;
    }
  }

  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.reserve(targetPoses->GetNumberOfItems());
  for (int i = 0; i < targetPoses->GetNumberOfItems(); ++i) {
    vtkMatrix4x4* targetPose = vtkMatrix4x4::SafeDownCast(targetPoses->GetItemAsObject(i));
    if (!targetPose) {
      vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: item " << i
                    << " is not a vtkMatrix4x4");
      return traj;
    }

    geometry_msgs::msg::Pose pose;
    vtkSlicerToROS2(targetPose, pose, node);
    waypoints.push_back(pose);
  }

  auto request = std::make_shared<moveit_msgs::srv::GetCartesianPath::Request>();
  request->group_name = groupName;
  request->waypoints = waypoints;
  request->max_step = eefStepMeters > 0.0 ? eefStepMeters : 0.01;
  request->jump_threshold = jumpThreshold > 0.0 ? jumpThreshold : 0.0;
  request->avoid_collisions = avoidCollisions;
  request->max_velocity_scaling_factor = velScale > 0.0 ? velScale : 1.0;
  request->max_acceleration_scaling_factor = accScale > 0.0 ? accScale : 1.0;
  if (!linkName.empty()) {
    request->link_name = linkName;
  }

  if (!startJointValues.empty()) {
    request->start_state.joint_state.name = startJointNames;
    request->start_state.joint_state.position = startJointValues;
    request->start_state.is_diff = false;
  } else {
    request->start_state.is_diff = true;
  }

  auto client = node->create_client<moveit_msgs::srv::GetCartesianPath>("/compute_cartesian_path");
  const double timeoutSec = planningTimeSec > 0.0 ? planningTimeSec : 5.0;
  const auto timeout = std::chrono::duration<double>(timeoutSec);
  if (!client->wait_for_service(timeout)) {
    vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: /compute_cartesian_path service "
                  << "is not available after " << timeoutSec << " seconds");
    return traj;
  }

  auto future = client->async_send_request(request);
  const auto startTime = std::chrono::steady_clock::now();
  while (future.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
    rclcpp::spin_some(node);
    if (std::chrono::steady_clock::now() - startTime > timeout) {
      vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: /compute_cartesian_path "
                    << "request timed out after " << timeoutSec << " seconds");
      return traj;
    }
  }

  auto response = future.get();
  if (!response) {
    vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: /compute_cartesian_path "
                  << "returned a null response");
    return traj;
  }

  auto setFallbackTiming = [](moveit_msgs::msg::RobotTrajectory& trajectory) {
    constexpr double stepSec = 0.1;
    auto& points = trajectory.joint_trajectory.points;
    for (size_t i = 0; i < points.size(); ++i) {
      const double t = static_cast<double>(i) * stepSec;
      const int32_t sec = static_cast<int32_t>(t);
      points[i].time_from_start.sec = sec;
      points[i].time_from_start.nanosec = static_cast<uint32_t>((t - sec) * 1e9);
    }
  };

  mInternals->LastCartesianPathFraction = response->fraction;
  moveit_msgs::msg::RobotTrajectory rosTrajectory = response->solution;
  if (response->fraction <= 0.0 || rosTrajectory.joint_trajectory.points.empty()) {
    vtkErrorMacro(<< "PlanMoveItCartesianTrajectory: Cartesian planning failed for group '"
                  << groupName << "' with fraction=" << response->fraction
                  << " and MoveItErrorCode=" << response->error_code.val);
    return traj;
  }

  const auto& points = rosTrajectory.joint_trajectory.points;
  const bool allTimesZero = std::all_of(
    points.begin(), points.end(),
    [](const auto& point) {
      return point.time_from_start.sec == 0 && point.time_from_start.nanosec == 0;
    });
  if (allTimesZero && points.size() > 1) {
    setFallbackTiming(rosTrajectory);
  }

  mInternals->CachedTrajectory = rosTrajectory;
  vtkROS2ToSlicer(rosTrajectory, vtkSmartPointer<vtkMoveitMsgsRobotTrajectory>(traj));
  return traj;
}

double vtkMRMLROS2MotionControlNode::GetLastCartesianPathFraction() const
{
  return mInternals->LastCartesianPathFraction;
}

bool vtkMRMLROS2MotionControlNode::ExecuteMoveItTrajectory(
    const std::string & groupName,
    vtkMoveitMsgsRobotTrajectory* trajectory)
{
  auto node = GetROSNodePointer();
  if (!node) { return false; }

#if SlicerROS2_LINK_MOVEIT
  if (groupName.empty()) {
    vtkErrorMacro(<< "ExecuteMoveItTrajectory: groupName is empty");
    return false;
  }
  if (!trajectory) {
    vtkErrorMacro(<< "ExecuteMoveItTrajectory: trajectory is null");
    return false;
  }

  try {
    moveit_msgs::msg::RobotTrajectory ros_traj;
    vtkSlicerToROS2(trajectory, ros_traj, node);

    if (ros_traj.joint_trajectory.points.empty()) {
      vtkErrorMacro(<< "ExecuteMoveItTrajectory: trajectory is empty");
      return false;
    }

    moveit::planning_interface::MoveGroupInterface moveGroup(node, groupName);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory = ros_traj;

    auto result = moveGroup.execute(plan);
    if (result == moveit::core::MoveItErrorCode::SUCCESS) {
      vtkInfoMacro(<< "ExecuteMoveItTrajectory: success for group '" << groupName << "'");
      return true;
    }
    vtkErrorMacro(<< "ExecuteMoveItTrajectory: failed for group '" << groupName
                  << "' with MoveItErrorCode=" << result.val);
    return false;
  }
  catch (const std::exception & e) {
    vtkErrorMacro(<< "ExecuteMoveItTrajectory: exception - " << e.what());
    return false;
  }
#else
  (void)groupName;
  if (!trajectory) {
    vtkErrorMacro(<< "ExecuteMoveItTrajectory: trajectory is null");
    return false;
  }
  try {
    moveit_msgs::msg::RobotTrajectory ros_traj;
    vtkSlicerToROS2(trajectory, ros_traj, node);
    if (ros_traj.joint_trajectory.points.empty()) {
      vtkErrorMacro(<< "ExecuteMoveItTrajectory: trajectory is empty");
      return false;
    }

    using ExecAction = moveit_msgs::action::ExecuteTrajectory;
    auto client = rclcpp_action::create_client<ExecAction>(node, "execute_trajectory");
    if (!client->wait_for_action_server(std::chrono::seconds(5))) {
      vtkErrorMacro(<< "ExecuteMoveItTrajectory: /execute_trajectory server is not available");
      return false;
    }

    ExecAction::Goal goal;
    goal.trajectory = ros_traj;
    auto goalFuture = client->async_send_goal(goal);
    const auto acceptDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (goalFuture.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      rclcpp::spin_some(node);
      if (std::chrono::steady_clock::now() > acceptDeadline) {
        vtkErrorMacro(<< "ExecuteMoveItTrajectory: timed out waiting for goal acceptance");
        return false;
      }
    }

    auto goalHandle = goalFuture.get();
    if (!goalHandle) {
      vtkErrorMacro(<< "ExecuteMoveItTrajectory: /execute_trajectory goal was rejected");
      return false;
    }

    auto resultFuture = client->async_get_result(goalHandle);
    const auto execDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
    while (resultFuture.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
      rclcpp::spin_some(node);
      if (std::chrono::steady_clock::now() > execDeadline) {
        vtkErrorMacro(<< "ExecuteMoveItTrajectory: timed out waiting for execution result");
        return false;
      }
    }

    auto wrappedResult = resultFuture.get();
    if (wrappedResult.code == rclcpp_action::ResultCode::SUCCEEDED &&
        wrappedResult.result &&
        wrappedResult.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      return true;
    }
    int32_t errVal = wrappedResult.result ? wrappedResult.result->error_code.val : -1;
    vtkErrorMacro(<< "ExecuteMoveItTrajectory: failed with MoveItErrorCode=" << errVal);
    return false;
  }
  catch (const std::exception & e) {
    vtkErrorMacro(<< "ExecuteMoveItTrajectory: exception - " << e.what());
    return false;
  }
#endif
}

bool vtkMRMLROS2MotionControlNode::ExecuteCachedMoveItTrajectory(const std::string & groupName)
{
  if (mInternals->CachedTrajectory.joint_trajectory.points.empty()) {
    vtkErrorMacro(<< "ExecuteCachedMoveItTrajectory: no cached trajectory. "
                     "Call PlanMoveItTrajectory first.");
    return false;
  }

  vtkSmartPointer<vtkMoveitMsgsRobotTrajectory> vtk_traj =
    vtkSmartPointer<vtkMoveitMsgsRobotTrajectory>::New();
  vtkROS2ToSlicer(mInternals->CachedTrajectory, vtk_traj);
  return ExecuteMoveItTrajectoryAsync(groupName, vtk_traj.Get());
}

bool vtkMRMLROS2MotionControlNode::PlanAndExecuteMoveItTrajectory(
    const std::string & groupName,
    const std::vector<double> & goalJointValues,
    double velocityScaling,
    double accelerationScaling,
    double planningTimeSec)
{
  auto * trajectory = PlanMoveItTrajectory(groupName, goalJointValues,
                                            velocityScaling, accelerationScaling,
                                            planningTimeSec);
  auto node = GetROSNodePointer();
  if (!node) { trajectory->Delete(); return false; }

  moveit_msgs::msg::RobotTrajectory ros_traj;
  vtkSlicerToROS2(trajectory, ros_traj, node);

  if (ros_traj.joint_trajectory.points.empty()) {
    vtkErrorMacro(<< "PlanAndExecuteMoveItTrajectory: planning failed, cannot execute");
    trajectory->Delete();
    return false;
  }

  bool result = ExecuteMoveItTrajectory(groupName, trajectory);
  trajectory->Delete();
  return result;
}

bool vtkMRMLROS2MotionControlNode::ExecuteMoveItTrajectoryAsync(
    const std::string & groupName,
    vtkMoveitMsgsRobotTrajectory* trajectory)
{
  auto node = GetROSNodePointer();
  if (!node) { return false; }

  if (!trajectory) {
    vtkErrorMacro(<< "ExecuteMoveItTrajectoryAsync: trajectory is null");
    return false;
  }

  moveit_msgs::msg::RobotTrajectory ros_traj;
  vtkSlicerToROS2(trajectory, ros_traj, node);

  if (ros_traj.joint_trajectory.points.empty()) {
    vtkErrorMacro(<< "ExecuteMoveItTrajectoryAsync: trajectory is empty");
    return false;
  }

#if SlicerROS2_LINK_MOVEIT
  std::thread([node, groupName, ros_traj]() {
    try {
      moveit::planning_interface::MoveGroupInterface moveGroup(node, groupName);
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      plan.trajectory = ros_traj;
      moveGroup.execute(plan);
    }
    catch (const std::exception & e) {
      // Cannot call vtkErrorMacro from a detached thread safely
      (void)e;
    }
  }).detach();

  return true;
#else
  (void)groupName;
  auto context = node->get_node_base_interface()->get_context();
  std::thread([context, ros_traj]() {
    try {
      static std::atomic<uint64_t> execCounter{0};
      const auto id = execCounter.fetch_add(1);
      rclcpp::NodeOptions opts;
      opts.context(context);
      auto execNode = std::make_shared<rclcpp::Node>(
          "slicer_ros2_exec_traj_" + std::to_string(id), opts);

      using ExecAction = moveit_msgs::action::ExecuteTrajectory;
      auto client = rclcpp_action::create_client<ExecAction>(execNode, "execute_trajectory");
      if (!client->wait_for_action_server(std::chrono::seconds(5))) {
        return;
      }

      ExecAction::Goal goal;
      goal.trajectory = ros_traj;
      auto goalFuture = client->async_send_goal(goal);
      const auto acceptDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (goalFuture.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
        rclcpp::spin_some(execNode);
        if (std::chrono::steady_clock::now() > acceptDeadline) {
          return;
        }
      }

      auto goalHandle = goalFuture.get();
      if (!goalHandle) {
        return;
      }

      auto resultFuture = client->async_get_result(goalHandle);
      const auto execDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
      while (resultFuture.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready) {
        rclcpp::spin_some(execNode);
        if (std::chrono::steady_clock::now() > execDeadline) {
          return;
        }
      }
      (void)resultFuture.get();
    }
    catch (const std::exception & e) {
      (void)e;
    }
  }).detach();

  return true;
#endif
}
