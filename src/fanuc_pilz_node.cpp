// fanuc_pilz_node.cpp
//
// A minimal MoveIt + Pilz demo that moves a FANUC robot back and forth
// between two hardcoded poses using PTP and LIN planners.
//
// Requires: fanuc_hardware_interface, fanuc_moveit_config, MoveIt 2

#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>

using moveit::planning_interface::MoveGroupInterface;

// ---------------------------------------------------------------------------
// SimpleMotion node
// ---------------------------------------------------------------------------
// Architecture note:
//   MoveGroupInterface needs its own executor to service internal callbacks
//   (e.g. receiving the current robot state). We create a second "inner" node
//   for that purpose and spin it on a dedicated thread – the same pattern used
//   in the original moveit_control.cpp.
// ---------------------------------------------------------------------------
class SimpleMotion : public rclcpp::Node
{
public:
  SimpleMotion(const rclcpp::NodeOptions &options)
    : Node("fanuc_pilz", options),
      inner_node_(std::make_shared<rclcpp::Node>("fanuc_pilz_inner")),
      executor_(std::make_shared<rclcpp::executors::SingleThreadedExecutor>())
  {
    // --- Spin the inner node so MoveGroupInterface can receive callbacks ---
    executor_->add_node(inner_node_);
    executor_thread_ = std::thread([this]() { executor_->spin(); });

    // --- Create the MoveGroupInterface for the "manipulator" planning group ---
    // This is the main handle we use to command the robot through MoveIt.
    move_group_ = std::make_shared<MoveGroupInterface>(inner_node_, "manipulator");

    // --- Select the Pilz industrial motion planner ---
    // Pilz provides deterministic, industrial-style motions: PTP, LIN, CIRC.
    move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");

    // --- Define the two poses we'll move between ---

    // Pose A – "place" pose
    pose_a_.header.frame_id = "world";
    pose_a_.pose.position.x =  0.524;
    pose_a_.pose.position.y = -0.455;
    pose_a_.pose.position.z =  0.526;
    pose_a_.pose.orientation.x = -0.326;
    pose_a_.pose.orientation.y =  0.124;
    pose_a_.pose.orientation.z =  0.057;
    pose_a_.pose.orientation.w =  0.935;

    // Pose B – "debug pick" pose
    pose_b_.header.frame_id = "world";
    pose_b_.pose.position.x =  0.490;
    pose_b_.pose.position.y = -0.010;
    pose_b_.pose.position.z =  0.386;
    pose_b_.pose.orientation.x = -0.344;
    pose_b_.pose.orientation.y =  0.057;
    pose_b_.pose.orientation.z =  0.241;
    pose_b_.pose.orientation.w =  0.906;

    // --- Start the motion loop on a background thread ---
    motion_thread_ = std::thread([this]() { run_motion_loop(); });
  }

  ~SimpleMotion()
  {
    // Clean shutdown: stop the executor so the inner-node thread can join.
    executor_->cancel();
    if (executor_thread_.joinable()) executor_thread_.join();
    if (motion_thread_.joinable())   motion_thread_.join();
  }

private:
  // ---- MoveIt plumbing ----
  rclcpp::Node::SharedPtr inner_node_;
  rclcpp::Executor::SharedPtr executor_;
  std::thread executor_thread_;
  std::shared_ptr<MoveGroupInterface> move_group_;

  // ---- Poses ----
  geometry_msgs::msg::PoseStamped pose_a_;  // "place"
  geometry_msgs::msg::PoseStamped pose_b_;  // "debug pick"

  // ---- Motion thread ----
  std::thread motion_thread_;

  // Pilz planner types
  enum PlannerType { PTP = 0, LIN = 1, CIRC = 2 };

  // -----------------------------------------------------------------------
  // move_to_pose – plan and execute a move to the given target pose
  // -----------------------------------------------------------------------
  // Parameters:
  //   target   – desired end-effector pose (PoseStamped so it carries frame_id)
  //   planner  – PTP (joint-space), LIN (straight-line), or CIRC (arc)
  //   fast     – if true, use higher velocity/accel scaling (0.5 vs 0.25)
  //
  // Returns true if planning + execution succeeded.
  // -----------------------------------------------------------------------
  bool move_to_pose(const geometry_msgs::msg::PoseStamped &target, PlannerType planner, bool fast = false)
  {
    // Tolerances – how close we need to get to the target
    move_group_->setGoalPositionTolerance(0.05);      // metres
    move_group_->setGoalOrientationTolerance(0.02);    // radians

    // Planning budget
    move_group_->setPlanningTime(5.0);                 // seconds
    move_group_->setNumPlanningAttempts(10);

    // Velocity / acceleration scaling (fraction of joint limits)
    double scaling = fast ? 0.5 : 0.25;
    move_group_->setMaxVelocityScalingFactor(scaling);
    move_group_->setMaxAccelerationScalingFactor(scaling);

    // Reference frame for interpreting the target pose
    move_group_->setPoseReferenceFrame(target.header.frame_id);

    // Always plan from the robot's current state (not from some stale state)
    move_group_->setStartStateToCurrentState();

    // Select the Pilz planner type
    switch (planner)
    {
      case PTP:  move_group_->setPlannerId("PTP");  break;
      case LIN:  move_group_->setPlannerId("LIN");  break;
      case CIRC: move_group_->setPlannerId("CIRC"); break;
      default:
        RCLCPP_ERROR(this->get_logger(), "Invalid planner type: %d", planner);
        return false;
    }

    // Set the target pose
    move_group_->setPoseTarget(target.pose);

    // Plan the trajectory
    MoveGroupInterface::Plan plan;
    bool plan_ok = static_cast<bool>(move_group_->plan(plan));

    if (!plan_ok)
    {
      RCLCPP_ERROR(this->get_logger(), "Planning failed!");
      return false;
    }

    // Execute the planned trajectory on the robot
    move_group_->execute(plan);
    return true;
  }

  // -----------------------------------------------------------------------
  // run_motion_loop – continuously moves between pose_a_ and pose_b_
  // -----------------------------------------------------------------------
  void run_motion_loop()
  {
    // Give MoveIt / move_group a moment to fully initialise
    RCLCPP_INFO(this->get_logger(), "Waiting 2 seconds for MoveIt to initialise...");
    std::this_thread::sleep_for(std::chrono::seconds(2));

    RCLCPP_INFO(this->get_logger(), "Starting motion loop (Pose A <-> Pose B)");

    // First move: use PTP to get to Pose A from any starting position.
    // LIN requires a valid straight-line Cartesian path from the current pose,
    // which can fail if the robot starts far away (e.g. all-zeros in mock mode).
    if (!move_to_pose(pose_a_, PTP))
    {
      RCLCPP_ERROR(this->get_logger(), "Initial PTP move to Pose A failed, exiting.");
      return;
    }

    // Main loop: use LIN (straight-line) moves between the two nearby poses
    int cycle = 0;
    while (rclcpp::ok())
    {
      cycle++;
      RCLCPP_INFO(this->get_logger(), "=== Cycle %d: Moving to Pose B (debug pick) ===", cycle);
      if (!move_to_pose(pose_b_, LIN))
      {
        RCLCPP_WARN(this->get_logger(), "Move to Pose B failed, retrying...");
        continue;
      }

      RCLCPP_INFO(this->get_logger(), "=== Cycle %d: Moving to Pose A (place) ===", cycle);
      if (!move_to_pose(pose_a_, LIN))
      {
        RCLCPP_WARN(this->get_logger(), "Move to Pose A failed, retrying...");
        continue;
      }

      RCLCPP_INFO(this->get_logger(), "=== Cycle %d complete ===", cycle);
    }
  }
};

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<SimpleMotion>(options);

  // Spin the main node (keeps ROS callbacks alive)
  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
