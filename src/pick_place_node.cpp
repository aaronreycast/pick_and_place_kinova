// Pick-and-place for Kinova Gen3 + Robotiq 2F-85 (ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic).
//
// Sequence: home -> open -> pre-grasp -> approach (Cartesian) -> grasp -> lift (Cartesian)
//           -> pre-place -> place (Cartesian) -> release -> retreat (Cartesian) -> home
//
// Interfaces:
//   MoveGroupInterface ("manipulator")   motion planning + execution (joint_trajectory_controller)
//   PlanningSceneInterface               object pose; attach/detach in the MoveIt scene
//   ParallelGripperCommand action        /robotiq_gripper_controller/gripper_cmd
//   /pick_place/attach, /pick_place/detach (std_msgs/Empty, bridged to gz)
//                                        Gazebo DetachableJoint: rigidly attaches the object to the
//                                        wrist, a workaround for the non-simulated mimic joints.
//
// The object is located from the planning scene, so the node can be re-run: it always moves the
// object to whichever of the two table targets (pick_xy / place_xy) it is not currently at.

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/parallel_gripper_command.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;
using GripperCommand = control_msgs::action::ParallelGripperCommand;
using moveit::planning_interface::MoveGroupInterface;

class PickPlace
{
public:
  explicit PickPlace(const rclcpp::Node::SharedPtr & node)
  : node_(node),
    log_(node->get_logger()),
    arm_group_(param<std::string>("arm_group", "manipulator")),
    arm_(node, arm_group_)
  {
    ee_link_ = param<std::string>("ee_link", "end_effector_link");
    object_id_ = param<std::string>("object_id", "pick_cylinder");
    pick_xy_ = param<std::vector<double>>("pick_xy", {0.50, 0.0});
    place_xy_ = param<std::vector<double>>("place_xy", {0.50, 0.25});
    grasp_ee_z_ = param<double>("grasp_ee_z", 0.18);
    place_ee_z_offset_ = param<double>("place_ee_z_offset", 0.003);
    approach_dist_ = param<double>("approach_dist", 0.12);
    grasp_yaw_ = param<double>("grasp_yaw", M_PI / 2.0);
    gripper_joint_ = param<std::string>("gripper_joint", "robotiq_85_left_knuckle_joint");
    gripper_open_ = param<double>("gripper_open", 0.0);
    gripper_close_ = param<double>("gripper_close", 0.35);
    gripper_effort_ = param<double>("gripper_effort", 50.0);
    // true: Gazebo DetachableJoint carries the object (sim workaround).
    // false: pure friction grasp, the closed fingers carry the object (dev_log #22).
    gazebo_attach_ = param<bool>("gazebo_attach", false);
    vel_scaling_ = param<double>("velocity_scaling", 0.3);
    acc_scaling_ = param<double>("accel_scaling", 0.3);
    cart_scaling_ = param<double>("cartesian_scaling", 0.15);
    use_pilz_ = param<bool>("use_pilz_ptp", true);

    gripper_client_ = rclcpp_action::create_client<GripperCommand>(
      node_, "/robotiq_gripper_controller/gripper_cmd");
    attach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/pick_place/attach", 10);
    detach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/pick_place/detach", 10);
    state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/pick_place/attach_state", 10,
      [this](const std_msgs::msg::String & msg) {
        RCLCPP_INFO(log_, "[gazebo] DetachableJoint state: %s", msg.data.c_str());
      });
    // Raw controller joint positions (not wrapped to [-pi, pi] like MoveIt's state), see unwind()
    js_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState & msg) {
        std::lock_guard<std::mutex> lock(js_mutex_);
        for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
          js_[msg.name[i]] = msg.position[i];
        }
      });

    arm_.setPoseReferenceFrame("world");
    arm_.setEndEffectorLink(ee_link_);
    arm_.setMaxVelocityScalingFactor(vel_scaling_);
    arm_.setMaxAccelerationScalingFactor(acc_scaling_);
    arm_.setPlanningTime(10.0);
    arm_.setNumPlanningAttempts(10);

    // Links allowed to touch the attached object: all gripper links + wrist
    touch_links_ =
      arm_.getRobotModel()->getJointModelGroup("gripper")->getLinkModelNamesWithCollisionGeometry();
    touch_links_.push_back("bracelet_link");
    touch_links_.push_back(ee_link_);
  }

  bool run()
  {
    // ---- Locate the object in the planning scene and choose the target ----
    auto poses = psi_.getObjectPoses({object_id_});
    if (poses.find(object_id_) == poses.end()) {
      RCLCPP_ERROR(log_, "Object '%s' not found in the planning scene", object_id_.c_str());
      return false;
    }
    const auto obj = poses[object_id_].position;
    const double d_pick = std::hypot(obj.x - pick_xy_[0], obj.y - pick_xy_[1]);
    const double d_place = std::hypot(obj.x - place_xy_[0], obj.y - place_xy_[1]);
    const std::vector<double> target = (d_pick <= d_place) ? place_xy_ : pick_xy_;
    RCLCPP_INFO(log_, "Object '%s' at (%.3f, %.3f, %.3f) -> place target (%.3f, %.3f)",
      object_id_.c_str(), obj.x, obj.y, obj.z, target[0], target[1]);

    const double pre_z = grasp_ee_z_ + approach_dist_;
    const double place_z = grasp_ee_z_ + place_ee_z_offset_;

    stage(1, "Home + open gripper");
    if (!moveNamed("Home")) {return false;}
    gripper(gripper_open_);
    if (gazebo_attach_) {gazebo(detach_pub_, "detach (ensure object is free)");}

    stage(2, "Pre-grasp (top-down, above object)");
    if (!moveToPose(topDown(obj.x, obj.y, pre_z))) {return false;}

    stage(3, "Approach (Cartesian, straight down)");
    if (!cartesian(0, 0, grasp_ee_z_ - pre_z)) {return false;}

    // Close first: both pads (mimic joints) centre the still-free object between them.
    // Attaching afterwards locks a balanced pose, so no finger pushes against the joint (dev_log #18).
    stage(4, gazebo_attach_ ? "Grasp: close gripper, then attach (Gazebo + MoveIt)"
                            : "Grasp: close gripper (friction grasp), attach in MoveIt");
    gripper(gripper_close_);
    std::this_thread::sleep_for(500ms);
    if (gazebo_attach_) {gazebo(attach_pub_, "attach");}
    arm_.attachObject(object_id_, ee_link_, touch_links_);
    std::this_thread::sleep_for(300ms);

    stage(5, "Lift (Cartesian, straight up)");
    if (!cartesian(0, 0, pre_z - grasp_ee_z_)) {return false;}

    stage(6, "Move to pre-place (Cartesian, horizontal)");
    if (!cartesian(target[0] - obj.x, target[1] - obj.y, 0.0)) {return false;}

    stage(7, "Place (Cartesian, straight down)");
    if (!cartesian(0, 0, place_z - pre_z)) {return false;}

    stage(8, gazebo_attach_ ? "Release: open gripper, detach (Gazebo + MoveIt)"
                            : "Release: open gripper, detach in MoveIt");
    gripper(gripper_open_);
    if (gazebo_attach_) {gazebo(detach_pub_, "detach");}
    arm_.detachObject(object_id_);
    std::this_thread::sleep_for(300ms);

    stage(9, "Retreat (Cartesian, straight up)");
    if (!cartesian(0, 0, pre_z - place_z)) {return false;}

    stage(10, "Return home");
    if (!moveNamed("Home")) {return false;}

    RCLCPP_INFO(log_, "===== Pick-and-place complete =====");
    return true;
  }

private:
  template<typename T>
  T param(const std::string & name, const T & default_value)
  {
    T value;
    if (!node_->get_parameter(name, value)) {value = default_value;}
    return value;
  }

  // Let the simulated arm settle after a trajectory so the next plan starts from a still state
  void settle() {std::this_thread::sleep_for(500ms);}

  void stage(int n, const std::string & text)
  {
    RCLCPP_INFO(log_, "===== [%d/10] %s =====", n, text.c_str());
  }

  geometry_msgs::msg::Pose topDown(double x, double y, double z) const
  {
    // end_effector_link z-axis pointing down (roll = pi); yaw sets the finger closing direction
    tf2::Quaternion q;
    q.setRPY(M_PI, 0.0, grasp_yaw_);
    geometry_msgs::msg::Pose p;
    p.position.x = x;
    p.position.y = y;
    p.position.z = z;
    p.orientation = tf2::toMsg(q);
    return p;
  }

  // Plan with Pilz PTP (predictable joint-space motion); fall back to OMPL if it fails.
  // Retries re-plan from the current state: execution is rejected if the robot has drifted
  // from the planned start state (allowed_start_tolerance), e.g. while still settling.
  bool planAndExecute()
  {
    for (int attempt = 1; attempt <= 3; ++attempt) {
      if (attempt > 1) {
        RCLCPP_WARN(log_, "Retrying (attempt %d/3)", attempt);
        std::this_thread::sleep_for(1s);
      }
      setWrappedStartState();
      MoveGroupInterface::Plan plan;
      bool ok = false;
      if (use_pilz_) {
        arm_.setPlanningPipelineId("pilz_industrial_motion_planner");
        arm_.setPlannerId("PTP");
        ok = static_cast<bool>(arm_.plan(plan));
        if (!ok) {RCLCPP_WARN(log_, "Pilz PTP failed, falling back to OMPL");}
      }
      if (!ok) {
        arm_.setPlanningPipelineId("ompl");
        arm_.setPlannerId("");
        ok = static_cast<bool>(arm_.plan(plan));
      }
      arm_.setStartStateToCurrentState();  // computeCartesianPath would reuse a fixed start state
      if (!ok) {
        RCLCPP_ERROR(log_, "Planning failed");
        continue;
      }
      unwind(plan.trajectory);
      if (static_cast<bool>(arm_.execute(plan))) {
        settle();
        return true;
      }
      RCLCPP_ERROR(log_, "Execution failed");
    }
    return false;
  }

  // Continuous joints (joint_1/3/5/7). joint_3 sits at +-pi: MoveIt wraps positions to [-pi, pi],
  // so a trajectory can start at -pi (or jump between +pi and -pi) while the Gazebo controller holds
  // +pi. The controller does not wrap and spins the forearm a full turn, sweeping the gripper
  // through the object (dev_log #27). Make every continuous joint continuous along the trajectory,
  // starting from the raw measured position.
  void unwind(moveit_msgs::msg::RobotTrajectory & traj)
  {
    auto & jt = traj.joint_trajectory;
    const auto model = arm_.getRobotModel();
    std::lock_guard<std::mutex> lock(js_mutex_);
    for (size_t j = 0; j < jt.joint_names.size(); ++j) {
      const auto * jm = model->getJointModel(jt.joint_names[j]);
      const auto * rj = dynamic_cast<const moveit::core::RevoluteJointModel *>(jm);
      if (!rj || !rj->isContinuous() || jt.points.empty()) {continue;}
      auto it = js_.find(jt.joint_names[j]);
      double prev = (it != js_.end()) ? it->second : jt.points.front().positions[j];
      for (auto & pt : jt.points) {
        double & q = pt.positions[j];
        q += 2.0 * M_PI * std::round((prev - q) / (2.0 * M_PI));
        prev = q;
      }
    }
  }

  // Planner start state with continuous joints inside [-pi, pi]: after unwind() the controller can
  // hold e.g. joint_3 = 3.15, which CheckStartStateBounds rejects. A small overshoot is clamped to
  // the same side (wrapping 3.15 to -3.13 makes Pilz plan a full turn back to Home's 3.14); a larger
  // one is wrapped (dev_log #27).
  void setWrappedStartState()
  {
    auto state = arm_.getCurrentState();
    for (const auto * jm : state->getJointModelGroup(arm_group_)->getActiveJointModels()) {
      const auto * rj = dynamic_cast<const moveit::core::RevoluteJointModel *>(jm);
      if (!rj || !rj->isContinuous()) {continue;}
      const double q = state->getVariablePosition(jm->getFirstVariableIndex());
      double w = std::remainder(q, 2.0 * M_PI);
      if (std::fabs(q) > M_PI && std::fabs(q) < M_PI + 0.05) {w = std::copysign(M_PI - 1e-6, q);}
      state->setVariablePosition(jm->getFirstVariableIndex(), w);
    }
    state->update();
    arm_.setStartState(*state);
  }

  bool moveNamed(const std::string & name)
  {
    arm_.setNamedTarget(name);
    return planAndExecute();
  }

  // Pose goal converted to a joint goal with IK seeded from the current state, so the arm keeps
  // its configuration (a plain pose goal lets IK pick any solution -> large joint-space swings).
  bool moveToPose(const geometry_msgs::msg::Pose & pose)
  {
    RCLCPP_INFO(log_, "Pose target ee (%.3f, %.3f, %.3f)", pose.position.x, pose.position.y,
      pose.position.z);
    setWrappedStartState();
    if (!arm_.setJointValueTarget(pose, ee_link_)) {
      RCLCPP_ERROR(log_, "No IK solution for the pose target");
      return false;
    }
    return planAndExecute();
  }

  // Straight-line motion of the end effector by (dx, dy, dz) metres, orientation kept; retried 3x.
  bool cartesian(double dx, double dy, double dz)
  {
    auto target = arm_.getCurrentPose(ee_link_).pose;
    target.position.x += dx;
    target.position.y += dy;
    target.position.z += dz;
    for (int attempt = 1; attempt <= 3; ++attempt) {
      if (attempt > 1) {
        RCLCPP_WARN(log_, "Retrying Cartesian move (attempt %d/3)", attempt);
        std::this_thread::sleep_for(1s);
      }
      std::vector<geometry_msgs::msg::Pose> waypoints{target};
      moveit_msgs::msg::RobotTrajectory traj;
      double fraction = arm_.computeCartesianPath(waypoints, 0.005, traj, true);
      if (fraction < 0.98) {
        RCLCPP_WARN(log_, "Cartesian path %.0f%% with collision checking; retrying without",
          fraction * 100.0);
        fraction = arm_.computeCartesianPath(waypoints, 0.005, traj, false);
      }
      RCLCPP_INFO(log_, "Cartesian (%.3f, %.3f, %.3f) m: %.0f%% of path computed", dx, dy, dz,
        fraction * 100.0);
      if (fraction < 0.98) {
        RCLCPP_ERROR(log_, "Cartesian path incomplete");
        continue;
      }
      // Slow, smooth time parameterization for the short vertical moves
      robot_trajectory::RobotTrajectory rt(arm_.getRobotModel(), arm_group_);
      rt.setRobotTrajectoryMsg(*arm_.getCurrentState(), traj);
      trajectory_processing::TimeOptimalTrajectoryGeneration totg;
      totg.computeTimeStamps(rt, cart_scaling_, cart_scaling_);
      rt.getRobotTrajectoryMsg(traj);
      unwind(traj);
      if (static_cast<bool>(arm_.execute(traj))) {
        settle();
        return true;
      }
      RCLCPP_ERROR(log_, "Cartesian execution failed");
    }
    return false;
  }

  // Gripper command; a stall on the object is acceptable, so only connection errors fail.
  bool gripper(double position)
  {
    if (!gripper_client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(log_, "Gripper action server not available");
      return false;
    }
    GripperCommand::Goal goal;
    goal.command.name = {gripper_joint_};
    goal.command.position = {position};
    goal.command.effort = {gripper_effort_};
    auto goal_future = gripper_client_->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready || !goal_future.get()) {
      RCLCPP_ERROR(log_, "Gripper goal rejected");
      return false;
    }
    auto result_future = gripper_client_->async_get_result(goal_future.get());
    if (result_future.wait_for(4s) != std::future_status::ready) {
      RCLCPP_WARN(log_, "Gripper result timeout (continuing)");
      return true;
    }
    const auto result = result_future.get().result;
    RCLCPP_INFO(log_, "Gripper -> %.2f: reached=%d stalled=%d position=%.3f", position,
      result->reached_goal, result->stalled,
      result->state.position.empty() ? -1.0 : result->state.position[0]);
    return true;
  }

  void gazebo(const rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr & pub, const char * what)
  {
    for (int i = 0; i < 30 && pub->get_subscription_count() == 0; ++i) {
      std::this_thread::sleep_for(100ms);
    }
    pub->publish(std_msgs::msg::Empty());
    RCLCPP_INFO(log_, "[gazebo] %s", what);
    std::this_thread::sleep_for(300ms);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  std::string arm_group_;
  MoveGroupInterface arm_;
  moveit::planning_interface::PlanningSceneInterface psi_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_client_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attach_pub_, detach_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  std::mutex js_mutex_;
  std::map<std::string, double> js_;
  std::vector<std::string> touch_links_;

  std::string ee_link_, object_id_, gripper_joint_;
  std::vector<double> pick_xy_, place_xy_;
  double grasp_ee_z_, place_ee_z_offset_, approach_dist_, grasp_yaw_;
  double gripper_open_, gripper_close_, gripper_effort_;
  bool gazebo_attach_;
  double vel_scaling_, acc_scaling_, cart_scaling_;
  bool use_pilz_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("pick_place_node", options);

  // MoveGroupInterface needs the node spinning (joint states, action feedback)
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});

  bool ok = false;
  {
    PickPlace pick_place(node);
    ok = pick_place.run();
  }

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
