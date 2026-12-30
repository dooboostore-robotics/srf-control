#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/context.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/msgs/controller_manager_msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"

#include "srf_control/controllers/joint_trajectory_controller.hpp"
#include "test_framework.hpp"

namespace {

const std::vector<std::string>& arm_joints() {
  static const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4",
                                               "gripper_left_joint"};
  return joints;
}

class MockArmSystem final : public srf_engine::device::Control {
 public:
  MockArmSystem() {
    for (const auto& joint : arm_joints()) {
      state_[joint] = std::make_shared<srf_engine::device::StateInterface>(joint + "/position");
      command_[joint] = std::make_shared<srf_engine::device::CommandInterface>(joint + "/position");
    }
    wheel_left_ = std::make_shared<srf_engine::device::StateInterface>("wheel_left_joint/position");
    wheel_right_ = std::make_shared<srf_engine::device::StateInterface>("wheel_right_joint/position");
    wheel_left_velocity_ =
        std::make_shared<srf_engine::device::StateInterface>("wheel_left_joint/velocity");
    wheel_right_velocity_ =
        std::make_shared<srf_engine::device::StateInterface>("wheel_right_joint/velocity");
    wheel_left_command_ =
        std::make_shared<srf_engine::device::CommandInterface>("wheel_left_joint/velocity");
    wheel_right_command_ =
        std::make_shared<srf_engine::device::CommandInterface>("wheel_right_joint/velocity");
  }

  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> export_state_interfaces() override {
    std::vector<std::shared_ptr<srf_engine::device::StateInterface>> result;
    for (const auto& [joint, state] : state_) {
      (void)joint;
      result.push_back(state);
    }
    result.push_back(wheel_left_);
    result.push_back(wheel_right_);
    result.push_back(wheel_left_velocity_);
    result.push_back(wheel_right_velocity_);
    return result;
  }

  std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> export_command_interfaces() override {
    std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> result;
    for (const auto& [joint, command] : command_) {
      (void)joint;
      result.push_back(command);
    }
    result.push_back(wheel_left_command_);
    result.push_back(wheel_right_command_);
    return result;
  }

  bool read(double time, double period) override {
    (void)time;
    if (fail_read.load()) return false;
    left_angle_ += wheel_left_command_->get() * period;
    right_angle_ += wheel_right_command_->get() * period;
    // 실기 엔코더처럼 바퀴 위치가 제어 주기보다 드물게 바뀔 수 있다 (encoder_every 주기마다)
    if (++reads_ % encoder_every.load() == 0) {
      wheel_left_->set(left_angle_);
      wheel_right_->set(right_angle_);
    }
    wheel_left_velocity_->set(wheel_left_command_->get());
    wheel_right_velocity_->set(wheel_right_command_->get());
    for (const auto& [joint, command] : command_) {
      state_[joint]->set(command->get());
    }
    return true;
  }

  bool write(double time, double period) override {
    (void)time;
    (void)period;
    return true;
  }

  [[nodiscard]] double command(const std::string& joint) const {
    const auto it = command_.find(joint);
    return it == command_.end() ? 0.0 : it->second->get();
  }
  [[nodiscard]] double wheel_command(const std::string& joint) const {
    if (joint == "left") return wheel_left_command_->get();
    if (joint == "right") return wheel_right_command_->get();
    return 0.0;
  }

 private:
  std::map<std::string, std::shared_ptr<srf_engine::device::StateInterface>> state_;
  std::map<std::string, std::shared_ptr<srf_engine::device::CommandInterface>> command_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_left_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_right_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_left_velocity_;
  std::shared_ptr<srf_engine::device::StateInterface> wheel_right_velocity_;
  std::shared_ptr<srf_engine::device::CommandInterface> wheel_left_command_;
  std::shared_ptr<srf_engine::device::CommandInterface> wheel_right_command_;
  double left_angle_ = 0.0;
  double right_angle_ = 0.0;
  long reads_ = 0;

 public:
  std::atomic<int> encoder_every{1};
  std::atomic<bool> fail_read{false};  // 선이 빠진 장치

 private:
};

template <class Predicate>
bool wait_until(Predicate predicate, double seconds = 3.0) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                            std::chrono::duration<double>(seconds));
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

}  // namespace

SRF_TEST(control_manager_jsb_jtc_and_switch) {
  srf_engine::Context context;
  MockArmSystem* hardware = nullptr;
  srf_engine::device::ControlRegistry hardware_registry;
  hardware_registry.add("test/MockArmSystem", [&hardware] {
    auto system = std::make_unique<MockArmSystem>();
    hardware = system.get();
    return system;
  });

  srf_control::ControllerManagerNode manager(
      context, "controller_manager",
      {{"update_rate", 50.0},
       {"hardware.plugin", std::string("test/MockArmSystem")},
       {"controller_plugins",
        std::vector<std::string>{"joint_state_broadcaster", "joint_trajectory_controller",
                                 "diff_drive_controller", "arm_command_controller"}},
       {"joint_state_broadcaster.type",
        std::string("joint_state_broadcaster/JointStateBroadcaster")},
       {"joint_trajectory_controller.type",
        std::string("joint_trajectory_controller/JointTrajectoryController")},
       {"joint_trajectory_controller.joints",
        std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
       {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
       {"diff_drive_controller.wheel_separation", 0.2},
       {"diff_drive_controller.wheel_radius", 0.05},
       {"diff_drive_controller.cmd_vel_topic", std::string("cmd_vel")},
       {"diff_drive_controller.odom_topic", std::string("odom")},
       {"diff_drive_controller.publish_tf", false},
       {"arm_command_controller.type",
        std::string("forward_command_controller/ForwardCommandController")},
       {"arm_command_controller.joints",
        std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
       {"arm_command_controller.command_topic", std::string("arm_joint_command")},
       {"arm_command_controller.auto_activate", false}},
      hardware_registry);
  CHECK(hardware != nullptr);
  CHECK(manager.state_of("joint_state_broadcaster") ==
        srf_control::ControllerManagerNode::State::Active);
  CHECK(manager.state_of("joint_trajectory_controller") ==
        srf_control::ControllerManagerNode::State::Active);
  CHECK(manager.state_of("diff_drive_controller") ==
        srf_control::ControllerManagerNode::State::Active);
  CHECK(manager.state_of("arm_command_controller") ==
        srf_control::ControllerManagerNode::State::Inactive);

  srf_engine::Node monitor(context, "monitor");
  std::atomic<int> joint_states{0};
  monitor.subscribe<srf_engine::msgs::JointState>(
      "joint_states",
      [&](const srf_engine::msgs::JointState& message) { joint_states.store(static_cast<int>(message.name.size())); });
  CHECK(wait_until([&] { return joint_states.load() >= 6; }, 2.0));
  std::atomic<double> odom_x{0.0};  // 구독 콜백(실행기 스레드)이 쓰고 이 스레드가 읽는다
  monitor.subscribe<srf_engine::msgs::Odometry>(
      "odom", [&](const srf_engine::msgs::Odometry& message) { odom_x = message.pose.pose.position.x; });
  srf_engine::msgs::Twist drive;
  drive.linear.x = 0.2;
  monitor.publish("cmd_vel", drive, srf_engine::QOS_COMMAND);
  CHECK(wait_until(
      [&] {
        return std::abs(hardware->wheel_command("left") - 4.0) < 1e-6 &&
               std::abs(hardware->wheel_command("right") - 4.0) < 1e-6;
      },
      2.0));
  CHECK(wait_until([&] { return odom_x.load() > 0.01; }, 2.0));
  // 엔코더가 3 주기마다 바뀌어도 odom 속도는 실제 0.2 m/s 근처 (예전엔 0 과 0.6 을 오갔다 → EKF 가 거리를 잘못 셌다)
  hardware->encoder_every = 3;
  std::atomic<double> v_min{1e9}, v_max{-1e9};
  std::atomic<int> v_count{0};
  auto speed = monitor.subscribe<srf_engine::msgs::Odometry>("odom", [&](const srf_engine::msgs::Odometry& message) {
    const double v = message.twist.twist.linear.x;
    if (v_count.fetch_add(1) < 3) return;  // 바꾼 직후 몇 개는 건너뛴다
    if (v < v_min.load()) v_min = v;
    if (v > v_max.load()) v_max = v;
  });
  for (int i = 0; i < 16; ++i) {  // 명령 시간 제한에 걸려 멈추지 않게 계속 보낸다
    monitor.publish("cmd_vel", drive, srf_engine::QOS_COMMAND);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  CHECK(v_count.load() > 5);
  if (!(v_min.load() > 0.15 && v_max.load() < 0.25)) std::fprintf(stderr, "odom v %.3f..%.3f (%d)\n", v_min.load(), v_max.load(), v_count.load());
  CHECK(v_min.load() > 0.15 && v_max.load() < 0.25);
  hardware->encoder_every = 1;

  const auto list = context.services().call<srf_engine::msgs::controller_manager_msgs::ListControllersRequest,
                                             srf_engine::msgs::controller_manager_msgs::ListControllersResponse>(
      "controller_manager/list_controllers", {});
  CHECK_EQ(4u, list.name.size());
  CHECK_EQ(4u, list.type.size());
  CHECK_EQ(4u, list.state.size());

  // 등록된 내장 컨트롤러 타입이 모두 나오고 base class 가 한 칸씩 붙는다
  const auto types = context.services().call<srf_engine::msgs::controller_manager_msgs::ListControllerTypesRequest,
                                              srf_engine::msgs::controller_manager_msgs::ListControllerTypesResponse>(
      "controller_manager/list_controller_types", {});
  CHECK_EQ(types.types.size(), types.base_classes.size());
  for (const char* type : {"joint_state_broadcaster/JointStateBroadcaster",
                           "joint_trajectory_controller/JointTrajectoryController",
                           "forward_command_controller/ForwardCommandController",
                           "diff_drive_controller/DiffDriveController"}) {
    CHECK(std::find(types.types.begin(), types.types.end(), type) != types.types.end());
  }
  for (const auto& base : types.base_classes) CHECK_EQ(std::string("controller_interface::ControllerInterface"), base);

  srf_engine::ActionClient<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                              srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                              srf_engine::msgs::control::FollowJointTrajectoryResult>
      client(context, "joint_trajectory_controller/follow_joint_trajectory");
  srf_engine::msgs::control::FollowJointTrajectoryGoal goal;
  goal.trajectory.header.frame_id = "base_link";  // stamp 0: 여러 번 보낸다
  goal.trajectory.joint_names = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  for (int index = 0; index <= 4; ++index) {
    srf_engine::msgs::control::JointTrajectoryPoint point;
    const double t = static_cast<double>(index) / 4.0;
    point.positions = {0.4 * t, 0.2 * t, -0.2 * t, 0.1 * t, 0.0};
    point.time_from_start = 0.2 * t;
    goal.trajectory.points.push_back(point);
  }
  goal.goal_time_tolerance = 0.2;
  const auto handle = client.send_goal(goal);
  const auto result = handle->result(5.0);
  CHECK(result.status == srf_engine::GoalStatus::Succeeded);
  CHECK(result.result.has_value());
  CHECK_EQ(srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL,
           std::any_cast<srf_engine::msgs::control::FollowJointTrajectoryResult>(result.result).error_code);
  CHECK(wait_until([&] { return std::abs(hardware->command("joint1") - 0.4) < 1e-6; }, 2.0));

  // 첫 점이 0 초가 아닌 궤적: 그 전까지는 관절마다 자기 첫 점이다 (예전에는 1 번 관절의 점들을 관절 순서로 냈다 → joint2 가 0.35)
  {
    srf_engine::msgs::control::FollowJointTrajectoryGoal late;
    late.trajectory.header = srf_engine::msgs::Header{context.now(), "base_link"};
    late.trajectory.joint_names = goal.trajectory.joint_names;
    late.trajectory.points.resize(2);
    late.trajectory.points[0].positions = {0.3, -0.5, 0.2, 0.1, 0.0};
    late.trajectory.points[0].time_from_start = 0.4;
    late.trajectory.points[1].positions = {0.35, -0.5, 0.2, 0.1, 0.0};
    late.trajectory.points[1].time_from_start = 0.5;
    late.goal_time_tolerance = 0.2;
    const auto late_handle = client.send_goal(late);
    CHECK(!wait_until([&] { return std::abs(hardware->command("joint2") - 0.35) < 1e-6; }, 0.3));
    CHECK(late_handle->result(5.0).status == srf_engine::GoalStatus::Succeeded);
    CHECK(std::abs(hardware->command("joint2") + 0.5) < 1e-6);
  }

  // JTC가 command interface를 잡고 있는 동안 forward controller를 켜면 충돌한다.
  CHECK(!manager.switch_controller({"arm_command_controller"}, {}, 1));
  CHECK(manager.state_of("arm_command_controller") ==
        srf_control::ControllerManagerNode::State::Inactive);

  // JTC를 내리고 forward controller를 켜면 수동 토픽이 하드웨어로 간다. 가던 궤적도, 기다리던 궤적도 성공이 아니라 취소로 끝난다
  auto slow = goal;
  for (auto& point : slow.trajectory.points) point.positions[0] += 0.5, point.time_from_start *= 15.0;
  const auto running = client.send_goal(slow), waiting = client.send_goal(slow);
  CHECK(wait_until([&] { return hardware->command("joint1") > 0.52; }, 3.0));
  CHECK(manager.switch_controller({"arm_command_controller"}, {"joint_trajectory_controller"}, 1));
  for (const auto& stopped : {running, waiting}) {
    const auto cut = stopped->result(2.0);
    CHECK(cut.status == srf_engine::GoalStatus::Canceled);
    CHECK(cut.result.has_value());
    if (cut.result.has_value())
      CHECK_EQ(srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL,
               std::any_cast<srf_engine::msgs::control::FollowJointTrajectoryResult>(cut.result).error_code);
  }
  srf_engine::msgs::JointState command;
  command.name = {"joint1", "joint2", "joint3", "joint4"};
  command.position = {0.11, 0.22, 0.33, 0.44};
  monitor.publish("arm_joint_command", command);
  CHECK(wait_until([&] { return std::abs(hardware->command("joint1") - 0.11) < 1e-6; }, 2.0));
  CHECK(wait_until([&] { return std::abs(hardware->command("joint4") - 0.44) < 1e-6; }, 2.0));
  // 다시 켜면 새 궤적은 끝까지 간다
  CHECK(manager.switch_controller({"joint_trajectory_controller"}, {"arm_command_controller"}, 1));
  CHECK(client.send_goal(goal)->result(5.0).status == srf_engine::GoalStatus::Succeeded);

  // 하드웨어를 못 읽으면 (선이 빠졌다) 가던 궤적도 기다리던 궤적도 취소로 끝나고, 돌아와도 이어 가지 않는다
  const auto moving = client.send_goal(slow), queued = client.send_goal(slow);
  CHECK(wait_until([&] { return hardware->command("joint1") > 0.52; }, 3.0));
  hardware->fail_read = true;
  for (const auto& stopped : {moving, queued}) {
    const auto cut = stopped->result(1.0);
    CHECK(cut.status == srf_engine::GoalStatus::Canceled);
    CHECK(cut.result.has_value());
    if (cut.result.has_value())
      CHECK_EQ(srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL,
               std::any_cast<srf_engine::msgs::control::FollowJointTrajectoryResult>(cut.result).error_code);
  }
  CHECK(client.send_goal(goal)->result(1.0).status == srf_engine::GoalStatus::Rejected);  // 끊긴 동안의 새 궤적
  const double stopped_at = hardware->command("joint1");
  hardware->fail_read = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(std::abs(hardware->command("joint1") - stopped_at) < 1e-6);
  // 바퀴와 새 궤적은 사람 손 없이 바로 된다
  monitor.publish("cmd_vel", drive, srf_engine::QOS_COMMAND);
  CHECK(wait_until([&] { return std::abs(hardware->wheel_command("left") - 4.0) < 1e-6; }, 0.3));
  CHECK(client.send_goal(goal)->result(5.0).status == srf_engine::GoalStatus::Succeeded);
}

namespace {

using srf_engine::msgs::control::FollowJointTrajectoryGoal;
using srf_engine::msgs::control::FollowJointTrajectoryResult;
using TrajectoryClient = srf_engine::ActionClient<FollowJointTrajectoryGoal, srf_engine::msgs::control::FollowJointTrajectoryFeedback, FollowJointTrajectoryResult>;

// 사람 곁의 팔: 앱이 물려받아 바꾸는 것 전부
class CarefulController final : public srf_control::JointTrajectoryController {
 protected:
  std::string refusal(const FollowJointTrajectoryGoal& goal, const std::vector<double>& start) const override {
    std::this_thread::sleep_for(std::chrono::milliseconds(check_ms));
    starts_at = start.empty() ? -1.0 : start.at(0);
    if (throws) throw std::runtime_error("the check broke");
    return goal.trajectory.points.at(0).positions.at(0) > 0.9 ? "too far for " + joints().at(0) : std::string();
  }
  std::string stopped() const override { return halted ? "halted" : ""; }
  bool newest_only() const override { return true; }
  bool needs_sender() const override {
    if (const int ms = late_ms.exchange(0); ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    return true;
  }

 public:
  static inline std::atomic<bool> halted{false};
  static inline std::atomic<int> late_ms{0};         // 다음 목표 하나는 볼 차례까지 이만큼 늦는다
  static inline std::atomic<bool> throws{false};     // refusal() 이 던진다
  static inline std::atomic<int> check_ms{0};        // 충돌을 보는 데 걸리는 시간
  static inline std::atomic<double> starts_at{0.0};  // 마지막으로 본 길이 시작하는 자리. -1: 서 있는 팔
};

template <class Trajectory>
struct OneJoint {  // joint1 하나를 Trajectory 로 움직이는 App
  explicit OneJoint(srf_engine::Context::Options options = {}) : context(std::move(options)) {
    srf_engine::device::ControlRegistry hardware_registry;
    hardware_registry.add("test/MockArmSystem", [this] {
      auto system = std::make_unique<MockArmSystem>();
      hardware = system.get();
      return system;
    });
    auto controllers = srf_control::builtin_controllers();
    controllers.add("joint_trajectory_controller/JointTrajectoryController", [] { return std::make_unique<Trajectory>(); });
    manager = std::make_unique<srf_control::ControllerManagerNode>(context, "controller_manager",
                                                                   std::map<std::string, srf_engine::ParamValue>{{"update_rate", 100.0},
                                                                                                                 {"hardware.plugin", std::string("test/MockArmSystem")},
                                                                                                                 {"controller_plugins", std::vector<std::string>{"arm"}},
                                                                                                                 {"arm.type", std::string("joint_trajectory_controller/JointTrajectoryController")},
                                                                                                                 {"arm.joints", std::vector<std::string>{"joint1"}},
                                                                                                                 {"arm.goal_time_tolerance", 0.0}},
                                                                   hardware_registry, controllers);
  }
  double at() const { return hardware->command("joint1"); }
  srf_engine::Context context;
  MockArmSystem* hardware = nullptr;
  std::unique_ptr<srf_control::ControllerManagerNode> manager;
};

FollowJointTrajectoryGoal one_point(double to, double seconds, const char* joint = "joint1") {
  FollowJointTrajectoryGoal goal;
  goal.trajectory.joint_names = {joint};
  goal.trajectory.points.resize(1);
  goal.trajectory.points[0].positions = {to}, goal.trajectory.points[0].time_from_start = seconds;
  return goal;
}

std::string said(const srf_engine::ActionResult& outcome) {
  const auto* result = std::any_cast<FollowJointTrajectoryResult>(&outcome.result);
  return result == nullptr ? "no result" : std::to_string(result->error_code) + " " + result->error_string;
}

void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

}  // namespace

// 거절한 목표는 까닭과 함께 실패로 끝나고 (성공이 아니다) 관절에 아무 명령도 안 간다
SRF_TEST(joint_trajectory_controller_refuses_what_the_app_refuses) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  const auto refused = client.send_goal(one_point(1.0, 0.1))->result(5.0);
  CHECK(refused.status == srf_engine::GoalStatus::Aborted);
  CHECK_EQ(std::string("-6 too far for joint1"), said(refused));
  CHECK(client.send_goal(one_point(0.3, 0.1, "nobody"))->result(5.0).status == srf_engine::GoalStatus::Aborted);  // a joint that it does not have
  CHECK(arm.at() == 0.0);
  CHECK(client.send_goal(one_point(0.3, 0.1))->result(5.0).status == srf_engine::GoalStatus::Succeeded);
}

// 팔이 가던 중에 서면 (E-STOP, 토크가 풀렸다) 성공으로 끝나지 않고 거기 선다. 서 있는 동안 온 것도 안 간다
SRF_TEST(joint_trajectory_controller_ends_a_goal_that_the_arm_cannot_follow) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  const auto going = client.send_goal(one_point(0.8, 1.0));
  sleep_ms(300);
  CarefulController::halted = true;
  const auto outcome = going->result(0.5);
  const double there = arm.at();
  const auto refused = client.send_goal(one_point(0.5, 0.1))->result(1.0);
  sleep_ms(200);
  CarefulController::halted = false;
  CHECK(outcome.status == srf_engine::GoalStatus::Aborted && refused.status == srf_engine::GoalStatus::Aborted);
  CHECK(said(outcome) == "-1 halted" && said(refused) == "-1 halted");
  CHECK(there > 0.05 && there < 0.6 && arm.at() == there);
}

// 첫 점이 나중이면 그때까지 지금 자리에서 고르게 간다 (ros2_controllers 처럼): 바로 시키면 빠르기도 길도 부탁한 것이 아니다
SRF_TEST(joint_trajectory_controller_takes_its_time_to_the_first_point) {
  OneJoint<srf_control::JointTrajectoryController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  for (const double to : {0.8, 0.2}) {
    const double from = arm.at();
    const auto began = std::chrono::steady_clock::now();
    const auto handle = client.send_goal(one_point(to, 1.0));
    double most = 0.0;
    while (handle->status() == srf_engine::GoalStatus::Accepted) {
      const double t = std::min(1.0, std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count());
      most = std::max(most, std::abs(arm.at() - (from + (to - from) * t)));
      sleep_ms(5);
    }
    CHECK(most < 0.08);  // 0.1 s 늦은 만큼
    CHECK_NEAR(to, arm.at(), 1e-9);
  }
}

// 새 목표가 앞의 것을 대신한다: 줄을 서지 않고, 명령은 끊기지 않고 이어진다
SRF_TEST(joint_trajectory_controller_newest_goal_takes_over) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  std::vector<decltype(client.send_goal({}))> steps;
  double before = arm.at(), jump = 0.0;
  const auto watch = [&](int ms) {
    for (int i = 0; i < ms / 2; ++i, sleep_ms(2)) jump = std::max(jump, std::abs(arm.at() - before)), before = arm.at();
  };
  for (int i = 1; i <= 5; ++i) steps.push_back(client.send_goal(one_point(0.1 * i, 0.4))), watch(100);  // 0.25 rad/s 쯤씩, 걸음보다 자주
  CHECK(steps.back()->result(2.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK_NEAR(0.5, arm.at(), 1e-9);
  CHECK(jump < 0.03);
  for (std::size_t i = 0; i + 1 < steps.size(); ++i) {
    const auto old = steps[i]->result(1.0);
    CHECK(old.status == srf_engine::GoalStatus::Canceled);
    CHECK_EQ(std::string("-1 Current goal cancelled due to new incoming action."), said(old));
  }
  // 한꺼번에 쌓인 것은 맨 뒤 것만 간다. 멈추기는 모두에게 바로
  for (int i = 0; i < 4; ++i) steps.push_back(client.send_goal(one_point(0.5 - 0.1 * i, 2.0)));
  sleep_ms(200);
  const double moving = arm.at();
  CHECK(moving < 0.499);
  client.cancel_all_goals();
  sleep_ms(60);
  const double stopped = arm.at();
  sleep_ms(300);
  CHECK(arm.at() == stopped && std::abs(stopped - moving) < 0.03);
}

// 새 목표가 거절되면 앞의 길을 끝까지 간다 (ros2_controllers 는 받기 전에 거절해서 앞의 것이 그대로다)
SRF_TEST(joint_trajectory_controller_goes_on_when_the_new_goal_is_refused) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  const auto going = client.send_goal(one_point(0.5, 0.6));
  sleep_ms(200);
  CHECK(client.send_goal(one_point(1.0, 0.1))->result(1.0).status == srf_engine::GoalStatus::Aborted);
  CHECK(client.send_goal(one_point(0.3, 0.1, "nobody"))->result(1.0).status == srf_engine::GoalStatus::Aborted);
  CHECK(going->result(1.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK_NEAR(0.5, arm.at(), 1e-9);
}

// 새 길을 보는 동안에도 앞의 길을 간다: 목표가 쉼 없이 와도 가다 서다 하지 않고, 새 길은 본 그 자리에서 이어진다
SRF_TEST(joint_trajectory_controller_does_not_stop_to_check_the_next_goal) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  std::vector<decltype(client.send_goal({}))> steps;
  CarefulController::check_ms = 12;
  int still = 0, ticks = 0;
  double before = 0.0, jump = 0.0;
  for (int i = 0; i < 60; ++i) {  // 50 Hz 로 0.5 rad/s: 늘 0.2 s 앞을 시킨다
    steps.push_back(client.send_goal(one_point(0.01 * i + 0.1, 0.2)));
    for (int k = 0; k < 2; ++k, before = arm.at()) {
      sleep_ms(10);
      if (i > 10) ++ticks, still += arm.at() - before < 1e-4 ? 1 : 0;
      jump = std::max(jump, std::abs(arm.at() - before));
    }
  }
  CarefulController::check_ms = 0;
  CHECK(steps.back()->result(2.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK_NEAR(0.69, arm.at(), 1e-9);
  if (!(still < ticks / 5 && jump < 0.03)) std::fprintf(stderr, "still %d of %d, jump %.3f\n", still, ticks, jump);
  CHECK(still < ticks / 5 && jump < 0.03);  // 이 시계와 제어 루프가 어긋나 몇 번은 두 번 같은 것을 본다

  // 오래 걸려 때를 놓치면 더 뒤의 자리로 다시 본다
  CHECK(client.send_goal(one_point(0.0, 0.3))->result(2.0).status == srf_engine::GoalStatus::Succeeded);
  const auto first = client.send_goal(one_point(0.8, 1.6));  // 0.5 rad/s
  sleep_ms(200);
  CarefulController::check_ms = 60;
  const auto second = client.send_goal(one_point(0.0, 1.0));
  double top = 0.0;
  while (second->status() == srf_engine::GoalStatus::Accepted) top = std::max(top, arm.at()), sleep_ms(2);
  CarefulController::check_ms = 0;
  CHECK(first->result(1.0).status == srf_engine::GoalStatus::Canceled && second->status() == srf_engine::GoalStatus::Succeeded);
  if (!(std::abs(top - CarefulController::starts_at) < 0.011)) std::fprintf(stderr, "top %.3f, checked %.3f\n", top, CarefulController::starts_at.load());
  CHECK(std::abs(top - CarefulController::starts_at) < 0.011);  // 제어 주기 하나 (5 mrad) 와 재는 틈
}

// header.stamp: 그 시각에 떠난다. 그때까지 앞의 길을 가고, 지난 시각이면 이미 지난 점은 건너뛴다 (ros2_controllers)
SRF_TEST(joint_trajectory_controller_starts_at_the_stamp) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  const auto at = [&](FollowJointTrajectoryGoal goal, double when) {
    goal.trajectory.header.stamp = when;
    return goal;
  };
  // 서 있던 팔: 보는 시간이 걸려도 정한 때에 떠난다
  CarefulController::check_ms = 60;
  const double leaves = arm.context.now() + 0.4;
  const auto first = client.send_goal(at(one_point(0.8, 1.6), leaves));  // 0.5 rad/s
  while (arm.context.now() < leaves - 0.02) CHECK_NEAR(0.0, arm.at(), 1e-9), sleep_ms(5);
  sleep_ms(420);
  double t = arm.context.now() - leaves;
  CHECK(std::abs(arm.at() - 0.5 * t) < 0.04);
  // 가던 팔: 그때까지 앞의 길을 그대로 가다가 이어받는다
  const double turns = arm.context.now() + 0.4;
  const auto second = client.send_goal(at(one_point(0.0, 1.0), turns));
  while (arm.context.now() < turns - 0.03) t = arm.context.now() - leaves, CHECK(std::abs(arm.at() - 0.5 * t) < 0.04), sleep_ms(5);
  CHECK(second->result(3.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK(first->result(1.0).status == srf_engine::GoalStatus::Canceled);
  CHECK(std::abs(arm.context.now() - turns - 1.0) < 0.15);
  CHECK_NEAR(0.0, arm.at(), 1e-9);
  // 늦게 온 길: 지난 점 (0.9) 은 건너뛰고 남은 것만
  auto late = one_point(0.9, 0.2);
  late.trajectory.points.push_back({{0.1}, {}, {}, {}, 1.0});
  double top = 0.0;
  const double began = arm.context.now();
  const auto third = client.send_goal(at(late, began - 0.5));
  while (third->status() == srf_engine::GoalStatus::Accepted) top = std::max(top, arm.at()), sleep_ms(2);
  CHECK(third->status() == srf_engine::GoalStatus::Succeeded);
  CHECK(arm.context.now() - began < 0.7);
  CHECK_NEAR(0.1, top, 1e-9);
  // 가던 팔에 늦게 온 길: 있던 자리에서 튀지 않고 남은 점으로
  const auto before = client.send_goal(one_point(0.9, 1.6));  // 0.5 rad/s
  sleep_ms(200);
  auto turned = one_point(0.9, 0.2);
  turned.trajectory.points.push_back({{0.0}, {}, {}, {}, 1.2});
  double last = arm.at(), most = 0.0;
  const auto fourth = client.send_goal(at(turned, arm.context.now() - 0.3));
  while (fourth->status() == srf_engine::GoalStatus::Accepted) most = std::max(most, std::abs(arm.at() - last)), last = arm.at(), sleep_ms(2);
  CHECK(fourth->status() == srf_engine::GoalStatus::Succeeded && before->result(1.0).status == srf_engine::GoalStatus::Canceled);
  CHECK(most < 0.05);
  CHECK_NEAR(0.0, arm.at(), 1e-9);
  // 남은 첫 점이 코앞이면 거절: 0.4 rad 을 0.1 s 에 가야 한다
  CHECK_EQ(std::string("the trajectory came too late: the arm would have to hurry to its next point"), said(client.send_goal(at(one_point(0.4, 1.0), arm.context.now() - 0.9))->result(1.0)).substr(3));
  // 너무 먼 앞날
  CHECK_EQ(std::string("header.stamp is more than max_stamp_ahead in the future"), said(client.send_goal(at(one_point(0.4, 1.0), arm.context.now() + 60.0))->result(1.0)).substr(3));
  CHECK_NEAR(0.0, arm.at(), 1e-9);
  // 다 지난 길은 거절되고, 가던 길은 그대로 간다
  const auto going = client.send_goal(one_point(0.0, 0.8));
  sleep_ms(200);
  CHECK_EQ(std::string("-1 the trajectory ends in the past").substr(3), said(client.send_goal(at(one_point(0.3, 0.1), began))->result(1.0)).substr(3));
  CHECK(going->result(2.0).status == srf_engine::GoalStatus::Succeeded);
  // 떠나기 전에 취소하거나 멈추면 가지 않는다. 떠나기 전에 온 새 목표가 이긴다
  const auto never = client.send_goal(at(one_point(0.5, 0.2), arm.context.now() + 0.4));
  sleep_ms(150);
  never->cancel();
  CHECK(never->result(1.0).status == srf_engine::GoalStatus::Canceled);
  const auto halted = client.send_goal(at(one_point(0.5, 0.2), arm.context.now() + 0.4));
  sleep_ms(150);
  CarefulController::halted = true;
  CHECK(halted->result(1.0).status == srf_engine::GoalStatus::Aborted);
  CarefulController::halted = false;
  sleep_ms(400);
  CHECK_NEAR(0.0, arm.at(), 1e-9);
  const auto waits = client.send_goal(at(one_point(0.5, 0.2), arm.context.now() + 0.6));
  sleep_ms(150);
  CHECK(client.send_goal(one_point(-0.2, 0.2))->result(2.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK(waits->result(1.0).status == srf_engine::GoalStatus::Canceled);
  sleep_ms(500);
  CHECK_NEAR(-0.2, arm.at(), 1e-9);
  CarefulController::check_ms = 0;
}

// 새 길을 보는 동안 온 멈춤도 바로 듣는다. 보고 있던 길은 그 뒤에 가지 않는다
SRF_TEST(joint_trajectory_controller_hears_a_stop_while_it_checks) {
  using Status = srf_engine::GoalStatus;
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  const auto stopped_by = [&](const char* what, auto stop, auto after) {
    CHECK(client.send_goal(one_point(0.0, 0.1))->result(2.0).status == Status::Succeeded);
    const auto going = client.send_goal(one_point(0.8, 1.6));
    sleep_ms(200);
    CarefulController::check_ms = 300;
    const auto next = client.send_goal(one_point(-0.5, 0.2));
    sleep_ms(50);
    const double then = arm.at();
    stop(*next);
    sleep_ms(80);
    const double held = arm.at();
    sleep_ms(600);
    const bool ok = std::abs(held - then) < 0.05 && arm.at() == held && going->status() != Status::Succeeded && next->status() != Status::Succeeded && next->status() != Status::Accepted;
    if (!ok) std::fprintf(stderr, "%s: %.3f, held %.3f, later %.3f, %d %d\n", what, then, held, arm.at(), static_cast<int>(going->status()), static_cast<int>(next->status()));
    CHECK(ok);
    CarefulController::check_ms = 0;
    after();
    sleep_ms(100);
    CHECK(arm.at() == held);
  };
  const auto nothing = [] {};
  stopped_by("cancel all", [&](auto&) { client.cancel_all_goals(); }, nothing);
  stopped_by("cancel the new one", [](auto& next) { next.cancel(); }, nothing);
  stopped_by("halted", [](auto&) { CarefulController::halted = true; }, [] { CarefulController::halted = false; });
  stopped_by("halted for a moment", [](auto&) { CarefulController::halted = true, sleep_ms(50), CarefulController::halted = false; }, nothing);
  stopped_by("hardware", [&](auto&) { arm.hardware->fail_read = true; }, [&] { arm.hardware->fail_read = false; });
  stopped_by("hardware for a moment", [&](auto&) { arm.hardware->fail_read = true, sleep_ms(30), arm.hardware->fail_read = false; }, nothing);
  stopped_by("deactivated", [&](auto&) { CHECK(arm.manager->switch_controller({}, {"arm"}, 1)); }, [&] { CHECK(arm.manager->switch_controller({"arm"}, {}, 1)); });
}

// 무게로 처진 팔: 모터 하나가 잠깐 조용했다 돌아올 때 잰 자리를 쥐면 그때마다 한 번 더 처진다
SRF_TEST(joint_trajectory_controller_holds_what_the_app_holds_when_the_hardware_is_back) {
  class Sagging final : public srf_control::JointTrajectoryController {
    std::vector<double> held(const std::vector<double>& measured) const override { return {measured.at(0) + 0.1}; }
  };
  OneJoint<Sagging> arm;
  arm.hardware->fail_read = true;
  sleep_ms(100);
  const double before = arm.at();
  arm.hardware->fail_read = false;
  CHECK(wait_until([&] { return std::abs(arm.at() - before) > 0.05; }));  // 이 모의 팔은 명령한 자리로 바로 가므로 잰 자리 + 0.1 이 보인다
}

// 서 있는 팔: 보는 동안 잠깐 멈췄다 풀려도 그 길은 가지 않는다
SRF_TEST(joint_trajectory_controller_standing_forgets_the_goal_that_was_stopped) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  CarefulController::check_ms = 300;
  const auto next = client.send_goal(one_point(0.5, 0.2));
  sleep_ms(100);
  CarefulController::halted = true, sleep_ms(50), CarefulController::halted = false;
  const auto outcome = next->result(2.0);
  CHECK(outcome.status == srf_engine::GoalStatus::Aborted && said(outcome).rfind("-1 ", 0) == 0);  // INVALID_GOAL: 이 길이 틀린 것이 아니다
  CarefulController::check_ms = 0;
  sleep_ms(200);
  CHECK(arm.at() == 0.0);
}

// 앞의 길만 취소되면 팔은 서고, 보고 있던 새 길은 선 자리에서 간다
SRF_TEST(joint_trajectory_controller_canceling_the_old_goal_keeps_the_new_one) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  const auto going = client.send_goal(one_point(0.8, 1.6));
  sleep_ms(200);
  CarefulController::check_ms = 200;
  const auto next = client.send_goal(one_point(0.4, 0.3));
  sleep_ms(50);
  going->cancel();
  sleep_ms(80);
  const double held = arm.at();
  sleep_ms(50);
  CHECK(arm.at() == held && held < 0.2);
  CHECK(next->result(3.0).status == srf_engine::GoalStatus::Succeeded);
  CarefulController::check_ms = 0;
  CHECK(going->result(1.0).status == srf_engine::GoalStatus::Canceled);
  CHECK_NEAR(0.4, arm.at(), 1e-9);
}

// 새 길을 보다가 던져도 앞의 길은 그대로 가고, 여전히 멈출 수 있다
SRF_TEST(joint_trajectory_controller_goes_on_when_the_check_throws) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  const auto going = client.send_goal(one_point(0.8, 1.6));
  sleep_ms(100);
  CarefulController::throws = true;
  const auto broken = client.send_goal(one_point(-0.5, 0.2));
  CHECK(broken->result(1.0).status == srf_engine::GoalStatus::Aborted);
  CarefulController::throws = false;
  sleep_ms(200);
  CHECK(going->status() == srf_engine::GoalStatus::Accepted && arm.at() > 0.1);
  going->cancel();
  sleep_ms(80);
  const double held = arm.at();
  sleep_ms(200);
  CHECK(arm.at() == held && held < 0.3);
}

// 거의 같이 온 목표들: 늘 마지막으로 받은 것이 이긴다. 줄에서 기다리던 하나만 취소하면 그것만 안 간다
SRF_TEST(joint_trajectory_controller_the_last_goal_wins) {
  OneJoint<CarefulController> arm;
  TrajectoryClient client(arm.context, "arm/follow_joint_trajectory");
  CarefulController::late_ms = 100;
  const auto old = client.send_goal(one_point(-0.4, 0.02));
  sleep_ms(30);
  const auto last = client.send_goal(one_point(0.4, 0.02));  // 늦은 앞의 것보다 먼저 봐진다
  CHECK(last->result(2.0).status == srf_engine::GoalStatus::Succeeded && old->result(2.0).status == srf_engine::GoalStatus::Canceled);
  sleep_ms(100);
  CHECK_NEAR(0.4, arm.at(), 1e-9);
  CHECK(client.send_goal(one_point(0.0, 0.1))->result(2.0).status == srf_engine::GoalStatus::Succeeded);
  const auto first = client.send_goal(one_point(0.8, 1.6));
  sleep_ms(100);
  CarefulController::check_ms = 150;
  const auto looked_at = client.send_goal(one_point(0.5, 1.0));
  sleep_ms(30);
  const auto waiting = client.send_goal(one_point(-0.5, 0.2));
  waiting->cancel();
  CHECK(looked_at->result(3.0).status == srf_engine::GoalStatus::Succeeded && waiting->result(1.0).status == srf_engine::GoalStatus::Canceled);
  CHECK(first->result(1.0).status == srf_engine::GoalStatus::Canceled);
  CarefulController::check_ms = 0;
  CHECK_NEAR(0.5, arm.at(), 1e-9);
}

// 보낸 App 이 사라지면 세울 사람이 없다: 선다. 기본은 끝까지 간다
SRF_TEST(joint_trajectory_controller_stops_when_its_sender_is_gone) {
  const auto left_alone = [](auto& arm, bool then = false) {  // then: 새 길을 보고 있는 동안 사라진다
    srf_engine::Context::Options there;
    there.name = there.network.name = "sender";
    there.network.security = false, there.network.add_server("127.0.0.1", arm.context.peer_network()->port());
    {
      srf_engine::Context sender(there);
      TrajectoryClient client(sender, "arm/follow_joint_trajectory");
      CHECK(wait_until([&] { return !sender.services().owners("arm/follow_joint_trajectory/send_goal").empty(); }));
      CHECK(client.send_goal(one_point(0.8, 1.0))->accepted());
      sleep_ms(300);
      if (then) CHECK(client.send_goal(one_point(-0.5, 0.2))->accepted()), sleep_ms(30);
    }
    const double gone_at = arm.at();
    sleep_ms(1200);
    return std::pair(gone_at, arm.at());
  };
  srf_engine::Context::Options here;
  here.name = here.network.name = "arms", here.network.security = false, here.network.host = "127.0.0.1", here.network.port = 0;
  OneJoint<CarefulController> careful(here);
  const auto [gone, end] = left_alone(careful);
  CHECK(gone > 0.05 && gone < 0.6 && end < gone + 0.1);
  OneJoint<CarefulController> checking(here);
  CarefulController::check_ms = 400;  // 첫 길도 이만큼 늦게 떠난다
  const auto [left, last] = left_alone(checking, true);
  CarefulController::check_ms = 0;
  CHECK(last > left - 0.01 && last < left + 0.1);
  OneJoint<srf_control::JointTrajectoryController> plain(here);
  CHECK_NEAR(0.8, left_alone(plain).second, 1e-9);
}
