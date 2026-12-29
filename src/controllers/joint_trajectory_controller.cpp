#include "srf_control/controllers/joint_trajectory_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"

namespace srf_control {

JointTrajectoryController::~JointTrajectoryController() {
  if (action_) {
    action_->shutdown();
  }
}

bool JointTrajectoryController::on_init(ControllerContext& context) {
  if (!Controller::on_init(context)) {
    return false;
  }
  joints_ = context.node->declare_parameter<std::vector<std::string>>(
      context.name + ".joints", std::vector<std::string>{}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  if (joints_.empty()) {
    context.node->logger().error("joint_trajectory_controller: %s.joints가 비어 있다",
                                 context.name.c_str());
    return false;
  }
  for (const auto& joint : joints_) {
    auto command = context.command(joint + "/position");
    auto state = context.state(joint + "/position");
    if (!command || !state) {
      context.node->logger().error("joint_trajectory_controller: %s/position 인터페이스가 없다",
                                   joint.c_str());
      return false;
    }
    commands_.push_back(std::move(command));
    states_.push_back(std::move(state));
  }
  action_name_ = context.node->declare_parameter<std::string>(context.name + ".action_name",
                                                              "follow_joint_trajectory", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  state_topic_ = context.node->declare_parameter<std::string>(context.name + ".state_topic",
                                                              context.name + "/state");
  command_topic_ = context.node->declare_parameter<std::string>(context.name + ".command_topic", "", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  context.node->switch_topic(state_topic_.value(), {.parameter = context.name + ".enable_state"});
  if (!command_topic_.value().empty()) context.node->switch_topic(command_topic_.value(), {.parameter = context.name + ".enable_command", .warning = "팔이 궤적을 따라가지 않는다"});
  goal_time_tolerance_ = context.node->declare_parameter<double>(
      context.name + ".goal_time_tolerance", 0.5, [](double value) { return value >= 0.0; });
  std::string action_name = action_name_.value();
  if (action_name.find('/') == std::string::npos) {
    action_name = context.name + "/" + action_name;
  }
  action_ = std::make_unique<srf_engine::ActionServer<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                                                      srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                                                      srf_engine::msgs::control::FollowJointTrajectoryResult>>(
      *context.node, action_name,
      [this](Handle& handle) { return execute(handle); },
      [this](const srf_engine::msgs::control::FollowJointTrajectoryGoal&) { return active_.load() && hardware_ok_.load(); });
  actual_.assign(joints_.size(), 0.0);
  desired_.assign(joints_.size(), 0.0);
  return true;
}

bool JointTrajectoryController::on_configure() {
  actual_.assign(joints_.size(), 0.0);
  return true;
}

bool JointTrajectoryController::on_activate() {
  hardware_ok_.store(context().hardware->read_ok());
  active_.store(true);
  apply_hold();
  return true;
}

bool JointTrajectoryController::on_deactivate() {
  active_.store(false);
  running_.store(false);  // done_ 은 그대로: execute() 가 다 간 것과 구별한다
  apply_hold();
  return true;
}

bool JointTrajectoryController::on_cleanup() {
  if (action_) {
    action_->shutdown();
    action_.reset();
  }
  return true;
}

std::vector<std::string> JointTrajectoryController::command_interface_names() const {
  std::vector<std::string> names;
  if (!command_topic_.value().empty()) return names;  // 토픽으로 낸다 — 인터페이스는 forward controller 가 쥔다
  names.reserve(joints_.size());
  for (const auto& joint : joints_) {
    names.push_back(joint + "/position");
  }
  return names;
}

void JointTrajectoryController::apply_hold() {
  std::lock_guard<std::mutex> lock(mutex_);
  running_.store(false);  // hold_ 와 한 번에: 사이에 update() 가 끼면 옛 hold_ 를 쓴다. done_ 은 그대로: execute() 가 다 간 것과 구별한다
  std::vector<double> measured;
  for (const auto& state : states_) measured.push_back(state->get());
  hold_ = held(measured);
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    if (hardware_ok_.load() && command_topic_.value().empty()) commands_[i]->set(hold_[i]);  // 못 읽는 동안의 상태 (켠 직후의 0 …) 는 명령이 아니다
  }
}

void JointTrajectoryController::write_command(double time, const std::vector<double>& values) {
  if (command_topic_.value().empty()) {
    for (std::size_t i = 0; i < commands_.size() && i < values.size(); ++i) commands_[i]->set(values[i]);
    return;
  }
  srf_engine::msgs::JointState message;
  message.header.stamp = time;
  message.name = joints_;
  message.position.assign(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(std::min(values.size(), joints_.size())));
  context().node->publish(command_topic_.value(), std::move(message), srf_engine::QOS_COMMAND);
}

bool JointTrajectoryController::set_trajectory(
    const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal, std::string& error) {
  const auto& message = goal.trajectory;
  if (message.points.empty() || message.joint_names.empty()) {
    error = "빈 궤적";
    return false;
  }
  std::vector<std::size_t> source_index;
  source_index.reserve(joints_.size());
  for (const auto& joint : joints_) {
    const auto found = std::find(message.joint_names.begin(), message.joint_names.end(), joint);
    if (found == message.joint_names.end()) {
      error = "관절이 궤적에 없다: " + joint;
      return false;
    }
    source_index.push_back(static_cast<std::size_t>(std::distance(message.joint_names.begin(), found)));
  }
  Trajectory trajectory;
  trajectory.times.reserve(message.points.size());
  trajectory.positions.assign(joints_.size(), {});
  double previous = 0.0;
  for (const auto& point : message.points) {
    if (point.positions.size() != message.joint_names.size()) {
      error = "JointTrajectoryPoint.positions 크기가 joint_names와 다르다";
      return false;
    }
    if (point.time_from_start < previous - 1e-9) {
      error = "time_from_start가 뒤로 간다";
      return false;
    }
    previous = point.time_from_start;
    trajectory.times.push_back(point.time_from_start);
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      trajectory.positions[i].push_back(point.positions[source_index[i]]);
    }
  }
  trajectory.duration = trajectory.times.empty() ? 0.0 : trajectory.times.back();
  std::lock_guard<std::mutex> lock(mutex_);
  if (trajectory.times.front() > 0.0) {  // 첫 점까지도 길이다: 지금 자리에서 고르게
    const auto from = held(actual_);
    trajectory.times.insert(trajectory.times.begin(), 0.0);
    for (std::size_t i = 0; i < joints_.size(); ++i) trajectory.positions[i].insert(trajectory.positions[i].begin(), from[i]);
  }
  trajectory_ = std::move(trajectory);
  start_time_ = context().node->now();
  done_.store(false);
  progress_.store(0.0);
  return true;
}

std::vector<double> JointTrajectoryController::sample(double elapsed) const {
  std::vector<double> position = actual_;
  if (trajectory_.positions.empty() || trajectory_.times.empty()) {
    return position;
  }
  const auto& times = trajectory_.times;
  if (elapsed <= times.front()) {  // positions 는 [관절][점] 이다: 관절마다 첫 점
    std::vector<double> first;
    first.reserve(trajectory_.positions.size());
    for (const auto& joint : trajectory_.positions) {
      first.push_back(joint.front());
    }
    return first;
  }
  if (elapsed >= times.back()) {
    std::vector<double> last;
    last.reserve(trajectory_.positions.size());
    for (const auto& joint : trajectory_.positions) {
      last.push_back(joint.back());
    }
    return last;
  }
  std::size_t index = 0;
  while (index + 1 < times.size() && times[index + 1] <= elapsed) {
    ++index;
  }
  const double segment = times[index + 1] - times[index];
  const double ratio = segment > 1e-9 ? std::clamp((elapsed - times[index]) / segment, 0.0, 1.0) : 1.0;
  std::vector<double> result;
  result.reserve(trajectory_.positions.size());
  for (const auto& joint : trajectory_.positions) {
    result.push_back(joint[index] + (joint[index + 1] - joint[index]) * ratio);
  }
  return result;
}

void JointTrajectoryController::update(double time, double period) {
  (void)period;
  std::vector<double> desired;
  bool finished = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < states_.size(); ++i) {
      actual_[i] = states_[i]->get();
    }
    if (!active_.load()) {
      publish_state(time, desired_, actual_, false);
      return;
    }
    // 장치를 못 읽는 동안 (켠 직후 · 끊겼을 때) 과 읽기 시작한 첫 번: 가던 궤적을 버리고 (execute() 가 취소로 끝낸다) 지금 자세를 쥔다. 이어 가면 그새 처지거나 옮겨진 팔이 튄다.
    //   ros2_control 은 컨트롤러를 끄고 사람이 다시 켠다 — 여기서는 켜 둔다: 새 목표는 돌아오면 바로 받는다
    const bool ok = context().hardware->read_ok();
    if (!ok || !hardware_ok_.load()) {
      if (running_.exchange(false)) context().node->logger().warn("joint_trajectory_controller: 하드웨어가 끊겨 가던 궤적을 취소한다");
      hold_ = held(actual_);
    }
    hardware_ok_.store(ok);
    if (!running_.load()) {
      // 궤적이 없을 때는 hold_ 위치를 유지한다. 측정값(actual)을 계속 목표로 넣으면
      // 중력으로 처진 위치가 곧 새 목표가 되어 조금씩 내려앉는다(래칫).
      // hold_는 활성화/취소 시 현재 위치, 궤적 완료 시 마지막 궤적 목표로 갱신된다.
      if (hold_.size() != commands_.size()) {
        hold_.assign(actual_.begin(), actual_.begin() + static_cast<std::ptrdiff_t>(
                                                      std::min(actual_.size(), commands_.size())));
      }
      // 토픽 모드는 궤적이 없을 때 아무것도 안 낸다 — forward controller 가 마지막 명령을 쥐고, 다른 mux 입력 (손 조작) 을 덮지 않는다
      if (ok && command_topic_.value().empty()) write_command(time, hold_);
      desired_ = hold_;
      publish_state(time, desired_, actual_, false);
      return;
    }
    const double elapsed = time - start_time_;
    desired = sample(elapsed);
    desired_ = desired;
    write_command(time, desired);
    progress_.store(trajectory_.duration > 1e-9 ? std::clamp(elapsed / trajectory_.duration, 0.0, 1.0)
                                                : 1.0);
    finished = elapsed >= trajectory_.duration + goal_time_tolerance_.value();
    if (finished) {
      done_.store(true);  // running_ 보다 먼저 (execute() 는 running_ 을 먼저 읽는다)
      running_.store(false);
      // 완료 후에는 "궤적의 마지막 목표"를 유지한다 (측정값 아님).
      hold_.resize(commands_.size());
      for (std::size_t i = 0; i < hold_.size() && i < trajectory_.positions.size(); ++i) {
        if (!trajectory_.positions[i].empty()) {
          hold_[i] = trajectory_.positions[i].back();
        }
      }
    }
  }
  publish_state(time, desired, actual_, finished);
}

void JointTrajectoryController::publish_state(double time, const std::vector<double>& desired,
                                              const std::vector<double>& actual, bool force) {
  if (!force && time - last_state_time_ < 0.1) {
    return;
  }
  last_state_time_ = time;
  if (!context().node->publishes(state_topic_.value())) return;
  srf_engine::msgs::control::JointTrajectoryControllerState message;
  message.header.stamp = time;
  message.header.frame_id.clear();
  message.joint_names = joints_;
  message.desired.positions = desired;
  message.actual.positions = actual;
  message.error.positions.resize(joints_.size());
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double target = i < desired.size() ? desired[i] : (i < actual.size() ? actual[i] : 0.0);
    const double current = i < actual.size() ? actual[i] : 0.0;
    message.error.positions[i] = target - current;
  }
  context().node->publish(state_topic_.value(), std::move(message), srf_engine::QOS_DEFAULT);
}

srf_engine::msgs::control::FollowJointTrajectoryResult JointTrajectoryController::replaced(Handle& handle) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_.exchange(false)) hold_ = desired_;  // 잰 자리가 아니라 명령한 자리에서 이어 간다: 걸음 사이가 안 끊긴다
  }
  handle.request_cancel();
  srf_engine::msgs::control::FollowJointTrajectoryResult result;
  result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL;
  result.error_string = "Current goal cancelled due to new incoming action.";  // ros2_controllers 와 같다
  return result;
}

srf_engine::msgs::control::FollowJointTrajectoryResult JointTrajectoryController::execute(Handle& handle) {
  if (newest_only() && action_->pending() > 0) return replaced(handle);
  // shortcut: 목표가 온 뒤 여기까지의 짧은 틈에 끊긴 것은 모른다. 엔진이 연결된 App 을 물어볼 길을 내면 여기서 한 번 묻는다
  const auto gone = std::make_shared<std::atomic<bool>>(false);  // 끊김 알림이 이 함수보다 늦게 돌아도 된다
  std::shared_ptr<const srf_engine::detail::OriginGone> watching;
  if (needs_sender() && handle.origin() != 0) watching = context().node->context().topics().on_origin_gone([gone, sender = handle.origin()](std::uint64_t app) {
    if (app == sender) gone->store(true);
  });
  srf_engine::msgs::control::FollowJointTrajectoryResult result;
  std::string error = stopped();
  const bool standing = !error.empty();
  if (!standing) error = refusal(handle.goal());
  if (!error.empty()) {  // 코드가 다르다: 팔이 서 있는 것과, 이 궤적만 안 되는 것
    result.error_code = standing ? srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL : srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_TRAJECTORY;
    result.error_string = error;
    handle.abort();
    context().node->logger().warn("joint_trajectory_controller: %s", error.c_str());
    return result;
  }
  if (!set_trajectory(handle.goal(), error)) {
    result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_TRAJECTORY;
    result.error_string = error;
    handle.abort();  // 안 움직였는데 성공으로 끝나면 안 된다
    context().node->logger().warn("joint_trajectory_controller: %s", error.c_str());
    return result;
  }
  running_.store(true);
  context().node->logger().info("joint_trajectory_controller: execute %zu points, %.2fs",
                                handle.goal().trajectory.points.size(),
                                handle.goal().trajectory.points.empty()
                                    ? 0.0
                                    : handle.goal().trajectory.points.back().time_from_start);
  double last_feedback = -1e18;
  while (!done_.load()) {
    if (gone->load() && !handle.is_cancel_requested()) {
      handle.request_cancel();
      context().node->logger().warn("joint_trajectory_controller: the App that sent the goal is gone, so it is canceled");
    }
    if (newest_only() && !handle.is_cancel_requested() && action_->pending() > 0) return replaced(handle);
    if (handle.is_cancel_requested()) {
      apply_hold();
      done_.store(true);
      result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL;
      result.error_string = "canceled";
      return result;
    }
    if (auto why = stopped(); !why.empty()) {
      apply_hold();
      done_.store(true);
      result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL;
      result.error_string = std::move(why);
      handle.abort();
      context().node->logger().warn("joint_trajectory_controller: %s", result.error_string.c_str());
      return result;
    }
    if ((!running_.load() || !active_.load()) && !done_.load()) {  // 가던 중이나 시작 전에 controller 가 꺼졌거나 하드웨어가 끊겼다
      running_.store(false);
      handle.request_cancel();  // 상태 = 취소. code · 글은 ros2_controllers 와 같고 상태만 다르다 (거기는 aborted)
      result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL;
      result.error_string = active_.load() ? "Current goal cancelled: hardware connection lost." : "Current goal cancelled during deactivate transition.";
      return result;
    }
    const double current = context().node->now();
    if (current - last_feedback >= 0.1) {
      last_feedback = current;
      srf_engine::msgs::control::FollowJointTrajectoryFeedback feedback;
      feedback.header.stamp = current;
      feedback.joint_names = joints_;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        feedback.desired.positions = desired_;
        feedback.actual.positions = actual_;
        feedback.error.positions.resize(joints_.size());
        for (std::size_t i = 0; i < joints_.size(); ++i) {
          const double target = i < desired_.size() ? desired_[i] : actual_[i];
          feedback.error.positions[i] = target - actual_[i];
        }
      }
      handle.publish_feedback(feedback);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL;
  return result;
}

}  // namespace srf_control
