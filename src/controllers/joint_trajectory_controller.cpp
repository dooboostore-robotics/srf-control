#include "srf_control/controllers/joint_trajectory_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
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
  max_stamp_ahead_ = context.node->declare_parameter<double>(
      context.name + ".max_stamp_ahead", 3.0, [](double value) { return value >= 0.0; });
  std::string action_name = action_name_.value();
  if (action_name.find('/') == std::string::npos) {
    action_name = context.name + "/" + action_name;
  }
  action_ = std::make_unique<srf_engine::ActionServer<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                                                      srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                                                      srf_engine::msgs::control::FollowJointTrajectoryResult>>(
      *context.node, action_name,
      [this](Handle& handle) { return execute(handle); },
      [this](const srf_engine::msgs::control::FollowJointTrajectoryGoal&) { return active_.load() && hardware_ok_.load(); },
      newest_only() ? 2 : 1);  // 하나가 가는 길을 지켜보는 동안 다른 하나가 새 길을 본다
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
  apply_hold();
  std::lock_guard<std::mutex> lock(mutex_);
  ++lost_, stopped_by_.clear();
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

bool JointTrajectoryController::apply_hold(std::uint64_t only) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (only != 0 && newest_ != only) return false;
  path_.clear(), ++holds_;
  std::vector<double> measured;
  for (const auto& state : states_) measured.push_back(state->get());
  hold_ = held(measured);
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    if (hardware_ok_.load() && command_topic_.value().empty()) commands_[i]->set(hold_[i]);  // 못 읽는 동안의 상태 (켠 직후의 0 …) 는 명령이 아니다
  }
  return true;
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

bool JointTrajectoryController::read(const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal, Trajectory& trajectory, std::string& error) const {
  const auto& message = goal.trajectory;
  if (!std::isfinite(message.header.stamp) || message.header.stamp < 0.0) {
    error = "header.stamp is not a time";
    return false;
  }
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
  trajectory.times.clear();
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
  return true;
}

void JointTrajectoryController::Trajectory::begin(double when, const std::vector<double>& from) {
  start = when;
  if (times.front() <= 0.0) return;
  times.insert(times.begin(), 0.0);
  for (std::size_t i = 0; i < positions.size(); ++i) positions[i].insert(positions[i].begin(), from[i]);
}

std::vector<double> JointTrajectoryController::Trajectory::at(double time) const {
  const double elapsed = time - start;
  if (elapsed <= times.front()) {  // positions 는 [관절][점] 이다: 관절마다 첫 점
    std::vector<double> first;
    first.reserve(positions.size());
    for (const auto& joint : positions) {
      first.push_back(joint.front());
    }
    return first;
  }
  if (elapsed >= times.back()) {
    std::vector<double> last;
    last.reserve(positions.size());
    for (const auto& joint : positions) {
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
  result.reserve(positions.size());
  for (const auto& joint : positions) {
    result.push_back(joint[index] + (joint[index + 1] - joint[index]) * ratio);
  }
  return result;
}

void JointTrajectoryController::update(double time, double period) {
  (void)period;
  std::vector<double> desired;
  bool finished = false, looking = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    looking = newcomer_ != nullptr;
  }
  const std::string why = looking ? stopped() : std::string();  // 길을 보는 동안의 짧은 멈춤도 놓치지 않는다. 서 있는 팔에는 지켜볼 execute() 가 없다
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!why.empty()) ++lost_, stopped_by_ = why;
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
      if (!path_.empty()) context().node->logger().warn("joint_trajectory_controller: 하드웨어가 끊겨 가던 궤적을 취소한다");
      path_.clear(), ++holds_, ++lost_, stopped_by_.clear();
      hold_ = held(actual_);
    }
    hardware_ok_.store(ok);
    if (path_.empty() || path_.front().start > time) {  // 뒤: 서 있던 팔이 떠날 때를 기다린다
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
    while (path_.size() > 1 && path_[1].start <= time) path_.pop_front();  // 새 길이 이어받는다
    const auto& path = path_.front();
    desired = path.at(time);
    desired_ = desired;
    write_command(time, desired);
    finished = path_.size() == 1 && time - path.start >= path.duration + goal_time_tolerance_.value();
    if (finished) {
      finished_ = path.id;
      for (std::size_t i = 0; i < hold_.size(); ++i) hold_[i] = path.positions[i].back();  // 측정값이 아니라 궤적의 마지막 목표를 쥔다
      path_.clear();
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
  handle.request_cancel();
  srf_engine::msgs::control::FollowJointTrajectoryResult result;
  result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL;
  result.error_string = "Current goal cancelled due to new incoming action.";  // 앱들 (ArmGoals) 이 이 code 로 안다
  return result;
}

std::string JointTrajectoryController::skip_past(srf_engine::msgs::control::JointTrajectory& trajectory, double when, const std::vector<double>& from) const {
  auto& points = trajectory.points;
  const double past = when - trajectory.header.stamp;
  if (past <= 0.0 || points.empty()) return {};
  Trajectory asked;
  std::string error;
  if (!read({trajectory, {}, {}, {}}, asked, error)) return error;
  asked.begin(0.0, from);
  const auto first = std::find_if(points.begin(), points.end(), [past](const auto& point) { return point.time_from_start >= past; });
  if (first == points.end()) return "the trajectory ends in the past";
  const auto next = static_cast<std::size_t>(std::find_if(asked.times.begin(), asked.times.end(), [past](double time) { return time >= past; }) - asked.times.begin());
  const double left = asked.times[next] - past, whole = next > 0 ? asked.times[next] - asked.times[next - 1] : 0.0;
  double fastest = 0.0, farthest = 0.0;  // 원래 길의 그 구간 (rad/s), 여기서 그 점까지 (rad)
  for (std::size_t i = 0; i < from.size(); ++i) {
    if (whole > 0.0) fastest = std::max(fastest, std::abs(asked.positions[i][next] - asked.positions[i][next - 1]) / whole);
    farthest = std::max(farthest, std::abs(asked.positions[i][next] - from[i]));
  }
  constexpr double kHurry = 1.5;  // 배: stamp 에 지금을 적어 보내면 늘 몇 십 ms 늦다. 그만큼은 봐 준다. 빠르기의 한계는 refusal() 이 따로 본다
  if (farthest > kHurry * fastest * left + 1e-6) return "the trajectory came too late: the arm would have to hurry to its next point";
  points.erase(points.begin(), first);
  for (auto& point : points) point.time_from_start -= past;
  trajectory.header.stamp = when;
  return {};
}

JointTrajectoryController::Taken JointTrajectoryController::take(Handle& handle, const std::atomic<bool>& gone, std::string& error) {
  constexpr double kAhead = 0.03;  // s: 가던 팔은 이만큼 뒤의 자리에서 잇는다. 그 안에 다 봐야 한다
  const auto& clock = *context().node;
  const double stamp = handle.goal().trajectory.header.stamp;  // ros2_controllers: 0 이면 지금, 앞날이면 그때까지 앞의 길을 간다
  const bool timed = stamp != 0.0;
  if (stamp > clock.now() + max_stamp_ahead_.value()) {
    error = "header.stamp is more than max_stamp_ahead in the future";
    return Taken::Refused;
  }
  std::uint64_t holds = 0, lost = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    lost = lost_;
  }
  double ahead = kAhead;
  for (int tries = 0; tries < 4; ++tries) {
    if (error = stopped(); !error.empty()) return Taken::Standing;
    std::vector<double> start;
    const double began = clock.now(), when = std::max(began + ahead, stamp);  // 때가 없는 길로 서 있던 팔이 떠나면 다 본 때가 대신한다
    std::vector<double> from;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      holds = holds_;
      if (!path_.empty()) {
        const auto next = std::find_if(path_.rbegin(), path_.rend(), [when](const Trajectory& one) { return one.start <= when; });
        start = (next == path_.rend() ? path_.front() : *next).at(when);
      }
      from = start.empty() ? held(actual_) : start;
    }
    auto goal = handle.goal();
    if (timed && !(error = skip_past(goal.trajectory, when, from)).empty()) return Taken::Refused;
    if (error = refusal(goal, start); !error.empty()) return Taken::Refused;
    Trajectory path;
    if (!read(goal, path, error)) return Taken::Refused;
    if (error = stopped(); !error.empty()) return Taken::Standing;  // 보는 동안 섰다
    std::lock_guard<std::mutex> lock(mutex_);
    if (handle.is_cancel_requested() || gone.load()) return Taken::Canceled;
    if (!active_.load() || lost_ != lost) {  // 그새 풀렸어도 이 길은 끝났다: 멈춘 뒤에는 새로 시켜야 간다
      error = stopped_by_;
      return error.empty() ? Taken::Lost : Taken::Standing;
    }
    if (handle.order() < newest_) return Taken::Older;
    const double now = clock.now();
    if (holds_ != holds || ((!start.empty() || timed) && now >= when)) {  // 본 자리에서 시작할 수 없다
      ahead = std::max(ahead, 2.0 * (now - began));
      continue;
    }
    path.begin(start.empty() && !timed ? now : when, start.empty() ? held(actual_) : start);
    path.id = newest_ = handle.order();
    std::erase_if(path_, [&path](const Trajectory& one) { return one.start >= path.start; });
    path_.push_back(std::move(path));
    changed_.notify_all();
    return Taken::Yes;
  }
  error = "the arm moves on faster than the check of the trajectory";
  return Taken::Refused;
}

srf_engine::msgs::control::FollowJointTrajectoryResult JointTrajectoryController::execute(Handle& handle) {
  // shortcut: 목표가 온 뒤 여기까지의 짧은 틈에 끊긴 것은 모른다. 엔진이 연결된 App 을 물어볼 길을 내면 여기서 한 번 묻는다
  const auto gone = std::make_shared<std::atomic<bool>>(false);  // 끊김 알림이 이 함수보다 늦게 돌아도 된다
  std::shared_ptr<const srf_engine::detail::OriginGone> watching;
  if (needs_sender() && handle.origin() != 0) watching = context().node->context().topics().on_origin_gone([gone, sender = handle.origin()](std::uint64_t app) {
    if (app == sender) gone->store(true);
  });
  srf_engine::msgs::control::FollowJointTrajectoryResult result;
  const auto canceled = [&] {
    if (gone->load() && !handle.is_cancel_requested()) context().node->logger().warn("joint_trajectory_controller: the App that sent the goal is gone, so it is canceled");
    handle.request_cancel();
    result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL;
    result.error_string = "canceled";
    return result;
  };
  const auto lost = [&] {
    handle.request_cancel();  // 상태 = 취소. code · 글은 ros2_controllers 와 같고 상태만 다르다 (거기는 aborted)
    result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL;
    result.error_string = active_.load() ? "Current goal cancelled: hardware connection lost." : "Current goal cancelled during deactivate transition.";
    return result;
  };
  const auto aborted = [&](int code, std::string why) {  // 코드가 다르다: 팔이 서 있는 것 (INVALID_GOAL) 과, 이 궤적만 안 되는 것 (INVALID_TRAJECTORY)
    result.error_code = code;
    result.error_string = std::move(why);
    handle.abort();  // 안 움직였는데 성공으로 끝나면 안 된다
    context().node->logger().warn("joint_trajectory_controller: %s", result.error_string.c_str());
    return result;
  };
  const std::uint64_t mine = handle.order();
  {
    std::lock_guard<std::mutex> one_by_one(checking_);
    if (newest_only() && action_->pending() > 0) return replaced(handle);
    if (handle.is_cancel_requested()) return canceled();  // 기다리는 동안 취소됐다: 앞의 길과는 상관없다
    struct LookingAt {  // refusal() 이 던져도 없어진 목표를 가리키지 않게
      JointTrajectoryController& self;
      LookingAt(JointTrajectoryController& controller, const Handle& one) : self(controller) { set(&one); }
      ~LookingAt() { set(nullptr); }
      LookingAt(const LookingAt&) = delete;
      LookingAt& operator=(const LookingAt&) = delete;
      void set(const Handle* one) {
        std::lock_guard<std::mutex> lock(self.mutex_);
        self.newcomer_ = one;
      }
    };
    std::string error;
    const auto taken = [&] {
      const LookingAt looking(*this, handle);
      return take(handle, *gone, error);
    }();
    switch (taken) {
      case Taken::Yes: break;
      case Taken::Older: return replaced(handle);  // 나중에 온 목표가 먼저 봐졌다
      case Taken::Refused: return aborted(srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_TRAJECTORY, error);
      case Taken::Standing: return aborted(srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL, error);
      case Taken::Lost: return lost();
      case Taken::Canceled:
        apply_hold();  // 앞의 길도 선다: 멈추라고 한 쪽은 새 길이 이미 가는 줄 안다
        return canceled();
    }
  }
  context().node->logger().info("joint_trajectory_controller: execute %zu points, %.2fs",
                                handle.goal().trajectory.points.size(),
                                handle.goal().trajectory.points.back().time_from_start);
  double last_feedback = -1e18;
  for (;;) {
    bool standing = false, cancel = handle.is_cancel_requested() || gone->load();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (finished_ == mine) break;
      if (newest_ != mine) return replaced(handle);
      standing = path_.empty();
      cancel = cancel || (newcomer_ != nullptr && newcomer_->is_cancel_requested());
    }
    if (cancel) {
      if (!apply_hold(mine)) continue;  // 그새 새 길이 이어받았다
      return canceled();
    }
    if (auto why = stopped(); !why.empty()) {
      if (!apply_hold(mine)) continue;
      return aborted(srf_engine::msgs::control::FollowJointTrajectoryResult::INVALID_GOAL, std::move(why));
    }
    if (standing || !active_.load()) return lost();  // controller 가 꺼졌거나 하드웨어가 끊겼다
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
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait_for(lock, std::chrono::milliseconds(20), [this, mine] { return newest_ != mine; });
  }
  result.error_code = srf_engine::msgs::control::FollowJointTrajectoryResult::SUCCESSFUL;
  return result;
}

}  // namespace srf_control
