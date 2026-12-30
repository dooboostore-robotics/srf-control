#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/action/action_server.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_control/controller.hpp"

namespace srf_control {

// control joint_trajectory_controller 흉내.
//   FollowJointTrajectory 액션으로 궤적을 받아 update()에서 위치 command interface로 보간해 쓴다. 첫 점이 나중이면 그때까지 지금 자리에서 고르게 간다
//   앱마다 다른 것은 물려받아 바꾼다 (protected 의 virtual). 그 클래스를 이 type 이름으로 레지스트리에 다시 add 해서 넘긴다
class JointTrajectoryController : public Controller {
 public:
  ~JointTrajectoryController() override;

  bool on_init(ControllerContext& context) override;
  bool on_configure() override;
  bool on_activate() override;
  bool on_deactivate() override;
  bool on_cleanup() override;

  void update(double time, double period) override;
  [[nodiscard]] std::vector<std::string> command_interface_names() const override;
  [[nodiscard]] std::string type() const override {
    return "joint_trajectory_controller/JointTrajectoryController";
  }

 protected:
  [[nodiscard]] const std::vector<std::string>& joints() const { return joints_; }
  // 목표가 가기 전에 (한계 · 빠르기 · 충돌 …): 빈 글이면 가고, 아니면 그 까닭으로 거절한다 (INVALID_TRAJECTORY). 앞의 길은 그동안에도, 거절된 뒤에도 그대로 간다
  //   start: 가던 팔이면 앞의 길에서 떨어져 나와 이 길을 시작할 자리, joints() 차례. 서 있는 팔이면 비어 있다. 늦으면 다른 start 로 다시 묻는다
  //   goal: header.stamp 가 지난 시각이면 이미 지난 점은 빠져 있고, 시간은 이 길이 떠나는 때부터다
  [[nodiscard]] virtual std::string refusal(const srf_engine::msgs::control::FollowJointTrajectoryGoal& /*goal*/, const std::vector<double>& /*start*/) const { return {}; }
  // 가는 동안 자꾸, 새 목표에는 refusal() 보다 먼저: 팔이 따라갈 수 없는 까닭 (E-STOP, 토크 없음). 글이 있으면 그 까닭으로 aborted. 없으면 안 움직인 팔의 목표가 시간이 지나 성공으로 끝난다
  [[nodiscard]] virtual std::string stopped() const { return {}; }
  // 지금 세우면 쥘 자리, joints() 차례. 첫 점까지의 길도 여기서 시작한다. 무게로 처지는 팔은 명령한 자리를 준다: 잰 자리를 쥐면 한 번 더 처진다
  [[nodiscard]] virtual std::vector<double> held(const std::vector<double>& measured) const { return measured; }
  [[nodiscard]] virtual bool newest_only() const { return false; }   // 새 목표가 앞의 것을 대신한다 (ros2_controllers 처럼). 아니면 차례로 돈다
  [[nodiscard]] virtual bool needs_sender() const { return false; }  // 다른 App 이 보낸 목표는 그 App 과 끊기면 취소한다. 팔처럼 세울 사람이 없으면 안 되는 것에

 private:
  using Handle = srf_engine::ServerGoalHandle<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                                             srf_engine::msgs::control::FollowJointTrajectoryFeedback>;

  struct Trajectory {
    std::vector<double> times;
    std::vector<std::vector<double>> positions;  // [joint][point]
    double duration = 0.0;
    double start = 0.0;    // 시계의 시각
    std::uint64_t id = 0;  // 몇 번째로 받은 목표의 길인가 (Handle::order)

    [[nodiscard]] std::vector<double> at(double time) const;
    void begin(double when, const std::vector<double>& from);  // 첫 점이 나중이면 거기까지도 길이다: from 에서 고르게
  };
  enum class Taken { Yes, Refused, Standing, Canceled, Lost, Older };

  [[nodiscard]] bool read(const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal, Trajectory& out, std::string& error) const;
  // stamp 가 when 보다 앞이면 이미 지난 점을 빼고 시간을 when 부터로 고친다. 글이 있으면 못 간다: 다 지났거나, from 에서 남은 첫 점까지 원래 길의 그 구간보다 많이 서둘러야 한다
  [[nodiscard]] std::string skip_past(srf_engine::msgs::control::JointTrajectory& trajectory, double when, const std::vector<double>& from) const;
  // 새 길을 보고 앞의 길에 잇는다. 보는 동안 앞의 길은 그대로 간다. 본 그대로의 자리와 때에서만 이어지고, 그새 팔이 섰거나 때를 놓쳤으면 다시 본다
  [[nodiscard]] Taken take(Handle& handle, const std::atomic<bool>& gone, std::string& error);
  bool apply_hold(std::uint64_t only = 0);  // only: 가장 새 길이 이것일 때만. 아니면 false
  void write_command(double time, const std::vector<double>& values);  // command interface 또는 command_topic
  void publish_state(double time, const std::vector<double>& desired,
                     const std::vector<double>& actual, bool force);
  srf_engine::msgs::control::FollowJointTrajectoryResult execute(Handle& handle);
  static srf_engine::msgs::control::FollowJointTrajectoryResult replaced(Handle& handle);  // 새 목표가 대신한다

  std::vector<std::string> joints_;
  std::vector<std::shared_ptr<device::CommandInterface>> commands_;
  std::vector<std::shared_ptr<device::StateInterface>> states_;
  srf_engine::Parameter<std::string> action_name_;
  srf_engine::Parameter<std::string> state_topic_;
  srf_engine::Parameter<std::string> command_topic_;  // 비어 있지 않으면 command interface 대신 이 토픽 (JointState) 으로 낸다 — srf-mux 의 JointStateMuxNode 입력
  srf_engine::Parameter<double> goal_time_tolerance_;
  srf_engine::Parameter<double> max_stamp_ahead_;  // s: header.stamp 가 이보다 먼 앞날이면 거절한다

  mutable std::mutex mutex_;
  std::condition_variable changed_;   // newest_ 가 바뀌었다
  std::deque<Trajectory> path_;       // 앞의 것이 가는 길, 뒤의 것은 제 start 에 이어받는다. 비면 hold_ 를 쥔다
  std::uint64_t newest_ = 0;          // 마지막으로 받아들인 길
  std::uint64_t finished_ = 0;        // 마지막으로 끝까지 간 길
  std::uint64_t holds_ = 0, lost_ = 0;  // 길을 버리고 선 횟수 · 보고 있던 길까지 버릴 횟수 (꺼짐, 끊김, stopped())
  std::string stopped_by_;            // 마지막 lost_ 의 stopped(). 꺼지거나 끊긴 것이면 빈 글
  const Handle* newcomer_ = nullptr;  // 지금 보고 있는 목표: 이것을 취소해도 앞의 길이 바로 선다
  std::mutex checking_;               // 새 길은 하나씩 본다. mutex_ 보다 먼저 쥔다
  std::vector<double> actual_;
  std::vector<double> desired_;
  std::vector<double> hold_;  // 궤적이 없을 때 유지할 목표 (측정값이 아니라 마지막 목표)
  std::atomic<bool> active_{false};
  std::atomic<bool> hardware_ok_{false};  // 지난 update() 때 장치를 읽고 있었나. 아니면 목표를 받지 않는다
  double last_state_time_ = -1e18;

  std::unique_ptr<srf_engine::ActionServer<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                                           srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                                           srf_engine::msgs::control::FollowJointTrajectoryResult>>
      action_;
};

}  // namespace srf_control
