#pragma once

#include <atomic>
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
  // 목표가 가기 전에 한 번 (한계 · 빠르기 · 충돌 …): 빈 글이면 가고, 아니면 그 까닭으로 거절한다 (INVALID_TRAJECTORY)
  [[nodiscard]] virtual std::string refusal(const srf_engine::msgs::control::FollowJointTrajectoryGoal& /*goal*/) const { return {}; }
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
  };

  [[nodiscard]] bool set_trajectory(const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal,
                                    std::string& error);
  [[nodiscard]] std::vector<double> sample(double elapsed) const;
  void apply_hold();
  void write_command(double time, const std::vector<double>& values);  // command interface 또는 command_topic
  void publish_state(double time, const std::vector<double>& desired,
                     const std::vector<double>& actual, bool force);
  srf_engine::msgs::control::FollowJointTrajectoryResult execute(Handle& handle);
  srf_engine::msgs::control::FollowJointTrajectoryResult replaced(Handle& handle);  // 새 목표가 왔다

  std::vector<std::string> joints_;
  std::vector<std::shared_ptr<device::CommandInterface>> commands_;
  std::vector<std::shared_ptr<device::StateInterface>> states_;
  srf_engine::Parameter<std::string> action_name_;
  srf_engine::Parameter<std::string> state_topic_;
  srf_engine::Parameter<std::string> command_topic_;  // 비어 있지 않으면 command interface 대신 이 토픽 (JointState) 으로 낸다 — srf-mux 의 JointStateMuxNode 입력
  srf_engine::Parameter<double> goal_time_tolerance_;

  mutable std::mutex mutex_;
  Trajectory trajectory_;
  double start_time_ = 0.0;
  std::vector<double> actual_;
  std::vector<double> desired_;
  std::vector<double> hold_;  // 궤적이 없을 때 유지할 목표 (측정값이 아니라 마지막 목표)
  std::atomic<bool> active_{false};
  std::atomic<bool> hardware_ok_{false};  // 지난 update() 때 장치를 읽고 있었나. 아니면 목표를 받지 않는다
  std::atomic<bool> running_{false};
  std::atomic<bool> done_{false};
  std::atomic<double> progress_{0.0};
  double last_state_time_ = -1e18;

  std::unique_ptr<srf_engine::ActionServer<srf_engine::msgs::control::FollowJointTrajectoryGoal,
                                           srf_engine::msgs::control::FollowJointTrajectoryFeedback,
                                           srf_engine::msgs::control::FollowJointTrajectoryResult>>
      action_;
};

}  // namespace srf_control
