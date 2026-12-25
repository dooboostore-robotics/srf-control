#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_control/controller.hpp"

namespace srf_control {

// control joint_trajectory_controller 흉내.
//   FollowJointTrajectory 액션으로 궤적을 받아 update()에서 위치 command interface로 보간해 쓴다.
class JointTrajectoryController final : public Controller {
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

  std::vector<std::string> joints_;
  std::vector<std::shared_ptr<CommandInterface>> commands_;
  std::vector<std::shared_ptr<StateInterface>> states_;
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
