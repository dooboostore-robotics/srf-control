#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_control/controller.hpp"
#include "srf_engine/topic/subscription.hpp"

namespace srf_control {

// control diff_drive_controller 흉내.
//   cmd_vel -> 바퀴 velocity command, 바퀴 position state -> odom(+선택 TF).
//   실제 ROS2처럼 바퀴 명령은 hardware interface를 통해 나간다.
class DiffDriveController final : public Controller {
 public:
  bool on_init(ControllerContext& context) override;
  bool on_activate() override;
  bool on_deactivate() override;
  void update(double time, double period) override;

  [[nodiscard]] std::vector<std::string> command_interface_names() const override;
  [[nodiscard]] std::string type() const override {
    return "diff_drive_controller/DiffDriveController";
  }

 private:
  void on_cmd_vel(const srf_engine::msgs::Twist& message);
  void publish_odometry(double time, double linear, double angular);

  srf_engine::Parameter<std::string> left_wheel_;
  srf_engine::Parameter<std::string> right_wheel_;
  srf_engine::Parameter<std::string> cmd_vel_topic_;
  srf_engine::Parameter<std::string> odom_topic_;
  srf_engine::Parameter<std::string> odom_frame_;
  srf_engine::Parameter<std::string> base_frame_;
  srf_engine::Parameter<double> wheel_separation_;
  srf_engine::Parameter<double> wheel_radius_;
  srf_engine::Parameter<double> command_timeout_;
  srf_engine::Parameter<double> jump_threshold_;
  srf_engine::Parameter<double> odom_publish_rate_;
  srf_engine::Parameter<std::vector<double>> pose_covariance_;
  srf_engine::Parameter<std::vector<double>> twist_covariance_;

  std::shared_ptr<device::StateInterface> left_state_;
  std::shared_ptr<device::StateInterface> right_state_;
  std::shared_ptr<device::CommandInterface> left_command_;
  std::shared_ptr<device::CommandInterface> right_command_;
  srf_engine::Subscription<srf_engine::msgs::Twist> command_subscription_;

  std::mutex command_mutex_;
  srf_engine::msgs::Twist command_;
  double command_time_ = -1e18;

  bool has_previous_ = false;
  double previous_left_ = 0.0;
  double previous_right_ = 0.0;
  double acc_time_ = 0.0;     // 지난 바퀴 위치 변화 뒤 지난 시간
  double last_linear_ = 0.0;  // 마지막 변화로 잰 속도
  double last_angular_ = 0.0;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  double last_publish_ = -1e18;
};

}  // namespace srf_control
