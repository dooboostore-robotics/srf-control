#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "srf_control/control.hpp"
#include "srf_control/controller.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/timer.hpp"

namespace srf_control {

// ros2_control 의 controller_manager 흉내.
//   hardware(plugin) -> state/command interfaces -> controller(plugin) -> update loop.
//   서비스: list_controllers / list_controller_types / load_controller / configure_controller / switch_controller (srf_engine/msgs/controller_manager_msgs.hpp).
//   실제 ROS2와 같이 command interface 하나를 두 컨트롤러가 동시에 쓸 수 없다.
class ControllerManagerNode final : public srf_engine::Node {
 public:
  enum class State { Unconfigured, Inactive, Active, Finalized };

  explicit ControllerManagerNode(srf_engine::Context& context, std::string name = "controller_manager",
                             std::map<std::string, srf_engine::ParamValue> parameters = {},
                             const ControlRegistry& hardware_registry = {},
                             ControllerRegistry controllers = builtin_controllers());
  // 외부(ControlManager)가 하드웨어 lifecycle/read/write를 소유하는 모드.
  // 이 모드에서는 타이머를 만들지 않고 update(time, period)만 제공한다.
  ControllerManagerNode(srf_engine::Context& context, std::string name,
                    std::map<std::string, srf_engine::ParamValue> parameters,
                    Control& hardware,
                    ControllerRegistry controllers = builtin_controllers());
  ~ControllerManagerNode() override;

  ControllerManagerNode(const ControllerManagerNode&) = delete;
  ControllerManagerNode& operator=(const ControllerManagerNode&) = delete;

  // 외부 모드에서 ControlManager의 control tick이 호출한다.
  void update(double time, double period);

  [[nodiscard]] bool load_controller(const std::string& controller_name);
  [[nodiscard]] bool configure_controller(const std::string& controller_name);
  [[nodiscard]] bool switch_controller(const std::vector<std::string>& start,
                                       const std::vector<std::string>& stop,
                                       std::int64_t strictness = 1);
  [[nodiscard]] State state_of(const std::string& controller_name) const;
  [[nodiscard]] std::vector<std::string> controller_names() const;
  [[nodiscard]] std::string state_text(State state) const;

  [[nodiscard]] const std::map<std::string, std::shared_ptr<StateInterface>>& state_interfaces() const {
    return state_interfaces_;
  }
  [[nodiscard]] const std::map<std::string, std::shared_ptr<CommandInterface>>& command_interfaces() const {
    return command_interfaces_;
  }

 private:
  void on_update_rate(double rate);
  struct Entry {
    std::string name;
    std::string type;
    std::unique_ptr<Controller> controller;
    std::unique_ptr<ControllerContext> context;
    State state = State::Unconfigured;
    bool auto_activate = true;
  };

  void update();
  void configure_controllers();
  [[nodiscard]] Entry* find(const std::string& controller_name);
  [[nodiscard]] const Entry* find(const std::string& controller_name) const;
  [[nodiscard]] bool activate_locked(Entry& entry);
  void deactivate_locked(Entry& entry);
  [[nodiscard]] bool claimed_by_other_locked(const std::string& controller_name,
                                             const std::vector<std::string>& interfaces) const;
  [[nodiscard]] std::vector<std::string> active_claims_locked(const std::string& except) const;

  srf_engine::Parameter<double> update_rate_;
  srf_engine::Parameter<std::string> hardware_plugin_;
  srf_engine::Parameter<std::string> hardware_name_;
  srf_engine::Parameter<std::vector<std::string>> controller_plugins_;

  ControllerRegistry registry_;
  std::unique_ptr<Control> owned_hardware_;
  Control* hardware_ = nullptr;
  bool external_hardware_ = false;
  bool hardware_active_ = false;
  std::map<std::string, std::shared_ptr<StateInterface>> state_interfaces_;
  std::map<std::string, std::shared_ptr<CommandInterface>> command_interfaces_;

  mutable std::mutex mutex_;
  std::vector<std::unique_ptr<Entry>> entries_;
  std::string hardware_status_ = "unconfigured";
  srf_engine::Timer update_timer_;
  srf_engine::ServiceServer list_service_;
  srf_engine::ServiceServer list_types_service_;
  srf_engine::ServiceServer load_service_;
  srf_engine::ServiceServer configure_service_;
  srf_engine::ServiceServer switch_service_;
};

}  // namespace srf_control
