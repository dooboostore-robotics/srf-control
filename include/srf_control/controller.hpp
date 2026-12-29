#pragma once

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/device/control.hpp"
#include "srf_engine/node.hpp"

// control의 controller 기반 클래스.
//   unconfigured -> inactive -> active 수명 주기를 가진다.
//   컨트롤러는 command interface를 읽고/쓰며, update()가 controller_manager 주기마다 불린다.
namespace srf_control {

namespace device = srf_engine::device;  // Control · StateInterface · CommandInterface

struct ControllerContext {
  srf_engine::Node* node = nullptr;
  std::string name;
  const device::Control* hardware = nullptr;  // read_ok(): 장치를 읽고 있는가
  std::map<std::string, std::shared_ptr<device::StateInterface>> state_interfaces;
  std::map<std::string, std::shared_ptr<device::CommandInterface>> command_interfaces;

  [[nodiscard]] std::shared_ptr<device::StateInterface> state(const std::string& interface_name) const {
    const auto it = state_interfaces.find(interface_name);
    return it == state_interfaces.end() ? nullptr : it->second;
  }
  [[nodiscard]] std::shared_ptr<device::CommandInterface> command(const std::string& interface_name) const {
    const auto it = command_interfaces.find(interface_name);
    return it == command_interfaces.end() ? nullptr : it->second;
  }
};

class Controller {
 public:
  virtual ~Controller() = default;

  virtual bool on_init(ControllerContext& context) {
    context_ = &context;
    return true;
  }
  virtual bool on_configure() { return true; }
  virtual bool on_activate() { return true; }
  virtual bool on_deactivate() { return true; }
  virtual bool on_cleanup() { return true; }

  virtual void update(double time, double period) = 0;

  // 이 컨트롤러가 쓰는 command interface 이름. controller_manager가 활성화 충돌을 막는다.
  [[nodiscard]] virtual std::vector<std::string> command_interface_names() const { return {}; }

  [[nodiscard]] const std::string& name() const { return context_ == nullptr ? empty_name() : context_->name; }
  [[nodiscard]] virtual std::string type() const = 0;

 protected:
  [[nodiscard]] ControllerContext& context() const { return *context_; }
  ControllerContext* context_ = nullptr;

 private:
  static const std::string& empty_name() {
    static const std::string value;
    return value;
  }
};

using ControllerRegistry = srf_engine::PluginRegistry<Controller>;

// JSB, JTC, forward command controller를 등록해 돌려준다.
ControllerRegistry builtin_controllers();

}  // namespace srf_control
