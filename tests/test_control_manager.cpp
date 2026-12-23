#include <memory>
#include <string>
#include <vector>

#include "srf_control/control.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_engine/context.hpp"

#include "test_framework.hpp"

namespace {

class FakeControl final : public srf_control::Control {
 public:
  bool fail_read = false;
  bool fail_write = false;
  int reads = 0;
  int writes = 0;
  std::vector<std::string> events;

  std::vector<std::shared_ptr<srf_control::StateInterface>> export_state_interfaces() override {
    return {};
  }
  std::vector<std::shared_ptr<srf_control::CommandInterface>> export_command_interfaces() override {
    return {};
  }
  bool read(double, double) override {
    ++reads;
    events.push_back("read");
    return !fail_read;
  }
  bool write(double, double) override {
    ++writes;
    events.push_back("write");
    return !fail_write;
  }
};

}  // namespace

SRF_TEST(control_manager_read_hook_write_order) {
  srf_engine::Context context;
  FakeControl control;
  srf_control::ControlManager manager(context);
  CHECK(manager.add(control, "control", 0.1, 0.25));
  CHECK(!manager.add(control, "control", 0.1, 0.25));

  std::vector<std::string> order;
  manager.set_control_hook([&](double, double) { order.push_back("hook"); }, 0.2);
  CHECK(manager.start(false));

  CHECK_EQ(0u, manager.poll(0.0));
  CHECK_EQ(2u, control.events.size());
  CHECK_EQ(std::string("read"), control.events[0]);
  CHECK_EQ(std::string("write"), control.events[1]);
  CHECK_EQ(1u, order.size());

  CHECK_EQ(0u, manager.poll(0.05));
  CHECK_EQ(0u, manager.poll(0.1));
  CHECK_EQ(2, control.reads);
  CHECK_EQ(0u, manager.poll(0.2));
  CHECK_EQ(3, control.reads);
  CHECK_EQ(2u, order.size());
  CHECK_EQ(0u, manager.poll(0.3));
  CHECK_EQ(4, control.reads);
  CHECK_EQ(2, control.writes);

  control.fail_write = true;
  CHECK_EQ(1u, manager.poll(0.5));
  CHECK_EQ(1u, manager.write_failures());
  manager.stop();
}

// 배속과 무관해야 한다: 시뮬레이션 시간을 밀면(스레드 대기 없이) 제어가 그 시각에 맞춰 정확히 돈다.
SRF_TEST(control_manager_follows_simulated_time_without_wall_polling) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  FakeControl control;
  srf_control::ControlManager controls(context);
  CHECK(controls.add(control, "control", 0.02, 0.02));
  CHECK(controls.start());

  for (int i = 0; i < 100; ++i) {  // 10 ms 100 스텝 = 1 s. 실제로는 순식간 (= 아주 큰 배속)
    time->advance(0.01);
  }
  CHECK(control.reads >= 49 && control.reads <= 51);
  CHECK(control.writes >= 49 && control.writes <= 51);

  controls.stop();
  const int reads = control.reads;
  time->advance(0.5);  // 멈춘 뒤에는 리스너가 아무것도 하지 않는다
  CHECK_EQ(reads, control.reads);
}

SRF_TEST(control_manager_add_and_remove_while_running) {
  // 하드웨어 노드처럼: 매니저에 언제든 붙이고, 소멸 전에 뗀다 (돌고 있어도)
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  {
    srf_control::ControlManager controls(context);
    CHECK(controls.start());
    {
      FakeControl control;
      CHECK(controls.add(control, "control", 0.02, 0.02));
      for (int i = 0; i < 10; ++i) {
        time->advance(0.01);
      }
      CHECK(control.writes >= 4);
      CHECK(controls.remove("control"));
      CHECK(!controls.remove("control"));
    }
    time->advance(0.1);  // 뗀 뒤 소멸했어도 매니저는 손대지 않는다
  }
  time->advance(0.1);  // 매니저가 stop() 없이 소멸했어도 시간 리스너는 끊겨 있다
  context.shutdown();
}
