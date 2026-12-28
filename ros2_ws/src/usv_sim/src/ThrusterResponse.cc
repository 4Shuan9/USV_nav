// Motor dynamics upstream of Gazebo's native force-driven Thruster systems.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/msgs/double.pb.h>
#include <gz/transport/Node.hh>
#include <gz/plugin/Register.hh>

namespace usv {
class ThrusterResponse final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
  struct Motor {
    std::atomic<double> cmd{0};
    std::atomic<unsigned long> seq{0};
    unsigned long seen = 0;
    double last = 0, force = 0;
    gz::transport::Node::Publisher out;
  };
  std::array<Motor, 2> motors;
  double tau, dead, reverse, limit, timeout;
  gz::transport::Node node;

 public:
  void Configure(const gz::sim::Entity &id, const std::shared_ptr<const sdf::Element> &s,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    tau = s->Get<double>("tau");
    dead = s->Get<double>("deadband");
    reverse = s->Get<double>("reverse_ratio");
    limit = s->Get<double>("limit");
    timeout = s->Get<double>("timeout");
    if (!(tau > 0 && dead >= 0 && limit > dead && reverse > 0 && reverse <= 1 && timeout > 0))
      throw std::invalid_argument("Invalid USV motor parameters");
    const auto root = "/model/" + gz::sim::Model(id).Name(ecm);
    for (int i = 0; i < 2; ++i) {
      auto &m = motors[i];
      const std::string suffix = i ? "/joint/motor_stbd_joint/cmd_thrust"
                                   : "/joint/motor_port_joint/cmd_thrust";
      m.out = node.Advertise<gz::msgs::Double>(root + "_drive" + suffix);
      std::function<void(const gz::msgs::Double &)> receive =
          [&m](const gz::msgs::Double &msg) {
            m.cmd = std::isfinite(msg.data()) ? msg.data() : 0.;
            ++m.seq;
          };
      if (!m.out || !node.Subscribe(root + suffix, receive))
        throw std::runtime_error("USV motor topic setup failed");
    }
  }
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &) override {
    const double dt = std::chrono::duration<double>(info.dt).count();
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (info.paused || dt == 0) return;
    for (auto &m : motors) {
      if (dt < 0 || t < m.last) {
        m.force = 0;
        m.cmd = 0;
        m.last = t;
      }
      const auto seq = m.seq.load();
      if (seq != m.seen) {
        m.last = t;
        m.seen = seq;
      }
      const double u = t-m.last > timeout ? 0 : std::clamp(m.cmd.load(), -limit, limit);
      const double active = std::max(0., std::abs(u)-dead) * limit/(limit-dead);
      const double target = u < 0 ? -reverse*active : active;
      if (dt > 0) m.force += -std::expm1(-dt/tau)*(target-m.force);
      if (std::abs(m.force) < 1e-8 && target == 0) m.force = 0;
      gz::msgs::Double msg;
      msg.set_data(m.force);
      m.out.Publish(msg);
    }
  }
};
}
GZ_ADD_PLUGIN(usv::ThrusterResponse, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
