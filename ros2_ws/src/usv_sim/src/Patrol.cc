// Prescribed G1 traffic, driven entirely by simulation time.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

namespace usv {
class Patrol final : public gz::sim::System, public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate {
  gz::sim::Entity id{gz::sim::kNullEntity};
  gz::math::Pose3d center;
  double a{}, b{}, period{}, phase{};
  bool shuttle{};

 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &s,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    id = entity;
    center = s->Get<gz::math::Pose3d>("center");
    a = s->Get<double>("a");
    b = s->Get<double>("b");
    period = s->Get<double>("period");
    phase = s->Get<double>("phase");
    shuttle = s->Get<bool>("shuttle");
    if (!(a > 0 && b > 0 && period > 0))
      throw std::invalid_argument("Patrol requires positive axes and period");
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const double cycles = std::chrono::duration<double>(info.simTime).count()/period + phase;
    const double t = cycles - std::floor(cycles);
    double x, y, yaw;
    if (shuttle) {
      // Each half-cycle: 28 s sailing, 1 s stopped, 6 s turning, 1 s stopped.
      // The return trip retraces the same fairway. All endpoints have zero speed.
      const bool returning = t >= .5;
      const double local = (t - (returning ? .5 : 0.0))*72;
      const double progress = .5*(1-std::cos(GZ_PI*std::min(local/28, 1.0)));
      const double distance = b*(returning ? 1-progress : progress);
      const double u = std::clamp((distance-11.6)/4.6, 0.0, 1.0);
      x = -a*u*u*(3-2*u);
      y = -distance;
      const double turn = std::clamp((local-29)/6, 0.0, 1.0);
      yaw = std::atan2(-1.0, -a*6*u*(1-u)/4.6)
          + GZ_PI*((returning ? 1 : 0) + turn*turn*(3-2*turn));
    } else {
      const double angle = 2*GZ_PI*t;
      x = a*std::cos(angle);
      y = b*std::sin(angle);
      yaw = std::atan2(b*std::cos(angle), -a*std::sin(angle));
    }
    gz::sim::Model(id).SetWorldPoseCmd(ecm,
        center * gz::math::Pose3d(x, y, 0, 0, 0, yaw));
  }
};
}
GZ_ADD_PLUGIN(usv::Patrol, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
