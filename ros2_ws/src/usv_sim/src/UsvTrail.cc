// USV_nav Gazebo GUI overlay plugin: waterline trajectory ribbon for the active USV.
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <QEvent>
#include <QString>

#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/Plugin.hh>
#include <gz/math/Color.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/odometry.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/Marker.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/transport/Node.hh>

namespace usv
{
namespace
{
using Point = gz::math::Vector3d;
using Color = gz::math::Color;

constexpr double kWaterlineZ = 0.045;
constexpr double kSampleInterval = 1.0 / 30.0;
constexpr double kMinStepDist = 0.025;
constexpr double kTrailWindow = 40.0;  // simulation seconds
constexpr double kMaxSegmentGap = 1.5;
constexpr double kHeadHalfWidth = 0.085;
constexpr double kTailHalfWidth = 0.012;
constexpr double kMaxSubSegLen = 0.08;
constexpr std::size_t kShadeCount = 96;
constexpr double kTrailOpacity = 0.58;

struct Sample
{
  double time;
  Point point;
};

Color TrailColor(double fraction)
{
  // Match UAV_slung SlungTrail heatmap ramp: oldest blue -> cyan -> yellow -> orange -> newest red.
  const std::array<Color, 5> stops{{
    {0.11f, 0.35f, 0.92f, 1.0f},
    {0.10f, 0.70f, 0.87f, 1.0f},
    {0.98f, 0.86f, 0.20f, 1.0f},
    {1.00f, 0.43f, 0.10f, 1.0f},
    {0.96f, 0.09f, 0.13f, 1.0f},
  }};
  const double scaled = std::clamp(fraction, 0.0, 1.0) * (stops.size() - 1);
  const auto low = std::min(static_cast<std::size_t>(scaled), stops.size() - 2);
  const double u = scaled - low;
  const auto &a = stops[low];
  const auto &b = stops[low + 1];
  return {
    static_cast<float>(a.R() + u * (b.R() - a.R())),
    static_cast<float>(a.G() + u * (b.G() - a.G())),
    static_cast<float>(a.B() + u * (b.B() - a.B())),
    1.0f};
}

struct Overlay
{
  gz::rendering::VisualPtr visual;
  gz::rendering::MarkerPtr marker;
};

bool Joined(const Sample &from, const Sample &to)
{
  const double dt = to.time - from.time;
  return dt > 0.0 && dt <= kMaxSegmentGap;
}
}  // namespace

class UsvTrail : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(bool showTrail READ ShowTrail WRITE SetShowTrail NOTIFY ShowTrailChanged)

public:
  void LoadConfig(const tinyxml2::XMLElement *pluginElem) override
  {
    this->title = "USV trail";
    auto *window = gz::gui::App()->findChild<gz::gui::MainWindow *>();
    if (!window)
      return;

    std::string configuredTopic;
    if (pluginElem)
    {
      if (const auto *topicElem = pluginElem->FirstChildElement("topic"))
      {
        if (topicElem->GetText())
          configuredTopic = topicElem->GetText();
      }
    }

    if (!configuredTopic.empty())
    {
      node_.Subscribe(configuredTopic, &UsvTrail::OnOdom, this);
    }
    else
    {
      node_.Subscribe("/catamaran/odom", &UsvTrail::OnOdom, this);
      node_.Subscribe("/monohull/odom", &UsvTrail::OnOdom, this);
    }
    window->installEventFilter(this);
  }

  bool ShowTrail() const { return showTrail_.load(); }

  void SetShowTrail(bool value)
  {
    if (showTrail_.exchange(value) != value)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      dirty_ = true;
      emit ShowTrailChanged();
    }
  }

  Q_INVOKABLE void ClearTrail()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    trail_.clear();
    dirty_ = true;
  }

signals:
  void ShowTrailChanged();

protected:
  bool eventFilter(QObject *object, QEvent *event) override
  {
    if (event->type() == gz::gui::events::Render::kType)
      Render();
    return QObject::eventFilter(object, event);
  }

private:
  void OnOdom(const gz::msgs::Odometry &msg)
  {
    const auto &stamp = msg.header().stamp();
    const double t = static_cast<double>(stamp.sec()) + 1e-9 * stamp.nsec();
    const auto &pos = msg.pose().position();
    const Point pt(pos.x(), pos.y(), kWaterlineZ);
    if (!std::isfinite(t) || !pt.IsFinite())
      return;

    std::lock_guard<std::mutex> lock(mutex_);
    if (!trail_.empty() && t < trail_.back().time)
      trail_.clear();

    if (!trail_.empty())
    {
      const double dt = t - trail_.back().time;
      const double dist = pt.Distance(trail_.back().point);
      if (dt < kSampleInterval && dist < kMinStepDist)
        return;
    }

    trail_.push_back({t, pt});
    while (trail_.size() > 1 && t - trail_[1].time >= kTrailWindow)
      trail_.pop_front();
    dirty_ = true;
  }

  Overlay CreateOverlay(const Color &color, double opacity)
  {
    auto visual = scene_->CreateVisual();
    auto marker = scene_->CreateMarker();
    marker->SetType(gz::rendering::MT_TRIANGLE_LIST);
    auto material = scene_->CreateMaterial();
    material->SetDiffuse(color);
    material->SetAmbient(color);
    material->SetEmissive(color);
    material->SetLightingEnabled(false);
    material->SetCastShadows(false);
    material->SetTransparency(1.0 - opacity);
    marker->SetMaterial(material, true);
    scene_->DestroyMaterial(material);
    visual->AddGeometry(marker);
    visual->SetVisibilityFlags(GZ_VISIBILITY_GUI & ~GZ_VISIBILITY_SELECTABLE);
    visual->SetVisible(false);
    scene_->RootVisual()->AddChild(visual);
    return {visual, marker};
  }

  void DrawTrail()
  {
    std::array<bool, kShadeCount> hasPoints{};
    for (const auto &seg : segments_)
      seg.marker->ClearPoints();

    if (trail_.size() > 1)
    {
      const double now = trail_.back().time;
      const double oldest = now - kTrailWindow;

      std::vector<Point> normals;
      normals.reserve(trail_.size());
      for (std::size_t i = 0; i < trail_.size(); ++i)
      {
        const auto &cur = trail_[i];
        const auto &prev = (i > 0 && Joined(trail_[i - 1], cur)) ? trail_[i - 1] : cur;
        const auto &next = (i + 1 < trail_.size() && Joined(cur, trail_[i + 1])) ? trail_[i + 1] : cur;
        Point dir = next.point - prev.point;
        dir.Z(0.0);
        if (dir.Length() < 1e-6)
          dir = Point::UnitX;
        else
          dir.Normalize();
        normals.emplace_back(-dir.Y(), dir.X(), 0.0);
      }

      for (std::size_t i = 1; i < trail_.size(); ++i)
      {
        const auto &a = trail_[i - 1];
        const auto &b = trail_[i];
        const double segDist = a.point.Distance(b.point);
        if (b.time <= oldest || !Joined(a, b) || segDist < 1e-5)
          continue;

        const double fracA = std::clamp(1.0 - (now - a.time) / kTrailWindow, 0.0, 1.0);
        const double fracB = std::clamp(1.0 - (now - b.time) / kTrailWindow, 0.0, 1.0);
        const int shadeSpan = static_cast<int>(
          std::ceil(std::abs(fracB - fracA) * (kShadeCount - 1)));
        const int distSteps = static_cast<int>(std::ceil(segDist / kMaxSubSegLen));
        const int steps = std::max(1, std::max(shadeSpan, distSteps));

        const double wA = kTailHalfWidth + (kHeadHalfWidth - kTailHalfWidth) * fracA;
        const double wB = kTailHalfWidth + (kHeadHalfWidth - kTailHalfWidth) * fracB;
        const Point al = a.point + normals[i - 1] * wA;
        const Point ar = a.point - normals[i - 1] * wA;
        const Point bl = b.point + normals[i] * wB;
        const Point br = b.point - normals[i] * wB;

        for (int s = 0; s < steps; ++s)
        {
          const double u0 = static_cast<double>(s) / steps;
          const double u1 = static_cast<double>(s + 1) / steps;
          const double fracMid = fracA + (fracB - fracA) * ((u0 + u1) * 0.5);
          const auto shade = static_cast<std::size_t>(
            std::lround(std::clamp(fracMid, 0.0, 1.0) * (kShadeCount - 1)));

          const Point p0l = al + (bl - al) * u0;
          const Point p0r = ar + (br - ar) * u0;
          const Point p1l = al + (bl - al) * u1;
          const Point p1r = ar + (br - ar) * u1;

          auto &marker = *segments_[shade].marker;
          for (const Point &p : {p0l, p0r, p1l, p0r, p1r, p1l})
            marker.AddPoint(p, Color::White);
          hasPoints[shade] = true;
        }
      }
    }

    for (std::size_t i = 0; i < kShadeCount; ++i)
      segments_[i].visual->SetVisible(hasPoints[i]);
  }

  void Render()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ShowTrail())
    {
      if (displayed_)
      {
        for (const auto &seg : segments_)
          seg.visual->SetVisible(false);
        displayed_ = false;
      }
      return;
    }

    if (!scene_)
    {
      auto scene = gz::rendering::sceneFromFirstRenderEngine();
      if (!scene || !scene->IsInitialized())
        return;
      for (unsigned int i = 0; i < scene->NodeCount(); ++i)
      {
        const auto camera = std::dynamic_pointer_cast<gz::rendering::Camera>(scene->NodeByIndex(i));
        if (camera && camera->HasUserData("user-camera"))
        {
          const auto user = camera->UserData("user-camera");
          if (const auto *flag = std::get_if<bool>(&user); flag && *flag)
          {
            scene_ = scene;
            break;
          }
        }
      }
      if (!scene_)
        return;

      for (std::size_t i = 0; i < kShadeCount; ++i)
      {
        const double frac = static_cast<double>(i) / (kShadeCount - 1);
        segments_[i] = CreateOverlay(TrailColor(frac), kTrailOpacity);
      }
    }

    if (dirty_ || !displayed_)
    {
      DrawTrail();
      dirty_ = false;
    }
    displayed_ = true;
  }

  std::mutex mutex_;
  std::atomic<bool> showTrail_{false};
  bool displayed_{false};
  bool dirty_{false};
  std::deque<Sample> trail_;
  gz::rendering::ScenePtr scene_;
  std::array<Overlay, kShadeCount> segments_;
  gz::transport::Node node_;
};
}  // namespace usv

GZ_ADD_PLUGIN(usv::UsvTrail, gz::gui::Plugin)

#include "UsvTrail.moc"
