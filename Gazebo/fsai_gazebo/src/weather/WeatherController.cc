#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/light.pb.h>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/LightCmd.hh>
#include <gz/sim/components/Material.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/VisualCmd.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <sdf/Pbr.hh>

#include "WeatherCommand.hh"

namespace weather_controller
{

/// \brief World plugin: runtime weather control through /weather/control.
///
/// Threading: the service callback runs on a transport thread, so it only
/// parses the text and updates `requested` under a mutex. All ECM access and
/// publishing happens in PreUpdate on the simulation thread.
///
/// SDF parameters (all optional):
///   <light_name>sun</light_name>
///   <rain_topic>/weather/rain/emitter/cmd</rain_topic>
///   <fog_topic>/weather/fog/emitter/cmd</fog_topic>   (repeatable)
///   <sun_visual>sun_visual</sun_visual>    model moved to where the sun is
///   <sun_distance>100</sun_distance>      metres from the origin
///   <scale_diffuse>false</scale_diffuse>   true = dim via diffuse colour
///                                          instead of light intensity
class WeatherController :
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_world,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    // The sun is changed through Gazebo's own /world/<name>/light_config
    // service (the same path "gz service ... light_config" uses).
    const auto *worldName =
        _ecm.Component<gz::sim::components::Name>(_world);
    this->lightService = "/world/" +
        (worldName ? worldName->Data() : std::string("default")) +
        "/light_config";

    this->lightName = _sdf->Get<std::string>("light_name", "sun").first;
    this->world = gz::sim::World(_world);
    this->followVehicle = _sdf->Get<std::string>("follow_vehicle", "").first;
    this->roadState = this->node.Advertise<gz::msgs::Double_V>("/weather/road_state");
    this->scaleDiffuse = _sdf->Get<bool>("scale_diffuse", false).first;
    this->visualName = _sdf->Get<std::string>("sun_visual", "sun_visual").first;
    this->visualDistance = _sdf->Get<double>("sun_distance", 100.0).first;
    // One or more <rain_topic> elements; the total rain rate is split
    // evenly between them so several emitters can tile a large track.
    std::string rainTopics;
    for (auto e = _sdf->FindElement("rain_topic"); e;
         e = e->GetNextElement("rain_topic"))
    {
      const auto t = e->Get<std::string>();
      this->rainPubs.push_back(
          this->node.Advertise<gz::msgs::ParticleEmitter>(t));
      rainTopics += t + " ";
    }
    if (this->rainPubs.empty())
    {
      rainTopics = "/weather/rain/emitter/cmd";
      this->rainPubs.push_back(
          this->node.Advertise<gz::msgs::ParticleEmitter>(rainTopics));
    }

    // One or more <fog_topic> elements; all fog emitters follow one command.
    std::string fogTopics;
    for (auto e = _sdf->FindElement("fog_topic"); e;
         e = e->GetNextElement("fog_topic"))
    {
      const auto t = e->Get<std::string>();
      this->fogPubs.push_back(
          this->node.Advertise<gz::msgs::ParticleEmitter>(t));
      fogTopics += t + " ";
    }
    if (this->fogPubs.empty())
    {
      fogTopics = "/weather/fog/emitter/cmd";
      this->fogPubs.push_back(
          this->node.Advertise<gz::msgs::ParticleEmitter>(fogTopics));
    }

    if (!this->node.Advertise("/weather/control",
                              &WeatherController::HandleRequest, this))
    {
      gzerr << "[WeatherController] could not advertise /weather/control\n";
      return;
    }
    gzmsg << "[WeatherController] ready: /weather/control (light='"
          << this->lightName << "' via " << this->lightService << ", rain='" << rainTopics << "', fog='"
          << fogTopics << "')\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    // Locate the sun lazily and remember its original SDF values.
    if (this->sunEntity == gz::sim::kNullEntity)
    {
      _ecm.Each<gz::sim::components::Name, gz::sim::components::Light>(
        [&](const gz::sim::Entity &_e,
            const gz::sim::components::Name *_n,
            const gz::sim::components::Light *_l) -> bool
        {
          if (_n->Data() == this->lightName)
          {
            this->sunEntity = _e;
            this->baseLight = _l->Data();
            return false;
          }
          return true;
        });

      if (this->sunEntity == gz::sim::kNullEntity)
      {
        if (!this->warnedNoSun)
        {
          gzwarn << "[WeatherController] light '" << this->lightName
                 << "' not found yet; sun commands will wait.\n";
          this->warnedNoSun = true;
        }
      }
      else
      {
        std::lock_guard<std::mutex> lock(this->mutex);
        // Start the shadow state from what the world file actually says.
        const auto d = this->baseLight.Direction();
        this->requested.sunAzimuthDeg =
            std::fmod(std::atan2(d.Y(), d.X()) * 180.0 / M_PI + 360.0, 360.0);
        this->requested.sunElevationDeg =
            std::asin(-d.Normalized().Z()) * 180.0 / M_PI;
        this->baseIntensity = this->baseLight.Intensity();
      }
    }

    // Automatic motion: spin (azimuth) and sweep (elevation), in real time.
    {
      const double dt = std::chrono::duration<double>(
          _info.realTime - this->lastTick).count();
      this->lastTick = _info.realTime;
      std::lock_guard<std::mutex> lock(this->mutex);
      if (!_info.paused)
        AdvanceRoad(this->requested, std::chrono::duration<double>(_info.dt).count());
      if (dt > 0.0 && dt < 1.0 &&
          AdvanceSun(this->requested, dt, this->sweepDir))
        this->dirtySun = true;
    }

    // This world has no server-side renderer, so nobody ever removes the
    // LightCmd component that light_config creates. A stale LightCmd makes
    // every later sun change (intensity, direction) fail to reach the GUI:
    // only the first one works. So we delete it ~120 ms after it appeared,
    // and only send the next sun update once it is gone. Using real time
    // (not sim time) keeps this working while the simulation is paused.
    using ms = std::chrono::milliseconds;
    bool cmdExists = false;
    if (this->sunEntity != gz::sim::kNullEntity)
    {
      cmdExists = _ecm.Component<gz::sim::components::LightCmd>(
          this->sunEntity) != nullptr;
      if (cmdExists)
      {
        if (!this->cmdSeen)
        {
          this->cmdSeen = true;
          this->cmdSeenAt = _info.realTime;
        }
        else if (_info.realTime - this->cmdSeenAt > ms(120))
        {
          _ecm.RemoveComponent<gz::sim::components::LightCmd>(this->sunEntity);
          this->cmdSeen = false;
          cmdExists = false;
        }
      }
      else
      {
        this->cmdSeen = false;
      }
    }
    const bool sunReady = this->sunEntity != gz::sim::kNullEntity &&
        !cmdExists && (_info.realTime - this->lastSunSend) >= ms(250);

    WeatherState snapshot;
    bool sun, rain, fog;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      sun = this->dirtySun && sunReady;
      rain = this->dirtyRain; fog = this->dirtyFog;
      this->dirtySun = this->dirtySun && !sun;  // stays pending until sent
      this->dirtyRain = this->dirtyFog = false;
      snapshot = this->requested;
    }
    if (sun) this->lastSunSend = _info.realTime;
    this->UpdateSunVisual(snapshot, _ecm);
    if (_info.realTime - this->lastRoadUpdate >= ms(200))
    {
      this->lastRoadUpdate = _info.realTime;
      gz::msgs::Double_V road;
      for (double value : {snapshot.wetness, snapshot.standingWater, SurfaceGrip(snapshot),
                           snapshot.airTemperature, snapshot.asphaltTemperature,
                           snapshot.fogOn ? snapshot.fogVisibility : 0., snapshot.dust,
                           snapshot.rainOn ? std::min(1., snapshot.rainRate / 3000.) : 0.})
        road.add_data(value);
      this->roadState.Publish(road);
      if (!this->followVehicle.empty())
      {
        this->ShadeRoad(snapshot, _ecm);
        this->ShadeSky(snapshot, _ecm);
        this->PlacePuddles(snapshot, _ecm);
      }
    }
    if (!this->followVehicle.empty() && (snapshot.rainOn || snapshot.fogOn) &&
        _info.realTime - this->lastWeatherPose >= ms(80))
    {
      this->lastWeatherPose = _info.realTime;
      this->FollowWeather(snapshot, _ecm);
    }

    if (sun) this->ApplySun(snapshot);
    if (rain)
    {
      const double each = snapshot.rainRate / this->rainPubs.size();
      for (auto &pub : this->rainPubs)
        this->PublishEmitter(pub, snapshot.rainOn, each);
      gzmsg << "[WeatherController] rain " << (snapshot.rainOn ? "on" : "off")
            << ", " << snapshot.rainRate << " particles/s over "
            << this->rainPubs.size() << " emitter(s)\n";
    }
    if (fog)
    {
      for (auto &pub : this->fogPubs)
        this->PublishEmitter(pub, snapshot.fogOn, snapshot.fogRate);
      gzmsg << "[WeatherController] fog " << (snapshot.fogOn ? "on" : "off")
            << ", " << snapshot.fogRate << " particles/s\n";
    }
  }

private:
  void PlacePuddles(const WeatherState &weather, gz::sim::EntityComponentManager &ecm)
  {
    const double elevation = weather.standingWater < .017 ? -500. :
        -.015 + .026 * std::sqrt(std::min(1., weather.standingWater / .13));
    if (std::abs(elevation - this->lastPuddleHeight) < .00035)
      return;
    const auto model = this->world.ModelByName(ecm, "asurt_puddles");
    if (model == gz::sim::kNullEntity)
      return;
    ecm.SetComponentData<gz::sim::components::Pose>(model, gz::math::Pose3d(0, 0, elevation, 0, 0, 0));
    this->lastPuddleHeight = elevation;
  }

  std::pair<gz::sim::Entity, sdf::Material> VisualMaterial(
      const std::string &label, gz::sim::EntityComponentManager &ecm)
  {
    std::pair<gz::sim::Entity, sdf::Material> result{gz::sim::kNullEntity, sdf::Material()};
    ecm.Each<gz::sim::components::Visual, gz::sim::components::Name, gz::sim::components::Material>(
        [&](const gz::sim::Entity &entity, const auto *, const auto *name, const auto *material)
        {
          if (name->Data() != label)
            return true;
          result = {entity, material->Data()};
          return false;
        });
    return result;
  }

  void ApplyMaterial(gz::sim::Entity visual, const sdf::Material &material,
                     gz::sim::EntityComponentManager &ecm)
  {
    gz::msgs::Visual command;
    command.set_id(visual);
    *command.mutable_material() = gz::sim::convert<gz::msgs::Material>(material);
    ecm.SetComponentData<gz::sim::components::VisualCmd>(visual, command);
  }

  void ShadeSky(const WeatherState &weather, gz::sim::EntityComponentManager &ecm)
  {
    const double cover = weather.nightOn ? -1. : weather.cloudCover;
    if (std::abs(cover - this->lastSkyCover) < .015)
      return;
    if (this->skyVisual == gz::sim::kNullEntity)
      std::tie(this->skyVisual, this->daySky) = VisualMaterial("asurt_sky_dome", ecm);
    if (this->skyVisual == gz::sim::kNullEntity)
      return;
    const gz::math::Color blue(.23, .53, .76, 1.);
    const gz::math::Color overcast(.18, .21, .26, 1.);
    const auto color = weather.nightOn ? gz::math::Color(.015, .022, .05, 1.) :
        gz::math::Color(blue.R() + (overcast.R() - blue.R()) * cover,
                        blue.G() + (overcast.G() - blue.G()) * cover,
                        blue.B() + (overcast.B() - blue.B()) * cover, 1.);
    auto material = this->daySky;
    material.SetAmbient(color);
    material.SetDiffuse(color);
    this->ApplyMaterial(this->skyVisual, material, ecm);
    this->lastSkyCover = cover;
  }

  void ShadeRoad(const WeatherState &weather, gz::sim::EntityComponentManager &ecm)
  {
    // A thin water film darkens asphalt before pools become apparent.
    const double darkening = std::sqrt(std::max(weather.wetness, weather.standingWater));
    const double gloss = std::clamp(weather.wetness + weather.standingWater, 0., 1.);
    if (std::abs(darkening - this->lastRoadShade) < .015 && std::abs(gloss - this->lastRoadGloss) < .02)
      return;
    if (this->roadVisual == gz::sim::kNullEntity)
      std::tie(this->roadVisual, this->dryAsphalt) = VisualMaterial("asurt_asphalt", ecm);
    if (this->roadVisual == gz::sim::kNullEntity)
      return;
    const auto tint = [darkening](const gz::math::Color &color)
    {
      const double scale = 1. - .64 * darkening;
      return gz::math::Color(color.R() * scale, color.G() * scale, color.B() * scale, color.A());
    };
    auto material = this->dryAsphalt;
    material.SetAmbient(tint(material.Ambient()));
    material.SetDiffuse(tint(material.Diffuse()));
    material.SetSpecular(gz::math::Color(.33 * gloss, .35 * gloss, .39 * gloss, 1.));
    if (const auto *pbr = material.PbrMaterial())
    {
      auto surfaces = *pbr;
      if (const auto *metal = surfaces.Workflow(sdf::PbrWorkflowType::METAL))
      {
        auto workflow = *metal;
        workflow.SetRoughness(std::max(.22, workflow.Roughness() - .62 * gloss));
        surfaces.SetWorkflow(sdf::PbrWorkflowType::METAL, workflow);
        material.SetPbrMaterial(surfaces);
      }
    }
    this->ApplyMaterial(this->roadVisual, material, ecm);
    this->lastRoadShade = darkening;
    this->lastRoadGloss = gloss;
  }

  void FollowWeather(const WeatherState &weather, gz::sim::EntityComponentManager &ecm)
  {
    const auto vehicle = this->world.ModelByName(ecm, this->followVehicle);
    const auto *vehiclePose = ecm.Component<gz::sim::components::Pose>(vehicle);
    if (!vehiclePose)
      return;
    const auto &pose = vehiclePose->Data();
    const double yaw = pose.Rot().Yaw();
    const auto move = [&](const char *name, double ahead, double height, double pitch)
    {
      const auto entity = this->world.ModelByName(ecm, name);
      if (entity == gz::sim::kNullEntity)
        return;
      const gz::math::Pose3d target(pose.X() + ahead * std::cos(yaw), pose.Y() + ahead * std::sin(yaw),
                                   height, 0, pitch, yaw);
      ecm.SetComponentData<gz::sim::components::Pose>(entity, target);
    };
    if (weather.rainOn)
      move("weather_rain", 2, 9.5, M_PI / 2);
    if (weather.fogOn)
      move("weather_fog", 18, 1.8, 0);
  }

  /// Moves the visible sun disc to where the sun is (opposite to the
  /// direction the light travels). Runs every step, so it is smooth even
  /// while the light itself is updated a few times per second.
  void UpdateSunVisual(const WeatherState &_s,
                       gz::sim::EntityComponentManager &_ecm)
  {
    if (this->visualName.empty()) return;
    if (this->visualEntity == gz::sim::kNullEntity)
    {
      _ecm.Each<gz::sim::components::Name, gz::sim::components::Model>(
        [&](const gz::sim::Entity &_e, const gz::sim::components::Name *_n,
            const gz::sim::components::Model *) -> bool
        {
          if (_n->Data() == this->visualName)
          {
            this->visualEntity = _e;
            return false;
          }
          return true;
        });
      if (this->visualEntity == gz::sim::kNullEntity)
      {
        if (!this->warnedNoVisual)
        {
          gzwarn << "[WeatherController] model '" << this->visualName
                 << "' (the visible sun) not found; no sun disc will move.\n";
          this->warnedNoVisual = true;
        }
        return;
      }
    }
    const EffectiveSun e = Effective(_s);
    const int visible = e.meshVisible ? 1 : 0;
    if (e.lightAz == this->lastVisualAz && e.elevation == this->lastVisualEl &&
        visible == this->lastVisible)
      return;
    this->lastVisualAz = e.lightAz;
    this->lastVisualEl = e.elevation;
    this->lastVisible = visible;

    // The mesh sits exactly opposite to the light direction, so the light
    // really "comes from" it. In night mode it is parked far below the
    // ground, where nothing can see it.
    double x = 0, y = 0, z = -300;
    if (e.meshVisible)
      SunSkyPosition(e.lightAz, e.elevation, this->visualDistance, x, y, z);
    _ecm.SetComponentData<gz::sim::components::Pose>(
        this->visualEntity, gz::math::Pose3d(x, y, z, 0, 0, 0));
  }

  /// Always send a COMPLETE light message. A partial message makes Gazebo
  /// reset the omitted fields (intensity, cast_shadows, attenuation) to
  /// protobuf defaults, which is what broke the "restore sun" attempt.
  void ApplySun(const WeatherState &_s)
  {
    const EffectiveSun e = Effective(_s);
    gz::msgs::Light msg = gz::sim::convert<gz::msgs::Light>(this->baseLight);
    msg.set_id(this->sunEntity);

    double x, y, z;
    SunDirectionVector(e.lightAz, e.elevation, x, y, z);
    msg.mutable_direction()->set_x(x);
    msg.mutable_direction()->set_y(y);
    msg.mutable_direction()->set_z(z);

    // colour = the world's own sun colour x the physical tint (orange when
    // the sun is low, bluish at night); brightness = intensity.
    const auto c = this->baseLight.Diffuse();
    float k = 1.0f;
    if (this->scaleDiffuse) k = static_cast<float>(e.intensity);
    else msg.set_intensity(e.intensity * this->baseIntensity);
    msg.mutable_diffuse()->set_r(std::min(1.0f, c.R() * static_cast<float>(e.tintR) * k));
    msg.mutable_diffuse()->set_g(std::min(1.0f, c.G() * static_cast<float>(e.tintG) * k));
    msg.mutable_diffuse()->set_b(std::min(1.0f, c.B() * static_cast<float>(e.tintB) * k));

    msg.set_cast_shadows(e.shadows);
    msg.clear_pose();   // never move the light, only change its look
    msg.set_name(this->lightName);

    if (!this->node.Request(this->lightService, msg,
                            &WeatherController::OnLightReply, this))
    {
      gzerr << "[WeatherController] could not send request to "
            << this->lightService << "\n";
      return;
    }
    gzmsg << "[WeatherController] sun az=" << e.lightAz << " el="
          << e.elevation << " light=" << e.intensity << " shadows="
          << (e.shadows ? "on" : "off") << (_s.autoOn ? " (auto)" : "")
          << (_s.nightOn ? " (night)" : "") << "\n";
  }

  void OnLightReply(const gz::msgs::Boolean &_rep, const bool _ok)
  {
    if (!_ok || !_rep.data())
      gzerr << "[WeatherController] light_config REJECTED the sun update "
            << "(is the UserCommands system loaded and is the light named '"
            << this->lightName << "'?)\n";
  }

  void PublishEmitter(gz::transport::Node::Publisher &_pub, bool _on,
                      double _rate)
  {
    gz::msgs::ParticleEmitter m;
    m.mutable_emitting()->set_data(_on);
    m.mutable_rate()->set_data(static_cast<float>(_rate));
    if (!_pub.Publish(m))
      gzwarn << "[WeatherController] emitter publish failed\n";
  }

  bool HandleRequest(const gz::msgs::StringMsg &_req,
                     gz::msgs::StringMsg &_rep)
  {
    const auto parsed = Parse(_req.data());
    if (!parsed.command)
    {
      _rep.set_data("ERROR: " + parsed.error);
      return true;   // transport succeeded; the error is in the reply text
    }

    std::lock_guard<std::mutex> lock(this->mutex);
    const Command &c = *parsed.command;
    if (c.type == CommandType::Status)
    {
      _rep.set_data("OK: " + Describe(this->requested));
      return true;
    }

    Apply(c, this->requested);
    switch (c.type)
    {
      case CommandType::SunIntensity:
      case CommandType::SunDirection:
      case CommandType::SunSpin:
      case CommandType::SunSweep:
      case CommandType::SunShadowsOn:
      case CommandType::SunShadowsOff:
      case CommandType::SunAutoOn:
      case CommandType::SunAutoOff:
      case CommandType::SunNightOn:
      case CommandType::SunNightOff:
      case CommandType::SunReset:
        this->dirtySun = true; break;
      case CommandType::RainOn:
      case CommandType::RainOff:
      case CommandType::RainRate:
        this->dirtyRain = true; break;
      case CommandType::FogOn:
      case CommandType::FogOff:
      case CommandType::FogRate:
        this->dirtyFog = true; break;
      case CommandType::Reset:
        this->dirtySun = this->dirtyRain = this->dirtyFog = true; break;
      default: break;
    }
    _rep.set_data("OK: " + Describe(this->requested));
    return true;
  }

  gz::transport::Node node;
  std::vector<gz::transport::Node::Publisher> rainPubs, fogPubs;

  std::mutex mutex;
  WeatherState requested;
  bool dirtySun{false}, dirtyRain{false}, dirtyFog{false};

  std::string lightName{"sun"};
  std::string lightService;
  bool scaleDiffuse{false};
  bool warnedNoSun{false};
  gz::sim::World world;
  std::string followVehicle;
  gz::transport::Node::Publisher roadState;
  gz::sim::Entity roadVisual{gz::sim::kNullEntity};
  sdf::Material dryAsphalt;
  gz::sim::Entity skyVisual{gz::sim::kNullEntity};
  sdf::Material daySky;
  double lastSkyCover{-1000.};
  double lastPuddleHeight{-500.};
  std::chrono::steady_clock::duration lastRoadUpdate{};
  double lastRoadShade{0.}, lastRoadGloss{0.};
  std::chrono::steady_clock::duration lastWeatherPose{};
  std::string visualName{"sun_visual"};
  double visualDistance{100.0};
  gz::sim::Entity visualEntity{gz::sim::kNullEntity};
  double lastVisualAz{-1000.0}, lastVisualEl{-1000.0};
  int lastVisible{-1};
  int sweepDir{1};
  bool warnedNoVisual{false};
  std::chrono::steady_clock::duration lastTick{};
  bool cmdSeen{false};
  std::chrono::steady_clock::duration cmdSeenAt{}, lastSunSend{};
  gz::sim::Entity sunEntity{gz::sim::kNullEntity};
  sdf::Light baseLight;
  double baseIntensity{1.0};
};

}  // namespace weather_controller

GZ_ADD_PLUGIN(weather_controller::WeatherController,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(weather_controller::WeatherController,
                    "weather_controller::WeatherController")
