#include <algorithm>
#include <array>
#include <atomic>
#include <unordered_map>
#include <unordered_set>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/eigen3/Conversions.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/physics/Events.hh>
#include <gz/transport/Node.hh>

namespace asurt
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr double pi = 3.141592653589793;
constexpr std::array<const char *, 4> corners{
    "front_left", "front_right", "rear_left", "rear_right"};

struct Command
{
  double throttle{0}, brake{1}, steering{0};
  bool handbrake{true};
  double gear{1};
};

struct SuspensionSpring
{
  double preload{}, stiffness{}, damping{};
};

double Clamp(double value, double low, double high)
{
  return std::clamp(value, low, high);
}
}

class DriveSystem final : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate
{
 public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &events) override
  {
    model = gz::sim::Model(entity);
    body = gz::sim::Link(model.LinkByName(ecm, "base_link"));
    if (!body.Valid(ecm))
      return;
    body.EnableVelocityChecks(ecm);
    for (size_t i = 0; i < corners.size(); ++i)
    {
      const std::string name(corners[i]);
      wheels[i] = gz::sim::Joint(model.JointByName(ecm, name + "_wheel_joint"));
      steering[i] = gz::sim::Joint(model.JointByName(ecm, name + "_steer_joint"));
      suspension[i] = gz::sim::Joint(model.JointByName(ecm, name + "_suspension_joint"));
      if (!wheels[i].Valid(ecm) || !steering[i].Valid(ecm) || !suspension[i].Valid(ecm))
      {
        gzerr << "ASURT missing joints for " << name << "\n";
        return;
      }
      wheels[i].EnableVelocityCheck(ecm);
      steering[i].EnablePositionCheck(ecm);
      suspension[i].EnablePositionCheck(ecm);
      const gz::sim::Link wheel(model.LinkByName(ecm, name + "_wheel"));
      for (const auto collision : wheel.Collisions(ecm))
      {
        tireSurfaces.emplace(collision, i);
        ecm.CreateComponent(collision, gz::sim::components::EnableContactSurfaceCustomization(true));
      }
    }
    roadContacts = events.Connect<gz::sim::events::CollectContactSurfaceProperties>(
      [this](const gz::sim::Entity &first, const gz::sim::Entity &second, const auto &,
             const auto &, const auto &normal, const auto &, size_t, auto &params)
      {
        const bool firstIsRoad = groundSurfaces.count(first);
        if (!firstIsRoad && !groundSurfaces.count(second))
          return;
        const auto tire = tireSurfaces.find(firstIsRoad ? second : first);
        if (tire != tireSurfaces.end())
        {
          params.frictionCoeff = grip;
          params.secondaryFrictionCoeff = grip;
          const auto i = tire->second;
          if (normal)
          {
            const auto tangent = lateralAxes[i] - *normal * lateralAxes[i].Dot(*normal);
            if (tangent.SquaredLength() > 1e-8)
              params.firstFrictionalDirection = gz::math::eigen3::convert(tangent.Normalized());
          }
          groundContact = true;
          ++contactSamples;
        }
      });
    gearing = sdf->Get<double>("final_drive_ratio");
    serviceBrake = sdf->Get<double>("service_brake_nm");
    handBrake = sdf->Get<double>("handbrake_nm");
    parkSpeed = sdf->Get<double>("park_settle_speed_mps");
    dragArea = sdf->Get<double>("drag_area_m2");
    timeout = sdf->Get<double>("command_timeout_s");
    steerRate = sdf->Get<double>("steering_rate_limit_rad_s");
    steerGain = sdf->Get<double>("steering_position_gain");
    wheelbase = sdf->Get<double>("wheelbase_m");
    track = sdf->Get<double>("track_m");
    speedLimit = sdf->Get<double>("speed_limit_mps");
    if (const auto springs = sdf->FindElement("suspension"))
      for (size_t i = 0; i < corners.size(); ++i)
      {
        const auto corner = springs->FindElement(corners[i]);
        if (!corner)
        {
          gzerr << "ASURT missing suspension settings for " << corners[i] << "\n";
          return;
        }
        springsByCorner[i] = {corner->Get<double>("preload"),
                              corner->Get<double>("rate"), corner->Get<double>("damping")};
        suspension[i].EnableVelocityCheck(ecm);
      }
    const auto motor = sdf->FindElement("motor");
    if (!motor)
      return;
    maxRpm = motor->Get<double>("max_rpm");
    coastDamping = motor->Get<double>("damping_zero_throttle");
    fullDamping = motor->Get<double>("damping_full_throttle");
    for (auto point = motor->FindElement("point"); point; point = point->GetNextElement("point"))
    {
      double rpm, torque;
      if (!(std::istringstream(point->Get<std::string>()) >> rpm >> torque) ||
          !std::isfinite(rpm) || !std::isfinite(torque) ||
          (!curve.empty() && rpm <= curve.back().first))
      {
        gzerr << "ASURT motor curve has an invalid point\n";
        return;
      }
      curve.emplace_back(rpm, torque);
    }
    if (curve.size() < 2)
      return;
    const auto topic = "/model/" + model.Name(ecm);
    state = transport.Advertise<gz::msgs::Double_V>(topic + "/drive_state");
    ready = transport.Subscribe(topic + "/drive", &DriveSystem::Receive, this);
    transport.Advertise(topic + "/place_parked", &DriveSystem::QueuePlacement, this);
    transport.Subscribe(topic + "/road_grip", &DriveSystem::SetGrip, this);
    transport.Subscribe("/weather/road_state", &DriveSystem::RoadTemperature, this);
    if (ready)
      gzmsg << "ASURT calibrated drivetrain ready at " << topic << "/drive\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
  {
    if (!ready || info.paused)
      return;
    const bool grounded = std::exchange(groundContact, false);
    if (resettingVelocity)
    {
      ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(model.Entity());
      ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(model.Entity());
      resettingVelocity = false;
    }
    std::optional<gz::math::Pose3d> placement;
    {
      std::lock_guard<std::mutex> lock(mutex);
      placement = std::exchange(pendingPlacement, std::nullopt);
    }
    if (placement)
    {
      // The world set_pose service leaves the underlying free-body and joint state intact.
      model.SetWorldPoseCmd(ecm, *placement);
      ecm.SetComponentData<gz::sim::components::LinearVelocityCmd>(model.Entity(), gz::math::Vector3d::Zero);
      ecm.SetComponentData<gz::sim::components::AngularVelocityCmd>(model.Entity(), gz::math::Vector3d::Zero);
      for (size_t i = 0; i < corners.size(); ++i)
      {
        wheels[i].ResetVelocity(ecm, {0.});
        steering[i].ResetPosition(ecm, {0.});
        steering[i].ResetVelocity(ecm, {0.});
        suspension[i].ResetVelocity(ecm, {0.});
      }
      resettingVelocity = true;
      cameraFollowed = false;
      return;
    }
    if (groundSurfaces.empty())
    {
      const gz::sim::World world(gz::sim::worldEntity(ecm));
      const gz::sim::Model ground(world.ModelByName(ecm, "ground_plane"));
      for (const auto link : ground.Links(ecm))
        for (const auto collision : gz::sim::Link(link).Collisions(ecm))
          groundSurfaces.insert(collision);
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt > 0)
      grip += Clamp(targetGrip.load() - grip, -dt * .08, dt * .04);
    Command active;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (std::chrono::duration<double>(Clock::now() - received).count() < timeout)
        active = command;
    }
    const auto velocity = body.WorldLinearVelocity(ecm);
    const auto pose = body.WorldPose(ecm);
    if (!velocity || !pose)
      return;
    const double forward = pose->Rot().RotateVector({1, 0, 0}).Dot(*velocity);
    UpdateChaseCamera(*pose, forward, dt, ecm);
    if (dt > 0)
    {
      const double speed = std::abs(forward);
      const double heat = std::min(26., .6 * speed + active.brake * speed + 1.6 * std::abs(active.steering) * speed);
      const double targetTire = asphaltTemperature.load() + heat;
      tireTemperature += (targetTire - tireTemperature) * (1. - std::exp(-dt / 95.));
    }
    std::array<double, 4> wheelSpeed{};
    for (size_t i = 0; i < corners.size(); ++i)
      wheelSpeed[i] = Measure(wheels[i].Velocity(ecm));

    const double shaftSpeed = gearing * std::abs((wheelSpeed[2] + wheelSpeed[3]) / 2);
    const double rpm = shaftSpeed * 60 / (2 * pi);
    const double damping = coastDamping + active.throttle * (fullDamping - coastDamping);
    const double brake = active.handbrake ? handBrake : active.brake * serviceBrake;
    const double throttle = active.brake > 0 || active.handbrake ? 0 :
      active.throttle * Clamp((speedLimit - std::abs(forward)) / .3, 0, 1);
    const double axleTorque = gearing * (active.gear * throttle * Torque(rpm) -
      damping * gearing * (wheelSpeed[2] + wheelSpeed[3]) / 2);
    for (size_t i = 0; i < corners.size(); ++i)
    {
      const double force = (i >= 2 ? axleTorque / 2 : 0) -
        Clamp(wheelSpeed[i] * 45, -brake, brake);
      wheels[i].SetForce(ecm, {force});
      const auto &spring = springsByCorner[i];
      if (spring.stiffness > 0)
      {
        const double compression = Measure(suspension[i].Position(ecm));
        const double speed = Measure(suspension[i].Velocity(ecm));
        const double restoringForce = spring.preload + spring.stiffness * compression + spring.damping * speed;
        suspension[i].SetForce(ecm, {-restoringForce});
      }
    }

    const double curvature = std::tan(active.steering) / wheelbase;
    double measuredCurvature = 0.;
    std::array<double, 2> frontSteer{};
    for (size_t i = 0; i < steering.size(); ++i)
    {
      const double offset = (i == 0 ? 1 : -1) * track / 2;
      const double target = i < 2 ? std::atan2(wheelbase * curvature, 1 - offset * curvature) : 0;
      const double position = Measure(steering[i].Position(ecm));
      // Keep the contact friction directions aligned with the tyre tread.
      lateralAxes[i] = pose->Rot().RotateVector({-std::sin(position), std::cos(position), 0.});
      if (i < frontSteer.size())
      {
        frontSteer[i] = position;
        const double tangent = std::tan(position);
        measuredCurvature += .5 * tangent / (wheelbase + offset * tangent);
      }
      const double error = target - position;
      // Solve rack motion with the tyre contact constraints. An explicit
      // torque loop from last step's velocity fights the contact impulses.
      steering[i].SetVelocity(ecm, {Clamp(steerGain * error, -steerRate, steerRate)});
    }
    const gz::math::Vector3d planar(velocity->X(), velocity->Y(), 0);
    const double planarSpeed = planar.Length();
    body.AddWorldForce(ecm, -.5 * 1.225 * dragArea * planarSpeed * planar);
    // Hold the parked chassis against solver creep on the asphalt, while
    // allowing vertical suspension motion. Service braking uses wheel torque.
    if (active.handbrake && grounded && planarSpeed < parkSpeed)
    {
      const auto vertical = pose->Rot().RotateVectorReverse({0., 0., velocity->Z()});
      ecm.SetComponentData<gz::sim::components::LinearVelocityCmd>(model.Entity(), vertical);
      ecm.SetComponentData<gz::sim::components::AngularVelocityCmd>(model.Entity(), gz::math::Vector3d::Zero);
      resettingVelocity = true;
    }
    if (info.simTime < lastReport || info.simTime - lastReport >= std::chrono::milliseconds(50))
    {
      gz::msgs::Double_V status;
      for (double value : {rpm, forward, throttle, brake, active.steering, grip, static_cast<double>(contactSamples),
                           std::atan(wheelbase * measuredCurvature), active.handbrake ? 1. : active.brake,
                           tireTemperature, static_cast<double>(active.handbrake), frontSteer[0], frontSteer[1],
                           pose->Rot().Roll(), pose->Rot().Pitch()})
        status.add_data(value);
      for (const auto &corner : suspension)
        status.add_data(Measure(corner.Position(ecm)));
      state.Publish(status);
      lastReport = info.simTime;
    }
  }

 private:
  bool QueuePlacement(const gz::msgs::Pose &request, gz::msgs::Boolean &reply)
  {
    const auto target = gz::msgs::Convert(request);
    std::lock_guard<std::mutex> lock(mutex);
    const bool valid = target.Pos().IsFinite() && target.Rot().IsFinite() &&
        target.Rot() != gz::math::Quaterniond::Zero && command.handbrake && !pendingPlacement;
    if (valid)
      pendingPlacement = target;
    reply.set_data(valid);
    return true;
  }

  static double Measure(const std::optional<std::vector<double>> &measurement)
  {
    return measurement && !measurement->empty() ? measurement->front() : 0;
  }

  void SetGrip(const gz::msgs::Double &message)
  {
    if (std::isfinite(message.data()))
      targetGrip.store(Clamp(message.data(), .65, 1.));
  }

  void RoadTemperature(const gz::msgs::Double_V &message)
  {
    if (message.data_size() >= 5 && std::isfinite(message.data(4)))
      asphaltTemperature.store(message.data(4));
  }

  void Receive(const gz::msgs::Double_V &message)
  {
    if (message.data_size() != 6 ||
        !std::all_of(message.data().begin(), message.data().end(),
                     [](double value) { return std::isfinite(value); }))
      return;
    const double lockAngle = std::atan(wheelbase / (wheelbase / std::tan(pi / 6) + track / 2));
    std::lock_guard<std::mutex> lock(mutex);
    command = {Clamp(message.data(0), 0, 1), Clamp(message.data(1), 0, 1),
               Clamp(message.data(2), -lockAngle, lockAngle), message.data(3) > .5,
               message.data(5) < 0 ? -1.0 : 1.0};
    received = Clock::now();
  }

  void UpdateChaseCamera(const gz::math::Pose3d &pose, double speed, double dt,
                         gz::sim::EntityComponentManager &ecm)
  {
    if (!chaseCameraChecked)
    {
      const gz::sim::World world(gz::sim::worldEntity(ecm));
      chaseCamera = world.ModelByName(ecm, "asurt_chase_camera");
      chaseCameraChecked = true;
    }
    if (chaseCamera == gz::sim::kNullEntity)
      return;

    const double yaw = pose.Rot().Yaw();
    const double pullback = .55 * Clamp(std::abs(speed) / 16., 0., 1.);
    // Snap after car placement. During driving, follow the car in the plane and
    // filter its height and heading. The camera never inherits pitch or roll.
    const bool reset = !cameraFollowed || dt <= 0. ||
        (pose.Pos() - lastCarPosition).Length() > 1. ||
        std::abs(std::remainder(yaw - chaseYaw, 2 * pi)) > .7;
    const double blend = reset ? 1. : -std::expm1(-dt / .17);
    chaseYaw += blend * std::remainder(yaw - chaseYaw, 2 * pi);
    chaseHeight += blend * (pose.Z() - chaseHeight);
    chasePullback += blend * (pullback - chasePullback);
    const double distance = 3.65 + chasePullback;
    const gz::math::Pose3d target(pose.X() - distance * std::cos(chaseYaw),
                                  pose.Y() - distance * std::sin(chaseYaw),
                                  chaseHeight + 1.70, 0., .31, chaseYaw);
    ecm.SetComponentData<gz::sim::components::Pose>(chaseCamera, target);
    lastCarPosition = pose.Pos();
    cameraFollowed = true;
  }

  double Torque(double rpm) const
  {
    if (rpm > maxRpm)
      return 0;
    const auto next = std::upper_bound(curve.begin(), curve.end(), rpm,
      [](double value, const auto &point) { return value < point.first; });
    if (next == curve.begin())
      return next->second;
    const auto previous = next - 1;
    if (next == curve.end())
      return previous->second;
    return previous->second + (next->second - previous->second) *
      (rpm - previous->first) / (next->first - previous->first);
  }

  gz::sim::Link body;
  gz::sim::Model model;
  std::array<gz::sim::Joint, 4> wheels, steering, suspension;
  std::array<SuspensionSpring, 4> springsByCorner{};
  gz::transport::Node transport;
  gz::transport::Node::Publisher state;
  std::vector<std::pair<double, double>> curve;
  std::mutex mutex;
  std::optional<gz::math::Pose3d> pendingPlacement;
  Command command;
  Clock::time_point received{};
  std::chrono::steady_clock::duration lastReport{};
  double gearing{}, serviceBrake{}, handBrake{}, dragArea{}, timeout{}, steerRate{}, steerGain{};
  double parkSpeed{};
  double wheelbase{}, track{}, maxRpm{}, coastDamping{}, fullDamping{}, speedLimit{};
  std::unordered_map<gz::sim::Entity, size_t> tireSurfaces;
  std::unordered_set<gz::sim::Entity> groundSurfaces;
  std::array<gz::math::Vector3d, 4> lateralAxes{};
  gz::common::ConnectionPtr roadContacts;
  std::atomic<double> targetGrip{1.};
  std::atomic<double> asphaltTemperature{22.};
  double tireTemperature{22.};
  double grip{1.};
  unsigned long contactSamples{};
  gz::sim::Entity chaseCamera{gz::sim::kNullEntity};
  gz::math::Vector3d lastCarPosition;
  double chaseYaw{0.}, chaseHeight{0.}, chasePullback{0.};
  bool chaseCameraChecked{false}, cameraFollowed{false};
  bool resettingVelocity{false};
  bool groundContact{false};
  bool ready{false};
};
}

GZ_ADD_PLUGIN(asurt::DriveSystem, gz::sim::System, asurt::DriveSystem::ISystemConfigure,
              asurt::DriveSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(asurt::DriveSystem, "asurt::DriveSystem")
