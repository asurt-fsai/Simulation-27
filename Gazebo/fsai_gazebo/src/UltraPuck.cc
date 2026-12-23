#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace asurt
{
namespace
{
using Cloud = gz::msgs::PointCloudPacked;
constexpr auto rawTopic = "/asurt/velodyne/raw";
constexpr auto calibratedTopic = "/asurt/velodyne/points";
constexpr double pi = 3.14159265358979323846;
constexpr std::array<const char *, 4> floatFields{"x", "y", "z", "intensity"};

struct Point
{
  std::array<float, 4> values;
  std::uint16_t ring;
  std::uint16_t padding{0};
};
static_assert(sizeof(Point) == 20);

struct Weather
{
  std::atomic<double> fogVisibility{0.};
  std::atomic<double> dust{0.};
  std::atomic<double> rain{0.};
};

struct Beam
{
  int row;
  int shift;
  double cosElevation;
  double sinElevation;
};

struct Calibration
{
  int columns{0};
  int rows{0};
  std::vector<Beam> beams;
  std::vector<std::array<double, 2>> azimuths;
};
}

// Resample in the Gazebo process so the dense ray grid stays off IPC.
class UltraPuck final : public gz::sim::System,
                        public gz::sim::ISystemConfigure,
                        public gz::sim::ISystemPreUpdate
{
 public:
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    auto rays = std::make_shared<Calibration>();
    rays->columns = sdf->Get<int>("horizontal_samples");
    rays->rows = sdf->Get<int>("vertical_samples");
    if (rays->columns < 2 || rays->rows < 2)
    {
      gzerr << "Invalid ASURT Ultra Puck sample count\n";
      return;
    }
    for (int column = 0; column < rays->columns - 1; ++column)
    {
      const double azimuth = pi * (2. * column / (rays->columns - 1) - 1.);
      rays->azimuths.push_back({std::cos(azimuth), std::sin(azimuth)});
    }
    auto config = sdf->Clone();
    for (auto beam = config->FindElement("beam"); beam; beam = beam->GetNextElement("beam"))
    {
      const double elevation = beam->Get<double>("elevation");
      const double azimuth = beam->Get<double>("clockwise_azimuth");
      const int row = std::lround((elevation + 25.) * (rays->rows - 1) / 40.);
      const int shift = std::lround(-azimuth * (rays->columns - 1) / 360.);
      if (row < 0 || row >= rays->rows || std::abs(shift) >= rays->columns - 1)
      {
        gzerr << "Invalid ASURT Ultra Puck beam calibration\n";
        return;
      }
      const double rayElevation = (40. * row / (rays->rows - 1) - 25.) * pi / 180.;
      rays->beams.push_back({row, shift, std::cos(rayElevation), std::sin(rayElevation)});
    }
    if (rays->beams.size() != 32)
    {
      gzerr << "Missing ASURT Ultra Puck ray grid or 32-beam calibration\n";
      return;
    }
    calibration = std::move(rays);
    publisher = node.Advertise<Cloud>(calibratedTopic);
    node.Subscribe<gz::msgs::Double_V>("/weather/road_state", [state = weather](const auto &msg)
    {
      if (msg.data_size() >= 8)
      {
        state->fogVisibility.store(msg.data(5));
        state->dust.store(msg.data(6));
        state->rain.store(msg.data(7));
      }
    });
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &) override
  {
    if (info.dt < decltype(info.dt)::zero())
      nextCheck = info.simTime;
    if (!publisher || info.simTime < nextCheck)
      return;
    nextCheck = info.simTime + std::chrono::milliseconds(200);
    const bool needed = publisher.HasConnections();
    if (needed && !subscribed)
    {
      // Gazebo transport can still finish a queued callback during unsubscribe.
      // Capture the immutable data and publisher instead of the world system.
      subscribed = node.Subscribe<gz::msgs::LaserScan>(rawTopic,
          [pub = publisher, rays = calibration, conditions = weather](const gz::msgs::LaserScan &scan) mutable
          {
            OnScan(scan, pub, *rays, *conditions);
          });
    }
    else if (!needed && subscribed)
    {
      node.Unsubscribe(rawTopic);
      subscribed = false;
    }
  }

 private:
  static void OnScan(const gz::msgs::LaserScan &source, gz::transport::Node::Publisher &publisher,
                     const Calibration &rays, const Weather &weather)
  {
    const int sampleCount = rays.columns * rays.rows;
    if (source.count() != static_cast<unsigned>(rays.columns) ||
        source.vertical_count() != static_cast<unsigned>(rays.rows) ||
        source.ranges_size() != sampleCount || source.intensities_size() != sampleCount)
      return;
    Cloud output;
    *output.mutable_header() = source.header();
    for (std::size_t i = 0; i < floatFields.size(); ++i)
    {
      auto *field = output.add_field();
      field->set_name(floatFields[i]);
      field->set_offset(i * sizeof(float));
      field->set_count(1);
      field->set_datatype(Cloud::Field::FLOAT32);
    }
    auto *ringField = output.add_field();
    ringField->set_name("ring");
    ringField->set_offset(offsetof(Point, ring));
    ringField->set_count(1);
    ringField->set_datatype(Cloud::Field::UINT16);
    // Match the installed adapter's dry optical loss, general dropout and
    // relative changes under precipitation, fog and dust.
    const double visibility = weather.fogVisibility.load();
    const double fog = visibility > 0. ? std::clamp(38. / visibility, 0., 1.) : 0.;
    const double dust = weather.dust.load();
    const double rain = weather.rain.load();
    const double extinction = .012 * std::pow(rain, .85) + .085 * fog * fog + .030 * dust * dust;
    const auto &stamp = source.header().stamp();
    std::minstd_rand rng(static_cast<unsigned>(stamp.sec() * 1000003u + stamp.nsec()));
    std::uniform_real_distribution<float> sample(0.f, 1.f);
    std::normal_distribution<double> rangeNoise(0., .02);
    const int columns = rays.columns - 1;
    auto &data = *output.mutable_data();
    data.reserve(columns * rays.beams.size() * sizeof(Point));
    for (std::size_t id = 0; id < rays.beams.size(); ++id)
    {
      const auto [row, shift, cosElevation, sinElevation] = rays.beams[id];
      int column = (columns + shift) % columns;
      for (int i = 0; i < columns; ++i)
      {
        const int index = row * rays.columns + column;
        const auto [cosAzimuth, sinAzimuth] = rays.azimuths[column];
        if (++column == columns)
          column = 0;
        double range = source.ranges(index);
        if (!std::isfinite(range) || sample(rng) < .02f)
          continue;
        range = std::clamp(range + rangeNoise(rng), source.range_min(), source.range_max());
        // Gazebo's GPU ray intensity is the material retro value. Use a
        // diffuse baseline where the SDF has no calibrated retro material.
        const double intensity = source.intensities(index);
        const double reflectance = std::isfinite(intensity) && intensity > 0. ? std::clamp(intensity, 0., 1.) : .32;
        const double dry = reflectance * std::exp(-.004 * range);
        const double transmission = std::exp(-extinction * range);
        const double signal = dry * transmission;
        const double weak = 1. - std::clamp(signal / .12, 0., 1.);
        const double loss = (1. - transmission) * (.15 + .85 * weak) +
            .10 * (1. - std::clamp(dry / .15, 0., 1.));
        if (sample(rng) < loss)
          continue;
        const double horizontal = range * cosElevation;
        const Point point{{static_cast<float>(horizontal * cosAzimuth), static_cast<float>(horizontal * sinAzimuth),
                           static_cast<float>(range * sinElevation), static_cast<float>(signal)},
                          static_cast<std::uint16_t>(id)};
        data.append(reinterpret_cast<const char *>(&point), sizeof(point));
      }
    }
    output.set_height(1);
    output.set_width(data.size() / sizeof(Point));
    output.set_point_step(sizeof(Point));
    output.set_row_step(data.size());
    output.set_is_bigendian(false);
    output.set_is_dense(true);
    publisher.Publish(output);
  }

  std::shared_ptr<Weather> weather = std::make_shared<Weather>();
  std::shared_ptr<const Calibration> calibration;
  gz::transport::Node node;
  gz::transport::Node::Publisher publisher;
  std::chrono::steady_clock::duration nextCheck{};
  bool subscribed{false};
};
}

GZ_ADD_PLUGIN(asurt::UltraPuck, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
