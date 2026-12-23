// Gazebo-independent command parsing, state and sun physics for the weather
// controller. Kept free of gz headers so it can be unit-tested without a
// simulator.
#ifndef WEATHER_CONTROLLER_WEATHER_COMMAND_HH_
#define WEATHER_CONTROLLER_WEATHER_COMMAND_HH_

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
#include <string>

namespace weather_controller
{

constexpr double kPi = 3.14159265358979323846;

// Default sun values, derived from the skidpad world's
// <direction>-0.5 0.1 -0.9</direction> and <diffuse>0.8 0.8 0.8</diffuse>.
constexpr double kDefaultSunAzimuthDeg = 168.69;
constexpr double kDefaultSunElevationDeg = 60.47;

/// The sun lives on the UPPER half of an imaginary sphere around the world:
/// any azimuth (0..360) and an elevation between these limits.
constexpr double kMinElevationDeg = 2.0;
constexpr double kMaxElevationDeg = 90.0;
constexpr double kMoonIntensity = 0.03;        // night-mode light level

/// Everything the controller can be asked to change.
struct WeatherState
{
  // --- sun position (azimuth: direction the LIGHT travels) ---
  double sunAzimuthDeg{kDefaultSunAzimuthDeg};      // 0..360
  double sunElevationDeg{kDefaultSunElevationDeg};  // 2..90 above horizon
  double sunSpinDegPerSec{0.0};     // automatic rotation around the world
  double sunSweepDegPerSec{0.0};    // automatic up/down sweep of the elevation
  // --- sun light ---
  bool   autoOn{false};   // true: brightness/colour/shadows follow elevation
  bool   nightOn{false};  // true: night lighting, sun mesh hidden
  double sunIntensity{1.0};   // manual brightness 0..2 (used when auto is off)
  bool   shadowsOn{true};     // manual shadows (used when auto is off)
  // --- rain ---
  bool   rainOn{false};
  double rainRate{450.0};           // particles / s (total)
  // --- fog ---
  bool   fogOn{false};
  double fogRate{0.0};              // particles / s (density proxy)
  double fogVisibility{65.0};       // Visibility in metres at ground level.
  double dust{0.0};                // Airborne dust intensity, zero to one.
  double wetness{0.0};              // Fractional surface water film.
  double standingWater{0.0};        // Fractional standing water.
  double airTemperature{22.0};      // Weather input, degrees Celsius.
  double asphaltTemperature{22.0};  // Estimated surface temperature.
  double cloudBaseline{0.0};
  double cloudCover{0.0};
};

// Separate precipitation, the water film and slower drainage. These are
// simulator surface states, adapted from ASURT CARLA's road_weather model.
inline void AdvanceRoad(WeatherState &state, double seconds)
{
  if (seconds <= 0)
    return;
  const double rain = state.rainOn ? std::clamp(state.rainRate / 3000., 0., 1.) : 0.;
  const double rainClouds = rain > 0. ? .45 + .5 * rain : 0.;
  const double clouds = std::max(state.cloudBaseline, rainClouds);
  const double cloudTime = state.cloudCover < clouds ? 5. : 22.;
  state.cloudCover = clouds + (state.cloudCover - clouds) * std::exp(-seconds / cloudTime);
  const double solar = state.nightOn ? 0. : std::sin(state.sunElevationDeg * M_PI / 180.) *
      std::clamp(state.sunIntensity, 0., 1.) * (1. - .82 * state.cloudCover);
  const double surfaceTarget = state.airTemperature + 22. * solar - 5. * rain;
  state.asphaltTemperature = surfaceTarget + (state.asphaltTemperature - surfaceTarget) * std::exp(-seconds / 75.);
  const double drying = std::clamp(.0025 + .0045 * solar + .00012 * (state.asphaltTemperature - 20.),
                                  .0008, .010);
  if (rain > 0.)
  {
    const double wetting = .032 * rain;
    const double rate = wetting + drying;
    const double target = wetting / rate;
    state.wetness = target + (state.wetness - target) * std::exp(-rate * seconds);
  }
  else
    state.wetness = std::max(0., state.wetness - drying * seconds);
  const double standing = std::max(0., rain - .28) * state.wetness;
  const double drainSeconds = state.standingWater < standing ? 45. : 28.;
  state.standingWater = standing + (state.standingWater - standing) * std::exp(-seconds / drainSeconds);
  if (standing == 0. && state.standingWater < .0001)
    state.standingWater = 0.;
}

inline double SurfaceGrip(const WeatherState &state)
{
  return 1. - .28 * std::max(state.wetness, state.standingWater) - .07 * state.standingWater;
}

enum class CommandType
{
  SunIntensity, SunDirection, SunSpin, SunSweep, SunShadowsOn, SunShadowsOff,
  SunAutoOn, SunAutoOff, SunNightOn, SunNightOff, SunReset,
  RainOn, RainOff, RainRate,
  FogOn, FogOff, FogRate, FogVisibility, Dust, Wetness, StandingWater,
  AirTemperature,
  CloudCover,
  Status, Reset
};

struct Command
{
  CommandType type;
  double a{0.0};   // first numeric argument
  double b{0.0};   // second numeric argument
};

struct ParseResult
{
  std::optional<Command> command;
  std::string error;     // non-empty when command is empty
};

inline const char *Usage()
{
  return "Supported: sun intensity <0..2> | sun direction <azimuth_deg> "
         "<elevation_deg> | sun spin <deg_per_s -60..60> | "
         "sun sweep <deg_per_s 0..30> | sun shadows on|off | "
         "sun auto on|off | sun night on|off | sun reset | "
         "rain on|off | rain rate <0..5000> | fog on|off | "
         "fog rate <0..500> | fog visibility <8..300> | dust density <0..100> | "
         "road wetness <0..100> | road water <0..100> | air temperature <-20..55> | cloud cover <0..100> | status | reset";
}

inline double Clamp(double v, double lo, double hi)
{
  return std::min(hi, std::max(lo, v));
}

inline double WrapDeg(double d)
{
  return std::fmod(std::fmod(d, 360.0) + 360.0, 360.0);
}

/// Parse a text command such as "sun intensity 0.4".
inline ParseResult Parse(const std::string &_text)
{
  std::istringstream in(_text);
  std::string feature, action;
  in >> feature >> action;

  auto fail = [](const std::string &m) {
    ParseResult r; r.error = m; return r; };
  auto ok = [](Command c) {
    ParseResult r; r.command = c; return r; };

  // Reads exactly n finite numbers and nothing else.
  auto numbers = [&in](int n, double &x, double &y) -> bool {
    if (!(in >> x)) return false;
    if (n == 2 && !(in >> y)) return false;
    std::string extra;
    if (in >> extra) return false;
    return std::isfinite(x) && (n == 1 || std::isfinite(y));
  };
  // Reads exactly "on" or "off" and nothing else.
  auto onOff = [&in](bool &on) -> bool {
    std::string mode, extra;
    if (!(in >> mode) || (in >> extra)) return false;
    if (mode == "on") { on = true; return true; }
    if (mode == "off") { on = false; return true; }
    return false;
  };

  if (feature.empty()) return fail("Empty command. " + std::string(Usage()));

  if (feature == "status" && action.empty())
    return ok({CommandType::Status});
  if (feature == "reset" && action.empty())
    return ok({CommandType::Reset});

  double x = 0, y = 0;
  bool on = false;
  if (feature == "sun")
  {
    if (action == "intensity")
    {
      if (!numbers(1, x, y)) return fail("sun intensity needs one number");
      return ok({CommandType::SunIntensity, Clamp(x, 0.0, 2.0)});
    }
    if (action == "direction")
    {
      if (!numbers(2, x, y))
        return fail("sun direction needs <azimuth_deg> <elevation_deg>");
      return ok({CommandType::SunDirection, WrapDeg(x),
                 Clamp(y, kMinElevationDeg, kMaxElevationDeg)});
    }
    if (action == "spin")
    {
      if (!numbers(1, x, y)) return fail("sun spin needs one number (deg/s)");
      return ok({CommandType::SunSpin, Clamp(x, -60.0, 60.0)});
    }
    if (action == "sweep")
    {
      if (!numbers(1, x, y)) return fail("sun sweep needs one number (deg/s)");
      return ok({CommandType::SunSweep, Clamp(x, 0.0, 30.0)});
    }
    if (action == "shadows")
    {
      if (!onOff(on)) return fail("sun shadows needs 'on' or 'off'");
      return ok({on ? CommandType::SunShadowsOn : CommandType::SunShadowsOff});
    }
    if (action == "auto")
    {
      if (!onOff(on)) return fail("sun auto needs 'on' or 'off'");
      return ok({on ? CommandType::SunAutoOn : CommandType::SunAutoOff});
    }
    if (action == "night")
    {
      if (!onOff(on)) return fail("sun night needs 'on' or 'off'");
      return ok({on ? CommandType::SunNightOn : CommandType::SunNightOff});
    }
    if (action == "reset") return ok({CommandType::SunReset});
  }
  else if (feature == "air" && action == "temperature")
  {
    if (!numbers(1, x, y) || x < -20. || x > 55.)
      return fail("air temperature needs a number between -20 and 55 °C");
    return ok({CommandType::AirTemperature, x});
  }
  else if (feature == "cloud" && action == "cover")
  {
    if (!numbers(1, x, y) || x < 0. || x > 100.)
      return fail("cloud cover needs a percentage between 0 and 100");
    return ok({CommandType::CloudCover, x / 100.});
  }
  else if ((feature == "dust" && action == "density") ||
           (feature == "road" && (action == "wetness" || action == "water")))
  {
    if (!numbers(1, x, y) || x < 0. || x > 100.)
      return fail(feature + " " + action + " needs a percentage between 0 and 100");
    const auto type = feature == "dust" ? CommandType::Dust :
        (action == "wetness" ? CommandType::Wetness : CommandType::StandingWater);
    return ok({type, x / 100.});
  }
  else if (feature == "rain")
  {
    if (action == "on")  return ok({CommandType::RainOn});
    if (action == "off") return ok({CommandType::RainOff});
    if (action == "rate")
    {
      if (!numbers(1, x, y)) return fail("rain rate needs one number");
      return ok({CommandType::RainRate, Clamp(x, 0.0, 5000.0)});
    }
  }
  else if (feature == "fog")
  {
    if (action == "on")  return ok({CommandType::FogOn});
    if (action == "off") return ok({CommandType::FogOff});
    if (action == "visibility")
    {
      if (!numbers(1, x, y) || x < 8. || x > 300.)
        return fail("fog visibility needs a distance between 8 and 300 metres");
      return ok({CommandType::FogVisibility, x});
    }
    if (action == "rate")
    {
      if (!numbers(1, x, y)) return fail("fog rate needs one number");
      return ok({CommandType::FogRate, Clamp(x, 0.0, 500.0)});
    }
  }
  return fail("Unknown command '" + _text + "'. " + std::string(Usage()));
}

// ------------------------------------------------------------ sun physics

/// Relative optical air mass (Kasten & Young 1989): 1 at the zenith,
/// about 38 at the horizon.
inline double AirMass(double elDeg)
{
  const double el = Clamp(elDeg, 0.0, 90.0);
  return 1.0 / (std::sin(el * kPi / 180.0) +
                0.50572 * std::pow(el + 6.07995, -1.6364));
}

/// Sunlight reaching the ground relative to the sun at the zenith.
/// Brightness: Meinel's atmospheric transmission 0.7^(AM^0.678), which gives
/// about 100 % at the zenith, ~26 % at air mass 10 and ~2 % at the horizon.
/// Colour: Rayleigh-like extinction removes blue fastest, then green, so a
/// low sun is dimmer AND redder. The cosine law (surfaces facing the sun are
/// brighter) is done by the renderer, so it is NOT included here.
struct Sunlight { double intensity, r, g, b; };

inline Sunlight SunlightAt(double elDeg)
{
  const double am = std::max(1.0, AirMass(elDeg));   // never below 1
  const double intensity = std::pow(0.7, std::pow(am, 0.678) - 1.0);
  // channel extinction per air mass (red 0.050, green 0.098, blue 0.200),
  // expressed relative to red so the strongest channel stays at 1
  return {intensity, 1.0, std::exp(-0.048 * (am - 1.0)),
          std::exp(-0.150 * (am - 1.0))};
}

/// What the light and the sun mesh should actually do right now.
struct EffectiveSun
{
  double lightAz;     // direction the light travels (deg)
  double elevation;   // sun elevation above the horizon (deg)
  double bearing;     // where the sun is in the sky (deg, = lightAz + 180)
  double intensity;   // final intensity multiplier
  double tintR, tintG, tintB;   // colour multipliers (largest = 1)
  bool   shadows;
  bool   meshVisible; // false in night mode
};

inline EffectiveSun Effective(const WeatherState &s)
{
  EffectiveSun e{};
  e.lightAz = s.sunAzimuthDeg;
  e.elevation = s.sunElevationDeg;
  e.bearing = WrapDeg(s.sunAzimuthDeg + 180.0);
  e.meshVisible = !s.nightOn;
  if (s.nightOn)
  {
    e.intensity = kMoonIntensity;            // faint, cool moonlight
    e.tintR = 0.70; e.tintG = 0.80; e.tintB = 1.0;
    e.shadows = false;
  }
  else if (s.autoOn)
  {
    const Sunlight l = SunlightAt(s.sunElevationDeg);
    e.intensity = l.intensity;
    e.tintR = l.r; e.tintG = l.g; e.tintB = l.b;
    e.shadows = true;                         // always while the sun is up
  }
  else
  {
    e.intensity = s.sunIntensity;
    e.tintR = e.tintG = e.tintB = 1.0;
    e.shadows = s.shadowsOn;
  }
  return e;
}

/// Leave auto mode and keep the scene exactly as it looks right now
/// (brightness and shadows become the manual values).
inline void LeaveAuto(WeatherState &s)
{
  if (s.autoOn)
  {
    WeatherState day = s;
    day.nightOn = false;
    const EffectiveSun e = Effective(day);
    s.sunIntensity = Clamp(e.intensity, 0.0, 2.0);
    s.shadowsOn = e.shadows;
  }
  s.autoOn = false;
}

/// Apply a parsed command to the state.
inline void Apply(const Command &c, WeatherState &s)
{
  switch (c.type)
  {
    // brightness / shadows are manual controls: they leave auto mode
    case CommandType::SunIntensity:
      LeaveAuto(s); s.sunIntensity = c.a; break;
    case CommandType::SunShadowsOn:  LeaveAuto(s); s.shadowsOn = true;  break;
    case CommandType::SunShadowsOff: LeaveAuto(s); s.shadowsOn = false; break;
    // position / motion work in both modes
    case CommandType::SunDirection:
      s.sunAzimuthDeg = c.a; s.sunElevationDeg = c.b; break;
    case CommandType::SunSpin:  s.sunSpinDegPerSec = c.a; break;
    case CommandType::SunSweep: s.sunSweepDegPerSec = c.a; break;
    case CommandType::SunAutoOn:  s.autoOn = true; break;
    case CommandType::SunAutoOff: LeaveAuto(s); break;
    case CommandType::SunNightOn:  s.nightOn = true; break;
    case CommandType::SunNightOff: s.nightOn = false; break;
    case CommandType::SunReset:
      s.autoOn = false; s.nightOn = false; s.shadowsOn = true;
      s.sunIntensity = 1.0;
      s.sunSpinDegPerSec = 0.0; s.sunSweepDegPerSec = 0.0;
      s.sunAzimuthDeg = kDefaultSunAzimuthDeg;
      s.sunElevationDeg = kDefaultSunElevationDeg;
      break;
    case CommandType::RainOn:  s.rainOn = true;  break;
    case CommandType::RainOff: s.rainOn = false; break;
    case CommandType::RainRate: s.rainRate = c.a; break;
    case CommandType::FogOn:   s.fogOn = true;  break;
    case CommandType::FogOff:  s.fogOn = false; break;
    case CommandType::FogRate: s.fogRate = c.a; break;
    case CommandType::FogVisibility: s.fogVisibility = c.a; break;
    case CommandType::Dust: s.dust = c.a; break;
    case CommandType::Wetness: s.wetness = c.a; break;
    case CommandType::StandingWater: s.standingWater = c.a; break;
    case CommandType::AirTemperature: s.airTemperature = c.a; break;
    case CommandType::CloudCover: s.cloudBaseline = c.a; break;
    case CommandType::Reset:   s = WeatherState{}; break;
    case CommandType::Status:  break;
  }
}

/// Advance the automatic motion by `dt` seconds. The azimuth turns at the
/// spin rate; the elevation sweeps up and down between the limits, bouncing
/// at both ends (`sweepDir` is +1 going up, -1 going down). Together they
/// trace a spiral over the upper hemisphere. Returns true if anything moved.
inline bool AdvanceSun(WeatherState &s, double dt, int &sweepDir)
{
  bool moved = false;
  if (s.sunSpinDegPerSec != 0.0)
  {
    s.sunAzimuthDeg = WrapDeg(s.sunAzimuthDeg + s.sunSpinDegPerSec * dt);
    moved = true;
  }
  if (s.sunSweepDegPerSec > 0.0)
  {
    double el = s.sunElevationDeg + sweepDir * s.sunSweepDegPerSec * dt;
    for (int i = 0;
         i < 8 && (el > kMaxElevationDeg || el < kMinElevationDeg); ++i)
    {
      if (el > kMaxElevationDeg)
      {
        el = 2.0 * kMaxElevationDeg - el;
        sweepDir = -1;
      }
      else
      {
        el = 2.0 * kMinElevationDeg - el;
        sweepDir = 1;
      }
    }
    s.sunElevationDeg = Clamp(el, kMinElevationDeg, kMaxElevationDeg);
    moved = true;
  }
  return moved;
}

/// Unit vector the light travels along (from the sun toward the ground).
/// Azimuth is counter-clockwise from +X; elevation is above the horizon.
inline void SunDirectionVector(double azDeg, double elDeg,
                               double &x, double &y, double &z)
{
  const double az = azDeg * kPi / 180.0, el = elDeg * kPi / 180.0;
  x = std::cos(el) * std::cos(az);
  y = std::cos(el) * std::sin(az);
  z = -std::sin(el);
}

/// Where the sun MESH sits in the world: opposite to the direction the light
/// travels, `dist` metres from the origin, so the light really comes from it.
inline void SunSkyPosition(double azDeg, double elDeg, double dist,
                           double &x, double &y, double &z)
{
  double dx, dy, dz;
  SunDirectionVector(azDeg, elDeg, dx, dy, dz);
  x = -dx * dist; y = -dy * dist; z = -dz * dist;
}

inline std::string Describe(const WeatherState &s)
{
  const EffectiveSun e = Effective(s);
  std::ostringstream o;
  o << "sun intensity=" << s.sunIntensity
    << " azimuth=" << e.lightAz << " elevation=" << e.elevation
    << " | rain " << (s.rainOn ? "on" : "off") << " rate=" << s.rainRate
    << " | fog " << (s.fogOn ? "on" : "off") << " rate=" << s.fogRate
    << " | spin=" << s.sunSpinDegPerSec << " sun_bearing=" << e.bearing
    << " sun_elevation=" << e.elevation
    << " | auto=" << (s.autoOn ? "on" : "off")
    << " night=" << (s.nightOn ? "on" : "off")
    << " sweep=" << s.sunSweepDegPerSec << " light=" << e.intensity
    << " shadows=" << (e.shadows ? "on" : "off")
    << " fog_visibility=" << s.fogVisibility << " dust=" << 100. * s.dust
    << " wetness=" << s.wetness << " standing_water=" << s.standingWater
    << " surface_grip=" << SurfaceGrip(s)
    << " air_c=" << s.airTemperature << " asphalt_c=" << s.asphaltTemperature
    << " cloud_base=" << 100. * s.cloudBaseline << " cloud_cover=" << 100. * s.cloudCover;
  return o.str();
}

}  // namespace weather_controller
#endif
