#include "arm_config.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include "json_lite.h"

using json_lite::value;

static double number(const value &obj, const std::string &key, const std::string &where)
{
  const value &v = obj.at(key);
  if (v.kind != value::number_v || !std::isfinite(v.num))
    throw std::runtime_error(where + key + " must be a (finite) number");
  return v.num;
}

static int integer(const value &obj, const std::string &key, const std::string &where, int lo, int hi)
{
  const double v = number(obj, key, where);
  if (v != std::floor(v) || v < lo || v > hi)
    throw std::runtime_error(where + key + " must be a whole number in " + std::to_string(lo) + ".." + std::to_string(hi));
  return static_cast<int>(v);
}

// Highest goal current the motors accept (XM430 Current Limit 1193 x 2.69 mA).
// A larger goal current is rejected by the motor, which then silently keeps
// its previous one -- so it must never be configured.
static constexpr double MAX_CURRENT_LIMIT_MA = 3209.0;

static bool boolean(const value &obj, const std::string &key, const std::string &where)
{
  const value &v = obj.at(key);
  if (v.kind != value::bool_v)
    throw std::runtime_error(where + key + " must be true or false");
  return v.b;
}

static double positive(const value &obj, const std::string &key, const std::string &where)
{
  const double v = number(obj, key, where);
  if (!(v > 0.0))
    throw std::runtime_error(where + key + " must be > 0");
  return v;
}

static crane::dynamics_model read_dynamics(const value &d)
{
  const std::string w = "dynamics.";
  crane::dynamics_model m;
  m.grav = number(d, "grav", w);
  m.m2 = number(d, "m2", w);
  m.m3 = number(d, "m3", w);
  m.m4 = number(d, "m4", w);
  m.c2 = number(d, "c2", w);
  m.c3 = number(d, "c3", w);
  m.c4 = number(d, "c4", w);
  m.l2 = number(d, "l2", w);
  m.l3 = number(d, "l3", w);
  m.Ix2 = number(d, "Ix2", w);
  m.Ix3 = number(d, "Ix3", w);
  m.Iy2 = number(d, "Iy2", w);
  m.J_floor = positive(d, "J_floor", w);
  return m;
}

static joint_settings read_joint(const value &j, int index)
{
  const std::string name = crane::JOINT_NAMES[index];
  const std::string w = "joints." + name + ".";
  joint_settings s;

  s.id = static_cast<uint8_t>(integer(j, "id", w, 0, 252));
  s.active = boolean(j, "active", w);

  // "inertia": "model" (Joint1..Joint3) or a number [kg m^2]
  const value &inertia = j.at("inertia");
  if (inertia.kind == value::string_v && inertia.str == "model")
  {
    if (index > crane::JOINT3_INDEX)
      throw std::runtime_error(w + "inertia: \"model\" is only available for Joint1..Joint3");
    s.inertia_from_model = true;
  }
  else
  {
    s.inertia = positive(j, "inertia", w);
  }

  s.gravity = boolean(j, "gravity", w);
  if (s.gravity && (index < crane::JOINT2_INDEX || index > crane::JOINT4_INDEX))
    throw std::runtime_error(w + "gravity: the model only has gravity terms for Joint2..Joint4");

  s.friction_D = number(j, "friction_D", w);
  s.dob_cutoff = positive(j, "dob_cutoff", w);
  s.kp = number(j, "kp", w);
  s.kd = number(j, "kd", w);
  s.kf = number(j, "kf", w);
  s.current_limit_mA = positive(j, "current_limit_mA", w);
  if (s.current_limit_mA > MAX_CURRENT_LIMIT_MA)
    throw std::runtime_error(w + "current_limit_mA must be <= " + std::to_string(static_cast<int>(MAX_CURRENT_LIMIT_MA)) +
                             " (the motor's own current limit)");
  return s;
}

arm_config load_arm_config(const std::string &dir, const std::string &name)
{
  arm_config cfg;
  cfg.name = name;
  cfg.file = dir + "/" + name + ".json";

  std::ifstream f(cfg.file);
  if (!f)
    throw std::runtime_error("cannot open " + cfg.file);
  std::stringstream ss;
  ss << f.rdbuf();

  try
  {
    const value root = json_lite::parse(ss.str());
    cfg.enabled = boolean(root, "enabled", "");

    cfg.bilateral_role = root.at("bilateral_role").str;
    if (cfg.bilateral_role != "master" && cfg.bilateral_role != "slave")
      throw std::runtime_error("bilateral_role must be \"master\" or \"slave\"");

    const value &port = root.at("port");
#ifdef _WIN32
    cfg.port = port.at("windows").str;
#else
    cfg.port = port.at("linux").str;
#endif
    if (cfg.port.empty())
      throw std::runtime_error("empty port");

    cfg.baudrate = integer(root, "baudrate", "", 9600, 10500000);
    cfg.dynamics = read_dynamics(root.at("dynamics"));

    const value &joints = root.at("joints");
    std::set<int> seen;
    for (int i = 0; i < crane::NUM_JOINTS; ++i)
    {
      const value &j = joints.at(crane::JOINT_NAMES[i]);
      cfg.joints[i] = read_joint(j, i);
      if (!seen.insert(cfg.joints[i].id).second)
        throw std::runtime_error(std::string("joints.") + crane::JOINT_NAMES[i] + ".id " +
                                 std::to_string(cfg.joints[i].id) + " is used by another joint");
    }
  }
  catch (const std::exception &e)
  {
    throw std::runtime_error(cfg.file + ": " + e.what());
  }
  return cfg;
}

static bool same_port(std::string a, std::string b)
{
#ifdef _WIN32
  // COM port names are case-insensitive
  auto upper = [](std::string s) { std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); }); return s; };
  a = upper(a);
  b = upper(b);
#endif
  return a == b;
}

std::vector<arm_config> load_arm_configs(const std::string &dir)
{
  std::vector<arm_config> arms;
  for (const char *name : {"arm1", "arm2"})
    arms.push_back(load_arm_config(dir, name));
  for (size_t a = 0; a < arms.size(); ++a)
    for (size_t b = a + 1; b < arms.size(); ++b)
      if (arms[a].enabled && arms[b].enabled && same_port(arms[a].port, arms[b].port))
        throw std::runtime_error(arms[a].name + " and " + arms[b].name + " are both on port " + arms[a].port +
                                 " -- each arm needs its own U2D2 / port");
  return arms;
}
