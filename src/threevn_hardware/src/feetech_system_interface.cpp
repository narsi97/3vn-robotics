// Copyright 2026 3VN Systems
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "threevn_hardware/feetech_system_interface.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include "threevn_hardware/serial_transport.hpp"
#include "threevn_hardware/tcp_transport.hpp"

namespace threevn
{
namespace hardware
{

namespace
{
rclcpp::Logger logger()
{
  return rclcpp::get_logger("FeetechSystemInterface");
}

template<typename Map>
std::string lookup(const Map & map, const std::string & key, const std::string & fallback)
{
  const auto it = map.find(key);
  return it == map.end() ? fallback : it->second;
}

bool hasInterface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces, const std::string & name)
{
  return std::any_of(
    interfaces.begin(), interfaces.end(),
    [&name](const hardware_interface::InterfaceInfo & i) {return i.name == name;});
}

std::string position(const std::string & joint)
{
  return joint + "/" + hardware_interface::HW_IF_POSITION;
}

std::string velocity(const std::string & joint)
{
  return joint + "/" + hardware_interface::HW_IF_VELOCITY;
}

std::string effort(const std::string & joint)
{
  return joint + "/" + hardware_interface::HW_IF_EFFORT;
}

/// Not one of ros2_control's standard names: a servo's own temperature,
/// degrees C. joint_state_broadcaster publishes it on /dynamic_joint_states.
constexpr char kTemperature[] = "temperature";

std::string temperature(const std::string & joint)
{
  return joint + "/" + kTemperature;
}

/// A hardware or joint parameter as a number, or `fallback` when absent.
/// Throws std::invalid_argument when present and not a number.
template<typename Map>
double number(const Map & map, const std::string & key, double fallback)
{
  const auto it = map.find(key);
  if (it == map.end() || it->second.empty()) {
    return fallback;
  }
  std::size_t used = 0;
  const double value = std::stod(it->second, &used);
  if (used != it->second.size()) {
    throw std::invalid_argument(key);
  }
  return value;
}

/// Bytes from Present_Position (56) to Present_Temperature (63), inclusive.
constexpr uint8_t kStatusBlockSize =
  feetech::reg::kPresentTemperature - feetech::reg::kPresentPosition + 1;
}  // namespace

void FeetechSystemInterface::setTransport(std::unique_ptr<Transport> transport)
{
  transport_ = std::move(transport);
}

void FeetechSystemInterface::fail(const std::string & why)
{
  last_fault_ = why;
  RCLCPP_ERROR(logger(), "%s", why.c_str());
}

hardware_interface::CallbackReturn FeetechSystemInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  last_fault_.clear();

  const auto & info = params.hardware_info;
  transport_kind_ = lookup(info.hardware_parameters, "transport", "serial");
  endpoint_ = lookup(info.hardware_parameters, "endpoint", "/dev/ttyACM0");
  if (transport_kind_ != "serial" && transport_kind_ != "tcp") {
    // An unknown transport is refused here. Accepting it and behaving
    // as serial would be a configuration that silently means something
    // else.
    fail("transport '" + transport_kind_ + "' is not one of: serial, tcp");
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    baud_ = std::stoi(lookup(info.hardware_parameters, "baud", "1000000"));
    control_rate_hz_ = std::stod(lookup(info.hardware_parameters, "control_rate_hz", "50"));
    response_timeout_ms_ =
      std::stoi(lookup(info.hardware_parameters, "response_timeout_ms", "10"));
  } catch (const std::exception &) {
    fail("baud, control_rate_hz and response_timeout_ms must be numbers");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // What the first sessions on the real arm taught (PR #39): replies go
  // missing now and then, a move faster than 0.5 rad/s is not one to
  // make yet, and a supply that sags or a joint that falls far behind
  // its goal is a reason to stop. Every one of these is a number in the
  // profile, emitted by describe(); only the retry has a default that
  // does anything, so a description without them behaves as it did.
  try {
    const auto & hw = info.hardware_parameters;
    read_retries_ = static_cast<int>(number(hw, "read_retries", 1));
    max_velocity_ = number(hw, "max_velocity", 0.0);
    track_limit_ = number(hw, "track_limit", 0.0);
    watch_supply_sag_ = number(hw, "watch_supply_sag", 0.0);
    watch_temperature_c_ = static_cast<int>(number(hw, "watch_temperature_c", 0));
    watch_load_ = number(hw, "watch_load", 0.0);
    watch_load_for_s_ = number(hw, "watch_load_for_s", 0.0);
  } catch (const std::exception &) {
    fail(
      "read_retries, max_velocity, track_limit and the watch_* parameters "
      "must be numbers");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (read_retries_ < 0 || read_retries_ > 5 || max_velocity_ < 0.0 || track_limit_ < 0.0) {
    fail("read_retries must be 0-5, and max_velocity and track_limit not negative");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Half a second short of answers ends the link, whatever the loop rate.
  stale_limit_ = static_cast<uint32_t>(std::max(5.0, control_rate_hz_ * 0.5));

  joints_.clear();
  ids_.clear();
  std::set<int> seen;
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      fail("joint '" + joint.name + "' must have exactly one position command interface");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (!hasInterface(joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
      !hasInterface(joint.state_interfaces, hardware_interface::HW_IF_VELOCITY))
    {
      fail("joint '" + joint.name + "' must have position and velocity state interfaces");
      return hardware_interface::CallbackReturn::ERROR;
    }

    Joint entry;
    entry.name = joint.name;
    entry.position = std::numeric_limits<double>::quiet_NaN();
    entry.goal = std::numeric_limits<double>::quiet_NaN();
    entry.reports_effort = hasInterface(joint.state_interfaces, hardware_interface::HW_IF_EFFORT);
    entry.reports_temperature = hasInterface(joint.state_interfaces, kTemperature);
    int id = -1;
    try {
      // No default for the id. A joint that does not say which servo
      // it is must not be guessed at: two joints sharing an id means
      // two servos answering one packet.
      id = std::stoi(lookup(joint.parameters, "id", ""));
      entry.calibration.zero_count = std::stoi(
        lookup(joint.parameters, "zero_count", std::to_string(feetech::kCentreCount)));
      entry.calibration.direction = std::stoi(lookup(joint.parameters, "direction", "1"));
    } catch (const std::exception &) {
      fail(
        "joint '" + joint.name + "' needs an integer `id` parameter "
        "(and integer zero_count and direction, if given)");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (entry.reports_effort) {
      // No default here either. A load is a percentage; turning it into
      // N.m needs to know what 100 % is, and a guess would put a number
      // on /joint_states that looks measured and is not.
      try {
        entry.full_load_effort = std::stod(lookup(joint.parameters, "full_load_effort", ""));
      } catch (const std::exception &) {
        entry.full_load_effort = 0.0;
      }
      if (!(entry.full_load_effort > 0.0)) {
        fail(
          "joint '" + joint.name + "' has an effort state interface, so it needs a "
          "positive `full_load_effort` parameter: the effort at 100 % servo load");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    try {
      entry.min_rad = number(
        joint.parameters, "min_rad", -std::numeric_limits<double>::infinity());
      entry.max_rad = number(
        joint.parameters, "max_rad", std::numeric_limits<double>::infinity());
      entry.torque_limit = static_cast<int>(number(joint.parameters, "torque_limit", 1000));
      entry.p_gain = static_cast<int>(number(joint.parameters, "p_gain", 0));
    } catch (const std::exception &) {
      fail("joint '" + joint.name + "': min_rad, max_rad, torque_limit and p_gain must be numbers");
      return hardware_interface::CallbackReturn::ERROR;
    }
    entry.stall_ok = lookup(joint.parameters, "stall_ok", "false") == "true";
    if (!(entry.min_rad < entry.max_rad)) {
      fail("joint '" + joint.name + "': min_rad must be below max_rad");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (entry.torque_limit < 1 || entry.torque_limit > 1000) {
      fail("joint '" + joint.name + "': torque_limit is of 1000, and above 0");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (entry.p_gain < 0 || entry.p_gain > 64) {
      fail("joint '" + joint.name + "': p_gain is 1-64, or 0 to leave the servo's own");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (id < 0 || id > 253) {
      fail("joint '" + joint.name + "': id " + std::to_string(id) + " is not 0-253");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (!seen.insert(id).second) {
      fail(
        "joint '" + joint.name + "' repeats bus id " + std::to_string(id) +
        "; every servo needs its own");
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (entry.calibration.direction != 1 && entry.calibration.direction != -1) {
      fail("joint '" + joint.name + "': direction must be 1 or -1");
      return hardware_interface::CallbackReturn::ERROR;
    }
    entry.id = static_cast<uint8_t>(id);
    ids_.push_back(entry.id);
    joints_.push_back(entry);
  }
  if (joints_.empty()) {
    fail("the description names no joints");
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool FeetechSystemInterface::transact(
  const std::vector<uint8_t> & request, const std::vector<uint8_t> & ids,
  std::map<uint8_t, feetech::Status> & replies)
{
  replies.clear();

  // Throw away anything still in the pipe. A reply that arrives late
  // belongs to the question before this one, and taking it for this
  // one's answer would report where the arm WAS.
  uint8_t buffer[256];
  for (int drained = 0; drained < 16; ++drained) {
    const int n = transport_->read(buffer, sizeof(buffer));
    if (n < 0) {
      return false;
    }
    if (n == 0) {
      break;
    }
  }
  parser_.reset();

  if (!transport_->write(request.data(), request.size())) {
    return false;
  }

  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(response_timeout_ms_);
  while (replies.size() < ids.size()) {
    const int n = transport_->read(buffer, sizeof(buffer));
    if (n < 0) {
      return false;
    }
    if (n > 0) {
      parser_.push(buffer, static_cast<std::size_t>(n));
      feetech::Status status;
      while (parser_.next(status)) {
        // Only an id that was asked. Anything else on the line is not
        // an answer to this.
        if (std::find(ids.begin(), ids.end(), status.id) != ids.end()) {
          replies[status.id] = status;
        }
      }
      continue;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    // Nothing yet. A reply is ten bytes at a megabaud, so the wait is
    // for the USB adapter, not the servo.
    std::this_thread::sleep_for(std::chrono::microseconds(200));
  }
  return replies.size() == ids.size();
}

bool FeetechSystemInterface::readPositions(std::vector<uint8_t> & silent, int retries)
{
  silent.clear();
  // Position, speed, load, voltage and temperature are adjacent, so one
  // request fetches all five. Eight bytes instead of four per servo:
  // at a megabaud that is 32 microseconds more for the whole arm.
  //
  // On the real arm a reply goes missing now and then (seen on the Mac's
  // own bus code, which retries every read). A servo that did not answer
  // is asked again, on its own, before the cycle counts it as silent: a
  // second request costs a millisecond, a stale cycle costs a joint's
  // state.
  std::map<uint8_t, feetech::Status> got;
  std::vector<uint8_t> asking = ids_;
  for (int attempt = 0; attempt <= retries && !asking.empty(); ++attempt) {
    if (attempt == 1) {
      ++retried_reads_;
    }
    std::map<uint8_t, feetech::Status> replies;
    transact(
      feetech::encodeSyncRead(feetech::reg::kPresentPosition, kStatusBlockSize, asking), asking,
      replies);
    for (const auto & reply : replies) {
      const auto & data = reply.second.params;
      // A reply of the wrong size, or with a position no shaft can be
      // at, is not an answer. It is never held on.
      if (data.size() == kStatusBlockSize &&
        feetech::isPosition(feetech::fromBytes(data[0], data[1])))
      {
        got[reply.first] = reply.second;
      }
    }
    asking.clear();
    for (const auto id : ids_) {
      if (got.find(id) == got.end()) {
        asking.push_back(id);
      }
    }
  }

  for (auto & joint : joints_) {
    const auto it = got.find(joint.id);
    if (it == got.end()) {
      silent.push_back(joint.id);
      continue;
    }
    const auto & data = it->second.params;
    const int count = feetech::fromBytes(data[0], data[1]);
    const int speed = feetech::fromSignMagnitude(feetech::fromBytes(data[2], data[3]), 15);
    const int load = feetech::fromSignMagnitude(feetech::fromBytes(data[4], data[5]), 10);
    joint.position = feetech::toRadians(count, joint.calibration);
    // Tenths of a percent, sign in bit 10. The sign is the servo's
    // direction of push, so it is turned into the joint's direction the
    // same way position and speed are.
    joint.load = joint.calibration.direction * (load / 1000.0);
    joint.volts = data[6] / 10.0;
    joint.temperature = data[7];
    joint.error = it->second.error;
    set_state(position(joint.name), joint.position);
    set_state(velocity(joint.name), feetech::toRadiansPerSecond(speed, joint.calibration));
    if (joint.reports_effort) {
      set_state(effort(joint.name), joint.load * joint.full_load_effort);
    }
    if (joint.reports_temperature) {
      set_state(temperature(joint.name), static_cast<double>(joint.temperature));
    }

    if (joint.error != 0) {
      RCLCPP_WARN_THROTTLE(
        logger(), clock_, 5000, "servo %u (%s) reports fault flags 0x%02X",
        joint.id, joint.name.c_str(), joint.error);
    }
  }
  return silent.empty();
}

bool FeetechSystemInterface::readServoSetup()
{
  // Asked once, at configure: what each servo will and will not do,
  // whatever it is told. Three tries each, as for the ping.
  for (auto & joint : joints_) {
    std::map<uint8_t, feetech::Status> reply;
    bool heard = false;
    for (int attempt = 0; attempt < 3 && !heard; ++attempt) {
      heard = transact(
        feetech::encodeRead(joint.id, feetech::reg::kMinPositionLimit, 4), {joint.id}, reply) &&
        reply[joint.id].params.size() == 4;
    }
    if (!heard) {
      fail("servo " + std::to_string(joint.id) + " (" + joint.name +
        ") did not answer a read of its position limits");
      return false;
    }
    const auto & limits = reply[joint.id].params;
    joint.servo_min = feetech::fromBytes(limits[0], limits[1]);
    joint.servo_max = feetech::fromBytes(limits[2], limits[3]);
    if (joint.servo_max > feetech::kMaxCount || joint.servo_min >= joint.servo_max) {
      fail("servo " + std::to_string(joint.id) + " (" + joint.name + ") keeps its goals to " +
        std::to_string(joint.servo_min) + ".." + std::to_string(joint.servo_max) +
        " counts, which leaves it no travel. Check them with scripts/servo_limits.py show.");
      return false;
    }

    heard = false;
    for (int attempt = 0; attempt < 3 && !heard; ++attempt) {
      heard = transact(
        feetech::encodeRead(joint.id, feetech::reg::kMode, 1), {joint.id}, reply) &&
        reply[joint.id].params.size() == 1;
    }
    if (!heard) {
      fail("servo " + std::to_string(joint.id) + " (" + joint.name +
        ") did not answer a read of its mode");
      return false;
    }
    if (reply[joint.id].params[0] != 0) {
      fail("servo " + std::to_string(joint.id) + " (" + joint.name + ") is in mode " +
        std::to_string(reply[joint.id].params[0]) +
        ", not position mode (0): a goal would not mean a place");
      return false;
    }

    char gain[48] = "";
    if (joint.p_gain > 0) {
      int was = 0;
      if (!writeGain(joint, was)) {
        return false;
      }
      std::snprintf(
        gain, sizeof(gain), "; P %d%s", joint.p_gain,
        was == joint.p_gain ? "" : (" (was " + std::to_string(was) + ")").c_str());
    }

    const double a = feetech::toRadians(joint.servo_min, joint.calibration);
    const double b = feetech::toRadians(joint.servo_max, joint.calibration);
    char setup[64] = "";
    if (std::isfinite(joint.min_rad) || std::isfinite(joint.max_rad)) {
      std::snprintf(
        setup, sizeof(setup), "; this setup %+.2f..%+.2f rad", joint.min_rad, joint.max_rad);
    }
    RCLCPP_INFO(
      logger(), "%s (id %u): servo goal limits %d..%d counts (%+.2f..%+.2f rad)%s%s",
      joint.name.c_str(), joint.id, joint.servo_min, joint.servo_max, std::min(a, b),
      std::max(a, b), setup, gain);
  }
  return true;
}

bool FeetechSystemInterface::readByte(uint8_t id, uint8_t address, int & value)
{
  std::map<uint8_t, feetech::Status> reply;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (transact(feetech::encodeRead(id, address, 1), {id}, reply) &&
      reply[id].params.size() == 1)
    {
      value = reply[id].params[0];
      return true;
    }
  }
  return false;
}

bool FeetechSystemInterface::writeGain(const Joint & joint, int & was)
{
  // Only with the EEPROM lock shut: then the gain lasts until power-off
  // and the servo's stored one comes back, so nothing here changes the
  // servo for good. An open lock is someone's unfinished EEPROM write.
  int lock = -1;
  if (!readByte(joint.id, feetech::reg::kLock, lock) ||
    !readByte(joint.id, feetech::reg::kPositionP, was))
  {
    fail("servo " + std::to_string(joint.id) + " (" + joint.name +
      ") did not answer a read of its gain and EEPROM lock");
    return false;
  }
  if (lock != 1) {
    fail("servo " + std::to_string(joint.id) + " (" + joint.name + ") has its EEPROM lock " +
      "open (register 55 = " + std::to_string(lock) + "): a gain written now would stay " +
      "after power-off. Power the servo off and on, then start again.");
    return false;
  }
  int now = was;
  for (int attempt = 0; attempt < 3 && now != joint.p_gain; ++attempt) {
    std::map<uint8_t, feetech::Status> reply;
    transact(
      feetech::encodeWrite(
        joint.id, feetech::reg::kPositionP, {static_cast<uint8_t>(joint.p_gain)}),
      {joint.id}, reply);
    if (!readByte(joint.id, feetech::reg::kPositionP, now)) {
      now = -1;
    }
  }
  if (now != joint.p_gain) {
    fail("servo " + std::to_string(joint.id) + " (" + joint.name + ") did not take P " +
      std::to_string(joint.p_gain) + " (reads " + std::to_string(now) + ")");
    return false;
  }
  return true;
}

bool FeetechSystemInterface::writeTorque(bool enabled)
{
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> values;
  for (const auto id : ids_) {
    values.push_back({id, {static_cast<uint8_t>(enabled ? 1 : 0)}});
  }
  const auto packet = feetech::encodeSyncWrite(feetech::reg::kTorqueEnable, 1, values);
  return transport_->write(packet.data(), packet.size());
}

bool FeetechSystemInterface::writeTorqueLimits()
{
  // RAM, so every start sets them: a range test that stopped part way
  // leaves a joint weak, and a power cycle puts the EEPROM's back.
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> values;
  for (const auto & joint : joints_) {
    values.push_back({joint.id, feetech::toBytes(static_cast<uint16_t>(joint.torque_limit))});
  }
  const auto packet = feetech::encodeSyncWrite(feetech::reg::kTorqueLimit, 2, values);
  return transport_->write(packet.data(), packet.size());
}

int FeetechSystemInterface::goalCount(const Joint & joint, double radians) const
{
  // The servo clamps a goal to its own limits anyway. Clamping here too
  // means the goal this interface remembers is the goal the servo has.
  const int count = feetech::toCount(radians, joint.calibration);
  return std::min(std::max(count, joint.servo_min), joint.servo_max);
}

bool FeetechSystemInterface::writeGoals(const std::vector<double> & radians)
{
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> values;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const int count = goalCount(joints_[i], radians[i]);
    values.push_back({joints_[i].id, feetech::toBytes(static_cast<uint16_t>(count))});
  }
  const auto packet = feetech::encodeSyncWrite(feetech::reg::kGoalPosition, 2, values);
  return transport_->write(packet.data(), packet.size());
}

std::string FeetechSystemInterface::checkGuards(double dt)
{
  // The same reasons to stop as scripts/pick_place.py, the code that has
  // moved the real arm, with the profile's thresholds. Each is something
  // a servo reports about itself, so each is checked every cycle.
  char why[256];
  double lowest = std::numeric_limits<double>::infinity();
  for (auto & joint : joints_) {
    lowest = std::min(lowest, joint.volts);
    if (joint.error & feetech::fault::kStop) {
      std::snprintf(
        why, sizeof(why), "%s (servo %u) raised fault flags 0x%02X "
        "(0x02 angle sensor, 0x04 overheat, 0x08 overcurrent, 0x20 overload)",
        joint.name.c_str(), joint.id, joint.error);
      return why;
    }
    if (watch_temperature_c_ > 0 && joint.temperature >= watch_temperature_c_) {
      std::snprintf(
        why, sizeof(why), "%s (servo %u) is at %d C", joint.name.c_str(), joint.id,
        joint.temperature);
      return why;
    }
    if (joint.stall_ok) {
      continue;
    }
    if (watch_load_ > 0.0 && std::fabs(joint.load) >= watch_load_) {
      joint.loaded_for += dt;
      if (joint.loaded_for >= watch_load_for_s_) {
        std::snprintf(
          why, sizeof(why), "%s at %.0f%% load for %.1f s: pushing on something, or "
          "carrying more than it can", joint.name.c_str(), std::fabs(joint.load) * 100.0,
          joint.loaded_for);
        return why;
      }
    } else {
      joint.loaded_for = 0.0;
    }
    // A joint far behind its goal has hit something, or lost torque: a
    // servo that browned out and restarted is limp, and falls.
    if (track_limit_ > 0.0 && std::fabs(joint.position - joint.goal) > track_limit_) {
      std::snprintf(
        why, sizeof(why), "%s is %.2f rad from its goal (more than %.2f): it hit something, "
        "or lost torque", joint.name.c_str(), std::fabs(joint.position - joint.goal),
        track_limit_);
      return why;
    }
  }
  // One low reading is noise on a shared supply; three in a row, 60 ms
  // at 50 Hz, is a supply that is sagging under the arm.
  if (watch_supply_sag_ > 0.0 && volts_at_activation_ > 0.0 &&
    lowest < volts_at_activation_ * (1.0 - watch_supply_sag_))
  {
    if (++sag_cycles_ >= 3) {
      std::snprintf(
        why, sizeof(why), "the supply sagged to %.1f V from %.1f V", lowest,
        volts_at_activation_);
      return why;
    }
  } else {
    sag_cycles_ = 0;
  }
  return "";
}

void FeetechSystemInterface::hold(const std::string & why)
{
  // Every goal becomes where the joint is now, torque on: nothing keeps
  // pushing on what it ran into, and nothing drops. What the Mac's own
  // bus code does on any error, for the same reason.
  holding_ = true;
  hold_reason_ = why;
  std::vector<double> here;
  for (auto & joint : joints_) {
    if (std::isfinite(joint.position)) {
      joint.goal = joint.position;
    }
    here.push_back(joint.goal);
  }
  if (transport_ && transport_->isOpen() && active_) {
    writeGoals(here);
  }
  RCLCPP_ERROR(
    logger(), "HOLDING, torque on: %s. Support the arm, then stop the stack (Ctrl-C) and "
    "it goes limp.", why.c_str());
}

hardware_interface::CallbackReturn FeetechSystemInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  last_fault_.clear();
  if (!transport_) {
    if (transport_kind_ == "tcp") {
      transport_ = std::make_unique<TcpTransport>(endpoint_);
    } else {
      transport_ = std::make_unique<SerialTransport>(endpoint_, baud_);
    }
  }
  if (!transport_->open()) {
    fail("cannot open the servo bus: " + transport_->lastError());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Every servo the description names must be on the bus, and say so,
  // before anything is allowed to come up. Five answering out of six
  // is an arm with one joint nobody is controlling. Three tries each:
  // one lost reply is not a missing servo.
  std::string missing;
  for (const auto & joint : joints_) {
    std::map<uint8_t, feetech::Status> reply;
    bool heard = false;
    for (int attempt = 0; attempt < 3 && !heard; ++attempt) {
      heard = transact(feetech::encodePing(joint.id), {joint.id}, reply);
    }
    if (!heard) {
      missing += (missing.empty() ? "" : ", ") + joint.name +
        " (id " + std::to_string(joint.id) + ")";
    }
  }
  if (!missing.empty()) {
    fail(
      "no answer on " + endpoint_ + " from: " + missing +
      ". Check power, the bus cable, and that each servo was given its id.");
    transport_->close();
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!readServoSetup()) {
    transport_->close();
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::vector<uint8_t> silent;
  if (!readPositions(silent, 3)) {
    fail("the servos answered a ping but not a position read");
    transport_->close();
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    logger(), "%zu servos answering on %s (%s)", joints_.size(), endpoint_.c_str(),
    transport_kind_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FeetechSystemInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  last_fault_.clear();
  stale_cycles_ = 0;
  link_lost_ = false;
  holding_ = false;
  hold_reason_.clear();
  sag_cycles_ = 0;

  std::vector<uint8_t> silent;
  if (!readPositions(silent, 3)) {
    fail("cannot read where the arm is, so it will not be powered");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Nothing is powered into a state the arm cannot be held in. Each of
  // these is a reason to refuse, not to correct: correcting means moving.
  double lowest = std::numeric_limits<double>::infinity();
  for (const auto & joint : joints_) {
    lowest = std::min(lowest, joint.volts);
    if (joint.error & feetech::fault::kStop) {
      char why[160];
      std::snprintf(
        why, sizeof(why), "%s (servo %u) reports fault flags 0x%02X: power it off and on "
        "before torque goes on", joint.name.c_str(), joint.id, joint.error);
      fail(why);
      return hardware_interface::CallbackReturn::ERROR;
    }
    // The servo clamps every goal to its limits. Holding a joint that
    // is outside them would pull it to the nearer one, at full speed.
    const int count = feetech::toCount(joint.position, joint.calibration);
    if (count < joint.servo_min || count > joint.servo_max) {
      fail(joint.name + " is at count " + std::to_string(count) + ", outside the " +
        std::to_string(joint.servo_min) + ".." + std::to_string(joint.servo_max) +
        " its servo keeps goals to: torque on would pull it there. Move it inside by hand.");
      return hardware_interface::CallbackReturn::ERROR;
    }
    // And a joint outside the range this setup allows would be driven
    // back into it by the first command. Not on its own: by hand.
    if (joint.position < joint.min_rad || joint.position > joint.max_rad) {
      char why[200];
      std::snprintf(
        why, sizeof(why), "%s is at %+.2f rad, outside the %+.2f..%+.2f rad this setup "
        "allows (a measured stop, kept clear of). Turn it back by hand.", joint.name.c_str(),
        joint.position, joint.min_rad, joint.max_rad);
      fail(why);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  volts_at_activation_ = lowest;

  // ORDER MATTERS. The goal is set to where each joint already is, and
  // only then is torque enabled. The other way round, every servo
  // drives to whatever its goal register happened to hold the moment
  // it is powered -- at full speed, with the arm wherever it was left.
  std::vector<double> here;
  for (auto & joint : joints_) {
    here.push_back(joint.position);
    joint.goal = joint.position;
    joint.loaded_for = 0.0;
    // And the controllers start from here too. Without this the first
    // command they could send is NaN or zero, and zero is a pose.
    set_command(position(joint.name), joint.position);
  }
  if (!writeGoals(here) || !writeTorque(true) || !writeTorqueLimits()) {
    fail("cannot write to the servo bus: " + transport_->lastError());
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_ = true;

  char cap[48] = "";
  if (max_velocity_ > 0.0) {
    std::snprintf(cap, sizeof(cap), ", goals capped at %.2f rad/s", max_velocity_);
  }
  RCLCPP_INFO(
    logger(), "torque enabled; holding the pose the arm was found in (supply %.1f V%s)",
    volts_at_activation_, cap);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FeetechSystemInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Release torque on the way out, as the 3VN arm's interface does:
  // servos left energised after deactivation are an arm holding a pose
  // that nothing is controlling.
  //
  // On this arm that means it goes LIMP and settles under its own
  // weight. That is why the profile has a `rest` pose, and why the arm
  // is driven there before it is stopped.
  active_ = false;
  if (transport_ && transport_->isOpen()) {
    release();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

void FeetechSystemInterface::release()
{
  // Said out loud: on a real bench this is the line that says the arm is
  // about to settle, and a released arm that does not settle is a servo
  // that did not hear.
  if (writeTorque(false)) {
    RCLCPP_INFO(logger(), "torque off on all %zu servos: the arm is limp", joints_.size());
  } else {
    RCLCPP_WARN(
      logger(), "torque off was sent but the bus write failed: %s. If the arm still holds, "
      "switch its power off.", transport_->lastError().c_str());
  }
}

hardware_interface::CallbackReturn FeetechSystemInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  if (transport_) {
    if (transport_->isOpen()) {
      writeTorque(false);
    }
    transport_->close();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FeetechSystemInterface::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // The controller manager calls this, not on_deactivate, when read() or
  // write() returns ERROR, and takes the controllers out of service. The
  // arm stays where it is, held: a lost reply or a dipping supply is not
  // a reason to drop it. A bus that is gone cannot be told anything, and
  // its servos hold their last goal by themselves.
  if (!holding_) {
    // Where it is NOW, if the bus still answers: the last reading is a
    // cycle old, and a cycle of a moving joint is a jolt back.
    if (transport_ && transport_->isOpen()) {
      std::vector<uint8_t> silent;
      readPositions(silent, 0);
    }
    hold(last_fault_.empty() ? std::string("the hardware reported an error") : last_fault_);
  }
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FeetechSystemInterface::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // After a clean stop on_deactivate has released the arm already; after
  // an error it is still held (on_error), and this is where it lets go.
  const bool held = active_ || holding_;
  active_ = false;
  if (transport_) {
    if (transport_->isOpen()) {
      if (held) {
        release();
      } else {
        writeTorque(false);
      }
    }
    transport_->close();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type FeetechSystemInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!transport_ || !transport_->isOpen()) {
    return hardware_interface::return_type::ERROR;
  }
  if (holding_) {
    return hardware_interface::return_type::ERROR;
  }

  std::vector<uint8_t> silent;
  if (readPositions(silent, read_retries_)) {
    stale_cycles_ = 0;
    link_lost_ = false;
    if (active_) {
      const std::string why = checkGuards(std::clamp(period.seconds(), 0.0, 0.1));
      if (!why.empty()) {
        last_fault_ = why;
        hold(why);
        return hardware_interface::return_type::ERROR;
      }
    }
    return hardware_interface::return_type::OK;
  }

  // One missed reply is a glitch and the last known state stands. A
  // servo that stays quiet is a robot whose position is no longer
  // known, and that is reported as an error so the controller manager
  // can act -- rather than logged while the controllers carry on
  // against a snapshot.
  ++stale_cycles_;
  if (!link_lost_ && stale_cycles_ >= stale_limit_) {
    link_lost_ = true;
    std::string who;
    for (const auto id : silent) {
      who += (who.empty() ? "" : ", ") + std::to_string(id);
    }
    last_fault_ = "no answer from servo id(s) " + who + " for " +
      std::to_string(stale_cycles_) + " cycles; link lost";
    RCLCPP_ERROR(logger(), "%s", last_fault_.c_str());
  }
  return link_lost_ ? hardware_interface::return_type::ERROR :
         hardware_interface::return_type::OK;
}

hardware_interface::return_type FeetechSystemInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!transport_ || !transport_->isOpen()) {
    return hardware_interface::return_type::ERROR;
  }
  if (holding_) {
    return hardware_interface::return_type::ERROR;
  }

  // How far a goal may move this cycle. The period the controller
  // manager measured, but never more than two nominal cycles: after a
  // stall the goal does not catch up in one jump.
  const double nominal = 1.0 / control_rate_hz_;
  double dt = period.seconds();
  if (!(dt > 0.0)) {
    dt = nominal;
  }
  dt = std::min(dt, 2.0 * nominal);
  const double step = max_velocity_ > 0.0 ? max_velocity_ * dt :
    std::numeric_limits<double>::infinity();

  std::vector<double> goals;
  for (auto & joint : joints_) {
    const double command = get_command<double>(position(joint.name));
    if (!std::isfinite(joint.goal)) {
      // Never activated: nothing is known, so say nothing to the servos
      // rather than guess.
      return hardware_interface::return_type::OK;
    }
    // Not finite means nothing has commanded this joint. Hold the last
    // goal. Sending zero would drive it to the reference pose.
    double target = std::isfinite(command) ? command : joint.goal;
    // The range this setup allows, then no faster than the cap. The
    // controllers' own limits are the description's; a table clamp is
    // not in the description.
    target = std::min(std::max(target, joint.min_rad), joint.max_rad);
    target = joint.goal + std::min(std::max(target - joint.goal, -step), step);
    // And what the servo will take: the goal remembered is the one it has.
    joint.goal = feetech::toRadians(goalCount(joint, target), joint.calibration);
    if (std::fabs(joint.goal - target) < feetech::kRadiansPerCount) {
      joint.goal = target;     // not rounded to a count, or a slow move never starts
    }
    goals.push_back(joint.goal);
  }

  if (!writeGoals(goals)) {
    RCLCPP_ERROR_THROTTLE(
      logger(), clock_, 2000, "bus write failed: %s", transport_->lastError().c_str());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace hardware
}  // namespace threevn

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  threevn::hardware::FeetechSystemInterface, hardware_interface::SystemInterface)
