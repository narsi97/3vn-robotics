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

/// \file
/// The Feetech hardware interface: the SO-101's third target.
///
/// `target:=feetech`. Everything above this file -- controllers, client,
/// scenarios, tests -- is what already runs against `mock` and `gz`. This
/// is the only code that is different when the arm is real.
///
/// Compare it with Esp32SystemInterface, because the contrast is the
/// lesson. The 3VN arm's hobby servos are open-loop, so that interface
/// needs a microcontroller, a protocol of our own, and a heartbeat to
/// decide what "the device went quiet" means. A bus servo is already a
/// closed-loop controller with a serial port. There is no firmware of
/// ours on the far side: every control cycle the interface asks the
/// servos where they are and tells them where to go.
///
/// What it is responsible for, and nothing else:
///
///   * refusing to start if a servo the description names is not there
///   * never moving the arm on activation: the first goal is wherever
///     the arm already is
///   * converting between a joint's radians and a servo's counts, using
///     the calibration in the robot profile
///   * saying so, as an error the controller manager can act on, when
///     the bus stops answering
///   * passing on what the servos measure about themselves, load and
///     temperature, for joints whose description asks for them
///
/// It talks to a Transport and not to a file descriptor, so all of that
/// is tested against a simulated bus, and the same class runs unchanged
/// over a serial port or a TCP socket.

#ifndef THREEVN_HARDWARE__FEETECH_SYSTEM_INTERFACE_HPP_
#define THREEVN_HARDWARE__FEETECH_SYSTEM_INTERFACE_HPP_

#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "threevn_hardware/feetech_protocol.hpp"
#include "threevn_hardware/transport.hpp"

namespace threevn
{
namespace hardware
{

class FeetechSystemInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(FeetechSystemInterface)

  /// Inject a transport, for tests. Ownership is taken.
  void setTransport(std::unique_ptr<Transport> transport);

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  /// After a read or write returned ERROR. The arm is HELD, torque on,
  /// where it was last seen: letting go here would drop an arm in the
  /// air because a reply went missing or the supply dipped.
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  /// The process is going away. Torque off and the bus closed, whatever
  /// state the hardware was left in: a stopped stack is a limp arm,
  /// including after an error.
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // -- exposed for tests -------------------------------------------

  /// Consecutive read cycles in which not every servo answered.
  uint32_t staleCycles() const {return stale_cycles_;}

  /// True once the bus has been short of answers for longer than the limit.
  bool linkLost() const {return link_lost_;}

  /// Why the last lifecycle transition failed, in words. Empty if it did not.
  const std::string & lastFault() const {return last_fault_;}

  /// True once a guard has stopped the arm: every goal is where the
  /// joint was when it tripped, and commands are no longer followed.
  bool holding() const {return holding_;}

  /// Why the arm is being held, in words. Empty while it is not.
  const std::string & holdReason() const {return hold_reason_;}

  /// Read cycles that needed a retry to hear from every servo.
  uint32_t retriedReads() const {return retried_reads_;}

private:
  struct Joint
  {
    std::string name;
    uint8_t id = 0;
    feetech::Calibration calibration;
    /// Last position the servo reported, radians. NaN until it has.
    double position = 0.0;
    /// Effort at 100 % load, in the joint's units (N.m for a revolute
    /// joint). The servo reports load as a share of what it can deliver;
    /// this turns that share into an effort.
    double full_load_effort = 0.0;
    /// Whether the description gives this joint `effort` and
    /// `temperature` state interfaces. Optional: without them the
    /// interface behaves exactly as it did before they existed.
    bool reports_effort = false;
    bool reports_temperature = false;

    /// The range this SETUP allows, radians: a stop measured on the real
    /// arm (the table clamp), kept clear of. Infinite where nothing
    /// narrower than the description's own limits is known.
    double min_rad = -std::numeric_limits<double>::infinity();
    double max_rad = std::numeric_limits<double>::infinity();
    /// The servo's own goal limits, EEPROM registers 9 and 11, counts.
    /// Read at configure. A goal outside them is clamped by the servo,
    /// and the joint stalls short of where it was sent.
    int servo_min = 0;
    int servo_max = feetech::kMaxCount;
    /// Torque limit written at activation, of 1000. RAM, so a range test
    /// that left it lowered, or a power cycle, is put right every start.
    int torque_limit = 1000;
    /// The servo's position P gain, written at configure with its EEPROM
    /// lock shut, so RAM only, and read back. 0 leaves the servo's own.
    /// Something else (LeRobot) may have changed it since; every start
    /// puts the profile's back.
    int p_gain = 0;
    /// A gripper closes on things: it is expected to stall, work hard and
    /// fall behind its goal. Exempt from the load and tracking guards.
    bool stall_ok = false;

    /// The goal last sent, radians: where the velocity cap starts from.
    double goal = 0.0;
    /// Measured this cycle.
    double load = 0.0;           // share of full load, signed
    double volts = 0.0;
    int temperature = 0;
    uint8_t error = 0;
    /// Seconds this joint has been above the load limit.
    double loaded_for = 0.0;
  };

  /// Send `request` and collect one status packet from each id listed.
  ///
  /// Returns true only if every one of them answered inside the timeout.
  /// `replies` holds whichever did, so a caller can name the ones that
  /// did not.
  bool transact(
    const std::vector<uint8_t> & request, const std::vector<uint8_t> & ids,
    std::map<uint8_t, feetech::Status> & replies);

  /// Read position, speed, load, voltage and temperature from every
  /// servo, in one request: the five registers are adjacent. Servos that
  /// did not answer are asked again, up to `retries` more times, alone.
  bool readPositions(std::vector<uint8_t> & silent, int retries);
  /// Read each servo's mode and EEPROM goal limits. False, with
  /// last_fault_ set, if any servo cannot be driven as configured.
  bool readServoSetup();
  /// One byte, read with retries, as readServoSetup's reads are.
  bool readByte(uint8_t id, uint8_t address, int & value);
  /// The joint's p_gain, with its EEPROM lock shut, read back; `was` is
  /// what the servo held before.
  bool writeGain(const Joint & joint, int & was);
  bool writeTorque(bool enabled);
  void release();
  bool writeTorqueLimits();
  bool writeGoals(const std::vector<double> & radians);
  /// The count to send for a joint: its setup range, then its servo's.
  int goalCount(const Joint & joint, double radians) const;
  /// Check what the servos said about themselves this cycle. Returns why
  /// the arm must stop, or an empty string.
  std::string checkGuards(double dt);
  /// Stop where it is: every goal becomes the last measured position.
  void hold(const std::string & why);
  void fail(const std::string & why);

  std::unique_ptr<Transport> transport_;
  feetech::StatusParser parser_;
  rclcpp::Clock clock_{RCL_STEADY_TIME};

  std::vector<Joint> joints_;
  std::vector<uint8_t> ids_;

  std::string transport_kind_ = "serial";
  std::string endpoint_;
  int baud_ = 1000000;
  double control_rate_hz_ = 50.0;
  /// How long a servo has to answer, milliseconds.
  int response_timeout_ms_ = 10;

  /// Extra attempts, per read cycle, for servos whose reply went missing.
  int read_retries_ = 1;
  /// Fastest a goal may move, rad/s. Zero: no cap of this interface's own.
  double max_velocity_ = 0.0;
  /// How far a joint may lag its goal before the arm is held, radians.
  /// Zero: not checked.
  double track_limit_ = 0.0;
  /// The supply falling this share below what it read at activation.
  double watch_supply_sag_ = 0.0;
  int watch_temperature_c_ = 0;
  double watch_load_ = 0.0;
  double watch_load_for_s_ = 0.0;
  /// Lowest supply reading when torque came on, volts.
  double volts_at_activation_ = 0.0;
  /// Consecutive cycles the supply read low: one low reading is noise.
  uint32_t sag_cycles_ = 0;

  /// Read cycles short of answers before the link counts as lost.
  uint32_t stale_limit_ = 25;      // 0.5 s at 50 Hz
  uint32_t stale_cycles_ = 0;
  uint32_t retried_reads_ = 0;
  bool link_lost_ = false;
  bool active_ = false;
  bool holding_ = false;
  std::string hold_reason_;
  std::string last_fault_;
};

}  // namespace hardware
}  // namespace threevn

#endif  // THREEVN_HARDWARE__FEETECH_SYSTEM_INTERFACE_HPP_
