#include "driftless/pros_adapters/DeviceRegistry.hpp"

#include <cstdlib>
#include <utility>

#include "driftless/diagnostic/DiagnosticManager.hpp"
#include "driftless/pros_adapters/ProsADIPotentiometer.hpp"
#include "driftless/pros_adapters/ProsColorSensor.hpp"
#include "driftless/pros_adapters/ProsDistanceSensor.hpp"
#include "driftless/pros_adapters/ProsInertialSensor.hpp"
#include "driftless/pros_adapters/ProsPiston.hpp"
#include "driftless/pros_adapters/ProsRotationSensor.hpp"
#include "driftless/pros_adapters/ProsSerialDevice.hpp"
#include "driftless/pros_adapters/ProsV5Motor.hpp"
#include "pros/adi.h"
#include "pros/distance.h"
#include "pros/error.h"
#include "pros/imu.h"
#include "pros/motors.h"
#include "pros/optical.h"
#include "pros/rotation.h"

namespace driftless::pros_adapters {
namespace {
/// @brief Converts an integer reading, which PROS sets to PROS_ERR on failure
/// @param reading __int32_t__ The reading from PROS
/// @return __double__ The reading, or infinity if it failed
double toSample(int32_t reading) {
  return reading == PROS_ERR ? PROS_ERR_F : reading;
}

/// @brief Reserves a port in a set of ports
/// @param ports __std::bitset<PORT_COUNT>&__ The reserved ports
/// @param port __uint8_t__ The port to reserve
/// @param rail __const std::string&__ The name of the set, used in errors
/// @param name __const std::string&__ The name of the device
/// @return __uint8_t__ The port, or 0 if it is invalid or already reserved
template <std::size_t PORT_COUNT>
uint8_t claimPort(std::bitset<PORT_COUNT>& ports, uint8_t port,
                  const std::string& rail, const std::string& name) {
  uint8_t claimed_port{0};
  const std::string description{rail + " port " + std::to_string(port) +
                                " for " + name};

  if (port == 0 || port > PORT_COUNT) {
    diagnostic::DiagnosticManager::getInstance().reportError(description +
                                                             " is invalid");
  } else if (ports.test(port - 1)) {
    diagnostic::DiagnosticManager::getInstance().reportError(
        description + " is already in use");
  } else {
    ports.set(port - 1);
    claimed_port = port;
  }

  return claimed_port;
}
}  // namespace

std::unique_ptr<io::IMotor> DeviceRegistry::createMotor(
    int8_t port, const std::string& name, pros::MotorGearset gearset,
    std::unique_ptr<io::motor_voltage_control::IVoltageController>
        voltage_controller) {
  std::unique_ptr<pros::Motor> motor{};
  const uint8_t claimed_port{
      claimSmartPort(static_cast<uint8_t>(std::abs(port)), name)};

  if (claimed_port != 0) {
    motor = std::make_unique<pros::Motor>(port, gearset);

    // samples use the signed port, so that velocity respects reversed motors
    auto& diagnostics = diagnostic::DiagnosticManager::getInstance();
    diagnostics.addSample(claimed_port, name, "temperature", "C", [port] {
      return pros::c::motor_get_temperature(port);
    });
    diagnostics.addSample(claimed_port, name, "current", "mA", [port] {
      return toSample(pros::c::motor_get_current_draw(port));
    });
    diagnostics.addSample(claimed_port, name, "velocity", "rpm", [port] {
      return pros::c::motor_get_actual_velocity(port);
    });
  }

  return std::make_unique<ProsV5Motor>(std::move(motor),
                                       std::move(voltage_controller));
}

std::unique_ptr<io::IRotationSensor> DeviceRegistry::createRotationSensor(
    int8_t port, const std::string& name) {
  static constexpr double CENTIDEGREES_PER_DEGREE{100.0};

  std::unique_ptr<pros::Rotation> rotation_sensor{};
  const uint8_t claimed_port{
      claimSmartPort(static_cast<uint8_t>(std::abs(port)), name)};

  if (claimed_port != 0) {
    rotation_sensor = std::make_unique<pros::Rotation>(port);

    diagnostic::DiagnosticManager::getInstance().addSample(
        claimed_port, name, "angle", "deg", [claimed_port] {
          return toSample(pros::c::rotation_get_angle(claimed_port)) /
                 CENTIDEGREES_PER_DEGREE;
        });
  }

  return std::make_unique<ProsRotationSensor>(std::move(rotation_sensor));
}

std::unique_ptr<io::IInertialSensor> DeviceRegistry::createInertialSensor(
    uint8_t port, const std::string& name, double tuning_constant) {
  std::unique_ptr<pros::IMU> inertial_sensor{};
  const uint8_t claimed_port{claimSmartPort(port, name)};

  if (claimed_port != 0) {
    inertial_sensor = std::make_unique<pros::IMU>(claimed_port);

    diagnostic::DiagnosticManager::getInstance().addSample(
        claimed_port, name, "heading", "deg",
        [claimed_port] { return pros::c::imu_get_heading(claimed_port); });
  }

  return std::make_unique<ProsInertialSensor>(std::move(inertial_sensor),
                                              tuning_constant);
}

std::unique_ptr<io::IDistanceSensor> DeviceRegistry::createDistanceSensor(
    uint8_t port, const std::string& name, double tuning_constant,
    double tuning_offset) {
  std::unique_ptr<pros::Distance> distance_sensor{};
  const uint8_t claimed_port{claimSmartPort(port, name)};

  if (claimed_port != 0) {
    distance_sensor = std::make_unique<pros::Distance>(claimed_port);

    diagnostic::DiagnosticManager::getInstance().addSample(
        claimed_port, name, "distance", "mm", [claimed_port] {
          return toSample(pros::c::distance_get(claimed_port));
        });
  }

  return std::make_unique<ProsDistanceSensor>(std::move(distance_sensor),
                                              tuning_constant, tuning_offset);
}

std::unique_ptr<io::IColorSensor> DeviceRegistry::createColorSensor(
    uint8_t port, const std::string& name) {
  std::unique_ptr<pros::Optical> optical_sensor{};
  const uint8_t claimed_port{claimSmartPort(port, name)};

  if (claimed_port != 0) {
    optical_sensor = std::make_unique<pros::Optical>(claimed_port);

    auto& diagnostics = diagnostic::DiagnosticManager::getInstance();
    diagnostics.addSample(
        claimed_port, name, "hue", "deg",
        [claimed_port] { return pros::c::optical_get_hue(claimed_port); });
    diagnostics.addSample(
        claimed_port, name, "proximity", "", [claimed_port] {
          return toSample(pros::c::optical_get_proximity(claimed_port));
        });
  }

  return std::make_unique<ProsColorSensor>(std::move(optical_sensor));
}

std::unique_ptr<io::ISerialDevice> DeviceRegistry::createSerialDevice(
    uint8_t port, const std::string& name, int32_t baud_rate) {
  std::unique_ptr<pros::Serial> serial_device{};
  const uint8_t claimed_port{claimSmartPort(port, name)};

  if (claimed_port != 0) {
    serial_device = std::make_unique<pros::Serial>(claimed_port, baud_rate);
  }

  return std::make_unique<ProsSerialDevice>(std::move(serial_device));
}

std::unique_ptr<io::IPotentiometer> DeviceRegistry::createPotentiometer(
    uint8_t port, const std::string& name, bool reversed) {
  std::unique_ptr<pros::adi::AnalogIn> potentiometer{};
  const uint8_t claimed_port{claimADIPort(port, name)};

  if (claimed_port != 0) {
    potentiometer = std::make_unique<pros::adi::AnalogIn>(claimed_port);

    // labelled as ADI, because smart ports use the same numbers
    diagnostic::DiagnosticManager::getInstance().addSample(
        claimed_port, "ADI " + name, "reading", "", [claimed_port] {
          return toSample(pros::c::adi_analog_read(claimed_port));
        });
  }

  return std::make_unique<ProsADIPotentiometer>(std::move(potentiometer),
                                                reversed);
}

std::unique_ptr<io::IPiston> DeviceRegistry::createPiston(
    uint8_t port, const std::string& name, bool extended_value) {
  std::unique_ptr<pros::adi::DigitalOut> digital_out{};
  const uint8_t claimed_port{claimADIPort(port, name)};

  if (claimed_port != 0) {
    digital_out = std::make_unique<pros::adi::DigitalOut>(claimed_port);
  }

  return std::make_unique<ProsPiston>(std::move(digital_out), extended_value);
}

uint8_t DeviceRegistry::claimSmartPort(uint8_t port, const std::string& name) {
  return claimPort(m_smart_ports, port, "Smart", name);
}

uint8_t DeviceRegistry::claimADIPort(uint8_t port, const std::string& name) {
  return claimPort(m_adi_ports, port, "ADI", name);
}
}  // namespace driftless::pros_adapters
