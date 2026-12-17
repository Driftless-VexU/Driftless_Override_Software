#ifndef __DEVICE_REGISTRY_HPP__
#define __DEVICE_REGISTRY_HPP__

#include <bitset>
#include <cstdint>
#include <memory>
#include <string>

#include "driftless/io/IColorSensor.hpp"
#include "driftless/io/IDistanceSensor.hpp"
#include "driftless/io/IInertialSensor.hpp"
#include "driftless/io/IMotor.hpp"
#include "driftless/io/IPiston.hpp"
#include "driftless/io/IPotentiometer.hpp"
#include "driftless/io/IRotationSensor.hpp"
#include "driftless/io/ISerialDevice.hpp"
#include "driftless/io/motor_voltage_control/IVoltageController.hpp"
#include "pros/motors.hpp"

/// @brief The namespace for driftless library code
/// @author Matthew Backman
namespace driftless {

/// @brief The namespace for PROS adapters
/// @author Matthew Backman
namespace pros_adapters {

/// @brief Creates the devices of a single robot
/// @details Each device reserves its port and adds its samples to the
/// DiagnosticManager. If a port is invalid or already reserved, an error is
/// reported and the new device does nothing when used.
class DeviceRegistry {
 public:
  /// @brief Creates a V5 motor, sampling temperature, current, and velocity
  /// @param port __int8_t__ The smart port, negative if reversed
  /// @param name __const std::string&__ The name used in diagnostics
  /// @param gearset __pros::MotorGearset__ The gearset, left unchanged on the
  /// motor by default
  /// @param voltage_controller
  /// __std::unique_ptr<io::motor_voltage_control::IVoltageController>__ The
  /// voltage controller for velocity control, if any
  /// @return __std::unique_ptr<io::IMotor>__ The new motor
  std::unique_ptr<io::IMotor> createMotor(
      int8_t port, const std::string& name,
      pros::MotorGearset gearset = pros::MotorGearset::invalid,
      std::unique_ptr<io::motor_voltage_control::IVoltageController>
          voltage_controller = nullptr);

  /// @brief Creates a rotation sensor, sampling angle
  /// @param port __int8_t__ The smart port, negative if reversed
  /// @param name __const std::string&__ The name used in diagnostics
  /// @return __std::unique_ptr<io::IRotationSensor>__ The new sensor
  std::unique_ptr<io::IRotationSensor> createRotationSensor(
      int8_t port, const std::string& name);

  /// @brief Creates an inertial sensor, sampling heading
  /// @param port __uint8_t__ The smart port
  /// @param name __const std::string&__ The name used in diagnostics
  /// @param tuning_constant __double__ The multiplier applied to readings
  /// @return __std::unique_ptr<io::IInertialSensor>__ The new sensor
  std::unique_ptr<io::IInertialSensor> createInertialSensor(
      uint8_t port, const std::string& name, double tuning_constant = 1);

  /// @brief Creates a distance sensor, sampling distance
  /// @param port __uint8_t__ The smart port
  /// @param name __const std::string&__ The name used in diagnostics
  /// @param tuning_constant __double__ The multiplier applied to readings
  /// @param tuning_offset __double__ The offset added to readings
  /// @return __std::unique_ptr<io::IDistanceSensor>__ The new sensor
  std::unique_ptr<io::IDistanceSensor> createDistanceSensor(
      uint8_t port, const std::string& name, double tuning_constant = 1,
      double tuning_offset = 0);

  /// @brief Creates a color sensor, sampling hue and proximity
  /// @param port __uint8_t__ The smart port
  /// @param name __const std::string&__ The name used in diagnostics
  /// @return __std::unique_ptr<io::IColorSensor>__ The new sensor
  std::unique_ptr<io::IColorSensor> createColorSensor(uint8_t port,
                                                      const std::string& name);

  /// @brief Creates a serial device
  /// @details This is not sampled, as reading would take data from its user
  /// @param port __uint8_t__ The smart port
  /// @param name __const std::string&__ The name used in diagnostics
  /// @param baud_rate __int32_t__ The baud rate
  /// @return __std::unique_ptr<io::ISerialDevice>__ The new device
  std::unique_ptr<io::ISerialDevice> createSerialDevice(uint8_t port,
                                                        const std::string& name,
                                                        int32_t baud_rate);

  /// @brief Creates an ADI potentiometer, sampling its raw reading
  /// @param port __uint8_t__ The ADI port, from 1 to 8
  /// @param name __const std::string&__ The name used in diagnostics
  /// @param reversed __bool__ Whether the potentiometer is reversed
  /// @return __std::unique_ptr<io::IPotentiometer>__ The new potentiometer
  std::unique_ptr<io::IPotentiometer> createPotentiometer(
      uint8_t port, const std::string& name, bool reversed);

  /// @brief Creates an ADI piston
  /// @details This is not sampled, as it has nothing to measure
  /// @param port __uint8_t__ The ADI port, from 1 to 8
  /// @param name __const std::string&__ The name used in diagnostics
  /// @param extended_value __bool__ The output that extends the piston
  /// @return __std::unique_ptr<io::IPiston>__ The new piston
  std::unique_ptr<io::IPiston> createPiston(uint8_t port,
                                            const std::string& name,
                                            bool extended_value = true);

 private:
  static constexpr uint8_t SMART_PORT_COUNT{21};

  static constexpr uint8_t ADI_PORT_COUNT{8};

  /// @brief The reserved smart ports, where bit 0 is port 1
  std::bitset<SMART_PORT_COUNT> m_smart_ports{};

  /// @brief The reserved ADI ports, where bit 0 is port 1
  std::bitset<ADI_PORT_COUNT> m_adi_ports{};

  /// @brief Reserves a smart port, reporting an error if it is unavailable
  /// @param port __uint8_t__ The port to reserve
  /// @param name __const std::string&__ The name of the device
  /// @return __uint8_t__ The port, or 0 if it is invalid or already reserved
  uint8_t claimSmartPort(uint8_t port, const std::string& name);

  /// @brief Reserves an ADI port, reporting an error if it is unavailable
  /// @param port __uint8_t__ The port to reserve
  /// @param name __const std::string&__ The name of the device
  /// @return __uint8_t__ The port, or 0 if it is invalid or already reserved
  uint8_t claimADIPort(uint8_t port, const std::string& name);
};
}  // namespace pros_adapters
}  // namespace driftless
#endif
