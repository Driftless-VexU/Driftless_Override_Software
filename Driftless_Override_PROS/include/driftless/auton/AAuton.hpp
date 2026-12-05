#ifndef __A_AUTON_HPP__
#define __A_AUTON_HPP__

#include <string>

#include "driftless/alliance/EAlliance.hpp"
#include "driftless/alliance/IAlliance.hpp"
#include "driftless/control/ControlSystem.hpp"
#include "driftless/control/EControl.hpp"
#include "driftless/control/EControlCommand.hpp"
#include "driftless/control/EControlState.hpp"
#include "driftless/control/motion/ETurnDirection.hpp"
#include "driftless/control/trajectory/QuinticBezierSplinePath.hpp"
#include "driftless/control/trajectory/trajectory_generator/TrajectoryGenerator.hpp"
#include "driftless/control/trajectory/trajectory_generator/TrajectoryProcessor.hpp"
#include "driftless/control/trajectory/trajectory_generator/kinematics/CentripetalAccelerationConstraint.hpp"
#include "driftless/control/trajectory/trajectory_generator/kinematics/LinearAccelerationConstraint.hpp"
#include "driftless/control/trajectory/trajectory_generator/kinematics/MaxVelocityConstraint.hpp"
#include "driftless/control/trajectory/trajectory_generator/modifiers/HolonomicSpinModifier.hpp"
#include "driftless/robot/Robot.hpp"
#include "driftless/robot/commands/Commands.hpp"
#include "driftless/robot/subsystems/ESubsystem.hpp"
#include "driftless/robot/subsystems/ESubsystemState.hpp"
#include "driftless/robot/subsystems/holonomic_drive_train/HolonomicMotionVector.hpp"
#include "driftless/robot/subsystems/odometry/Position.hpp"
#include "driftless/rtos/IClock.hpp"
#include "driftless/rtos/IDelayer.hpp"
#include "driftless/utils/UtilityFunctions.hpp"

/// @brief Namespace for driftless library code
/// @author Matthew Backman
namespace driftless {

/// @brief Namespace for autonomous routines
/// @author Matthew Backman
namespace auton {

/// @brief Abstract class for a generic autonomous routine
/// @author Matthew Backman
class AAuton {
 private:
  static constexpr uint8_t LOOP_DELAY{10};

  std::string m_name{};

 protected:
  std::shared_ptr<robot::Robot> m_robot{};

  std::shared_ptr<control::ControlSystem> m_control_system{};

  std::shared_ptr<alliance::IAlliance> m_alliance{};

  std::shared_ptr<rtos::IClock> m_clock{};

  std::shared_ptr<rtos::IDelayer> m_delayer{};

  uint32_t getTime();

  void delay(uint32_t delay_time);

  void delayUntil(uint32_t time);

  robot::subsystems::odometry::Position getOdomPosition();

  void setOdomPosition(double x, double y, double theta);

  void followTrajectory(
      std::vector<control::trajectory::TrajectoryPoint>& trajectory);

  bool trajectoryTargetReached();

  void waitForTrajectory(control::trajectory::TrajectoryPoint& endpoint,
                         double tolerance, uint32_t timeout);

  void goToPoint(control::Point target_point, double target_velocity);

  bool goToPointTargetReached();

  void waitForGoToPoint(control::Point target_point, double tolerance,
                        uint32_t timeout);

  void setMotionLinearVelocity(double velocity);

  void setMotionAngularVelocity(double velocity);

  void goToPose(control::Point target_point, double target_velocity,
                double target_angular_velocity,
                double linear_acceleration = __DBL_MAX__);

  bool goToPoseTargetReached();

  void waitForGoToPose(control::Point target_point, double position_tolerance,
                       uint32_t timeout);

  void turnToPoint(control::Point target_point, double target_velocity,
                   control::motion::ETurnDirection direction =
                       control::motion::ETurnDirection::AUTO);

  void turnToHeading(double heading, double target_velocity,
                     control::motion::ETurnDirection direction =
                         control::motion::ETurnDirection::AUTO);

  bool turnTargetReached();

  void waitForTurnToPoint(control::Point target_point, double tolerance,
                          uint32_t timeout);

  void waitForTurnToAngle(double heading, double tolerance, uint32_t timeout);

  void stopMotion();

  inline void deployBrakes() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::BRAKES,
                         robot::commands::brakes::SetBrakeStateCommand{true});
  }

  inline void retractBrakes() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::BRAKES,
                         robot::commands::brakes::SetBrakeStateCommand{false});
  }

  inline void raiseIntake() {
    m_robot->sendCommand(
        robot::subsystems::ESubsystem::INTAKE,
        robot::commands::intake::SetIntakePistonHeightCommand{false});
  }

  inline void lowerIntake() {
    m_robot->sendCommand(
        robot::subsystems::ESubsystem::INTAKE,
        robot::commands::intake::SetIntakePistonHeightCommand{true});
  }

  inline void runIntakeIn() {
    m_robot->sendCommand(
        robot::subsystems::ESubsystem::INTAKE,
        robot::commands::intake::SetIntakeMotorVoltageCommand{12.0f});
  }

  inline void runIntakeOut() {
    m_robot->sendCommand(
        robot::subsystems::ESubsystem::INTAKE,
        robot::commands::intake::SetIntakeMotorVoltageCommand{-12.0f});
  }

  inline void stopIntake() {
    m_robot->sendCommand(
        robot::subsystems::ESubsystem::INTAKE,
        robot::commands::intake::SetIntakeMotorVoltageCommand{0.0f});
  }

  inline void openClaw() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::CLAW,
                         robot::commands::claw::SetClawOpenCloseCommand{false});
  }

  inline void closeClaw() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::CLAW,
                         robot::commands::claw::SetClawOpenCloseCommand{true});
  }

  inline void spinClawUp() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::CLAW,
                         robot::commands::claw::SetClawUpDownCommand{true});
  }

  inline void spinClawDown() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::CLAW,
                         robot::commands::claw::SetClawUpDownCommand{false});
  }

  inline void setLiftHeight(float height) {
    m_robot->sendCommand(robot::subsystems::ESubsystem::LIFT,
                         robot::commands::lift::SetLiftHeightCommand{height});
  }

  inline void toggleSpin() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::TOGGLE,
                         robot::commands::toggle::SetToggleSpeedCommand{12.0f});
  }

  inline void toggleStop() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::TOGGLE,
                         robot::commands::toggle::SetToggleSpeedCommand{0.0f});
  }

  inline void deployAligner() {
    m_robot->sendCommand(
        robot::subsystems::ESubsystem::ALIGNER,
        robot::commands::aligner::SetAlignerStateCommand{true});
  }

  inline void retractAligner() {
    m_robot->sendCommand(
        robot::subsystems::ESubsystem::ALIGNER,
        robot::commands::aligner::SetAlignerStateCommand{false});
  }

  inline void armGoLoad() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::ARM,
                         robot::commands::arm::ArmGoLoadCommand{});
  }

  inline void armGoScoreLow() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::ARM,
                         robot::commands::arm::ArmGoScoreLowCommand{});
  }

  inline void armGoScoreHigh() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::ARM,
                         robot::commands::arm::ArmGoScoreHighCommand{});
  }

  inline void armReset() {
    m_robot->sendCommand(robot::subsystems::ESubsystem::ARM,
                         robot::commands::arm::ArmResetCommand{});
  }

 public:
  /// @brief Constructs a new AAuton object
  /// @param name __std::string__ The name of the auton
  AAuton(std::string name);

  /// @brief Deletes the auton
  virtual ~AAuton() = default;

  /// @brief Gets the name of the auton
  /// @return __std::string__ The name of the auton
  std::string getName();

  /// @brief Initializes the auton
  /// @param robot __std::shared_ptr<robot::Robot>&__ The robot being controlled
  /// @param control_system __std::shared_ptr<control::ControlSystem>&__ The
  /// control system used
  /// @param process_system __std::shared_ptr<processes::ProcessSystem>&__ The
  /// process system used
  virtual void init(
      std::shared_ptr<driftless::robot::Robot>& robot,
      std::shared_ptr<driftless::control::ControlSystem>& control_system) = 0;

  /// @brief Runs the auton
  /// @param robot __std::shared_ptr<robot::Robot>&__ The robot being controlled
  /// @param control_system __std::shared_ptr<control::ControlSystem>&__ The
  /// control system used
  /// @param process_system __std::shared_ptr<processes::ProcessSystem>&__ The
  /// process system used
  /// @param alliance __std::shared_ptr<alliance::IAlliance>&__ The current
  /// alliance
  /// @param clock __std::shared_ptr<rtos::IClock>&__ The system clock
  /// @param delayer __std::unique_ptr<rtos::IDelayer>__ The delayer used
  virtual void run(
      std::shared_ptr<driftless::robot::Robot>& robot,
      std::shared_ptr<driftless::control::ControlSystem>& control_system,
      std::shared_ptr<driftless::alliance::IAlliance>& alliance,
      std::shared_ptr<rtos::IClock>& clock,
      std::unique_ptr<rtos::IDelayer> delayer) = 0;

    virtual control::Point getStartingPoint() = 0;
};
}  // namespace auton
}  // namespace driftless
#endif