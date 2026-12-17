#include "driftless/config/OrangeConfig.hpp"

#include "driftless/hal/CoprocessorBuilder.hpp"
#include "driftless/pros_adapters/DeviceRegistry.hpp"
#include "driftless/robot/subsystems/arm/ArmSubsystem.hpp"
#include "driftless/robot/subsystems/arm/DefaultArmBuilder.hpp"
#include "driftless/robot/subsystems/claw/ClawBuilder.hpp"
#include "driftless/robot/subsystems/claw/ClawSubsystem.hpp"
#include "driftless/robot/subsystems/odometry/OdometrySubsystem.hpp"
#include "driftless/robot/subsystems/odometry/SparkFunPositionTrackerBuilder.hpp"


namespace driftless::config {
std::string OrangeConfig::getName() { return CONFIG_NAME; }

std::shared_ptr<control::ControlSystem> OrangeConfig::buildControlSystem() {
  std::shared_ptr<control::ControlSystem> control_system =
      std::make_shared<control::ControlSystem>();

  // clock and delayer for controls

  std::unique_ptr<rtos::IClock> clock{
      std::make_unique<pros_adapters::ProsClock>()};
  std::unique_ptr<rtos::IDelayer> delayer{
      std::make_unique<pros_adapters::ProsDelayer>()};

  // ## TRAJECTORY FOLLOWER ##

  // rtos
  std::unique_ptr<rtos::ITask> trajectory_follower_task{
      std::make_unique<pros_adapters::ProsTask>()};
  std::unique_ptr<rtos::IMutex> trajectory_follower_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  // PID controllers
  control::PID trajectory_follower_x_pid{
      clock->clone(), TRAJECTORY_FOLLOWER_X_KP, TRAJECTORY_FOLLOWER_X_KI,
      TRAJECTORY_FOLLOWER_X_KD};
  control::PID trajectory_follower_y_pid{
      clock->clone(), TRAJECTORY_FOLLOWER_Y_KP, TRAJECTORY_FOLLOWER_Y_KI,
      TRAJECTORY_FOLLOWER_Y_KD};
  control::PID trajectory_follower_theta_PID{
      clock->clone(), TRAJECTORY_FOLLOWER_THETA_KP,
      TRAJECTORY_FOLLOWER_THETA_KI, TRAJECTORY_FOLLOWER_THETA_KD};

  // build the trajectory follower
  control_system->addControl(
      std::make_unique<
          control::trajectory::trajectory_follower::TrajectoryFollowerControl>(
          control::trajectory::trajectory_follower::
              PIDTrajectoryFollowerBuilder{}
                  .withClock(clock->clone())
                  .withDelayer(delayer->clone())
                  .withTask(std::move(trajectory_follower_task))
                  .withMutex(std::move(trajectory_follower_mutex))
                  .withXPID(std::move(trajectory_follower_x_pid))
                  .withYPID(std::move(trajectory_follower_y_pid))
                  .withThetaPID(std::move(trajectory_follower_theta_PID))
                  .withTargetTolerance(TRAJECTORY_FOLLOWER_TARGET_TOLERANCE)
                  .withTargetVelocity(TRAJECTORY_FOLLOWER_TARGET_VELOCITY)
                  .buildUnique()));

  // ## MOTION CONTROL ##

  // rtos
  std::unique_ptr<rtos::ITask> drive_straight_task{
      std::make_unique<pros_adapters::ProsTask>()};
  std::unique_ptr<rtos::IMutex> drive_straight_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  std::unique_ptr<rtos::ITask> turn_task{
      std::make_unique<pros_adapters::ProsTask>()};
  std::unique_ptr<rtos::IMutex> turn_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  std::unique_ptr<rtos::ITask> go_to_point_task{
      std::make_unique<pros_adapters::ProsTask>()};
  std::unique_ptr<rtos::IMutex> go_to_point_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  std::unique_ptr<rtos::ITask> go_to_pose_task{
      std::make_unique<pros_adapters::ProsTask>()};
  std::unique_ptr<rtos::IMutex> go_to_pose_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  // PID controllers
  control::PID drive_straight_linear_pid{
      clock->clone(), DRIVE_STRAIGHT_LINEAR_KP, DRIVE_STRAIGHT_LINEAR_KI,
      DRIVE_STRAIGHT_LINEAR_KD};
  control::PID drive_straight_angular_pid{
      clock->clone(), DRIVE_STRAIGHT_ANGULAR_KP, DRIVE_STRAIGHT_ANGULAR_KI,
      DRIVE_STRAIGHT_ANGULAR_KD};

  control::PID turn_pid{clock->clone(), TURN_KP, TURN_KI, TURN_KD};

  control::PID go_to_point_x_pid{clock->clone(), GO_TO_POINT_X_KP,
                                 GO_TO_POINT_X_KI, GO_TO_POINT_X_KD};
  control::PID go_to_point_y_pid{clock->clone(), GO_TO_POINT_Y_KP,
                                 GO_TO_POINT_Y_KI, GO_TO_POINT_Y_KD};

  control::PID go_to_pose_x_pid{clock->clone(), GO_TO_POSE_X_KP,
                                GO_TO_POSE_X_KI, GO_TO_POSE_X_KD};
  control::PID go_to_pose_y_pid{clock->clone(), GO_TO_POSE_Y_KP,
                                GO_TO_POSE_Y_KI, GO_TO_POSE_Y_KD};
  control::PID go_to_pose_rotational_pid{
      clock->clone(), GO_TO_POSE_ROTATIONAL_KP, GO_TO_POSE_ROTATIONAL_KI,
      GO_TO_POSE_ROTATIONAL_KD};

  // add to the control system
  control_system->addControl(std::make_unique<control::motion::MotionControl>(
      control::motion::PIDDriveStraightBuilder{}
          .withDelayer(delayer->clone())
          .withMutex(std::move(drive_straight_mutex))
          .withTask(std::move(drive_straight_task))
          .withLinearPID(std::move(drive_straight_linear_pid))
          .withRotationalPID(std::move(drive_straight_angular_pid))
          .withTargetTolerance(MOTION_LINEAR_DISTANCE_TOLERANCE)
          .withTargetVelocity(1.0)
          .buildUnique(),
      control::motion::PIDHolonomicGoToPointBuilder{}
          .withDelayer(delayer->clone())
          .withMutex(std::move(go_to_point_mutex))
          .withTask(std::move(go_to_point_task))
          .withXPID(std::move(go_to_point_x_pid))
          .withYPID(std::move(go_to_point_y_pid))
          .withVelocityTolerance(MOTION_LINEAR_VELOCITY_TOLERANCE)
          .withDistanceTolerance(MOTION_LINEAR_DISTANCE_TOLERANCE)
          .buildUnique(),
      control::motion::PIDHolonomicGoToPoseBuilder{}
          .withDelayer(delayer->clone())
          .withMutex(std::move(go_to_pose_mutex))
          .withTask(std::move(go_to_pose_task))
          .withXPID(std::move(go_to_pose_x_pid))
          .withYPID(std::move(go_to_pose_y_pid))
          .withRotationalPID(std::move(go_to_pose_rotational_pid))
          .withVelocityTolerance(MOTION_LINEAR_VELOCITY_TOLERANCE)
          .withDistanceTolerance(MOTION_LINEAR_DISTANCE_TOLERANCE)
          .withAngularTolerance(MOTION_ANGULAR_DISTANCE_TOLERANCE)
          .buildUnique(),
      control::motion::PIDHolonomicTurnBuilder{}
          .withDelayer(delayer->clone())
          .withMutex(std::move(turn_mutex))
          .withTask(std::move(turn_task))
          .withRotationalPID(std::move(turn_pid))
          .withTargetTolerance(MOTION_ANGULAR_DISTANCE_TOLERANCE)
          .withTargetVelocity(0.1)
          .buildUnique()));

  return control_system;
}

std::shared_ptr<io::IController> OrangeConfig::buildController() {
  // creates a default pros controller
  std::unique_ptr<pros::Controller> pros_controller{
      std::make_unique<pros::Controller>(pros::E_CONTROLLER_MASTER)};
  // adapts the pros controller to work as an IController object
  std::shared_ptr<io::IController> adapted_controller{
      std::make_shared<pros_adapters::ProsController>(
          std::move(pros_controller))};
  // send back a new adapted controller
  return adapted_controller;
}

std::shared_ptr<robot::Robot> OrangeConfig::buildRobot() {
  std::shared_ptr<robot::Robot> robot{std::make_shared<robot::Robot>()};

  // creates all devices, checking their ports and sampling their diagnostics
  pros_adapters::DeviceRegistry devices{};

  // ## ODOM ##
  std::shared_ptr<hal::Coprocessor> coprocessor{
      hal::CoprocessorBuilder{}
          .withClock(std::make_unique<pros_adapters::ProsClock>())
          .withDelayer(std::make_unique<pros_adapters::ProsDelayer>())
          .withTask(std::make_unique<pros_adapters::ProsTask>())
          .withMutex(std::make_unique<pros_adapters::ProsMutex>())
          .withSerialDevice(devices.createSerialDevice(
              ARDUINO_PORT, "coprocessor", COPROCESSOR_BAUD_RATE))
          .build()};

  robot->addSubsystem(
      std::make_unique<robot::subsystems::odometry::OdometrySubsystem>(
          robot::subsystems::odometry::SparkFunPositionTrackerBuilder{}
              .withClock(std::make_unique<pros_adapters::ProsClock>())
              .withDelayer(std::make_unique<pros_adapters::ProsDelayer>())
              .withTask(std::make_unique<pros_adapters::ProsTask>())
              .withMutex(std::make_unique<pros_adapters::ProsMutex>())
              .withCoprocessor(coprocessor)
              .withLocalThetaOffset(ODOMETRY_LOCAL_THETA_OFFSET)
              .withLocalXOffset(ODOMETRY_LOCAL_X_OFFSET)
              .withLocalYOffset(ODOMETRY_LOCAL_Y_OFFSET)
              .buildUnique()));

  // ## DRIVE TRAIN ##

  // rtos
  std::unique_ptr<rtos::IDelayer> drive_delayer{
      std::make_unique<pros_adapters::ProsDelayer>()};
  std::unique_ptr<rtos::ITask> drive_task{
      std::make_unique<pros_adapters::ProsTask>()};
  std::unique_ptr<rtos::IMutex> drive_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  // create the motors
  std::unique_ptr<io::IMotor> drive_front_left_top_motor{
      devices.createMotor(DRIVE_FRONT_LEFT_TOP_PORT,
                          "drive front left top", DRIVE_GEARSET)};
  std::unique_ptr<io::IMotor> drive_front_left_bottom_motor{
      devices.createMotor(DRIVE_FRONT_LEFT_BOTTOM_PORT,
                          "drive front left bottom", DRIVE_GEARSET)};
  std::unique_ptr<io::IMotor> drive_front_right_top_motor{
      devices.createMotor(DRIVE_FRONT_RIGHT_TOP_PORT,
                          "drive front right top", DRIVE_GEARSET)};
  std::unique_ptr<io::IMotor> drive_front_right_bottom_motor{
      devices.createMotor(DRIVE_FRONT_RIGHT_BOTTOM_PORT,
                          "drive front right bottom", DRIVE_GEARSET)};
  std::unique_ptr<io::IMotor> drive_back_left_top_motor{
      devices.createMotor(DRIVE_BACK_LEFT_TOP_PORT,
                          "drive back left top", DRIVE_GEARSET)};
  std::unique_ptr<io::IMotor> drive_back_left_bottom_motor{
      devices.createMotor(DRIVE_BACK_LEFT_BOTTOM_PORT,
                          "drive back left bottom", DRIVE_GEARSET)};
  std::unique_ptr<io::IMotor> drive_back_right_top_motor{
      devices.createMotor(DRIVE_BACK_RIGHT_TOP_PORT,
                          "drive back right top", DRIVE_GEARSET)};
  std::unique_ptr<io::IMotor> drive_back_right_bottom_motor{
      devices.createMotor(DRIVE_BACK_RIGHT_BOTTOM_PORT,
                          "drive back right bottom", DRIVE_GEARSET)};

  // build the drive modules
  std::unique_ptr<robot::subsystems::holonomic_drive_train::
                      holonomic_drive_module::IHolonomicDriveModule>
      drive_front_left_module{
          std::make_unique<robot::subsystems::holonomic_drive_train::
                               holonomic_drive_module::XDriveModule>(
              hal::MotorGroup{std::move(drive_front_left_top_motor),
                              std::move(drive_front_left_bottom_motor)},
              DRIVE_FRONT_LEFT_ANGLE_OFFSET)};

  std::unique_ptr<robot::subsystems::holonomic_drive_train::
                      holonomic_drive_module::IHolonomicDriveModule>
      drive_front_right_module{
          std::make_unique<robot::subsystems::holonomic_drive_train::
                               holonomic_drive_module::XDriveModule>(
              hal::MotorGroup{std::move(drive_front_right_top_motor),
                              std::move(drive_front_right_bottom_motor)},
              DRIVE_FRONT_RIGHT_ANGLE_OFFSET)};

  std::unique_ptr<robot::subsystems::holonomic_drive_train::
                      holonomic_drive_module::IHolonomicDriveModule>
      drive_back_left_module{
          std::make_unique<robot::subsystems::holonomic_drive_train::
                               holonomic_drive_module::XDriveModule>(
              hal::MotorGroup{std::move(drive_back_left_top_motor),
                              std::move(drive_back_left_bottom_motor)},
              DRIVE_BACK_LEFT_ANGLE_OFFSET)};

  std::unique_ptr<robot::subsystems::holonomic_drive_train::
                      holonomic_drive_module::IHolonomicDriveModule>
      drive_back_right_module{
          std::make_unique<robot::subsystems::holonomic_drive_train::
                               holonomic_drive_module::XDriveModule>(
              hal::MotorGroup{std::move(drive_back_right_top_motor),
                              std::move(drive_back_right_bottom_motor)},
              DRIVE_BACK_RIGHT_ANGLE_OFFSET)};

  // add the subsystem to the robot
  robot->addSubsystem(std::make_unique<
                      robot::subsystems::holonomic_drive_train::
                          HolonomicDriveTrainSubsystem>(
      robot::subsystems::holonomic_drive_train::ModularHolonomicDriveBuilder{}
          .withModule(std::move(drive_front_left_module))
          .withModule(std::move(drive_front_right_module))
          .withModule(std::move(drive_back_left_module))
          .withModule(std::move(drive_back_right_module))
          .withDelayer(std::move(drive_delayer))
          .withTask(std::move(drive_task))
          .withMutex(std::move(drive_mutex))
          .withMaxLinearVelocity(DRIVE_MAX_LINEAR_VELOCITY)
          .withMaxAngularVelocity(DRIVE_MAX_ANGULAR_VELOCITY)
          .buildUnique()));

  // ## BRAKES ##

  // create devices
  std::unique_ptr<io::IPiston> brake_piston{
      devices.createPiston(BRAKE_PORT, "brake")};

  robot->addSubsystem(
      std::make_unique<robot::subsystems::brakes::BrakesSubsystem>(
          robot::subsystems::brakes::PneumaticPadBrakesBuilder{}
              .withPiston(std::move(brake_piston))
              .buildUnique()));

  // ## INTAKE ##

  // create devices
  std::unique_ptr<io::IPiston> intake_piston{
      devices.createPiston(INTAKE_HEIGHT_PISTON_PORT, "intake height", false)};

  std::unique_ptr<io::IMotor> intake_motor_down{
      devices.createMotor(INTAKE_TOP_MOTOR_PORT, "intake top")};
  std::unique_ptr<io::IMotor> intake_motor_up{
      devices.createMotor(INTAKE_COUNTER_ROLLER_MOTOR_PORT,
                          "intake counter roller")};
  robot->addSubsystem(std::make_unique<robot::subsystems::intake::IntakeSubsystem>(
      robot::subsystems::intake::IntakeBuilder{}
          .withPiston(std::move(intake_piston))
          .withMotor(std::move(intake_motor_down))
          .withMotor(std::move(intake_motor_up))
          .buildUnique()));

  // ## Lift ##

  // PID
  control::PID lift_pid{control::PID(
      std::make_unique<pros_adapters::ProsClock>(), LIFT_KP, LIFT_KI, LIFT_KD)};

  // rtos
  std::unique_ptr<rtos::IDelayer> lift_delayer{
      std::make_unique<pros_adapters::ProsDelayer>()};
  std::unique_ptr<rtos::ITask> lift_task{
      std::make_unique<pros_adapters::ProsTask>()};
  std::unique_ptr<rtos::IMutex> lift_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  // create devices
  std::unique_ptr<io::IMotor> lift_motor{
      devices.createMotor(LIFT_MOTOR_PORT_LEFT, "lift left",
                          pros::v5::MotorGearset::blue)};
  std::unique_ptr<io::IMotor> lift_motor_other{
      devices.createMotor(LIFT_MOTOR_PORT_RIGHT, "lift right",
                          pros::v5::MotorGearset::blue)};

  robot->addSubsystem(std::make_unique<robot::subsystems::lift::LiftSubsystem>(
      robot::subsystems::lift::DirectContinuousLiftBuilder{}
          .withMotor(std::move(lift_motor))
          .withMotor(std::move(lift_motor_other))
          .withDelayer(std::move(lift_delayer))
          .withTask(std::move(lift_task))
          .withMutex(std::move(lift_mutex))
          .withPID(lift_pid)
          .withCentidegreesToInches(LIFT_CENTIDEGREES_TO_INCHES)
          .buildUnique()));

  // ## TOGGLE ##

  // create devices
  std::unique_ptr<io::IMotor> toggle_motor{
      devices.createMotor(TOGGLE_PORT, "toggle")};

  robot->addSubsystem(
      std::make_unique<robot::subsystems::toggle::ToggleSubsystem>(
          robot::subsystems::toggle::ToggleBuilder{}
              .withMotor(std::move(toggle_motor))
              .buildUnique()));

  // ## ARM ##

  robot->addSubsystem(std::make_unique<robot::subsystems::arm::ArmSubsystem>(
      robot::subsystems::arm::DefaultArmBuilder{}
          .withElbowMotor(devices.createMotor(
              ELBOW_MOTOR_PORT, "arm elbow", ARM_ELBOW_MOTOR_GEARSET))
          .withWristMotor(devices.createMotor(
              WRIST_MOTOR_PORT, "arm wrist", ARM_WRIST_MOTOR_GEARSET))
          .withElbowPID(
              control::PID{std::make_unique<pros_adapters::ProsClock>(),
                           ARM_ELBOW_KP, ARM_ELBOW_KI, ARM_ELBOW_KD})
          .withWristPID(
              control::PID{std::make_unique<pros_adapters::ProsClock>(),
                           ARM_WRIST_KP, ARM_WRIST_KI, ARM_WRIST_KD})
          .withTask(std::make_unique<pros_adapters::ProsTask>())
          .withMutex(std::make_unique<pros_adapters::ProsMutex>())
          .withDelayer(std::make_unique<pros_adapters::ProsDelayer>())
          .withRobot(robot)
          .withArmTargets(robot::subsystems::arm::DefaultArmTargetPositions{
              .lift_load_height = ARM_LIFT_LOAD_HEIGHT,
              .lift_load_transition_height = ARM_LIFT_LOAD_TRANSITION_HEIGHT,
              .elbow_load_position = ARM_ELBOW_LOAD_POS,
              .elbow_score_low_position = ARM_ELBOW_SCORE_LOW_POS,
              .elbow_score_high_position = ARM_ELBOW_SCORE_HIGH_POS,
              .wrist_load_position = ARM_WRIST_LOAD_POS,
              .wrist_scan_position = ARM_WRIST_SCAN_POS,
              .wrist_score_low_position = ARM_WRIST_SCORE_LOW_POS,
              .wrist_score_high_position = ARM_WRIST_SCORE_HIGH_POS})
          .withElbowPositionTolerance(ARM_ELBOW_POSITION_TOLERANCE)
          .withWristPositionTolerance(ARM_WRIST_POSITION_TOLERANCE)
          .buildUnique()));

  // ## CLAW ##

  robot->addSubsystem(std::make_unique<robot::subsystems::claw::ClawSubsystem>(
      robot::subsystems::claw::ClawBuilder{}
          .withPiston(devices.createPiston(CLAW_GRABBER_PISTON_PORT,
                                           "claw grabber", true))
          .withPivotPID(
              control::PID(std::make_unique<pros_adapters::ProsClock>(),
                           CLAW_PIVOT_KP, CLAW_PIVOT_KI, CLAW_PIVOT_KD))
          .withTask(std::make_unique<pros_adapters::ProsTask>())
          .withMutex(std::make_unique<pros_adapters::ProsMutex>())
          .withDelayer(std::make_unique<pros_adapters::ProsDelayer>())
          .withPivotFlippedPosition(CLAW_PIVOT_FLIPPED_POSITION)
          .withPivotPositionTolerance(CLAW_PIVOT_POSITION_TOLERANCE)
          .buildUnique()));

  // ## ALIGNER ##

  // create devices
  std::unique_ptr<io::IPiston> aligner_piston{
      devices.createPiston(GOAL_ALIGNER_PISTON_PORT, "goal aligner")};

  robot->addSubsystem(
      std::make_unique<robot::subsystems::aligner::AlignerSubsystem>(
          robot::subsystems::aligner::AlignerBuilder{}
              .withPiston(std::move(aligner_piston))
              .buildUnique()));

  // return complete robot
  return robot;
}
}  // namespace driftless::config