#include "driftless/auton/BlueMatchAuton.hpp"

#include "pros/screen.hpp"
namespace driftless::auton {
BlueMatchAuton::BlueMatchAuton() : AAuton("BLUE_MATCH") {}

void BlueMatchAuton::init(
    std::shared_ptr<driftless::robot::Robot>& robot,
    std::shared_ptr<driftless::control::ControlSystem>& control_system) {
  m_robot = robot;
  m_control_system = control_system;
}

void BlueMatchAuton::run(
    std::shared_ptr<driftless::robot::Robot>& robot,
    std::shared_ptr<driftless::control::ControlSystem>& control_system,
    std::shared_ptr<driftless::alliance::IAlliance>& alliance,
    std::shared_ptr<rtos::IClock>& clock,
    std::unique_ptr<rtos::IDelayer> delayer) {
  m_robot = robot;
  m_control_system = control_system;
  m_alliance = alliance;
  m_clock = clock;
  m_delayer = delayer->clone();

  uint32_t start_time{getTime()};
  setOdomPosition(m_starting_pos.getX(), m_starting_pos.getY(),
                  m_starting_pos.getTheta());

  // Spin toggle
  toggleSpin();
  closeClaw();
  delay(400);
  toggleStop();

  // Setup for move
  setLiftHeight(10.0f);
  deployAligner();
  armReset();

  // Go to goal
  goToPose(m_first_goal, MAX_LINEAR_VELOCITY / 3.0, MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_first_goal, 2.0, 1100);
  stopMotion();

  // Lower arm
  armGoScoreLow();
  delay(250);
  setLiftHeight(0.0);
  delay(550);
  openClaw();
  delay(100);
  setLiftHeight(4.0);
  delay(250);
  closeClaw();
  armGoLoad();

  // back up to avoid clipping the goal before next point
  goToPoint(m_starting_pos, MAX_LINEAR_VELOCITY);
  delay(200);
  stopMotion();
  retractAligner();
  lowerIntake();

  goToPose(m_second_goal_prepare_pos, MAX_LINEAR_VELOCITY,
           MAX_ANGULAR_VELOCITY / 4.0);
  waitForGoToPose(m_second_goal_prepare_pos, 8.0, 2500);

  // go to pin on the auto line
  armGoLoad();
  runIntakeIn();
  goToPose(m_middle_intake_pin, MAX_LINEAR_VELOCITY, MAX_ANGULAR_VELOCITY,
           20.0);
  waitForGoToPose(m_middle_intake_pin, 2.0, 1500);
  stopMotion();
  delay(250);

  // go score pin on alliance goal
  goToPose(m_short_first_goal, MAX_LINEAR_VELOCITY / 2.0, MAX_ANGULAR_VELOCITY, 40.0);
  delay(200);
  raiseIntake();
  openClaw();
  setLiftHeight(1.25);
  waitForGoToPose(m_short_first_goal, 28.0, 1500);
  deployAligner();
  setMotionLinearVelocity(MAX_LINEAR_VELOCITY / 5.0);
  delay(200);
  stopIntake();
  closeClaw();
  waitForGoToPose(m_short_first_goal, 2.0, 1250);

  armGoScoreLow();
  delay(600);
  setLiftHeight(0.0);
  delay(500);
  openClaw();
  delay(100);
  setLiftHeight(4.0);
  retractAligner();
  delay(250);

  // back up to line up for match loader without clipping goal
  goToPose(m_get_ready_to_approach_match_load, MAX_LINEAR_VELOCITY,
           MAX_ANGULAR_VELOCITY);
  waitForGoToPose(m_get_ready_to_approach_match_load, 4.0, 1000);
  goToPose(m_move_thing_approach_spot, MAX_LINEAR_VELOCITY / 1.5,
           MAX_ANGULAR_VELOCITY);
  waitForGoToPose(m_move_thing_approach_spot, 6.0, 2000);

  // go to match loader (1)
  goToPose(m_stand_match_loader, MAX_LINEAR_VELOCITY / 1.5,
           MAX_ANGULAR_VELOCITY, 40.0);
  waitForGoToPose(m_stand_match_loader, 2.0, 2500);
  setLiftHeight(0);
  delay(150);
  goToPose(m_match_loader, MAX_LINEAR_VELOCITY / 3.0, MAX_ANGULAR_VELOCITY,
           40.0);
  waitForGoToPose(m_match_loader, 2.0, 1500);
  delay(250);
  closeClaw();
  delay(150);
  setLiftHeight(0.5);

  // score on front alliance goal (1)
  goToPose(m_backup_from_match_loader, MAX_LINEAR_VELOCITY,
           MAX_ANGULAR_VELOCITY);
  waitForGoToPose(m_backup_from_match_loader, 4.0, 1500);
  stopMotion();
  setLiftHeight(12.0);
  deployAligner();
  goToPose(m_backup_from_match_loader_spin, MAX_LINEAR_VELOCITY / 3.0,
           MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_backup_from_match_loader_spin, 2.0, 1500);
  goToPose(m_alliance_goal_from_loader, MAX_LINEAR_VELOCITY / 2.0,
           MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_alliance_goal_from_loader, 2.0, 1500);
  setLiftHeight(7.0);
  stopMotion();
  delay(350);
  openClaw();
  delay(200);

  // go back to match load (2)
  goToPose(m_spam_load_spot_backup, MAX_LINEAR_VELOCITY, MAX_ANGULAR_VELOCITY,
           50.0);
  waitForGoToPose(m_spam_load_spot_backup, 4.0, 1500);
  setLiftHeight(0.0);
  delay(100);
  goToPose(m_stand_infromt_match_loader_after_first, MAX_LINEAR_VELOCITY / 2.0,
           MAX_ANGULAR_VELOCITY);
  waitForGoToPose(m_stand_infromt_match_loader_after_first, 2.0, 1500);

  delay(100);
  goToPose(m_match_loader, MAX_LINEAR_VELOCITY / 3.0, MAX_ANGULAR_VELOCITY,
           40.0);
  waitForGoToPose(m_match_loader, 2.0, 1500);
  stopMotion();
  delay(350);
  closeClaw();
  delay(250);
  setLiftHeight(0.5);

  // go score on close alliance goal (2)
  goToPose(m_backup_from_match_loader, MAX_LINEAR_VELOCITY,
           MAX_ANGULAR_VELOCITY);
  waitForGoToPose(m_backup_from_match_loader, 4.0, 1500);
  stopMotion();
  setLiftHeight(18.0);
  deployAligner();
  goToPose(m_backup_from_match_loader_spin, MAX_LINEAR_VELOCITY,
           MAX_ANGULAR_VELOCITY);
  waitForGoToPose(m_backup_from_match_loader_spin, 4.0, 1500);
  goToPose(m_alliance_goal_from_loader, MAX_LINEAR_VELOCITY / 2.0,
           MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_alliance_goal_from_loader, 2.0, 1500);
  setLiftHeight(11.0);
  delay(250);
  openClaw();
  delay(100);

  goToPose(m_spam_load_spot_backup, MAX_LINEAR_VELOCITY, MAX_ANGULAR_VELOCITY,
           40.0);
  waitForGoToPose(m_spam_load_spot_backup, 6.0, 1500);
  setLiftHeight(0.0);
  delay(100);
  goToPose(m_stand_infromt_match_loader_after_first, MAX_LINEAR_VELOCITY / 3.0,
           MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_stand_infromt_match_loader_after_first, 2.0, 1500);

  delay(100);
  goToPose(m_match_loader, MAX_LINEAR_VELOCITY / 3.0, MAX_ANGULAR_VELOCITY,
           25.0);
  waitForGoToPose(m_match_loader, 2.0, 1500);
  delay(300);
  closeClaw();
  delay(250);
  setLiftHeight(0.5);
  goToPose(m_backup_from_match_loader, MAX_LINEAR_VELOCITY,
           MAX_ANGULAR_VELOCITY);
  waitForGoToPose(m_backup_from_match_loader, 6.0, 1500);
  stopMotion();
  setLiftHeight(24.0);
  deployAligner();
  goToPose(m_backup_from_match_loader_spin, MAX_LINEAR_VELOCITY,
           MAX_ANGULAR_VELOCITY, 40.0);
  waitForGoToPose(m_backup_from_match_loader_spin, 2.0, 1500);
  goToPose(m_alliance_goal_from_loader, MAX_LINEAR_VELOCITY / 2.0,
           MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_alliance_goal_from_loader, 2.0, 1500);
  setLiftHeight(18.0);
  delay(500);
  openClaw();
  delay(100);

  goToPose(m_spam_load_spot_backup, MAX_LINEAR_VELOCITY / 2.0,
           MAX_ANGULAR_VELOCITY, 40.0);
  waitForGoToPose(m_spam_load_spot_backup, 2.0, 1500);
  setLiftHeight(0.0);
  delay(100);
  goToPose(m_stand_infromt_match_loader_after_first, MAX_LINEAR_VELOCITY / 2.0,
           MAX_ANGULAR_VELOCITY, 40.0);
  waitForGoToPose(m_stand_infromt_match_loader_after_first, 2.0, 1500);

  delay(100);
  goToPose(m_match_loader, MAX_LINEAR_VELOCITY / 2.0, MAX_ANGULAR_VELOCITY,
           25.0);
  waitForGoToPose(m_match_loader, 2.0, 1500);
  delay(500);
  closeClaw();
  delay(250);
  setLiftHeight(0.5);
  goToPose(m_backup_from_match_loader, MAX_LINEAR_VELOCITY / 3.0,
           MAX_ANGULAR_VELOCITY, 40.0);
  waitForGoToPose(m_backup_from_match_loader, 2.0, 1500);
  stopMotion();
  setLiftHeight(21.0);
  armGoScoreHigh();
  deployAligner();
  goToPose(m_backup_from_match_loader_spin, MAX_LINEAR_VELOCITY / 3.0,
           MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_backup_from_match_loader_spin, 2.0, 1500);
  goToPose(m_alliance_goal_from_loader, MAX_LINEAR_VELOCITY / 2.0,
           MAX_ANGULAR_VELOCITY, 20.0);
  waitForGoToPose(m_alliance_goal_from_loader, 2.0, 1500);
  stopMotion();
  delay(250);
  setLiftHeight(14.0);
  delay(500);
  openClaw();
  delay(250);
  setLiftHeight(20.0);
  delay(250);

  // go mid for skills
  goToPose(m_end_pos, MAX_LINEAR_VELOCITY, MAX_ANGULAR_VELOCITY / 6.0, 30.0);
  delay(300);
  setLiftHeight(0.0);



  // leave at end
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 8, "Runtime: %7.2f",
                      (getTime() - start_time) / 1000.0);
}

control::Point BlueMatchAuton::getStartingPoint() {
  return m_starting_pos;
}
}  // namespace driftless::auton