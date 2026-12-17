#include "driftless/MatchController.hpp"

#include "driftless/diagnostic/DiagnosticManager.hpp"
#include "driftless/diagnostic/reporter/FileReporter.hpp"
#include "driftless/diagnostic/reporter/ConsoleReporter.hpp"
#include "driftless/pros_adapters/ProsMutex.hpp"
#include "driftless/pros_adapters/ProsTask.hpp"

namespace driftless {
MatchController::MatchController(std::unique_ptr<menu::IMenu> new_menu,
                                 std::shared_ptr<rtos::IClock>& clock,
                                 std::unique_ptr<rtos::IDelayer> delayer)
    : m_menu{std::move(new_menu)},
      m_clock{clock},
      m_delayer{std::move(delayer)},
      auton_manager{m_clock, m_delayer->clone()},
      op_control_manager{m_clock, m_delayer->clone()} {}

void MatchController::initDiagnostics() {
  std::unique_ptr<rtos::IClock> clock{m_clock->clone()};
  std::unique_ptr<rtos::IMutex> reporter_mutex{
      std::make_unique<pros_adapters::ProsMutex>()};

  std::unique_ptr<diagnostic::reporter::AReporter> reporter{
      std::make_unique<diagnostic::reporter::FileReporter>()};
  reporter->setClock(clock);
  reporter->setMutex(reporter_mutex);

  diagnostic::DiagnosticManager::getInstance().init(
      std::move(reporter), std::make_unique<pros_adapters::ProsTask>(),
      std::make_unique<pros_adapters::ProsMutex>(), m_delayer->clone());
}

void MatchController::init(bool fast_init) {
  // if the menu exists, display the menu
  if (m_menu) {
    m_menu->display();
    // delays until the menu is set up
    while (m_delayer && !m_menu->isStarted() && !fast_init) {
      m_delayer->delay(MENU_DELAY);
    }
  }

  // gather system configuration data
  SystemConfig system_config{};
  if (m_menu) {
    system_config = m_menu->getSystemConfig(fast_init);
  }
  m_alliance = system_config.alliance;
  // send the profile info to the op control manager
  auton_manager.setAlliance(system_config.alliance);
  auton_manager.setAuton(std::move(system_config.auton));
  op_control_manager.setProfile(std::move(system_config.profile));
  op_control_manager.setAlliance(system_config.alliance);
  // set up diagnostics before the configuration creates any devices
  initDiagnostics();
  // get configuration settings
  control_system = system_config.config->buildControlSystem();
  controller = system_config.config->buildController();
  robot = system_config.config->buildRobot();
  // all devices are now registered, so begin sampling them
  diagnostic::DiagnosticManager::getInstance().run();

  // if fast init isn't being used, take time to initialize the parts of the
  // robot
  if (!fast_init) {
    if (robot) {
      robot->init();
    }
    if (control_system) {
      control_system->init();
    }
    if (controller) {
      controller->init();
    }
  }

  // run the robot
  if (robot) {
    robot->run();
  }
  if (control_system) {
    control_system->run();
  }
  if (controller) {
    controller->run();
  }

  // initialize the auton and op control managers
  auton_manager.initAuton(robot, control_system);
  op_control_manager.init(control_system, controller, robot);
}

void MatchController::disabled() {
  // saves the diagnostics, then leaves the SD card safe to power off
  diagnostic::DiagnosticManager::getInstance().setRobotEnabled(false);
}

void MatchController::competitionInit() {
  // the robot is disabled until the match begins
  diagnostic::DiagnosticManager::getInstance().setRobotEnabled(false);
}

void MatchController::autonomous() {
  diagnostic::DiagnosticManager::getInstance().setRobotEnabled(true);
  auton_manager.runAuton(robot, control_system);
}

void MatchController::operatorControl() {
  diagnostic::DiagnosticManager::getInstance().setRobotEnabled(true);
  if (m_alliance->getAlliance() == alliance::EAlliance::NONE) {
    auton_manager.runAuton(robot, control_system);
  }
  op_control_manager.run(control_system, controller, robot);
}

}  // namespace driftless