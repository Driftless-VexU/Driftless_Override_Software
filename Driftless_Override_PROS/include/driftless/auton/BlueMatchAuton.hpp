#ifndef __BLUE_MATCH_AUTON_HPP__
#define __BLUE_MATCH_AUTON_HPP__

#include "driftless/auton/AAuton.hpp"

/// @brief Namespace for driftless library code
/// @author Matthew Backman
namespace driftless {

/// @brief Namespace for autonomous routines
/// @author Matthew Backman
namespace auton {

class BlueMatchAuton : public AAuton {
 public:
  /// @brief Construct a new Orange Match Auton object
  BlueMatchAuton();

  /// @brief Initializes the auton
  /// @param robot __std::shared_ptr<robot::Robot>&__ The robot being controlled
  /// @param control_system __std::shared_ptr<control::ControlSystem>&__ The
  /// control system used
  /// @param process_system __std::shared_ptr<processes::ProcessSystem>&__ The
  /// process system used
  void init(std::shared_ptr<driftless::robot::Robot>& robot,
            std::shared_ptr<driftless::control::ControlSystem>& control_system)
      override;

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
  void run(std::shared_ptr<driftless::robot::Robot>& robot,
           std::shared_ptr<driftless::control::ControlSystem>& control_system,
           std::shared_ptr<driftless::alliance::IAlliance>& alliance,
           std::shared_ptr<rtos::IClock>& clock,
           std::unique_ptr<rtos::IDelayer> delayer) override;

  control::Point getStartingPoint() override;

 private:
  static constexpr float MAX_LINEAR_VELOCITY{80.0};

  static constexpr double MAX_ANGULAR_VELOCITY{M_PI * 4.0};

  control::Point m_starting_pos{64.0, 11.0, M_PI / 2};

  control::Point m_first_goal{51.0, 24.0, 3 * (M_PI) / 4};

  control::Point m_second_goal_prepare_pos{68, 50, 0};

  control::Point m_middle_intake_pin{58.5, 48.0, 0};

  control::Point m_short_first_goal{89, 32, 15 * (M_PI) / 4};

  control::Point m_get_ready_to_approach_match_load{100, 50, -M_PI / 2};

  control::Point m_move_thing_approach_spot{106, 28, -M_PI / 2};

  control::Point m_stand_match_loader{126.0, 28, -M_PI / 2};

  control::Point m_match_loader{125.0, 15, -M_PI / 2};

  control::Point m_backup_from_match_loader{125.5, 24, -M_PI / 2};

  control::Point m_backup_from_match_loader_spin{125.5, 26.5, -M_PI};

  control::Point m_alliance_goal_from_loader{98, 27.5, -M_PI};

  control::Point m_spam_load_spot_backup{117.5, 26.5, -M_PI};

  control::Point m_stand_infromt_match_loader_after_first{125.0, 26.5,
                                                          -M_PI / 2};

  control::Point m_end_pos{84.0, 72.0, -3.0 * M_PI / 4.0};
};
}  // namespace auton
}  // namespace driftless
#endif