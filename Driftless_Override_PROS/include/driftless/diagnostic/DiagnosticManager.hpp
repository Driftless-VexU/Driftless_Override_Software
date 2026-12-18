#ifndef __DIAGNOSTIC_MANAGER_HPP__
#define __DIAGNOSTIC_MANAGER_HPP__

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "driftless/diagnostic/reporter/AReporter.hpp"
#include "driftless/rtos/IDelayer.hpp"
#include "driftless/rtos/IMutex.hpp"
#include "driftless/rtos/ITask.hpp"

namespace driftless {
namespace diagnostic {

/// @brief Collects messages, errors, and recurring samples from across the
/// project, and reports them once per task update
class DiagnosticManager {
public:
  /// @brief Gets the only instance of the diagnostic manager
  /// @return __DiagnosticManager&__ The instance
  static DiagnosticManager& getInstance();

  DiagnosticManager(const DiagnosticManager& other) = delete;

  DiagnosticManager& operator=(const DiagnosticManager& rhs) = delete;

  /// @brief Provides the objects used by the manager and initializes the reporter
  /// @details This must be called before other tasks use the manager. Only the
  /// first call has an effect, so the reporter can never be replaced. Messages
  /// and errors reported before this call are discarded.
  /// @param reporter __std::unique_ptr<reporter::AReporter>__ The reporter
  /// @param task __std::unique_ptr<rtos::ITask>__ The task to run on
  /// @param mutex __std::unique_ptr<rtos::IMutex>__ The mutex for the samples
  /// @param delayer __std::unique_ptr<rtos::IDelayer>__ The delayer to use
  void init(std::unique_ptr<reporter::AReporter> reporter,
            std::unique_ptr<rtos::ITask> task,
            std::unique_ptr<rtos::IMutex> mutex,
            std::unique_ptr<rtos::IDelayer> delayer);

  /// @brief Starts the task. Only the first call after init() has an effect
  void run();

  /// @brief Tells the reporter whether the robot is enabled
  /// @details This only sets a flag, so it is safe to call from competition
  /// tasks, which PROS can end at any time
  /// @param enabled __bool__ Whether the robot is enabled
  void setRobotEnabled(bool enabled);

  /// @brief Adds a value to be measured and reported every task update
  /// @param port __uint8_t__ The port of the device
  /// @param name __const std::string&__ The name of the device
  /// @param measurement_type __const std::string&__ The type of measurement
  /// @param unit __const std::string&__ The unit of the measurement
  /// @param sample __std::function<double()>__ Measures the value. Must return
  /// infinity or NaN if the measurement fails
  void addSample(uint8_t port, const std::string& name,
                 const std::string& measurement_type, const std::string& unit,
                 std::function<double()> sample);

  /// @brief Reports a message
  /// @param message __const std::string&__ The message to report
  void reportMessage(const std::string& message);

  /// @brief Reports an error
  /// @param error __const std::string&__ The error to report
  void reportError(const std::string& error);

private:
  /// @brief A measurement that is repeated every task update
  struct RecurringSample {
    uint8_t port{};
    std::string name{};
    std::string measurement_type{};
    std::string unit{};
    std::function<double()> sample{};
    bool failed{};
  };

  static constexpr uint8_t TASK_DELAY{100};

  static void taskLoop(void* param);

  std::unique_ptr<reporter::AReporter> m_reporter{};

  std::unique_ptr<rtos::ITask> m_task{};

  std::unique_ptr<rtos::IMutex> m_mutex{};

  std::unique_ptr<rtos::IDelayer> m_delayer{};

  std::vector<RecurringSample> m_samples{};

  bool m_running{};

  DiagnosticManager() = default;

  /// @brief Measures a sample and reports the result
  /// @details A failure is reported once, until the sample succeeds again
  /// @param sample __RecurringSample&__ The sample to update
  void updateSample(RecurringSample& sample);

  void taskUpdate();
};
} // namespace diagnostic
} // namespace driftless

#endif
