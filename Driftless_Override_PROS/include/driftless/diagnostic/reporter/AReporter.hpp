#ifndef __A_REPORTER_HPP__
#define __A_REPORTER_HPP__

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "driftless/rtos/IClock.hpp"
#include "driftless/rtos/IMutex.hpp"

namespace driftless {

namespace diagnostic {

namespace reporter {

/// @brief Interface for a generic reporter.
/// @details Reporters must accept messages, values, and errors, then report
/// them in a standardized fashion to a specified output. Every report is a
/// single CSV row with the columns in CSV_HEADER; columns that do not apply to
/// a report are left empty. Reports are stored until report() is called, so
/// that many can be written to the output at once.
class AReporter {
public:
  virtual ~AReporter() = default;

  /// @brief Gets the name of the reporter
  /// @return __std::string__ The name of the reporter
  virtual std::string getName() = 0;

  /// @brief Prepares the output and writes the CSV header
  /// @details Constructors must not use the output, as every reporter in the
  /// menu is constructed, but only the selected one is initialized
  virtual void init() = 0;

  /// @brief Sets the clock used to timestamp reports
  /// @param clock __std::unique_ptr<rtos::IClock>&__ The clock to use
  void setClock(std::unique_ptr<rtos::IClock>& clock);

  /// @brief Sets the mutex that allows multiple tasks to report safely
  /// @param mutex __std::unique_ptr<rtos::IMutex>&__ The mutex to use
  void setMutex(std::unique_ptr<rtos::IMutex>& mutex);

  /// @brief Sets whether the robot is enabled, which is assumed until this is
  /// called
  /// @param enabled __bool__ Whether the robot is enabled
  void setRobotEnabled(bool enabled);

  /// @brief Passes all stored reports to the output
  void report();

  /// @brief Stores a message, formatted as "time,message,,,,,,message"
  /// @param message __const std::string&__ The message to report
  void reportMessage(const std::string& message);

  /// @brief Stores a measured value from a device, formatted as
  /// "time,value,port,name,measurement_type,value,unit,"
  /// @details If the port is out of range, the same data is reported as an
  /// error instead.
  /// @param port __uint8_t__ The port of the device, from 1 to 21
  /// @param name __const std::string&__ The name of the device
  /// @param measurement_type __const std::string&__ The type of measurement
  /// (temperature, speed, etc.)
  /// @param value __double__ The value of the measurement
  /// @param unit __const std::string&__ The unit of the measurement
  void reportValue(uint8_t port, const std::string& name,
                   const std::string& measurement_type, double value,
                   const std::string& unit);

  /// @brief Stores an error, formatted as "time,error,,,,,,error"
  /// @param error __const std::string&__ The error to report
  void reportError(const std::string& error);

protected:
  /// @brief The names of the columns in each report. Reporters should write
  /// this once, before any reports
  static constexpr char CSV_HEADER[]{
      "time_ms,type,port,name,measurement,value,unit,message\n"};

  /// @brief Gets the current time
  /// @return __uint32_t__ The time in milliseconds, or 0 if no clock is set
  uint32_t getTime() const;

  /// @brief Gets whether the robot is enabled
  /// @return __bool__ Whether the robot is enabled
  bool isRobotEnabled() const;

  /// @brief Writes fully formatted reports to the output
  /// @details This is called by every report(), even if there is nothing new
  /// @param rows __const std::string&__ The CSV rows, each ending in a newline
  virtual void write(const std::string& rows) = 0;

private:
  /// @brief The largest valid device port
  static constexpr uint8_t MAX_PORT{21};

  std::unique_ptr<rtos::IClock> m_clock{};

  std::unique_ptr<rtos::IMutex> m_mutex{};

  /// @brief Atomic, as it is set and read by different tasks
  std::atomic<bool> m_robot_enabled{true};

  /// @brief The rows that have not been written yet
  std::string m_pending_rows{};

  /// @brief Stores a row to be written by the next call to report()
  /// @param row __const std::string&__ The CSV row, without a newline
  void addRow(const std::string& row);

  /// @brief Gets the time that leads each report
  /// @return __std::string__ The time in milliseconds, or an empty string if no
  /// clock is set
  std::string getTimestamp() const;

  /// @brief Makes text safe to use as a single CSV field
  /// @details Line breaks become spaces, so that a report is always one line
  /// @param text __const std::string&__ The text to convert
  /// @return __std::string__ The text, quoted if necessary
  static std::string toCsvField(const std::string& text);
};
} // namespace reporter
} // namespace diagnostic
} // namespace driftless
#endif
