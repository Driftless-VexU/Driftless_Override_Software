#ifndef __FILE_REPORTER_HPP__
#define __FILE_REPORTER_HPP__

#include <cstddef>
#include <cstdint>
#include <string>

#include "driftless/diagnostic/reporter/AReporter.hpp"

namespace driftless {

namespace diagnostic {

namespace reporter {

/// @brief Reporter that writes reports to a CSV file on the SD card
/// @details Each reporter creates its own file when initialized, named with the first unused
/// number (report_0.csv, report_1.csv, etc.). The reports folder must already
/// exist on the SD card, as PROS is unable to create directories.
///
/// Losing power or ending the program during a write can corrupt the whole SD
/// card. To make this unlikely, reports are kept in memory and written
/// together every WRITE_INTERVAL, and the file is closed between writes.
/// Reports since the last write are lost when the program ends.
///
/// When the robot is disabled, reports are written once, then the SD card is
/// not used until the robot is enabled. Up to MAX_DISABLED_SIZE of the reports
/// made while disabled are kept for the next write, and the rest are discarded.
class FileReporter : public AReporter {
public:
  /// @brief Gets the name of the reporter
  /// @return __std::string__ The name of the reporter
  std::string getName() override;

  /// @brief Creates a new file to report to and writes the CSV header
  /// @details If no file can be created, such as when there is no SD card,
  /// reports are discarded.
  void init() override;

protected:
  /// @brief Stores reports, writing them to the file every WRITE_INTERVAL and
  /// when the robot is disabled
  /// @param rows __const std::string&__ The CSV rows to write
  void write(const std::string& rows) override;

private:
  static constexpr char REPORTER_NAME[]{"FILE"};

  /// @brief The path of each report file, before its number
  static constexpr char FILE_PREFIX[]{"/usd/reports/report_"};

  /// @brief The extension of each report file
  static constexpr char FILE_EXTENSION[]{".csv"};

  /// @brief The maximum number of report files kept on the SD card
  static constexpr uint16_t MAX_FILES{1000};

  /// @brief The minimum time between writes to the SD card, in milliseconds
  static constexpr uint32_t WRITE_INTERVAL{10000};

  /// @brief The most bytes to store while the robot is disabled, so that a long
  /// wait does not fill the memory
  static constexpr std::size_t MAX_DISABLED_SIZE{262144};

  /// @brief The path of the file, or empty if reports are being discarded
  std::string m_path{};

  /// @brief The rows that have not been written to the file yet
  std::string m_unwritten_rows{};

  uint32_t m_last_write_time{};

  /// @brief Whether the robot was enabled during the last call to write()
  bool m_was_enabled{true};

  /// @brief Opens the file, writes to it, and closes it
  /// @param rows __const std::string&__ The CSV rows to write
  /// @param mode __const char*__ The fopen mode, "w" to create or "a" to append
  /// @return __bool__ Whether everything was written
  bool writeFile(const std::string& rows, const char* mode) const;
};

} // namespace reporter
} // namespace diagnostic
} // namespace driftless

#endif // __FILE_REPORTER_HPP__
