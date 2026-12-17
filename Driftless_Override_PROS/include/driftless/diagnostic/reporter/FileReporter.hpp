#ifndef __FILE_REPORTER_HPP__
#define __FILE_REPORTER_HPP__

#include <cstdint>
#include <fstream>
#include <string>

#include "driftless/diagnostic/reporter/AReporter.hpp"

namespace driftless {

namespace diagnostic {

namespace reporter {

/// @brief Reporter that writes reports to a CSV file on the SD card
/// @details Each reporter creates its own file, named with the first unused
/// number (report_0.csv, report_1.csv, etc.). Files are placed in the root of
/// the SD card, as PROS is unable to create directories.
class FileReporter : public AReporter {
public:
  /// @brief Creates a new file to report to and writes the CSV header
  /// @details If no file can be created, such as when there is no SD card,
  /// reports are discarded.
  FileReporter();

protected:
  /// @brief Writes reports to the file
  /// @param rows __const std::string&__ The CSV rows to write
  void write(const std::string& rows) override;

private:
  /// @brief The path of each report file, before its number
  static constexpr char FILE_PREFIX[]{"/usd/report_"};

  /// @brief The extension of each report file
  static constexpr char FILE_EXTENSION[]{".csv"};

  /// @brief The maximum number of report files kept on the SD card
  static constexpr uint16_t MAX_FILES{1000};

  std::ofstream m_file{};
};

} // namespace reporter
} // namespace diagnostic
} // namespace driftless

#endif // __FILE_REPORTER_HPP__
