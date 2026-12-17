#ifndef __CONSOLE_REPORTER_HPP__
#define __CONSOLE_REPORTER_HPP__

#include "driftless/diagnostic/reporter/AReporter.hpp"

namespace driftless {

namespace diagnostic {

namespace reporter {

/// @brief Reporter that prints reports to the console as CSV rows
class ConsoleReporter : public AReporter {
public:
  /// @brief Prints the CSV header to the console
  ConsoleReporter();

protected:
  /// @brief Prints reports to the console
  /// @param rows __const std::string&__ The CSV rows to print
  void write(const std::string& rows) override;
};

} // namespace reporter
} // namespace diagnostic
} // namespace driftless
#endif
