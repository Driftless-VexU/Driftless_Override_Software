#ifndef __CONSOLE_REPORTER_HPP__
#define __CONSOLE_REPORTER_HPP__

#include <string>

#include "driftless/diagnostic/reporter/AReporter.hpp"

namespace driftless {

namespace diagnostic {

namespace reporter {

/// @brief Reporter that prints reports to the console as CSV rows
class ConsoleReporter : public AReporter {
public:
  /// @brief Gets the name of the reporter
  /// @return __std::string__ The name of the reporter
  std::string getName() override;

  /// @brief Prints the CSV header to the console
  void init() override;

protected:
  /// @brief Prints reports to the console
  /// @param rows __const std::string&__ The CSV rows to print
  void write(const std::string& rows) override;

private:
  static constexpr char REPORTER_NAME[]{"CONSOLE"};
};

} // namespace reporter
} // namespace diagnostic
} // namespace driftless
#endif
