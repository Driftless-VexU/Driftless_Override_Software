#include "driftless/diagnostic/reporter/ConsoleReporter.hpp"

#include <version>

// The CI build uses C++20, which does not provide <print>
#ifdef __cpp_lib_print
#include <print>
#else
#include <iostream>
#endif

namespace driftless::diagnostic::reporter {
std::string ConsoleReporter::getName() { return REPORTER_NAME; }

void ConsoleReporter::init() { write(CSV_HEADER); }

void ConsoleReporter::write(const std::string& rows) {
#ifdef __cpp_lib_print
  std::print("{}", rows);
#else
  std::cout << rows << std::flush;
#endif
}
}  // namespace driftless::diagnostic::reporter
