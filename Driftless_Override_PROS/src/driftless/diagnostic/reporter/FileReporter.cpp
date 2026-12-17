#include "driftless/diagnostic/reporter/FileReporter.hpp"

namespace driftless::diagnostic::reporter {
FileReporter::FileReporter() {
  // opens the first file name that is not already in use
  for (uint16_t i{0}; i < MAX_FILES && !m_file.is_open(); ++i) {
    const std::string path{FILE_PREFIX + std::to_string(i) + FILE_EXTENSION};

    if (!std::ifstream{path}.is_open()) {
      m_file.open(path);

      // the name is free, so a failure means the SD card is unavailable
      if (!m_file.is_open()) {
        return;
      }
    }
  }

  FileReporter::write(CSV_HEADER);
}

void FileReporter::write(const std::string& rows) {
  if (m_file.is_open()) {
    // flushes every write so that none are lost when the robot powers off
    m_file << rows << std::flush;
  }
}
}  // namespace driftless::diagnostic::reporter
