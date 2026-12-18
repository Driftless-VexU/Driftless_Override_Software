#include "driftless/diagnostic/reporter/FileReporter.hpp"

#include <cstdio>

namespace driftless::diagnostic::reporter {
std::string FileReporter::getName() { return REPORTER_NAME; }

void FileReporter::init() {
  // finds the first file name that is not already in use
  for (uint16_t i{0}; i < MAX_FILES && m_path.empty(); ++i) {
    const std::string path{FILE_PREFIX + std::to_string(i) + FILE_EXTENSION};
    std::FILE* existing_file{std::fopen(path.c_str(), "r")};

    if (existing_file) {
      std::fclose(existing_file);
    } else {
      m_path = path;
    }
  }

  // the name is free, so a failure means the SD card or folder is unavailable
  if (!m_path.empty() && !writeFile(CSV_HEADER, "w")) {
    m_path.clear();
  }
}

void FileReporter::write(const std::string& rows) {
  if (m_path.empty()) {
    return;
  }

  const uint32_t time{getTime()};
  const bool enabled{isRobotEnabled()};
  const bool just_disabled{!enabled && m_was_enabled};

  if (enabled && !m_was_enabled) {
    // restarts the interval, so that a match never begins with a write
    m_last_write_time = time;
  }
  m_was_enabled = enabled;

  if (enabled || just_disabled ||
      m_unwritten_rows.size() + rows.size() <= MAX_DISABLED_SIZE) {
    m_unwritten_rows += rows;
  }

  const bool interval_passed{enabled &&
                             time - m_last_write_time >= WRITE_INTERVAL};
  if (!m_unwritten_rows.empty() && (just_disabled || interval_passed)) {
    // stops after a failure, so that a faulty SD card is not written to again
    if (!writeFile(m_unwritten_rows, "a")) {
      m_path.clear();
    }
    m_unwritten_rows.clear();
    m_last_write_time = time;
  }
}

bool FileReporter::writeFile(const std::string& rows, const char* mode) const {
  std::FILE* file{std::fopen(m_path.c_str(), mode)};
  if (!file) {
    return false;
  }

  const bool written{std::fwrite(rows.data(), 1, rows.size(), file) ==
                     rows.size()};
  // closing also writes any remaining data, so it can fail too
  const bool closed{std::fclose(file) == 0};

  return written && closed;
}
}  // namespace driftless::diagnostic::reporter
