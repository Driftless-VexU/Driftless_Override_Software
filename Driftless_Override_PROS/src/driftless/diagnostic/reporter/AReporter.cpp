#include "driftless/diagnostic/reporter/AReporter.hpp"

#include <utility>

namespace driftless::diagnostic::reporter {
void AReporter::setClock(std::unique_ptr<rtos::IClock>& clock) {
  m_clock = std::move(clock);
}

void AReporter::setMutex(std::unique_ptr<rtos::IMutex>& mutex) {
  m_mutex = std::move(mutex);
}

void AReporter::setRobotEnabled(bool enabled) { m_robot_enabled = enabled; }

void AReporter::report() {
  std::string rows{};

  if (m_mutex) {
    m_mutex->take();
  }

  std::swap(rows, m_pending_rows);

  if (m_mutex) {
    m_mutex->give();
  }

  // writes without the mutex, so that a slow output never blocks other tasks
  write(rows);
}

void AReporter::reportMessage(const std::string& message) {
  addRow(getTimestamp() + ",message,,,,,," + toCsvField(message));
}

void AReporter::reportValue(uint8_t port, const std::string& name,
                            const std::string& measurement_type, double value,
                            const std::string& unit) {
  const std::string measurement{std::to_string(port) + "," +
                                toCsvField(name) + "," +
                                toCsvField(measurement_type) + "," +
                                std::to_string(value) + "," +
                                toCsvField(unit) + ","};

  if (port == 0 || port > MAX_PORT) {
    addRow(getTimestamp() + ",error," + measurement + "Invalid port");
  } else {
    addRow(getTimestamp() + ",value," + measurement);
  }
}

void AReporter::reportError(const std::string& error) {
  addRow(getTimestamp() + ",error,,,,,," + toCsvField(error));
}

void AReporter::addRow(const std::string& row) {
  if (m_mutex) {
    m_mutex->take();
  }

  m_pending_rows += row + "\n";

  if (m_mutex) {
    m_mutex->give();
  }
}

uint32_t AReporter::getTime() const {
  return m_clock ? m_clock->getTime() : 0;
}

bool AReporter::isRobotEnabled() const { return m_robot_enabled; }

std::string AReporter::getTimestamp() const {
  std::string time{};
  if (m_clock) {
    time = std::to_string(m_clock->getTime());
  }

  return time;
}

std::string AReporter::toCsvField(const std::string& text) {
  std::string field{};
  bool needs_quotes{false};

  for (char character : text) {
    if (character == '\n' || character == '\r') {
      field += ' ';
    } else if (character == '"') {
      // quotes within a field are escaped by doubling them
      field += "\"\"";
      needs_quotes = true;
    } else {
      field += character;
      needs_quotes = needs_quotes || character == ',';
    }
  }

  return needs_quotes ? "\"" + field + "\"" : field;
}
}  // namespace driftless::diagnostic::reporter
