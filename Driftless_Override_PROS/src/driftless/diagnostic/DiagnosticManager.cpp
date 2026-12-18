#include "driftless/diagnostic/DiagnosticManager.hpp"

#include <cmath>
#include <utility>

namespace driftless::diagnostic {
DiagnosticManager& DiagnosticManager::getInstance() {
  static DiagnosticManager instance{};
  return instance;
}

void DiagnosticManager::init(std::unique_ptr<reporter::AReporter> reporter,
                             std::unique_ptr<rtos::ITask> task,
                             std::unique_ptr<rtos::IMutex> mutex,
                             std::unique_ptr<rtos::IDelayer> delayer) {
  if (!m_reporter && reporter) {
    m_reporter = std::move(reporter);
    m_task = std::move(task);
    m_mutex = std::move(mutex);
    m_delayer = std::move(delayer);
    m_reporter->init();
  }
}

void DiagnosticManager::run() {
  if (m_reporter && m_task && m_delayer && !m_running) {
    m_running = true;
    m_task->start(&DiagnosticManager::taskLoop, this);
  }
}

void DiagnosticManager::setRobotEnabled(bool enabled) {
  if (m_reporter) {
    m_reporter->setRobotEnabled(enabled);
  }
}

void DiagnosticManager::addSample(uint8_t port, const std::string& name,
                                  const std::string& measurement_type,
                                  const std::string& unit,
                                  std::function<double()> sample) {
  if (m_mutex) {
    m_mutex->take();
  }

  m_samples.push_back(
      RecurringSample{port, name, measurement_type, unit, std::move(sample)});

  if (m_mutex) {
    m_mutex->give();
  }
}

void DiagnosticManager::reportMessage(const std::string& message) {
  if (m_reporter) {
    m_reporter->reportMessage(message);
  }
}

void DiagnosticManager::reportError(const std::string& error) {
  if (m_reporter) {
    m_reporter->reportError(error);
  }
}

void DiagnosticManager::taskLoop(void* param) {
  auto* manager = static_cast<DiagnosticManager*>(param);
  while (true) {
    manager->taskUpdate();
    manager->m_delayer->delay(TASK_DELAY);
  }
}

void DiagnosticManager::updateSample(RecurringSample& sample) {
  const double value{sample.sample()};

  if (std::isfinite(value)) {
    m_reporter->reportValue(sample.port, sample.name, sample.measurement_type,
                            value, sample.unit);
    sample.failed = false;
  } else if (!sample.failed) {
    m_reporter->reportError("Port " + std::to_string(sample.port) +
                            " failed to read " + sample.name + " " +
                            sample.measurement_type);
    sample.failed = true;
  }
}

void DiagnosticManager::taskUpdate() {
  if (m_mutex) {
    m_mutex->take();
  }

  for (RecurringSample& sample : m_samples) {
    updateSample(sample);
  }

  if (m_mutex) {
    m_mutex->give();
  }

  // writes everything reported since the last update at once
  m_reporter->report();
}
}  // namespace driftless::diagnostic
