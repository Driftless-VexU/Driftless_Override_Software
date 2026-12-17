#include "driftless/pros_adapters/ProsPiston.hpp"

namespace driftless {
namespace pros_adapters {
ProsPiston::ProsPiston(std::unique_ptr<pros::adi::DigitalOut> adi_digital_out, bool extended_value)
    : m_adi_digital_out{std::move(adi_digital_out)}, m_extended_value{extended_value} {}

void ProsPiston::extend() {
  if (m_adi_digital_out) {
    m_adi_digital_out->set_value(m_extended_value);
  }
  extended = true;
}

void ProsPiston::retract() {
  if (m_adi_digital_out) {
    m_adi_digital_out->set_value(!m_extended_value);
  }
  extended = false;
}

void ProsPiston::toggleState() {
  if (extended) {
    retract();
  } else {
    extend();
  }
}

bool ProsPiston::isExtended() {
  return extended;
}
}  // namespace pros_adapters
}  // namespace driftless