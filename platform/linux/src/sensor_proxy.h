#pragma once

#include "../../../src/platform_backend.h"

namespace huxerui::sensors::detail {

/// Receives the system SensorProxy daemon's binary proximity state over D-Bus.
class SensorProxy {
public:
  SensorResult<SensorCapabilities> Query();
  SensorResult<StopAcquisition> Start(Receiver receiver);
};

} // namespace huxerui::sensors::detail
