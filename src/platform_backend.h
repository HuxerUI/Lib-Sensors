#pragma once

#include <compare>
#include <memory>

#include <huxerui/sensors.h>

namespace huxerui::sensors::detail {

struct Source {
  SensorKind kind;
  int selection = 0;

  auto operator<=>(const Source&) const = default;
};

struct Packet {
  std::any reading;
  SampleTime time;
  /// Acquisition resumed after an interruption. Ordered delivery starts a new batch at this reading.
  bool discontinuity = false;
};

using Receiver = SensorCallback<Packet>;
using StopAcquisition = std::function<void()>;

inline constexpr std::uint32_t platform_clock = 1;
inline constexpr std::uint32_t observation_clock = 2;

inline SampleTime ObserveNow() {
  return {std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch()),
          observation_clock};
}

template <class Reading>
void Publish(const Receiver& receiver, Reading reading, SampleTime time, bool discontinuity = false) {
  receiver(SensorResult<Packet>::Success(Packet{std::move(reading), time, discontinuity}));
}

SensorError Error(SensorErrorCode code);
SensorCapabilities Unsupported(SensorAvailability status);
SensorCapabilities Capability(SensorAvailability status, SensorAccess access, SensorMode mode);

/// An application-owned adapter. Queries, start and stop run on the application thread.
/// Receivers can run on any platform queue and own no reference to the application service.
class PlatformBackend {
public:
  virtual ~PlatformBackend() = default;
  /// Resolves aliases that select the same physical source so they share one registration.
  virtual Source CanonicalSource(Source source) const { return source; }
  virtual SensorResult<SensorCapabilities> Query(Source source) = 0;
  virtual SensorResult<StopAcquisition> Start(Source source, int rate_hz, Receiver receiver) = 0;
  virtual StopAcquisition QuerySteps(HistoryInterval interval, SensorCallback<StepCountInterval> completion);
};

using PlatformFactory = std::function<std::shared_ptr<PlatformBackend>(Runtime&)>;

void InstallService(ApplicationContext& context, PlatformFactory factory);

/// Creates the selected platform adapter, or the unsupported adapter on other targets.
std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime& runtime);

} // namespace huxerui::sensors::detail
