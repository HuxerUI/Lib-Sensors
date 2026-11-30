#include "../../../src/platform_backend.h"

#if !defined(HUXERUI_WINDOWS_7_COMPAT) && __has_include(<winrt/windows.devices.sensors.h>)

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <numbers>

#include <winrt/windows.devices.enumeration.h>
#include <winrt/windows.devices.sensors.h>
#include <winrt/windows.foundation.collections.h>
#include <winrt/windows.foundation.metadata.h>

namespace huxerui::sensors::detail {
namespace {

namespace win = winrt::Windows::Devices::Sensors;
namespace foundation = winrt::Windows::Foundation;
using Api = foundation::Metadata::ApiInformation;
using Availability = SensorAvailability;
using Code = SensorErrorCode;
using StartResult = SensorResult<StopAcquisition>;
using CapResult = SensorResult<SensorCapabilities>;

bool Periodic(SensorKind kind) {
  return kind != SensorKind::Proximity && kind != SensorKind::HingeAngle &&
         kind != SensorKind::HumanPresence && kind != SensorKind::MotionActivity;
}

Availability Support(Source source) {
  // The performance count was added in UniversalApiContract v5. Older systems cannot satisfy the
  // monotonic acquisition-time contract for continuous sources.
  if (Periodic(source.kind) && !Api::IsApiContractPresent(L"Windows.Foundation.UniversalApiContract", 5))
    return Availability::UnsupportedSensor;
  switch (source.kind) {
    case SensorKind::Accelerometer:
    case SensorKind::Gravity:
    case SensorKind::LinearAcceleration:
    case SensorKind::Gyroscope:
    case SensorKind::Illuminance:
    case SensorKind::Pressure:
    case SensorKind::RelativeAltitude:
    case SensorKind::Proximity:
    case SensorKind::MotionActivity:
      return Availability::Unknown;
    case SensorKind::MagneticField:
    case SensorKind::Heading:
      return source.selection == 0 ? Availability::Unknown : Availability::UnsupportedConfiguration;
    case SensorKind::HingeAngle:
      return Api::IsTypePresent(L"Windows.Devices.Sensors.HingeAngleSensor")
                 ? Availability::Unknown : Availability::UnsupportedSensor;
    case SensorKind::HumanPresence:
      return Api::IsTypePresent(L"Windows.Devices.Sensors.HumanPresenceSensor")
                 ? Availability::Unknown : Availability::UnsupportedSensor;
    default:
      return Availability::UnsupportedSensor;
  }
}

SensorError PlatformError(const winrt::hresult_error& failure, Code fallback) {
  const auto result = failure.code().value;
  // The HRESULTs describe access, a missing device, and an unavailable runtime class respectively.
  if (result == static_cast<std::int32_t>(0x80070005u)) fallback = Code::PermissionDenied;
  if (result == static_cast<std::int32_t>(0x8007048Fu) || result == static_cast<std::int32_t>(0x80070490u))
    fallback = Code::Unavailable;
  if (result == static_cast<std::int32_t>(0x80040154u)) fallback = Code::UnsupportedPlatform;
  auto error = Error(fallback);
  error.message += " " + winrt::to_string(failure.message());
  return error;
}

SensorCapabilities Describe(SensorKind kind, Availability availability) {
  auto result = Capability(availability, SensorAccess::Unknown,
                           kind == SensorKind::MotionActivity ? SensorMode::Events : SensorMode::Latest);
  if (Periodic(kind)) result.modes.push_back(SensorMode::Batches);
  return result;
}

template <class Sensor>
CapResult Describe(SensorKind kind, const Sensor& sensor) {
  auto result = Describe(kind, sensor ? Availability::Available : Availability::Unavailable);
  if (sensor) {
    const auto minimum = sensor.MinimumReportInterval();
    if (minimum) result.minimum_sample_period = std::chrono::milliseconds(minimum);
  }
  return CapResult::Success(std::move(result));
}

win::Accelerometer Accelerometer(SensorKind kind) {
  switch (kind) {
    case SensorKind::Gravity: return win::Accelerometer::GetDefault(win::AccelerometerReadingType::Gravity);
    case SensorKind::LinearAcceleration: return win::Accelerometer::GetDefault(win::AccelerometerReadingType::Linear);
    default: return win::Accelerometer::GetDefault();
  }
}

/// The platform returns the performance count in 100 ns units. The nullable value has to be checked for
/// each device. A wall-clock timestamp has a different origin and can move backwards.
template <class Reading>
std::optional<SampleTime> MeasuredAt(const Reading& reading) {
  const auto count = reading.PerformanceCount();
  if (!count) return std::nullopt;
  const auto ticks = count.Value().count();
  if (ticks < 0 || ticks > std::numeric_limits<std::int64_t>::max() / 100) return std::nullopt;
  return SampleTime{std::chrono::nanoseconds(ticks * 100), platform_clock};
}

/// Serializes reading conversion with initial-state delivery. A state event received during startup
/// takes precedence over the initial query. Terminal errors and cancellation both close the channel.
template <class Convert>
struct ReadingChannel {
  ReadingChannel(Receiver receiver, Convert convert) : receiver(std::move(receiver)), convert(std::move(convert)) {}

  template <class Read>
  void Receive(Read read, bool initial = false) {
    std::lock_guard lock(mutex);
    if (closed || (initial && received)) return;
    try {
      const auto reading = read();
      if (!reading) return;
      received = true;
      if (const auto error = convert(reading, receiver)) Fail(Error(*error));
    } catch (const winrt::hresult_error& error) {
      Fail(PlatformError(error, Code::ReadFailed));
    } catch (...) {
      Fail(Error(Code::ReadFailed));
    }
  }

  void Close() {
    std::lock_guard lock(mutex);
    closed = true;
  }

private:
  void Fail(SensorError error) {
    closed = true;
    receiver(SensorResult<Packet>::Failure(std::move(error)));
  }

  Receiver receiver;
  Convert convert;
  std::mutex mutex;
  bool received = false;
  bool closed = false;
};

/// Owns registration and the requested report interval until acquisition ends. For sensors with
/// current-state queries, subscribe before seeding to preserve changes that arrive during startup.
template <class Sensor, class Convert>
StartResult Connect(Sensor sensor, int rate_hz, Receiver receiver, Convert convert) {
  if (!sensor) return StartResult::Failure(Error(Code::Unavailable));
  if constexpr (std::is_same_v<Sensor, win::HumanPresenceSensor>) {
    if (const auto details = sensor.template try_as<win::IHumanPresenceSensor2>(); details && !details.IsPresenceSupported())
      return StartResult::Failure(Error(Code::Unavailable));
  }
  auto channel = std::make_shared<ReadingChannel<Convert>>(std::move(receiver), std::move(convert));
  std::uint32_t before = 0, applied = 0;
  const auto restore = [sensor](std::uint32_t before, std::uint32_t applied) {
    if constexpr (requires { sensor.ReportInterval(); }) {
      if (applied && before != applied && sensor.ReportInterval() == applied) sensor.ReportInterval(before);
    }
  };
  if constexpr (requires { sensor.ReportInterval(); }) {
    before = sensor.ReportInterval();
    applied = std::max(sensor.MinimumReportInterval(), static_cast<std::uint32_t>((1000 + rate_hz - 1) / rate_hz));
    if (before != applied) sensor.ReportInterval(applied);
  }
  if constexpr (std::is_same_v<Sensor, win::ActivitySensor>) {
    // Subscribe only to activity classes the device lists as supported.
    const auto subscribed = sensor.SubscribedActivities();
    for (const auto activity : sensor.SupportedActivities()) {
      std::uint32_t index = 0;
      if (!subscribed.IndexOf(activity, index)) subscribed.Append(activity);
    }
  }
  std::optional<winrt::event_token> token;
  foundation::IAsyncInfo initial{nullptr};
  try {
    token = sensor.ReadingChanged([channel](const auto&, const auto& args) {
      channel->Receive([&] { return args.Reading(); });
    });
    if constexpr (std::is_same_v<Sensor, win::HingeAngleSensor>) {
      const auto operation = sensor.GetCurrentReadingAsync();
      initial = operation;
      operation.Completed([channel](const auto& completed, foundation::AsyncStatus status) {
        if (status == foundation::AsyncStatus::Completed)
          channel->Receive([&] { return completed.GetResults(); }, true);
      });
    }
    if constexpr (std::is_same_v<Sensor, win::HumanPresenceSensor> || std::is_same_v<Sensor, win::ProximitySensor>) {
      channel->Receive([&] { return sensor.GetCurrentReading(); }, true);
    }
  } catch (...) {
    channel->Close();
    if (token) sensor.ReadingChanged(*token);
    try {
      if (initial) initial.Cancel();
      restore(before, applied);
    } catch (const winrt::hresult_error&) {
      // A removed device can reject both the start and the restoration.
    }
    throw;
  }
  return StartResult::Success([sensor, token = *token, channel, initial, restore, before, applied] {
    channel->Close();
    sensor.ReadingChanged(token);
    try {
      if (initial) initial.Cancel();
      restore(before, applied);
    } catch (const winrt::hresult_error&) {
      // The notification has already been revoked if the device is no longer reachable.
    }
  });
}

/// Owns a pending factory operation and the eventual event registration. Either cancellation or
/// completion can arrive first, and the registration is removed in both cases.
struct AsyncAcquisition {
  foundation::IAsyncInfo pending{nullptr};
  StopAcquisition stop;
  std::mutex mutex;
  bool cancelled = false;

  void Complete(StartResult result, const Receiver& receiver) {
    StopAcquisition undo;
    {
      std::lock_guard lock(mutex);
      pending = nullptr;
      if (result.Succeeded()) {
        if (cancelled) undo = std::move(result).Value();
        else stop = std::move(result).Value();
      } else if (!cancelled) {
        receiver(SensorResult<Packet>::Failure(result.Error()));
      }
    }
    if (undo) undo();
  }

  void Cancel() {
    StopAcquisition close;
    foundation::IAsyncInfo operation{nullptr};
    {
      std::lock_guard lock(mutex);
      cancelled = true;
      operation = std::exchange(pending, nullptr);
      close = std::move(stop);
    }
    try {
      if (operation) operation.Cancel();
    } catch (const winrt::hresult_error&) {
      // Completion can win the race with cancellation.
    }
    if (close) close();
  }

  bool Active() {
    std::lock_guard lock(mutex);
    return !cancelled;
  }
};

template <class Sensor, class Convert>
StartResult ConnectAsync(const foundation::IAsyncOperation<Sensor>& operation, int rate_hz,
                         Receiver receiver, Convert convert) {
  auto stream = std::make_shared<AsyncAcquisition>();
  stream->pending = operation;
  try {
    operation.Completed([stream, rate_hz, receiver = std::move(receiver), convert = std::move(convert)](
                            const auto& completed, foundation::AsyncStatus) {
      if (!stream->Active()) return;
      auto result = StartResult::Failure(Error(Code::StartFailed));
      try {
        result = Connect(completed.GetResults(), rate_hz, receiver, convert);
      } catch (const winrt::hresult_error& error) {
        result = StartResult::Failure(PlatformError(error, Code::StartFailed));
      } catch (...) {
        // Exceptions must stay inside the WinRT event handler.
      }
      stream->Complete(std::move(result), receiver);
    });
  } catch (...) {
    stream->Cancel();
    throw;
  }
  return StartResult::Success([stream] { stream->Cancel(); });
}

foundation::IAsyncOperation<win::ProximitySensor> FindProximity() {
  using winrt::Windows::Devices::Enumeration::DeviceInformation;
  auto cancellation = co_await winrt::get_cancellation_token();
  cancellation.enable_propagation();
  const auto selector = win::ProximitySensor::GetDeviceSelector();
  if (selector.empty()) co_return nullptr;
  const auto devices = co_await DeviceInformation::FindAllAsync(selector);
  std::vector<winrt::hstring> ids;
  for (const auto& device : devices) ids.push_back(device.Id());
  std::ranges::sort(ids, [](const auto& a, const auto& b) { return std::wstring_view(a) < std::wstring_view(b); });
  bool denied = false;
  for (const auto& id : ids) {
    try {
      if (const auto sensor = win::ProximitySensor::FromId(id)) co_return sensor;
    } catch (const winrt::hresult_access_denied&) {
      denied = true;
    }
  }
  if (denied) throw winrt::hresult_access_denied();
  co_return nullptr;
}

/// Converts WinRT samples while the platform event owns the reading. The portable queue only receives
/// plain values with their contract units and timestamps.
template <class Convert>
auto PeriodicReading(Convert convert) {
  return [convert](const auto& reading, const Receiver& receiver) mutable -> std::optional<Code> {
    const auto time = MeasuredAt(reading);
    if (!time) return Code::Unavailable;
    return convert(reading, receiver, *time);
  };
}

template <class Sample>
std::optional<Code> PublishVector(const Receiver& receiver, SampleTime time, double x, double y, double z) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return Code::ReadFailed;
  Publish(receiver, Sample{x, y, z, time}, time);
  return std::nullopt;
}

std::optional<MagneticFieldAccuracy> Accuracy(win::MagnetometerAccuracy accuracy) {
  switch (accuracy) {
    case win::MagnetometerAccuracy::Unreliable: return MagneticFieldAccuracy::Unreliable;
    case win::MagnetometerAccuracy::Approximate: return MagneticFieldAccuracy::Low;
    case win::MagnetometerAccuracy::High: return MagneticFieldAccuracy::High;
    default: return std::nullopt;
  }
}

class WindowsBackend final : public PlatformBackend {
public:
  CapResult Query(Source source) override {
    try {
      const auto support = Support(source);
      if (support != Availability::Unknown) return CapResult::Success(Unsupported(support));
      switch (source.kind) {
        case SensorKind::Accelerometer:
        case SensorKind::Gravity:
        case SensorKind::LinearAcceleration: return Describe(source.kind, Accelerometer(source.kind));
        case SensorKind::Gyroscope: return Describe(source.kind, win::Gyrometer::GetDefault());
        case SensorKind::MagneticField: return Describe(source.kind, win::Magnetometer::GetDefault());
        case SensorKind::Heading: return Describe(source.kind, win::Compass::GetDefault());
        case SensorKind::Pressure: return Describe(source.kind, win::Barometer::GetDefault());
        case SensorKind::RelativeAltitude: return Describe(source.kind, win::Altimeter::GetDefault());
        case SensorKind::Illuminance: return Describe(source.kind, win::LightSensor::GetDefault());
        default: return CapResult::Success(Describe(source.kind, Availability::Unknown));
      }
    } catch (const winrt::hresult_error& failure) {
      const auto error = PlatformError(failure, Code::QueryFailed);
      if (error.code == Code::UnsupportedPlatform) return CapResult::Success(Unsupported(Availability::UnsupportedPlatform));
      if (error.code == Code::Unavailable) return CapResult::Success(Describe(source.kind, Availability::Unavailable));
      if (error.code == Code::PermissionDenied) {
        auto capability = Describe(source.kind, Availability::Unknown);
        capability.access = SensorAccess::Denied;
        return CapResult::Success(std::move(capability));
      }
      return CapResult::Failure(error);
    }
  }

  StartResult Start(Source source, int rate_hz, Receiver receiver) override {
    try {
      return StartSource(source, rate_hz, std::move(receiver));
    } catch (const winrt::hresult_error& failure) {
      return StartResult::Failure(PlatformError(failure, Code::StartFailed));
    }
  }

private:
  StartResult StartSource(Source source, int rate_hz, Receiver receiver) {
    const auto support = Support(source);
    if (support == Availability::UnsupportedSensor) return StartResult::Failure(Error(Code::UnsupportedSensor));
    if (support == Availability::UnsupportedConfiguration)
      return StartResult::Failure(Error(Code::UnsupportedConfiguration));
    switch (source.kind) {
      case SensorKind::Accelerometer:
      case SensorKind::Gravity:
      case SensorKind::LinearAcceleration:
        return Connect(Accelerometer(source.kind), rate_hz, std::move(receiver),
            PeriodicReading([kind = source.kind](const auto& reading, const Receiver& receive, SampleTime time) {
              // WinRT reports -1 g along Z on a level, face-up device. The public convention is +g.
              constexpr double scale = -9.80665;
              const auto x = reading.AccelerationX() * scale;
              const auto y = reading.AccelerationY() * scale;
              const auto z = reading.AccelerationZ() * scale;
              if (kind == SensorKind::Gravity) return PublishVector<GravitySample>(receive, time, x, y, z);
              if (kind == SensorKind::LinearAcceleration)
                return PublishVector<LinearAccelerationSample>(receive, time, x, y, z);
              return PublishVector<AccelerometerSample>(receive, time, x, y, z);
            }));
      case SensorKind::Gyroscope:
        return Connect(win::Gyrometer::GetDefault(), rate_hz, std::move(receiver),
            PeriodicReading([](const auto& reading, const Receiver& receive, SampleTime time) {
              constexpr double radians = std::numbers::pi / 180;
              return PublishVector<GyroscopeSample>(receive, time, reading.AngularVelocityX() * radians,
                                                    reading.AngularVelocityY() * radians,
                                                    reading.AngularVelocityZ() * radians);
            }));
      case SensorKind::MagneticField:
        return Connect(win::Magnetometer::GetDefault(), rate_hz, std::move(receiver),
            PeriodicReading([](const auto& reading, const Receiver& receive, SampleTime time) -> std::optional<Code> {
              const auto x = reading.MagneticFieldX(), y = reading.MagneticFieldY(), z = reading.MagneticFieldZ();
              if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return Code::ReadFailed;
              Publish(receive, MagneticFieldSample{x, y, z, time, std::nullopt, Accuracy(reading.DirectionalAccuracy())},
                      time);
              return std::nullopt;
            }));
      case SensorKind::Heading:
        return Connect(win::Compass::GetDefault(), rate_hz, std::move(receiver),
            PeriodicReading([](const auto& reading, const Receiver& receive, SampleTime time) -> std::optional<Code> {
              const auto degrees = reading.HeadingMagneticNorth();
              if (!std::isfinite(degrees)) return Code::ReadFailed;
              const auto angle = std::fmod(std::fmod(degrees, 360.0) + 360.0, 360.0);
              Publish(receive, HeadingSample{angle, HeadingReference::MagneticNorth, std::nullopt, time}, time);
              return std::nullopt;
            }));
      case SensorKind::Pressure:
        return Connect(win::Barometer::GetDefault(), rate_hz, std::move(receiver),
            PeriodicReading([](const auto& reading, const Receiver& receive, SampleTime time) -> std::optional<Code> {
              const auto pascals = reading.StationPressureInHectopascals() * 100;
              if (!std::isfinite(pascals)) return Code::ReadFailed;
              Publish(receive, PressureSample{pascals, time}, time);
              return std::nullopt;
            }));
      case SensorKind::Illuminance:
        return Connect(win::LightSensor::GetDefault(), rate_hz, std::move(receiver),
            PeriodicReading([](const auto& reading, const Receiver& receive, SampleTime time) -> std::optional<Code> {
              const auto lux = reading.IlluminanceInLux();
              if (!std::isfinite(lux)) return Code::ReadFailed;
              Publish(receive, IlluminanceSample{lux, time}, time);
              return std::nullopt;
            }));
      case SensorKind::RelativeAltitude: {
        const auto baseline = next_baseline_++;
        return Connect(win::Altimeter::GetDefault(), rate_hz, std::move(receiver),
            PeriodicReading([baseline, first = std::optional<double>{}](const auto& reading,
                const Receiver& receive, SampleTime time) mutable -> std::optional<Code> {
              const auto altitude = reading.AltitudeChangeInMeters();
              if (!std::isfinite(altitude)) return Code::ReadFailed;
              if (!first) first = altitude;
              Publish(receive, RelativeAltitudeSample{altitude - *first, baseline, time}, time);
              return std::nullopt;
            }));
      }
      case SensorKind::Proximity:
        return ConnectAsync(FindProximity(), rate_hz, std::move(receiver),
            [](const auto& reading, const Receiver& receive) -> std::optional<Code> {
              const auto now = ObserveNow();
              const auto distance = reading.DistanceInMillimeters();
              Publish(receive, ProximitySample{reading.IsDetected(), distance ? std::optional<double>(distance.Value() / 1000.0)
                                                                                 : std::nullopt, now}, now);
              return std::nullopt;
            });
      case SensorKind::HingeAngle:
        return ConnectAsync(win::HingeAngleSensor::GetDefaultAsync(), rate_hz, std::move(receiver),
            [](const auto& reading, const Receiver& receive) -> std::optional<Code> {
              const auto now = ObserveNow();
              const auto angle = reading.AngleInDegrees();
              if (!std::isfinite(angle)) return Code::ReadFailed;
              Publish(receive, HingeAngleSample{angle, now}, now);
              return std::nullopt;
            });
      case SensorKind::HumanPresence:
        return ConnectAsync(win::HumanPresenceSensor::GetDefaultAsync(), rate_hz, std::move(receiver),
            [](const auto& reading, const Receiver& receive) -> std::optional<Code> {
              const auto now = ObserveNow();
              auto state = HumanPresenceState::Unknown;
              if (reading.Presence() == win::HumanPresence::Present) state = HumanPresenceState::Present;
              if (reading.Presence() == win::HumanPresence::NotPresent) state = HumanPresenceState::Absent;
              Publish(receive, HumanPresenceSample{state, now}, now);
              return std::nullopt;
            });
      case SensorKind::MotionActivity:
        return ConnectAsync(win::ActivitySensor::GetDefaultAsync(), rate_hz, std::move(receiver),
            [](const auto& reading, const Receiver& receive) -> std::optional<Code> {
              const auto now = ObserveNow();
              std::vector<MotionActivityKind> labels;
              switch (reading.Activity()) {
                case win::ActivityType::Stationary: labels.push_back(MotionActivityKind::Stationary); break;
                case win::ActivityType::Walking: labels.push_back(MotionActivityKind::Walking); break;
                case win::ActivityType::Running: labels.push_back(MotionActivityKind::Running); break;
                case win::ActivityType::Biking: labels.push_back(MotionActivityKind::Cycling); break;
                case win::ActivityType::InVehicle: labels.push_back(MotionActivityKind::Automotive); break;
                case win::ActivityType::Idle:
                case win::ActivityType::Fidgeting: labels.push_back(MotionActivityKind::Other); break;
                default: break;
              }
              const auto confidence = reading.Confidence() == win::ActivitySensorReadingConfidence::High
                                          ? ActivityConfidence::High : ActivityConfidence::Low;
              Publish(receive, MotionActivityEvent{std::move(labels), confidence, now}, now);
              return std::nullopt;
            });
      default:
        return StartResult::Failure(Error(Code::UnsupportedSensor));
    }
  }

  std::uint64_t next_baseline_ = 1;
};

} // namespace

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime&) {
  return std::make_shared<WindowsBackend>();
}

} // namespace huxerui::sensors::detail

#else

namespace huxerui::sensors::detail {
namespace {

/// Windows 7 compatibility builds and SDKs without the WinRT projection retain the shared API.
class WindowsBackend final : public PlatformBackend {
public:
  SensorResult<SensorCapabilities> Query(Source) override {
    return SensorResult<SensorCapabilities>::Success(Unsupported(SensorAvailability::UnsupportedPlatform));
  }

  SensorResult<StopAcquisition> Start(Source, int, Receiver) override {
    return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::UnsupportedPlatform));
  }
};

} // namespace

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime&) {
  return std::make_shared<WindowsBackend>();
}

} // namespace huxerui::sensors::detail

#endif
