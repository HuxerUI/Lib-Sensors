#include "platform_backend.h"
#include "sensors_test_runtime.h"

#include <chrono>
#include <iostream>
#include <map>
#include <stdexcept>
#include <thread>
#include <type_traits>

namespace {

using namespace std::chrono_literals;
using namespace huxerui;
using namespace huxerui::sensors;
using huxerui::sensors::testing::Check;
using huxerui::sensors::testing::TestRuntime;
namespace sensors_detail = huxerui::sensors::detail;

class TestBackend final : public sensors_detail::PlatformBackend {
public:
  SensorResult<SensorCapabilities> Query(sensors_detail::Source source) override {
    auto availability = SensorAvailability::Available;
    auto access = SensorAccess::NotRequired;
    SensorMode mode = SensorMode::Latest;
    switch (source.kind) {
      case SensorKind::Accelerometer: break;
      case SensorKind::Gyroscope: availability = SensorAvailability::Unavailable; break;
      case SensorKind::Proximity: access = SensorAccess::Denied; break;
      case SensorKind::StepDetected: mode = SensorMode::Events; break;
      case SensorKind::SignificantMotion: mode = SensorMode::OneShot; break;
      default:
        return SensorResult<SensorCapabilities>::Success(
            sensors_detail::Unsupported(SensorAvailability::UnsupportedSensor));
    }
    auto result = sensors_detail::Capability(availability, access, mode);
    if (source.kind == SensorKind::Accelerometer) result.modes.push_back(SensorMode::Batches);
    return SensorResult<SensorCapabilities>::Success(std::move(result));
  }

  SensorResult<sensors_detail::StopAcquisition> Start(sensors_detail::Source source, int rate,
                                                       sensors_detail::Receiver receiver) override {
    receivers[source.kind] = std::move(receiver);
    rates[source.kind] = rate;
    ++starts[source.kind];
    return SensorResult<sensors_detail::StopAcquisition>::Success([this, kind = source.kind] {
      receivers.erase(kind);
      ++stops[kind];
    });
  }

  std::map<SensorKind, sensors_detail::Receiver> receivers;
  std::map<SensorKind, int> rates;
  std::map<SensorKind, int> starts;
  std::map<SensorKind, int> stops;
};

Application MakeApplication(const std::shared_ptr<TestBackend>& backend) {
  return Application([]() -> View { return Text("Sensor test"); }, {
      .application_hooks = {[backend](ApplicationContext& context) {
        sensors_detail::InstallService(context, [backend](Runtime&) { return backend; });
      }},
  });
}

SampleTime Time(int index) { return {std::chrono::milliseconds(index * 40), 1}; }

void Acceleration(const sensors_detail::Receiver& receiver, int index) {
  const auto time = Time(index);
  sensors_detail::Publish(receiver, AccelerometerSample{static_cast<double>(index), 0, 0, time}, time);
}

template <class Key, class Reading>
concept AcceptsReading = requires(Sensors sensors, Key key, SensorCallback<Reading> callback) {
  sensors.Subscribe(key, callback);
};

static_assert(AcceptsReading<decltype(Accelerometer), AccelerometerSample>);
static_assert(!AcceptsReading<decltype(Accelerometer), PressureSample>);
static_assert(!AcceptsReading<decltype(SignificantMotion), SignificantMotionEvent>);

void VerifyAdmissionAndRetirement() {
  const auto backend = std::make_shared<TestBackend>();
  const auto application = MakeApplication(backend);
  TestRuntime runtime(application);
  const auto sensors = UseSensors();
  auto capabilities = sensors.GetCapabilities(Gyroscope);
  Check(capabilities.Succeeded() && capabilities.Value().availability == SensorAvailability::Unavailable,
        "Missing hardware must be a capability value.");
  capabilities = sensors.GetCapabilities(Pressure);
  Check(capabilities.Succeeded() && capabilities.Value().availability == SensorAvailability::UnsupportedSensor,
        "Unimplemented sensors must be a capability value.");
  auto unsupported = sensors.Subscribe(Pressure, [](auto) {});
  Check(!unsupported.Succeeded() && unsupported.Error().code == SensorErrorCode::UnsupportedSensor,
        "Unimplemented sensor must fail synchronously.");
  auto invalid = sensors.Subscribe(Accelerometer, [](auto) {}, {.rate_hz = 0});
  Check(!invalid.Succeeded() && invalid.Error().code == SensorErrorCode::InvalidArgument,
        "Invalid options must fail synchronously.");
  std::vector<SensorErrorCode> errors;
  auto gyro = sensors.Subscribe(Gyroscope, [&](auto result) { errors.push_back(result.Error().code); });
  auto proximity = sensors.Subscribe(Proximity, [&](auto result) { errors.push_back(result.Error().code); });
  Check(gyro.Succeeded() && proximity.Succeeded() && errors.empty(), "Hardware and access errors must be queued.");
  auto canceled = sensors.Subscribe(Gyroscope, [&](auto result) { errors.push_back(result.Error().code); });
  Check(canceled.Succeeded(), "An unavailable source must be admitted before asynchronous failure.");
  canceled.Value().Stop();
  runtime.Pump();
  Check(errors == std::vector{SensorErrorCode::Unavailable, SensorErrorCode::PermissionDenied},
        "Expected exactly one terminal error for each admitted subscription.");

  int callbacks = 0;
  auto live = sensors.Subscribe(Accelerometer, [&](auto) { ++callbacks; });
  Check(live.Succeeded(), "Accelerometer admission failed.");
  runtime.Pump();
  const auto receiver = backend->receivers.at(SensorKind::Accelerometer);
  Acceleration(receiver, 1);
  runtime.Shutdown();
  Acceleration(receiver, 2);
  runtime.Pump();
  Check(callbacks == 0 && backend->stops[SensorKind::Accelerometer] == 1, "Shutdown must invalidate queued delivery.");
  const auto closed = sensors.GetCapabilities(Accelerometer);
  Check(!closed.Succeeded() && closed.Error().code == SensorErrorCode::Closed, "Retained handles must report Closed.");
}

void VerifyCoalescingAndLifecycle() {
  const auto backend = std::make_shared<TestBackend>();
  const auto application = MakeApplication(backend);
  TestRuntime runtime(application);
  const auto sensors = UseSensors();
  std::vector<int> readings;
  Subscription other;
  auto first = sensors.Subscribe(Accelerometer, [&](auto result) {
    readings.push_back(static_cast<int>(result.Value().x));
    other.Stop();
  }, {.rate_hz = 60});
  auto second = sensors.Subscribe(Accelerometer, [](auto) {
    throw std::runtime_error("A subscription stopped before delivery must not run.");
  });
  Check(first.Succeeded() && second.Succeeded(), "Both subscriptions must be admitted.");
  other = std::move(second).Value();
  runtime.Pump();
  Check(backend->rates[SensorKind::Accelerometer] == 60 && backend->starts[SensorKind::Accelerometer] == 1,
        "Subscriptions must share the fastest requested stream.");
  const auto receiver = backend->receivers.at(SensorKind::Accelerometer);
  std::thread worker([&] {
    for (int i = 1; i <= 200; ++i) Acceleration(receiver, i);
    Acceleration(receiver, 199);
  });
  worker.join();
  Check(runtime.Pending() == 1 && readings.empty(), "Fast streams must queue only one drain.");
  runtime.Pump();
  Check(readings == std::vector{200}, "The drain must deliver the latest valid sample.");

  Acceleration(receiver, 201);
  runtime.UpdateApplicationLifecycleState(ApplicationLifecycleState::Background);
  runtime.Pump();
  Check(readings.size() == 1 && backend->receivers.empty(), "Backgrounding must stop acquisition and clear delivery.");
  runtime.UpdateApplicationLifecycleState(ApplicationLifecycleState::Active);
  runtime.Pump();
  Acceleration(receiver, 202);
  Acceleration(backend->receivers.at(SensorKind::Accelerometer), 203);
  runtime.Pump();
  Check(readings == std::vector{200, 203}, "Old generations must stay invalid after resuming.");
}

void VerifyOrderedAndOneShot() {
  const auto backend = std::make_shared<TestBackend>();
  const auto application = MakeApplication(backend);
  TestRuntime runtime(application);
  const auto sensors = UseSensors();
  std::vector<int> readings;
  bool has_gap = false;
  auto batches = sensors.SubscribeBatches(Accelerometer, [&](auto result) {
    const auto& batch = result.Value();
    has_gap = has_gap || batch.gap.has_value();
    for (const auto& reading : batch.readings) readings.push_back(static_cast<int>(reading.x));
  }, {.max_samples = 2, .capacity = 2, .max_latency = 0ms});
  Check(batches.Succeeded(), "Batch admission failed.");
  runtime.Pump();
  const auto receiver = backend->receivers.at(SensorKind::Accelerometer);
  for (int i = 1; i <= 4; ++i) Acceleration(receiver, i);
  runtime.Pump();
  Check(has_gap && readings == std::vector{3, 4}, "Batch overflow must preserve order and report a gap.");

  int old_count = 0, next_count = 0;
  auto old_trigger = sensors.Watch(SignificantMotion, [&](auto result) {
    Check(result.Succeeded(), "The trigger should deliver an event.");
    ++old_count;
  });
  Check(old_trigger.Succeeded(), "Trigger admission failed.");
  runtime.Pump();
  const auto time = Time(5);
  sensors_detail::Publish(backend->receivers.at(SensorKind::SignificantMotion), SignificantMotionEvent{{}, time}, time);
  auto next_trigger = sensors.Watch(SignificantMotion, [&](auto) { ++next_count; });
  Check(next_trigger.Succeeded(), "The next trigger should be admitted.");
  runtime.Pump();
  Check(old_count == 1 && next_count == 0, "A new subscription must not receive an already fired trigger.");
  sensors_detail::Publish(backend->receivers.at(SensorKind::SignificantMotion), SignificantMotionEvent{{}, time}, time);
  runtime.Pump();
  Check(next_count == 1 && backend->stops[SensorKind::SignificantMotion] == 2, "Each fired trigger must stop once.");
}

void VerifyAcquisitionDiscontinuity() {
  const auto backend = std::make_shared<TestBackend>();
  const auto application = MakeApplication(backend);
  TestRuntime runtime(application);
  const auto sensors = UseSensors();
  std::vector<SensorBatch<AccelerometerSample>> delivered;
  auto subscription = sensors.SubscribeBatches(Accelerometer, [&](auto result) {
    delivered.push_back(std::move(result).Value());
  }, {.max_samples = 2, .capacity = 3, .max_latency = 1s});
  Check(subscription.Succeeded(), "Batch admission failed.");
  runtime.Pump();
  const auto receiver = backend->receivers.at(SensorKind::Accelerometer);
  Acceleration(receiver, 1);
  runtime.Pump();
  Check(delivered.empty(), "The first sample should be waiting in a partial batch.");
  Acceleration(receiver, 2);
  const auto time = Time(3);
  sensors_detail::Publish(receiver, AccelerometerSample{3, 0, 0, time}, time, true);
  for (int i = 4; i <= 7; ++i) Acceleration(receiver, i);
  runtime.Pump();
  Check(delivered.size() == 1 && delivered.front().readings.size() == 2,
        "The first resumed batch must fill independently of the interrupted batch.");
  const auto& batch = delivered.front();
  Check(batch.readings[0].x == 5 && batch.readings[1].x == 6 && batch.gap && batch.gap->discontinuity &&
        !batch.gap->dropped, "The marker must survive overflow with an unknown number of dropped samples.");
  Acceleration(receiver, 8);
  runtime.Pump();
  Check(delivered.size() == 2 && delivered.back().readings[0].x == 7 && !delivered.back().gap,
        "Later batches must continue without repeating the acquisition gap.");
}

} // namespace

int main() {
  try {
    VerifyAdmissionAndRetirement();
    VerifyCoalescingAndLifecycle();
    VerifyOrderedAndOneShot();
    VerifyAcquisitionDiscontinuity();
    std::cout << "Sensor contracts passed.\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
