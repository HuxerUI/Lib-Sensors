#include "sensors_linux.h"
#include "sensors_test_runtime.h"

#include <array>
#include <cerrno>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>
#include <span>
#include <thread>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace {

namespace fs = std::filesystem;
using namespace std::chrono_literals;
using namespace huxerui;
using namespace huxerui::sensors;
using huxerui::sensors::testing::Check;
using huxerui::sensors::testing::TestRuntime;
namespace adapter = huxerui::sensors::detail;
using Code = SensorErrorCode;

class TemporaryDirectory {
public:
  TemporaryDirectory() {
    auto name = (fs::temp_directory_path() / "sensors-iio-XXXXXX").string();
    Check(mkdtemp(name.data()) != nullptr, "Could not create the IIO fixture directory.");
    path = std::move(name);
  }

  ~TemporaryDirectory() {
    std::error_code error;
    fs::remove_all(path, error);
  }

  fs::path path;
};

void Put(const fs::path& path, const auto& value) {
  std::ofstream output(path);
  output << value << '\n';
  output.close();
  Check(output.good(), "Could not write a fixture attribute.");
}

int Get(const fs::path& path) {
  std::ifstream input(path);
  int value = -1;
  input >> value;
  Check(input.good(), "Could not read a fixture attribute.");
  return value;
}

/// Uses a FIFO for the device node so the adapter exercises its normal poll, read, and lock paths.
/// Only sysfs writes are intercepted, to model the scan constraints a kernel driver can enforce.
class Fixture {
public:
  enum class Fault { None, ChannelDenied, RejectUnion, MixedAuxiliaryChannels, RejectAfterEnable, RejectRollback };

  explicit Fixture(bool modern = false)
      : root_(directory_.path / "sys"),
        device_(root_ / "iio:device0"),
        scan_(device_ / (modern ? "buffer0" : "scan_elements")),
        enable_(device_ / (modern ? "buffer0/enable" : "buffer/enable")),
        nodes_(directory_.path / "dev"),
        node_(nodes_ / device_.filename()) {
    fs::create_directories(scan_);
    fs::create_directories(enable_.parent_path());
    fs::create_directories(nodes_);
    Put(enable_, 0);
    Put(device_ / "current_timestamp_clock", "boottime");
    Put(device_ / "in_accel_mount_matrix", "0, -1, 0; 1, 0, 0; 0, 0, 1");
    Put(device_ / "in_anglvel_mount_matrix", "1, 0, 0; 0, 1, 0; 0, 0, 1");
    Put(device_ / "in_accel_scale", 0.5);
    Put(device_ / "in_accel_x_offset", 2);
    Put(device_ / "in_anglvel_scale", 0.25);
    Put(device_ / "in_pressure_scale", 0.5);
    Field("in_accel_x", 2, "be:s12/16>>4", 0);
    Field("in_accel_y", 0, "le:s16/16", 1);
    Field("in_accel_z", 4, "le:s32/32>>0", 0);
    Field("in_anglvel_x", 1, "le:s8/8>>0", 0);
    Field("in_anglvel_y", 3, "le:s32/32>>0", 0);
    Field("in_anglvel_z", 5, "be:s16/16>>0", 0);
    Field("in_timestamp", 6, "le:s64/64>>0", 0);
    Field("in_pressure", 7, "le:s16/16>>0", 0);
    Put(scan_ / "in_temp_en", 1);
    Check(mkfifo(node_.c_str(), 0600) == 0, "Could not create the fixture device node.");
    feeder_ = open(node_.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    Check(feeder_ >= 0, "Could not open the fixture device node.");
  }

  ~Fixture() { close(feeder_); }

  std::shared_ptr<adapter::PlatformBackend> Backend() {
    return adapter::CreateLinuxBackend(root_, nodes_, [this](const fs::path& path, int value) {
      ++writes;
      if (value == 1 && path == scan_ / "in_anglvel_y_en" && fault == Fault::ChannelDenied) return EACCES;
      if (value == 1 && fault == Fault::MixedAuxiliaryChannels &&
          ((path == scan_ / "in_anglvel_x_en" && IsEnabled("in_pressure")) ||
           (path == scan_ / "in_pressure_en" && IsEnabled("in_anglvel_x")))) return EINVAL;
      if (value == 1 && path == enable_) {
        const bool combined = IsEnabled("in_accel_x") && IsEnabled("in_anglvel_x");
        if (combined && (fault == Fault::RejectUnion || fault == Fault::RejectRollback)) {
          rejected_ = true;
          return EINVAL;
        }
        if (combined && fault == Fault::RejectAfterEnable) {
          Put(path, value);
          SendCombined(90);
          return EIO;
        }
        if (rejected_ && fault == Fault::RejectRollback) return EIO;
      }
      Put(path, value);
      if (value == 0 && path == enable_ && std::exchange(queue_old_scans, false)) {
        SendAcceleration(89);
        SendAcceleration(90);
      }
      return 0;
    });
  }

  void SendAcceleration(std::uint64_t tick) {
    std::array<std::uint8_t, 16> data{8, 0, 0xff, 0xc0, 0xfe, 0xff, 0xff, 0xff};
    SendScan(data, 8, tick);
  }

  void SendGyroscope(std::uint64_t tick) {
    std::array<std::uint8_t, 24> data{12, 0, 0, 0, 24, 0, 0, 0, 0xff, 0xf8};
    SendScan(data, 16, tick);
  }

  void SendCombined(std::uint64_t tick) {
    // Acceleration and gyroscope fields interleave and use distinct storage widths and byte orders.
    std::array<std::uint8_t, 32> data{8, 0, 12, 0, 0xff, 0xc0, 0, 0, 24, 0, 0, 0,
                                      0xfe, 0xff, 0xff, 0xff, 0xff, 0xf8};
    SendScan(data, 24, tick);
  }

  void SendAccelerationAndPressure(std::uint64_t tick) {
    std::array<std::uint8_t, 24> data{8, 0, 0xff, 0xc0, 0xfe, 0xff, 0xff, 0xff, 4};
    SendScan(data, 16, tick);
  }

  bool IsEnabled() const { return Get(enable_) == 1; }

  bool IsEnabled(std::string_view channel) const {
    return Get(scan_ / (std::string(channel) + "_en")) == 1;
  }

  void SetBufferEnabled(bool enabled) { Put(enable_, static_cast<int>(enabled)); }

  void SetGyroscopeIndex(int index) { Put(scan_ / "in_anglvel_x_index", index); }

  bool OriginalMask() const {
    return !IsEnabled() && !IsEnabled("in_accel_x") && IsEnabled("in_accel_y") && !IsEnabled("in_accel_z") &&
           !IsEnabled("in_anglvel_x") && !IsEnabled("in_anglvel_y") && !IsEnabled("in_anglvel_z") &&
           !IsEnabled("in_pressure") && !IsEnabled("in_timestamp") && IsEnabled("in_temp");
  }

  int LockDevice() const { return flock(feeder_, LOCK_EX | LOCK_NB); }
  void UnlockDevice() const { flock(feeder_, LOCK_UN); }

  Fault fault = Fault::None;
  bool queue_old_scans = false;
  int writes = 0;

private:
  void Field(std::string_view name, int index, std::string_view type, int enabled) {
    const auto base = (scan_ / name).string();
    Put(base + "_index", index);
    Put(base + "_type", type);
    Put(base + "_en", enabled);
  }

  void SendScan(std::span<std::uint8_t> data, size_t time_offset, std::uint64_t ticks) const {
    for (size_t i = 0; i < sizeof(ticks); ++i)
      data[time_offset + i] = static_cast<std::uint8_t>(ticks >> (8 * i));
    Check(write(feeder_, data.data(), data.size()) == static_cast<ssize_t>(data.size()),
          "Could not queue a scan on the fixture device.");
  }

  TemporaryDirectory directory_;
  fs::path root_, device_, scan_, enable_, nodes_, node_;
  int feeder_;
  bool rejected_ = false;
};

class Delivery {
public:
  adapter::Receiver Capture() {
    return [this](SensorResult<adapter::Packet> result) {
      std::lock_guard lock(mutex_);
      packets_.push_back(std::move(result));
      available_.notify_one();
    };
  }

  SensorResult<adapter::Packet> At(size_t index) {
    std::unique_lock lock(mutex_);
    Check(available_.wait_for(lock, 2s, [&] { return packets_.size() > index; }), "No reading arrived.");
    return packets_[index];
  }

  size_t Size() {
    std::lock_guard lock(mutex_);
    return packets_.size();
  }

private:
  std::mutex mutex_;
  std::condition_variable available_;
  std::vector<SensorResult<adapter::Packet>> packets_;
};

adapter::StopAcquisition Start(adapter::PlatformBackend& backend, SensorKind kind, Delivery& delivery) {
  auto result = backend.Start({kind}, 50, delivery.Capture());
  Check(result.Succeeded(), "The IIO fixture could not start acquisition.");
  return std::move(result).Value();
}

template <class Sample>
void CheckSample(Delivery& delivery, size_t index, std::array<double, 3> axes, int tick, bool discontinuity) {
  const auto packet = delivery.At(index);
  Check(packet.Succeeded(), "Expected an IIO reading.");
  const auto& value = packet.Value();
  const auto& reading = std::any_cast<const Sample&>(value.reading);
  Check(reading.x == axes[0] && reading.y == axes[1] && reading.z == axes[2], "The IIO axes were decoded incorrectly.");
  Check(value.time.ticks == std::chrono::nanoseconds(tick) && reading.timestamp.ticks == value.time.ticks &&
        reading.timestamp.clock_domain == value.time.clock_domain, "The source timestamp was lost.");
  Check(value.discontinuity == discontinuity, "Unexpected acquisition discontinuity.");
}

constexpr std::array<double, 3> acceleration{-4, -1, -1};
constexpr std::array<double, 3> angular_velocity{3, 6, -2};

void VerifySharedLayout(bool modern) {
  Fixture fixture(modern);
  Delivery accel, gyro, resumed;
  const auto backend = fixture.Backend();
  for (const auto kind : {SensorKind::Accelerometer, SensorKind::Gyroscope}) {
    const auto caps = backend->Query({kind});
    Check(caps.Succeeded() && caps.Value().availability == SensorAvailability::Available,
          "Both IIO sensor kinds must be independently discoverable.");
  }
  Check(fixture.writes == 0, "Capability lookup must leave the buffer untouched.");

  const auto stop_accel = Start(*backend, SensorKind::Accelerometer, accel);
  fixture.SendAcceleration(1);
  CheckSample<AccelerometerSample>(accel, 0, acceleration, 1, false);
  Check(!fixture.IsEnabled("in_anglvel_x"), "The first subscription must request only its own channels.");

  fixture.queue_old_scans = true;
  const auto stop_gyro = Start(*backend, SensorKind::Gyroscope, gyro);
  Check(fixture.IsEnabled() && fixture.IsEnabled("in_accel_x") && fixture.IsEnabled("in_anglvel_x"),
        "The shared scan mask must contain both sensor kinds.");
  Check(fixture.LockDevice() == -1 && errno == EWOULDBLOCK, "Expansion must keep exclusive ownership of the node.");
  fixture.SendCombined(1);
  fixture.SendCombined(2);
  CheckSample<AccelerometerSample>(accel, 1, acceleration, 2, true);
  CheckSample<GyroscopeSample>(gyro, 0, angular_velocity, 2, false);
  Check(accel.At(1).Value().time.clock_domain == gyro.At(0).Value().time.clock_domain,
        "One scan must use a common clock domain.");

  const int configured = fixture.writes;
  stop_accel();
  fixture.SendCombined(3);
  CheckSample<GyroscopeSample>(gyro, 1, angular_velocity, 3, false);
  Check(accel.Size() == 2 && fixture.writes == configured,
        "Stopping one sensor must leave the surviving sensor and buffer running.");

  const auto stop_resumed = Start(*backend, SensorKind::Accelerometer, resumed);
  stop_accel();
  fixture.SendCombined(4);
  CheckSample<AccelerometerSample>(resumed, 0, acceleration, 4, false);
  CheckSample<GyroscopeSample>(gyro, 2, angular_velocity, 4, false);
  Check(fixture.writes == configured, "A retained channel must be reusable without changing the layout.");
  stop_gyro();
  fixture.SendCombined(5);
  CheckSample<AccelerometerSample>(resumed, 1, acceleration, 5, false);
  Check(gyro.Size() == 3 && fixture.writes == configured, "Stopping either sensor must preserve the other stream.");
  stop_resumed();
  Check(fixture.OriginalMask(), "The last stop must restore the original buffer and channel settings.");
  Check(fixture.LockDevice() == 0, "The last stop must release the device lock.");
  fixture.UnlockDevice();
}

void VerifyRollback(Fixture::Fault fault, Code expected) {
  Fixture fixture;
  Delivery accel, gyro, recovered;
  const auto backend = fixture.Backend();
  const auto stop_accel = Start(*backend, SensorKind::Accelerometer, accel);
  fixture.SendAcceleration(1);
  CheckSample<AccelerometerSample>(accel, 0, acceleration, 1, false);

  fixture.fault = fault;
  const auto failed = backend->Start({SensorKind::Gyroscope}, 50, gyro.Capture());
  Check(!failed.Succeeded() && failed.Error().code == expected && gyro.Size() == 0,
        "The new stream must report the configuration error without delivering data.");
  if (fault == Fixture::Fault::RejectRollback) {
    const auto error = accel.At(1);
    Check(!error.Succeeded() && error.Error().code == Code::ReadFailed && fixture.OriginalMask(),
          "A failed rollback must end existing delivery and release the buffer.");
    fixture.fault = Fixture::Fault::None;
    const auto stop_recovered = Start(*backend, SensorKind::Accelerometer, recovered);
    stop_accel();
    fixture.SendAcceleration(2);
    CheckSample<AccelerometerSample>(recovered, 0, acceleration, 2, false);
    stop_recovered();
  } else {
    Check(fixture.IsEnabled() && fixture.IsEnabled("in_accel_x") && !fixture.IsEnabled("in_anglvel_x"),
          "Rollback must restore the previous enabled channels and restart the buffer.");
    fixture.SendAcceleration(2);
    CheckSample<AccelerometerSample>(accel, 1, acceleration, 2, true);
    fixture.fault = Fixture::Fault::None;
    const auto stop_gyro = Start(*backend, SensorKind::Gyroscope, gyro);
    fixture.SendCombined(3);
    CheckSample<AccelerometerSample>(accel, 2, acceleration, 3, true);
    CheckSample<GyroscopeSample>(gyro, 0, angular_velocity, 3, false);
    stop_gyro();
    stop_accel();
  }
  Check(fixture.OriginalMask(), "Stopping after a failed acquisition must restore the original settings.");
}

void VerifyGyroscopeStartedFirst() {
  Fixture fixture;
  Delivery accel, gyro;
  const auto backend = fixture.Backend();
  const auto stop_gyro = Start(*backend, SensorKind::Gyroscope, gyro);
  fixture.SendGyroscope(1);
  CheckSample<GyroscopeSample>(gyro, 0, angular_velocity, 1, false);
  const auto stop_accel = Start(*backend, SensorKind::Accelerometer, accel);
  fixture.SendCombined(2);
  CheckSample<GyroscopeSample>(gyro, 1, angular_velocity, 2, true);
  CheckSample<AccelerometerSample>(accel, 0, acceleration, 2, false);
  stop_gyro();
  fixture.SendCombined(3);
  CheckSample<AccelerometerSample>(accel, 1, acceleration, 3, false);
  stop_accel();
  Check(fixture.OriginalMask(), "Subscription order must not affect final cleanup.");
}

void VerifyExpansionReclaimsUnusedChannels() {
  Fixture fixture;
  Delivery accel, gyro, pressure;
  const auto backend = fixture.Backend();
  const auto stop_accel = Start(*backend, SensorKind::Accelerometer, accel);
  const auto stop_gyro = Start(*backend, SensorKind::Gyroscope, gyro);
  fixture.SendCombined(1);
  CheckSample<AccelerometerSample>(accel, 0, acceleration, 1, true);
  CheckSample<GyroscopeSample>(gyro, 0, angular_velocity, 1, false);
  stop_gyro();
  Check(fixture.IsEnabled("in_anglvel_x"), "Detaching a receiver must keep the installed scan mask.");

  fixture.fault = Fixture::Fault::MixedAuxiliaryChannels;
  const auto stop_pressure = Start(*backend, SensorKind::Pressure, pressure);
  Check(!fixture.IsEnabled("in_anglvel_x") && fixture.IsEnabled("in_pressure"),
        "A necessary expansion must omit unused channels from the new layout.");
  fixture.SendAccelerationAndPressure(2);
  CheckSample<AccelerometerSample>(accel, 1, acceleration, 2, true);
  const auto reading = pressure.At(0);
  Check(reading.Succeeded() && std::any_cast<PressureSample>(reading.Value().reading).pascals == 2000 &&
        !reading.Value().discontinuity, "The new pressure channel must decode with the expanded layout.");
  stop_pressure();
  const auto stop_restarted_gyro = Start(*backend, SensorKind::Gyroscope, gyro);
  Check(!fixture.IsEnabled("in_pressure") && fixture.IsEnabled("in_anglvel_x"),
        "Unused channels must be disabled before writing the newly enabled channels.");
  fixture.SendCombined(3);
  CheckSample<AccelerometerSample>(accel, 2, acceleration, 3, true);
  CheckSample<GyroscopeSample>(gyro, 1, angular_velocity, 3, false);
  stop_restarted_gyro();
  stop_accel();
  Check(fixture.OriginalMask(), "Replacing unused channels must preserve the original settings for final stop.");
}

void VerifyConflictWithoutReconfiguration() {
  Fixture fixture;
  Delivery accel, gyro;
  const auto backend = fixture.Backend();
  fixture.SetBufferEnabled(true);
  auto failed = backend->Start({SensorKind::Accelerometer}, 50, accel.Capture());
  Check(!failed.Succeeded() && failed.Error().code == Code::ConfigurationConflict &&
        fixture.IsEnabled() && fixture.writes == 0, "The library must leave an externally enabled buffer alone.");
  fixture.SetBufferEnabled(false);
  Check(fixture.LockDevice() == 0, "Could not create a competing IIO lock.");
  failed = backend->Start({SensorKind::Accelerometer}, 50, accel.Capture());
  Check(!failed.Succeeded() && failed.Error().code == Code::ConfigurationConflict && fixture.writes == 0,
        "An externally locked node must reject acquisition before any writes.");
  fixture.UnlockDevice();

  const auto stop_accel = Start(*backend, SensorKind::Accelerometer, accel);
  fixture.SetGyroscopeIndex(2);
  const int configured = fixture.writes;
  failed = backend->Start({SensorKind::Gyroscope}, 50, gyro.Capture());
  Check(!failed.Succeeded() && failed.Error().code == Code::ConfigurationConflict && fixture.writes == configured,
        "Conflicting scan indices must reject the union before interrupting the buffer.");
  fixture.SendAcceleration(1);
  CheckSample<AccelerometerSample>(accel, 0, acceleration, 1, false);
  stop_accel();
}

void VerifyFirstConfigurationFailure() {
  Fixture fixture;
  Delivery gyro;
  const auto backend = fixture.Backend();
  fixture.fault = Fixture::Fault::ChannelDenied;
  const auto failed = backend->Start({SensorKind::Gyroscope}, 50, gyro.Capture());
  Check(!failed.Succeeded() && failed.Error().code == Code::PermissionDenied && gyro.Size() == 0 &&
        fixture.OriginalMask(), "A failed first configuration must restore the entire original mask.");
  fixture.fault = Fixture::Fault::None;
  const auto stop_gyro = Start(*backend, SensorKind::Gyroscope, gyro);
  fixture.SendGyroscope(1);
  CheckSample<GyroscopeSample>(gyro, 0, angular_velocity, 1, false);
  stop_gyro();
  Check(fixture.OriginalMask(), "A retry after initial failure must be able to release the buffer normally.");
}

void VerifyApplicationSubscriptions() {
  Fixture fixture;
  const auto backend = fixture.Backend();
  const Application application([]() -> View { return Text("IIO subscription test"); }, {
      .application_hooks = {[backend](ApplicationContext& context) {
        adapter::InstallService(context, [backend](Runtime&) { return backend; });
      }},
  });
  TestRuntime runtime(application);
  const auto sensors = UseSensors();
  const auto thread = std::this_thread::get_id();
  const auto pump_until = [&](const auto& ready) {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      runtime.Pump();
      std::this_thread::sleep_for(1ms);
    }
    Check(ready(), "Application delivery did not arrive.");
  };

  std::vector<SensorBatch<AccelerometerSample>> acceleration_batches;
  auto started_accel = sensors.SubscribeBatches(Accelerometer, [&](auto result) {
    Check(std::this_thread::get_id() == thread, "Acceleration must be delivered on the application thread.");
    acceleration_batches.push_back(std::move(result).Value());
  }, {.max_samples = 1, .max_latency = 0ms});
  Check(started_accel.Succeeded(), "Acceleration subscription admission failed.");
  auto acceleration_subscription = std::move(started_accel).Value();
  runtime.Pump();
  fixture.SendAcceleration(100'000'000);
  pump_until([&] { return acceleration_batches.size() == 1; });
  Check(!acceleration_batches.back().gap, "The first acceleration scan must have no gap.");

  fixture.fault = Fixture::Fault::RejectUnion;
  std::optional<Code> rejected;
  auto rejected_gyro = sensors.Subscribe(Gyroscope, [&](auto result) {
    Check(!result.Succeeded(), "A rejected combination must not deliver readings.");
    rejected = result.Error().code;
  });
  Check(rejected_gyro.Succeeded() && !rejected, "A driver rejection must be delivered after admission.");
  runtime.Pump();
  Check(rejected == Code::ConfigurationConflict, "The new subscription must receive the IIO conflict.");
  fixture.SendAcceleration(200'000'000);
  pump_until([&] { return acceleration_batches.size() == 2; });
  Check(acceleration_batches.back().gap && acceleration_batches.back().gap->discontinuity &&
        !acceleration_batches.back().gap->dropped, "The surviving batch must report the rollback interruption.");

  fixture.fault = Fixture::Fault::None;
  std::vector<GyroscopeSample> gyroscope_readings;
  auto started_gyro = sensors.Subscribe(Gyroscope, [&](auto result) {
    Check(std::this_thread::get_id() == thread, "Gyroscope readings must be delivered on the application thread.");
    gyroscope_readings.push_back(std::move(result).Value());
  });
  Check(started_gyro.Succeeded(), "Gyroscope subscription admission failed.");
  auto gyroscope_subscription = std::move(started_gyro).Value();
  runtime.Pump();
  fixture.SendCombined(300'000'000);
  pump_until([&] { return acceleration_batches.size() == 3 && gyroscope_readings.size() == 1; });
  const auto& batch = acceleration_batches.back();
  const auto accel_time = batch.readings.front().timestamp;
  const auto gyro_time = gyroscope_readings.back().timestamp;
  Check(batch.gap && batch.gap->discontinuity && accel_time.ticks == gyro_time.ticks &&
        accel_time.clock_domain == gyro_time.clock_domain, "Both public subscriptions must share the scan timestamp.");

  acceleration_subscription.Stop();
  fixture.SendCombined(400'000'000);
  pump_until([&] { return gyroscope_readings.size() == 2; });
  Check(acceleration_batches.size() == 3, "Stopping acceleration must suppress delivery while the gyroscope continues.");
  gyroscope_subscription.Stop();
  Check(fixture.OriginalMask(), "Public subscription cleanup must restore the original controls.");
}

} // namespace

int main() {
  try {
    VerifySharedLayout(false);
    VerifySharedLayout(true);
    VerifyGyroscopeStartedFirst();
    VerifyRollback(Fixture::Fault::ChannelDenied, Code::PermissionDenied);
    VerifyRollback(Fixture::Fault::RejectUnion, Code::ConfigurationConflict);
    VerifyRollback(Fixture::Fault::RejectAfterEnable, Code::StartFailed);
    VerifyRollback(Fixture::Fault::RejectRollback, Code::ConfigurationConflict);
    VerifyExpansionReclaimsUnusedChannels();
    VerifyConflictWithoutReconfiguration();
    VerifyFirstConfigurationFailure();
    VerifyApplicationSubscriptions();
    std::cout << "Linux IIO sharing and rollback passed.\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
