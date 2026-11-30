#include "../../../../../src/platform_backend.h"

#include <android/looper.h>
#include <android/sensor.h>
#include <dlfcn.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <deque>
#include <future>
#include <map>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <thread>

#include <huxerui/android/platform_registry.h>

namespace huxerui::sensors::detail {
namespace {

constexpr auto activity_permission = "android.permission.ACTIVITY_RECOGNITION";

struct SensorSpec {
  int type;
  SensorMode mode = SensorMode::Latest;
  bool periodic = true;
};

std::optional<SensorSpec> Spec(Source source) {
  switch (source.kind) {
    case SensorKind::Accelerometer: return SensorSpec{ASENSOR_TYPE_ACCELEROMETER};
    case SensorKind::Gyroscope: return SensorSpec{ASENSOR_TYPE_GYROSCOPE};
    case SensorKind::Gravity: return SensorSpec{ASENSOR_TYPE_GRAVITY};
    case SensorKind::LinearAcceleration: return SensorSpec{ASENSOR_TYPE_LINEAR_ACCELERATION};
    case SensorKind::MagneticField:
      return SensorSpec{source.selection == static_cast<int>(MagneticFieldCalibration::Uncalibrated)
                            ? ASENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED : ASENSOR_TYPE_MAGNETIC_FIELD};
    case SensorKind::Attitude:
      return SensorSpec{source.selection == static_cast<int>(AttitudeFrame::MagneticNorth)
                            ? ASENSOR_TYPE_ROTATION_VECTOR : ASENSOR_TYPE_GAME_ROTATION_VECTOR};
    case SensorKind::Heading:
      return SensorSpec{source.selection == static_cast<int>(HeadingReference::TrueNorth)
                            ? ASENSOR_TYPE_HEADING : ASENSOR_TYPE_ROTATION_VECTOR};
    case SensorKind::Pressure: return SensorSpec{ASENSOR_TYPE_PRESSURE};
    case SensorKind::Illuminance: return SensorSpec{ASENSOR_TYPE_LIGHT};
    case SensorKind::AmbientTemperature: return SensorSpec{ASENSOR_TYPE_AMBIENT_TEMPERATURE};
    case SensorKind::RelativeHumidity: return SensorSpec{ASENSOR_TYPE_RELATIVE_HUMIDITY};
    case SensorKind::Proximity: return SensorSpec{ASENSOR_TYPE_PROXIMITY, SensorMode::Latest, false};
    case SensorKind::HingeAngle: return SensorSpec{ASENSOR_TYPE_HINGE_ANGLE, SensorMode::Latest, false};
    case SensorKind::StepCount: return SensorSpec{ASENSOR_TYPE_STEP_COUNTER, SensorMode::Latest, false};
    case SensorKind::StepDetected: return SensorSpec{ASENSOR_TYPE_STEP_DETECTOR, SensorMode::Events, false};
    case SensorKind::SignificantMotion: return SensorSpec{ASENSOR_TYPE_SIGNIFICANT_MOTION, SensorMode::OneShot, false};
    case SensorKind::MotionDetected: return SensorSpec{ASENSOR_TYPE_MOTION_DETECT, SensorMode::OneShot, false};
    case SensorKind::StationaryDetected: return SensorSpec{ASENSOR_TYPE_STATIONARY_DETECT, SensorMode::OneShot, false};
    default: return {};
  }
}

bool UsesActivityPermission(Source source) {
  return source.kind == SensorKind::StepCount || source.kind == SensorKind::StepDetected;
}

/// The context belongs to the application Runtime. JNI references created during a query are local to that call.
class AndroidContext {
public:
  explicit AndroidContext(Runtime& runtime) : runtime_(runtime) {}

  std::string PackageName() const {
    return Read([](JNIEnv& jni, jobject context) {
      const auto package = Package(jni, context);
      if (!package) return std::string{};
      const char* text = jni.GetStringUTFChars(package, nullptr);
      if (!text) return std::string{};
      std::string result(text);
      jni.ReleaseStringUTFChars(package, text);
      return result;
    });
  }

  int ApiLevel() const {
    return Read([](JNIEnv& jni, jobject) {
      auto type = jni.FindClass("android/os/Build$VERSION");
      if (!type) return 0;
      auto field = jni.GetStaticFieldID(type, "SDK_INT", "I");
      return field ? jni.GetStaticIntField(type, field) : 0;
    });
  }

  bool ActivityPermissionGranted() const {
    return Read([](JNIEnv& jni, jobject context) {
      auto method = jni.GetMethodID(jni.GetObjectClass(context), "checkSelfPermission", "(Ljava/lang/String;)I");
      return method && jni.CallIntMethod(context, method, jni.NewStringUTF(activity_permission)) == 0;
    });
  }

  float ProximityRange() const {
    return Read([](JNIEnv& jni, jobject context) {
      const auto service = jni.GetMethodID(jni.GetObjectClass(context), "getSystemService",
                                           "(Ljava/lang/String;)Ljava/lang/Object;");
      const auto manager = service ? jni.CallObjectMethod(context, service, jni.NewStringUTF("sensor")) : nullptr;
      if (!manager) return 0.0F;
      const auto get_sensor = jni.GetMethodID(jni.GetObjectClass(manager), "getDefaultSensor",
                                             "(I)Landroid/hardware/Sensor;");
      const auto sensor = get_sensor ? jni.CallObjectMethod(manager, get_sensor, ASENSOR_TYPE_PROXIMITY) : nullptr;
      if (!sensor) return 0.0F;
      const auto get_range = jni.GetMethodID(jni.GetObjectClass(sensor), "getMaximumRange", "()F");
      return get_range ? jni.CallFloatMethod(sensor, get_range) : 0.0F;
    });
  }

  bool DeclaresActivityPermission() const {
    return Read([](JNIEnv& jni, jobject context) {
      const auto type = jni.GetObjectClass(context);
      const auto get_manager = jni.GetMethodID(type, "getPackageManager", "()Landroid/content/pm/PackageManager;");
      if (!get_manager) return false;
      const auto manager = jni.CallObjectMethod(context, get_manager);
      if (!manager) return false;
      const auto get_info = jni.GetMethodID(jni.GetObjectClass(manager), "getPackageInfo",
                                           "(Ljava/lang/String;I)Landroid/content/pm/PackageInfo;");
      if (!get_info) return false;
      const auto package = Package(jni, context);
      if (!package) return false;
      constexpr int get_permissions = 4096;
      const auto info = jni.CallObjectMethod(manager, get_info, package, get_permissions);
      if (!info) return false;
      const auto field = jni.GetFieldID(jni.GetObjectClass(info), "requestedPermissions", "[Ljava/lang/String;");
      if (!field) return false;
      const auto permissions = static_cast<jobjectArray>(jni.GetObjectField(info, field));
      if (!permissions) return false;
      const auto count = jni.GetArrayLength(permissions);
      for (jsize i = 0; i < count; ++i) {
        auto item = static_cast<jstring>(jni.GetObjectArrayElement(permissions, i));
        if (!item) continue;
        const auto* text = jni.GetStringUTFChars(item, nullptr);
        const bool matches = text && std::string_view(text) == activity_permission;
        if (text) jni.ReleaseStringUTFChars(item, text);
        jni.DeleteLocalRef(item);
        if (matches) return true;
      }
      return false;
    });
  }

private:
  static jstring Package(JNIEnv& jni, jobject context) {
    const auto method = jni.GetMethodID(jni.GetObjectClass(context), "getPackageName", "()Ljava/lang/String;");
    return method ? static_cast<jstring>(jni.CallObjectMethod(context, method)) : nullptr;
  }

  template <class Function>
  auto Read(Function read) const -> decltype(read(std::declval<JNIEnv&>(), jobject{})) {
    const auto env = android::GetPlatformEnv(runtime_);
    if (!env.jni || !env.context) throw std::runtime_error("The Android application context is unavailable.");
    auto& jni = *env.jni;
    if (jni.PushLocalFrame(16) < 0) {
      jni.ExceptionClear();
      throw std::runtime_error("Could not allocate local Android sensor references.");
    }
    struct LocalFrame {
      JNIEnv& jni;
      ~LocalFrame() { jni.PopLocalFrame(nullptr); }
    } frame{jni};
    auto result = read(jni, env.context);
    if (jni.ExceptionCheck()) {
      jni.ExceptionClear();
      throw std::runtime_error("The Android sensor configuration query failed.");
    }
    return result;
  }

  Runtime& runtime_;
};

ASensorManager* SensorManager(const AndroidContext& context) {
  // Resolve the newer entry point at runtime so the library still loads on API 23–25.
  using ForPackage = ASensorManager* (*)(const char*);
  using Legacy = ASensorManager* (*)();
  if (const auto for_package = reinterpret_cast<ForPackage>(dlsym(RTLD_DEFAULT, "ASensorManager_getInstanceForPackage"))) {
    const auto package = context.PackageName();
    return package.empty() ? nullptr : for_package(package.c_str());
  }
  if (const auto legacy = reinterpret_cast<Legacy>(dlsym(RTLD_DEFAULT, "ASensorManager_getInstance")))
    return legacy();
  return nullptr;
}

int RegisterSensor(ASensorEventQueue* queue, const ASensor* sensor, int period) {
  using Register = int (*)(ASensorEventQueue*, const ASensor*, int32_t, int64_t);
  static const auto register_sensor =
      reinterpret_cast<Register>(dlsym(RTLD_DEFAULT, "ASensorEventQueue_registerSensor"));
  if (register_sensor) return register_sensor(queue, sensor, period, 0);

  // Older Android releases provide separate enable and rate operations.
  const int status = ASensorEventQueue_enableSensor(queue, sensor);
  if (status != 0 || !period || ASensor_getReportingMode(sensor) != AREPORTING_MODE_CONTINUOUS) return status;
  return ASensorEventQueue_setEventRate(queue, sensor, period);
}

std::atomic_uint64_t next_step_baseline{1};

struct Acquisition {
  Source source;
  SensorSpec spec;
  const ASensor* sensor;
  Receiver receiver;
  float proximity_range = 0;
  std::optional<std::uint64_t> step_origin;
  std::uint64_t last_step = 0;
  std::uint64_t baseline = 0;
};

std::optional<std::array<double, 4>> Orientation(const ASensorEvent& event) {
  double x = event.data[0], y = event.data[1], z = event.data[2], w = event.data[3];
  if (w == 0) w = std::sqrt(std::max(0.0, 1.0 - x * x - y * y - z * z));
  const auto norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (!std::isfinite(norm) || norm <= 0) return {};
  return std::array{x / norm, y / norm, z / norm, w / norm};
}

void Deliver(Acquisition& acquisition, const ASensorEvent& event) {
  if (event.type != acquisition.spec.type || (acquisition.spec.periodic && event.timestamp <= 0)) return;
  const SampleTime measured{std::chrono::nanoseconds(event.timestamp), platform_clock};
  const auto event_time = event.timestamp > 0 ? std::optional{measured} : std::nullopt;
  const auto observed = ObserveNow();
  const double x = event.data[0], y = event.data[1], z = event.data[2];
  const auto& emit = acquisition.receiver;
  if (acquisition.spec.periodic && !std::isfinite(x)) return;
  switch (acquisition.source.kind) {
    case SensorKind::Accelerometer:
      if (std::isfinite(y) && std::isfinite(z)) Publish(emit, AccelerometerSample{x, y, z, measured}, measured);
      break;
    case SensorKind::Gyroscope:
      if (std::isfinite(y) && std::isfinite(z)) Publish(emit, GyroscopeSample{x, y, z, measured}, measured);
      break;
    case SensorKind::Gravity:
      if (std::isfinite(y) && std::isfinite(z)) Publish(emit, GravitySample{x, y, z, measured}, measured);
      break;
    case SensorKind::LinearAcceleration:
      if (std::isfinite(y) && std::isfinite(z)) Publish(emit, LinearAccelerationSample{x, y, z, measured}, measured);
      break;
    case SensorKind::MagneticField:
      if (std::isfinite(y) && std::isfinite(z)) {
        const auto calibration = event.type == ASENSOR_TYPE_MAGNETIC_FIELD
            ? MagneticFieldCalibration::Calibrated : MagneticFieldCalibration::Uncalibrated;
        std::optional<MagneticFieldAccuracy> accuracy;
        if (event.type == ASENSOR_TYPE_MAGNETIC_FIELD) {
          switch (event.magnetic.status) {
            case ASENSOR_STATUS_UNRELIABLE: accuracy = MagneticFieldAccuracy::Unreliable; break;
            case ASENSOR_STATUS_ACCURACY_LOW: accuracy = MagneticFieldAccuracy::Low; break;
            case ASENSOR_STATUS_ACCURACY_MEDIUM: accuracy = MagneticFieldAccuracy::Medium; break;
            case ASENSOR_STATUS_ACCURACY_HIGH: accuracy = MagneticFieldAccuracy::High; break;
            default: break;
          }
        }
        Publish(emit, MagneticFieldSample{x, y, z, measured, calibration, accuracy}, measured);
      }
      break;
    case SensorKind::Attitude:
      if (const auto rotation = Orientation(event)) {
        const auto [qx, qy, qz, qw] = *rotation;
        Publish(emit, AttitudeSample{qx, qy, qz, qw, static_cast<AttitudeFrame>(acquisition.source.selection),
                                    measured}, measured);
      }
      break;
    case SensorKind::Heading:
      if (event.type == ASENSOR_TYPE_HEADING) {
        if (x >= 0 && x < 360) {
          const auto accuracy = std::isfinite(y) && y >= 0 ? std::optional{y} : std::nullopt;
          Publish(emit, HeadingSample{x, HeadingReference::TrueNorth, accuracy, measured}, measured);
        }
      } else if (const auto rotation = Orientation(event)) {
        const auto [qx, qy, qz, qw] = *rotation;
        // Project the device's +Y axis onto the east/north plane.
        const double east = 2 * (qx * qy - qz * qw);
        const double north = 1 - 2 * (qx * qx + qz * qz);
        if (std::hypot(east, north) > 1e-6) {
          double degrees = std::atan2(east, north) * 180 / std::numbers::pi;
          if (degrees < 0) degrees += 360;
          Publish(emit, HeadingSample{degrees, HeadingReference::MagneticNorth, {}, measured}, measured);
        }
      }
      break;
    case SensorKind::Pressure: Publish(emit, PressureSample{x * 100, measured}, measured); break;
    case SensorKind::Illuminance: Publish(emit, IlluminanceSample{x, measured}, measured); break;
    case SensorKind::AmbientTemperature: Publish(emit, AmbientTemperatureSample{x, measured}, measured); break;
    case SensorKind::RelativeHumidity:
      if (x >= 0 && x <= 100) Publish(emit, RelativeHumiditySample{x, measured}, measured);
      break;
    case SensorKind::Proximity:
      // The same Android API also represents binary proximity, so the raw value is used only for near/far.
      if (std::isfinite(x) && x >= 0)
        Publish(emit, ProximitySample{x < acquisition.proximity_range, {}, observed}, observed);
      break;
    case SensorKind::HingeAngle:
      if (std::isfinite(x) && x >= 0 && x <= 360) Publish(emit, HingeAngleSample{x, observed}, observed);
      break;
    case SensorKind::StepCount: {
      const auto count = event.u64.step_counter;
      if (!acquisition.step_origin || count < acquisition.last_step) {
        acquisition.step_origin = count;
        acquisition.baseline = next_step_baseline.fetch_add(1, std::memory_order_relaxed);
      }
      acquisition.last_step = count;
      Publish(emit, StepCountSample{count - *acquisition.step_origin, acquisition.baseline, observed}, observed);
      break;
    }
    case SensorKind::StepDetected: Publish(emit, StepDetectedEvent{event_time, observed}, observed); break;
    case SensorKind::SignificantMotion: Publish(emit, SignificantMotionEvent{event_time, observed}, observed); break;
    case SensorKind::MotionDetected: Publish(emit, MotionDetectedEvent{event_time, observed}, observed); break;
    case SensorKind::StationaryDetected: Publish(emit, StationaryDetectedEvent{event_time, observed}, observed); break;
    default: break;
  }
}

/// Serializes queue registration, sampling, and disposal on one worker while any Android acquisition is active.
class Worker {
public:
  explicit Worker(ASensorManager& manager) : manager_(manager) {
    std::promise<ALooper*> initialized;
    auto ready = initialized.get_future();
    thread_ = std::thread([this, initialized = std::move(initialized)]() mutable {
      auto* looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
      if (looper) ALooper_acquire(looper);
      initialized.set_value(looper);
      if (looper) Run(looper);
    });
    looper_ = ready.get();
    if (!looper_) {
      thread_.join();
      throw std::runtime_error("Could not initialize the Android sensor worker.");
    }
  }

  ~Worker() {
    {
      std::lock_guard lock(mutex_);
      closing_ = true;
    }
    ALooper_wake(looper_);
    thread_.join();
    ALooper_release(looper_);
  }

  int Start(Acquisition acquisition, int rate_hz) {
    const int id = next_id_++;
    Post([this, id, acquisition = std::move(acquisition), rate_hz]() mutable {
      auto* queue = ASensorManager_createEventQueue(&manager_, looper_, id, nullptr, nullptr);
      if (!queue) {
        acquisition.receiver(SensorResult<Packet>::Failure(Error(SensorErrorCode::StartFailed)));
        return;
      }

      const int period = rate_hz ? std::max(1'000'000 / rate_hz, ASensor_getMinDelay(acquisition.sensor)) : 0;
      const int status = RegisterSensor(queue, acquisition.sensor, period);
      if (status != 0) {
        ASensorManager_destroyEventQueue(&manager_, queue);
        const auto code = status == -EACCES || status == -EPERM ? SensorErrorCode::PermissionDenied
                                                               : SensorErrorCode::StartFailed;
        acquisition.receiver(SensorResult<Packet>::Failure(
            {code, "Android sensor registration returned " + std::to_string(status) + "."}));
        return;
      }
      queues_.emplace(id, Queue{queue, std::move(acquisition)});
    });
    return id;
  }

  void Stop(int id) {
    Post([this, id] { Release(id); });
  }

private:
  struct Queue {
    ASensorEventQueue* queue;
    Acquisition acquisition;
  };

  void Post(std::function<void()> command) {
    {
      std::lock_guard lock(mutex_);
      commands_.push_back(std::move(command));
    }
    ALooper_wake(looper_);
  }

  void Release(int id) {
    auto found = queues_.extract(id);
    if (found.empty()) return;
    auto& entry = found.mapped();
    ASensorEventQueue_disableSensor(entry.queue, entry.acquisition.sensor);
    ASensorManager_destroyEventQueue(&manager_, entry.queue);
  }

  void Read(int id) {
    const auto found = queues_.find(id);
    if (found == queues_.end()) return;
    auto& entry = found->second;
    std::array<ASensorEvent, 32> events;
    while (true) {
      const auto count = ASensorEventQueue_getEvents(entry.queue, events.data(), events.size());
      if (count < 0 && count != -EAGAIN) {
        entry.acquisition.receiver(SensorResult<Packet>::Failure(Error(SensorErrorCode::ReadFailed)));
        Release(id);
        return;
      }
      for (std::ptrdiff_t i = 0; i < count; ++i) {
        if (events[i].type != entry.acquisition.spec.type) continue;
        Deliver(entry.acquisition, events[i]);
        if (entry.acquisition.spec.mode == SensorMode::OneShot) {
          Release(id);
          return;
        }
      }
      if (count < static_cast<std::ptrdiff_t>(events.size())) return;
    }
  }

  void Run(ALooper* looper) {
    while (true) {
      std::deque<std::function<void()>> commands;
      {
        std::lock_guard lock(mutex_);
        if (closing_) break;
        commands.swap(commands_);
      }
      for (auto& command : commands) command();
      const int ready = ALooper_pollOnce(-1, nullptr, nullptr, nullptr);
      if (ready >= 0) Read(ready);
    }
    while (!queues_.empty()) Release(queues_.begin()->first);
  }

  ASensorManager& manager_;
  ALooper* looper_ = nullptr;
  std::thread thread_;
  std::mutex mutex_;
  std::deque<std::function<void()>> commands_;
  std::map<int, Queue> queues_;
  int next_id_ = 1;
  bool closing_ = false;
};

class AndroidBackend final : public PlatformBackend {
public:
  explicit AndroidBackend(Runtime& runtime)
      : context_(runtime), manager_(SensorManager(context_)), api_level_(context_.ApiLevel()) {}

  Source CanonicalSource(Source source) const override {
    if (source.kind == SensorKind::MagneticField && source.selection == 0)
      source.selection = static_cast<int>(MagneticFieldCalibration::Calibrated);
    return source;
  }

  SensorResult<SensorCapabilities> Query(Source source) override {
    const auto spec = Spec(source);
    if (!spec)
      return SensorResult<SensorCapabilities>::Success(Unsupported(SensorAvailability::UnsupportedSensor));
    const auto* sensor = FindSensor(*spec);
    const auto access = UsesActivityPermission(source) && api_level_ >= 29
        ? (context_.ActivityPermissionGranted() ? SensorAccess::Granted : SensorAccess::NotDetermined)
        : SensorAccess::NotRequired;
    auto capabilities = Capability(sensor ? SensorAvailability::Available : SensorAvailability::Unavailable,
                                   access, spec->mode);
    if (spec->periodic) {
      capabilities.modes.push_back(SensorMode::Batches);
      if (sensor && ASensor_getMinDelay(sensor) > 0)
        capabilities.minimum_sample_period = std::chrono::microseconds(ASensor_getMinDelay(sensor));
    }
    return SensorResult<SensorCapabilities>::Success(std::move(capabilities));
  }

  SensorResult<StopAcquisition> Start(Source source, int rate_hz, Receiver receiver) override {
    const auto spec = Spec(source);
    if (!spec || !manager_)
      return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::StartFailed));
    const auto* sensor = FindSensor(*spec);
    if (!sensor) return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::Unavailable));
    if (UsesActivityPermission(source) && api_level_ >= 29) {
      if (!context_.DeclaresActivityPermission())
        return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::ConfigurationMissing));
      if (!context_.ActivityPermissionGranted())
        return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::PermissionRequired));
    }
    const auto range = source.kind == SensorKind::Proximity ? context_.ProximityRange() : 0.0F;
    if (source.kind == SensorKind::Proximity && (!std::isfinite(range) || range <= 0))
      return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::StartFailed));
    auto worker = worker_.lock();
    if (!worker) {
      worker = std::make_shared<Worker>(*manager_);
      worker_ = worker;
    }
    const auto id = worker->Start({source, *spec, sensor, std::move(receiver), range}, rate_hz);
    return SensorResult<StopAcquisition>::Success([worker = std::move(worker), id] { worker->Stop(id); });
  }

private:
  const ASensor* FindSensor(const SensorSpec& spec) const {
    if (!manager_) return nullptr;
    const auto* sensor = ASensorManager_getDefaultSensor(manager_, spec.type);
    if (sensor && spec.mode == SensorMode::OneShot && ASensor_getReportingMode(sensor) != AREPORTING_MODE_ONE_SHOT)
      return nullptr;
    return sensor;
  }

  AndroidContext context_;
  ASensorManager* manager_;
  int api_level_;
  std::weak_ptr<Worker> worker_;
};

} // namespace

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime& runtime) {
  return std::make_shared<AndroidBackend>(runtime);
}

} // namespace huxerui::sensors::detail
