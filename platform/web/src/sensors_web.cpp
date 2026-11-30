#include "../../../src/platform_backend.h"

#include <emscripten.h>

#include <cmath>
#include <limits>
#include <map>
#include <numbers>

namespace huxerui::sensors::detail {
namespace {

enum WebStatus {
  Ready = 0,
  Unimplemented = 1,
  Unavailable = 2,
  AccessDenied = 3,
  Failure = 4,
  InsecureContext = 5,
};

enum WebPolicy {
  AccelerometerPolicy = 1,
  GyroscopePolicy = 2,
  MagnetometerPolicy = 4,
  LightPolicy = 8,
};

struct SensorSpec {
  const char* interface_name;
  int policy;
};

std::optional<SensorSpec> Spec(Source source) {
  switch (source.kind) {
    case SensorKind::Accelerometer: return SensorSpec{"Accelerometer", AccelerometerPolicy};
    case SensorKind::Gyroscope: return SensorSpec{"Gyroscope", GyroscopePolicy};
    case SensorKind::Gravity: return SensorSpec{"GravitySensor", AccelerometerPolicy};
    case SensorKind::LinearAcceleration: return SensorSpec{"LinearAccelerationSensor", AccelerometerPolicy};
    case SensorKind::MagneticField: return SensorSpec{"Magnetometer", MagnetometerPolicy};
    case SensorKind::Attitude:
      if (source.selection == static_cast<int>(AttitudeFrame::GravityAligned))
        return SensorSpec{"RelativeOrientationSensor", AccelerometerPolicy | GyroscopePolicy};
      return SensorSpec{"AbsoluteOrientationSensor", AccelerometerPolicy | GyroscopePolicy | MagnetometerPolicy};
    case SensorKind::Heading:
      return SensorSpec{"AbsoluteOrientationSensor", AccelerometerPolicy | GyroscopePolicy | MagnetometerPolicy};
    case SensorKind::Illuminance: return SensorSpec{"AmbientLightSensor", LightPolicy};
    default: return {};
  }
}

EM_JS(int, ProbeWebSensor, (const char* interface_name, int mask), {
  if (!globalThis.isSecureContext) return 5;
  if (typeof globalThis[UTF8ToString(interface_name)] !== "function") return 1;
  const policy = document.permissionsPolicy || document.featurePolicy;
  if (policy && typeof policy.allowsFeature === "function") {
    const features = ["accelerometer", "gyroscope", "magnetometer", "ambient-light-sensor"];
    for (let bit = 0; bit < features.length; ++bit) {
      if ((mask & (1 << bit)) && !policy.allowsFeature(features[bit])) return 3;
    }
  }
  return 0;
});

EM_JS(int, StartWebSensor, (int id, const char* interface_name, int rate), {
  if (!globalThis.isSecureContext) return 5;
  const Constructor = globalThis[UTF8ToString(interface_name)];
  if (typeof Constructor !== "function") return 1;
  const sources = Module.huxeruiSensorSources || (Module.huxeruiSensorSources = new Map());
  const status = error => {
    if (error && (error.name === "NotAllowedError" || error.name === "SecurityError")) return 3;
    if (error && (error.name === "NotReadableError" || error.name === "NotFoundError")) return 2;
    return 4;
  };
  let sensor;
  try {
    sensor = new Constructor({ frequency: rate, referenceFrame: "device" });
    sensor.onreading = () => {
      const q = sensor.quaternion;
      const x = q ? q[0] : sensor.illuminance ?? sensor.x;
      const y = q ? q[1] : sensor.y ?? 0;
      const z = q ? q[2] : sensor.z ?? 0;
      const w = q ? q[3] : 0;
      Module._huxerui_web_sensor_reading(id, sensor.timestamp ?? NaN, x ?? NaN, y, z, w);
    };
    sensor.onerror = event => Module._huxerui_web_sensor_error(id, status(event.error));
    sources.set(id, sensor);
    sensor.start();
    return 0;
  } catch (error) {
    sources.delete(id);
    if (sensor) {
      sensor.onreading = null;
      sensor.onerror = null;
      sensor.stop();
    }
    return status(error);
  }
});

EM_JS(void, StopWebSensor, (int id), {
  const sources = Module.huxeruiSensorSources;
  const sensor = sources && sources.get(id);
  if (!sensor) return;
  sources.delete(id);
  sensor.onreading = null;
  sensor.onerror = null;
  sensor.stop();
});

struct WebAcquisition {
  Source source;
  Receiver receiver;
};

std::map<int, WebAcquisition> acquisitions;
int next_id = 1;

SensorErrorCode ErrorForStatus(int status, SensorErrorCode fallback) {
  switch (status) {
    case Unimplemented:
    case Unavailable: return SensorErrorCode::Unavailable;
    case AccessDenied: return SensorErrorCode::PermissionDenied;
    case InsecureContext: return SensorErrorCode::ConfigurationMissing;
    default: return fallback;
  }
}

class WebBackend final : public PlatformBackend {
public:
  SensorResult<SensorCapabilities> Query(Source source) override {
    const auto spec = Spec(source);
    if (!spec)
      return SensorResult<SensorCapabilities>::Success(Unsupported(SensorAvailability::UnsupportedSensor));
    if ((source.kind == SensorKind::Heading && source.selection == static_cast<int>(HeadingReference::TrueNorth)) ||
        (source.kind == SensorKind::MagneticField && source.selection != 0))
      return SensorResult<SensorCapabilities>::Success(Unsupported(SensorAvailability::UnsupportedConfiguration));

    const auto status = ProbeWebSensor(spec->interface_name, spec->policy);
    if (status == Unimplemented)
      return SensorResult<SensorCapabilities>::Success(Unsupported(SensorAvailability::UnsupportedSensor));
    auto result = Capability(SensorAvailability::Unknown,
                              status == AccessDenied ? SensorAccess::Denied : SensorAccess::Unknown,
                              SensorMode::Latest);
    result.modes.push_back(SensorMode::Batches);
    return SensorResult<SensorCapabilities>::Success(std::move(result));
  }

  SensorResult<StopAcquisition> Start(Source source, int rate, Receiver receiver) override {
    const auto spec = Spec(source);
    if (!spec) return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::Unavailable));
    const auto id = next_id++;
    acquisitions.emplace(id, WebAcquisition{source, std::move(receiver)});
    const auto status = StartWebSensor(id, spec->interface_name, rate);
    if (status != Ready) {
      acquisitions.erase(id);
      return SensorResult<StopAcquisition>::Failure(Error(ErrorForStatus(status, SensorErrorCode::StartFailed)));
    }
    return SensorResult<StopAcquisition>::Success([id] {
      acquisitions.erase(id);
      StopWebSensor(id);
    });
  }
};

} // namespace

extern "C" EMSCRIPTEN_KEEPALIVE void huxerui_web_sensor_reading(int id, double milliseconds, double x, double y,
                                                              double z, double w) {
  const auto found = acquisitions.find(id);
  const double nanoseconds = milliseconds * 1e6;
  if (found == acquisitions.end() || !std::isfinite(nanoseconds) || nanoseconds < 0 ||
      nanoseconds >= static_cast<double>(std::numeric_limits<std::int64_t>::max()) ||
      !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w)) return;
  const auto& [source, receiver] = found->second;
  const SampleTime time{std::chrono::nanoseconds(static_cast<std::int64_t>(nanoseconds)), platform_clock};
  switch (source.kind) {
    case SensorKind::Accelerometer: Publish(receiver, AccelerometerSample{x, y, z, time}, time); break;
    case SensorKind::Gyroscope: Publish(receiver, GyroscopeSample{x, y, z, time}, time); break;
    case SensorKind::Gravity: Publish(receiver, GravitySample{x, y, z, time}, time); break;
    case SensorKind::LinearAcceleration: Publish(receiver, LinearAccelerationSample{x, y, z, time}, time); break;
    case SensorKind::MagneticField: Publish(receiver, MagneticFieldSample{x, y, z, time, {}}, time); break;
    case SensorKind::Attitude:
    case SensorKind::Heading: {
      const auto norm = std::sqrt(x * x + y * y + z * z + w * w);
      if (norm <= 0 || !std::isfinite(norm)) return;
      x /= norm;
      y /= norm;
      z /= norm;
      w /= norm;
      if (source.kind == SensorKind::Attitude) {
        Publish(receiver, AttitudeSample{x, y, z, w, static_cast<AttitudeFrame>(source.selection), time}, time);
      } else {
        const auto east = 2 * (x * y - z * w);
        const auto north = 1 - 2 * (x * x + z * z);
        if (std::hypot(east, north) <= 1e-6) return;
        auto degrees = std::atan2(east, north) * 180 / std::numbers::pi;
        if (degrees < 0) degrees += 360;
        Publish(receiver, HeadingSample{degrees, HeadingReference::MagneticNorth, {}, time}, time);
      }
      break;
    }
    case SensorKind::Illuminance: Publish(receiver, IlluminanceSample{x, time}, time); break;
    default: break;
  }
}

extern "C" EMSCRIPTEN_KEEPALIVE void huxerui_web_sensor_error(int id, int status) {
  const auto found = acquisitions.find(id);
  if (found != acquisitions.end()) {
    found->second.receiver(SensorResult<Packet>::Failure(Error(ErrorForStatus(status, SensorErrorCode::ReadFailed))));
  }
}

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime&) {
  return std::make_shared<WebBackend>();
}

} // namespace huxerui::sensors::detail
