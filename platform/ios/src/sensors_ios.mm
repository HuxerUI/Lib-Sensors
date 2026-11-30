#import <CoreLocation/CoreLocation.h>
#import <CoreMotion/CoreMotion.h>
#import <UIKit/UIKit.h>

#include "../../../src/platform_backend.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <numbers>

namespace huxerui::sensors::detail {
namespace {

constexpr double apple_acceleration_scale = -9.80665;

std::optional<SampleTime> MeasuredTime(NSTimeInterval seconds) {
  const double nanoseconds = seconds * 1e9;
  if (!std::isfinite(nanoseconds) || nanoseconds < 0 ||
      nanoseconds >= static_cast<double>(std::numeric_limits<std::int64_t>::max())) return {};
  return SampleTime{std::chrono::nanoseconds(static_cast<std::int64_t>(nanoseconds)), platform_clock};
}

bool FiniteVector(double x, double y, double z) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

SensorAccess Access(CMAuthorizationStatus status) {
  switch (status) {
    case CMAuthorizationStatusNotDetermined: return SensorAccess::NotDetermined;
    case CMAuthorizationStatusRestricted: return SensorAccess::Restricted;
    case CMAuthorizationStatusDenied: return SensorAccess::Denied;
    case CMAuthorizationStatusAuthorized: return SensorAccess::Granted;
  }
  return SensorAccess::Unknown;
}

SensorAccess MotionAccess() {
#if __IPHONE_OS_VERSION_MAX_ALLOWED >= 270200
  if (@available(iOS 27.2, *)) return Access(CMMotionManager.authorizationStatus);
#endif
  return SensorAccess::Unknown;
}

SensorAccess HeadingAccess() {
  CLLocationManager* manager = [CLLocationManager new];
  switch (manager.authorizationStatus) {
    case kCLAuthorizationStatusNotDetermined: return SensorAccess::NotDetermined;
    case kCLAuthorizationStatusRestricted: return SensorAccess::Restricted;
    case kCLAuthorizationStatusDenied: return SensorAccess::Denied;
    case kCLAuthorizationStatusAuthorizedAlways:
    case kCLAuthorizationStatusAuthorizedWhenInUse: return SensorAccess::Granted;
  }
  return SensorAccess::Unknown;
}

bool HasUsageDescription(NSString* key) {
  id description = [NSBundle.mainBundle objectForInfoDictionaryKey:key];
  return [description isKindOfClass:NSString.class] &&
         [(NSString*)description stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceAndNewlineCharacterSet]
             .length > 0;
}

SensorError MotionError(NSError* error, SensorErrorCode fallback = SensorErrorCode::ReadFailed) {
  auto code = fallback;
  if ([error.domain isEqualToString:CMErrorDomain]) {
    switch (error.code) {
      case CMErrorNotAuthorized:
      case CMErrorMotionActivityNotAuthorized: code = SensorErrorCode::PermissionDenied; break;
      case CMErrorNotAvailable:
      case CMErrorMotionActivityNotAvailable: code = SensorErrorCode::Unavailable; break;
      default: break;
    }
  }
  const char* text = error.localizedDescription.UTF8String;
  return text ? SensorError{code, text} : Error(code);
}

bool IsTrueHeading(Source source) {
  return source.kind == SensorKind::Heading &&
         source.selection == static_cast<int>(HeadingReference::TrueNorth);
}

std::optional<CMAttitudeReferenceFrame> RequiredFrame(Source source) {
  if (source.kind == SensorKind::Attitude) {
    return source.selection == static_cast<int>(AttitudeFrame::MagneticNorth)
        ? CMAttitudeReferenceFrameXMagneticNorthZVertical : CMAttitudeReferenceFrameXArbitraryZVertical;
  }
  if (source.kind == SensorKind::Heading) {
    return IsTrueHeading(source) ? CMAttitudeReferenceFrameXTrueNorthZVertical
                                 : CMAttitudeReferenceFrameXMagneticNorthZVertical;
  }
  return {};
}

bool UsesFusedMotion(Source source) {
  return source.kind == SensorKind::Gravity || source.kind == SensorKind::LinearAcceleration ||
         source.kind == SensorKind::Attitude || source.kind == SensorKind::Heading ||
         (source.kind == SensorKind::MagneticField &&
          source.selection == static_cast<int>(MagneticFieldCalibration::Calibrated));
}

std::optional<std::array<double, 4>> Rotation(CMAttitude* attitude, bool north_aligned) {
  const auto q = attitude.quaternion;
  const double length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(length) || length <= 0) return {};

  // Invert the Core Motion change of basis to map device vectors to reference vectors.
  const double x = -q.x / length, y = -q.y / length, z = -q.z / length, w = q.w / length;
  if (!north_aligned) return std::array{x, y, z, w};

  // Core Motion's north-aligned frame uses north, west, and up. Rotate to east, north, and up.
  constexpr auto half = std::numbers::sqrt2 / 2;
  return std::array{half * (x - y), half * (x + y), half * (z + w), half * (w - z)};
}

void DeliverMotion(Source source, const Receiver& receiver, CMDeviceMotion* reading) {
  const auto time = MeasuredTime(reading.timestamp);
  if (!time) return;
  switch (source.kind) {
    case SensorKind::Gravity: {
      const auto vector = reading.gravity;
      if (FiniteVector(vector.x, vector.y, vector.z))
        Publish(receiver, GravitySample{vector.x * apple_acceleration_scale, vector.y * apple_acceleration_scale,
                                       vector.z * apple_acceleration_scale, *time}, *time);
      break;
    }
    case SensorKind::LinearAcceleration: {
      const auto vector = reading.userAcceleration;
      if (FiniteVector(vector.x, vector.y, vector.z))
        Publish(receiver, LinearAccelerationSample{vector.x * apple_acceleration_scale,
                vector.y * apple_acceleration_scale, vector.z * apple_acceleration_scale, *time}, *time);
      break;
    }
    case SensorKind::MagneticField: {
      const auto field = reading.magneticField;
      std::optional<MagneticFieldAccuracy> accuracy;
      switch (field.accuracy) {
        case CMMagneticFieldCalibrationAccuracyLow: accuracy = MagneticFieldAccuracy::Low; break;
        case CMMagneticFieldCalibrationAccuracyMedium: accuracy = MagneticFieldAccuracy::Medium; break;
        case CMMagneticFieldCalibrationAccuracyHigh: accuracy = MagneticFieldAccuracy::High; break;
        default: break;
      }
      if (accuracy && FiniteVector(field.field.x, field.field.y, field.field.z))
        Publish(receiver, MagneticFieldSample{field.field.x, field.field.y, field.field.z, *time,
                                              MagneticFieldCalibration::Calibrated, accuracy}, *time);
      break;
    }
    case SensorKind::Attitude:
      if (const auto rotation = Rotation(reading.attitude, source.selection != 0)) {
        const auto [x, y, z, w] = *rotation;
        Publish(receiver, AttitudeSample{x, y, z, w, static_cast<AttitudeFrame>(source.selection), *time}, *time);
      }
      break;
    case SensorKind::Heading:
      if (const auto rotation = Rotation(reading.attitude, true)) {
        const auto [x, y, z, w] = *rotation;
        const auto east = 2 * (x * y - z * w);
        const auto north = 1 - 2 * (x * x + z * z);
        if (std::hypot(east, north) > 1e-6) {
          auto degrees = std::atan2(east, north) * 180 / std::numbers::pi;
          if (degrees < 0) degrees += 360;
          Publish(receiver, HeadingSample{degrees, static_cast<HeadingReference>(source.selection), {}, *time}, *time);
        }
      }
      break;
    default: break;
  }
}

struct ReceiverSet {
  struct Consumer {
    int rate;
    Receiver receiver;
  };

  void Add(Source source, int rate, Receiver receiver) {
    std::lock_guard lock(mutex);
    consumers.emplace(source, Consumer{rate, std::move(receiver)});
  }

  void Remove(Source source) {
    std::lock_guard lock(mutex);
    consumers.erase(source);
  }

  std::vector<std::pair<Source, Consumer>> Snapshot(std::uint64_t generation) {
    std::lock_guard lock(mutex);
    if (generation != current_generation) return {};
    return {consumers.begin(), consumers.end()};
  }

  std::uint64_t Advance() {
    std::lock_guard lock(mutex);
    return ++current_generation;
  }

  std::mutex mutex;
  std::map<Source, Consumer> consumers;
  std::uint64_t current_generation = 0;
};

struct StepBaseline {
  std::mutex mutex;
  std::optional<std::uint64_t> origin;
  std::uint64_t last = 0;
  std::uint64_t id = 0;
};

std::atomic_uint64_t next_baseline{1};

class IosBackend final : public PlatformBackend {
public:
  IosBackend() : motion_([CMMotionManager new]), altitude_([CMAltimeter new]), pedometer_([CMPedometer new]),
                 activity_([CMMotionActivityManager new]), queue_([NSOperationQueue new]) {
    queue_.name = @"org.huxerui.sensors";
    queue_.maxConcurrentOperationCount = 1;
  }

  Source CanonicalSource(Source source) const override {
    if (source.kind == SensorKind::MagneticField && source.selection == 0)
      source.selection = static_cast<int>(MagneticFieldCalibration::Uncalibrated);
    return source;
  }

  SensorResult<SensorCapabilities> Query(Source source) override {
    bool available = false;
    bool periodic = true;
    SensorMode mode = SensorMode::Latest;
    auto access = MotionAccess();
    switch (source.kind) {
      case SensorKind::Accelerometer: available = motion_.accelerometerAvailable; break;
      case SensorKind::Gyroscope: available = motion_.gyroAvailable; break;
      case SensorKind::Gravity:
      case SensorKind::LinearAcceleration:
      case SensorKind::Attitude:
      case SensorKind::Heading:
        available = motion_.deviceMotionAvailable;
        if (const auto frame = RequiredFrame(source))
          available = available && ([CMMotionManager availableAttitudeReferenceFrames] & *frame) != 0;
        if (IsTrueHeading(source)) access = HeadingAccess();
        break;
      case SensorKind::MagneticField:
        available = UsesFusedMotion(source) ? motion_.deviceMotionAvailable && motion_.magnetometerAvailable
                                            : motion_.magnetometerAvailable;
        break;
      case SensorKind::Pressure:
      case SensorKind::RelativeAltitude:
        available = [CMAltimeter isRelativeAltitudeAvailable];
        access = Access([CMAltimeter authorizationStatus]);
        break;
      case SensorKind::AbsoluteAltitude:
        available = [CMAltimeter isAbsoluteAltitudeAvailable];
        access = Access([CMAltimeter authorizationStatus]);
        break;
      case SensorKind::Proximity:
        // UIKit only exposes detection of an absent proximity sensor after attempting to enable monitoring.
        return SensorResult<SensorCapabilities>::Success(
            Capability(SensorAvailability::Unknown, SensorAccess::NotRequired, SensorMode::Latest));
      case SensorKind::StepCount:
        available = [CMPedometer isStepCountingAvailable];
        access = Access([CMPedometer authorizationStatus]);
        periodic = false;
        break;
      case SensorKind::MotionActivity:
        available = [CMMotionActivityManager isActivityAvailable];
        access = Access([CMMotionActivityManager authorizationStatus]);
        mode = SensorMode::Events;
        periodic = false;
        break;
      default:
        return SensorResult<SensorCapabilities>::Success(Unsupported(SensorAvailability::UnsupportedSensor));
    }
    auto result = Capability(available ? SensorAvailability::Available : SensorAvailability::Unavailable, access, mode);
    if (periodic) result.modes.push_back(SensorMode::Batches);
    if (source.kind == SensorKind::StepCount) result.modes.push_back(SensorMode::Historical);
    return SensorResult<SensorCapabilities>::Success(std::move(result));
  }

  SensorResult<StopAcquisition> Start(Source source, int rate_hz, Receiver receiver) override {
    if (source.kind == SensorKind::Proximity) return StartProximity(std::move(receiver));
    if (!HasUsageDescription(@"NSMotionUsageDescription"))
      return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::ConfigurationMissing));
    if (IsTrueHeading(source)) {
      if (!HasUsageDescription(@"NSLocationWhenInUseUsageDescription") &&
          !HasUsageDescription(@"NSLocationAlwaysAndWhenInUseUsageDescription"))
        return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::ConfigurationMissing));
      if (HeadingAccess() == SensorAccess::NotDetermined)
        return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::PermissionRequired));
    }
    if (UsesFusedMotion(source)) return StartFused(source, rate_hz, std::move(receiver));

    switch (source.kind) {
      case SensorKind::Accelerometer: return StartAccelerometer(rate_hz, std::move(receiver));
      case SensorKind::Gyroscope: return StartGyroscope(rate_hz, std::move(receiver));
      case SensorKind::MagneticField: return StartMagnetometer(rate_hz, std::move(receiver));
      case SensorKind::Pressure:
      case SensorKind::RelativeAltitude: return StartRelativeAltitude(source, std::move(receiver));
      case SensorKind::AbsoluteAltitude: return StartAbsoluteAltitude(std::move(receiver));
      case SensorKind::StepCount: return StartSteps(std::move(receiver));
      case SensorKind::MotionActivity: return StartActivity(std::move(receiver));
      default: return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::UnsupportedSensor));
    }
  }

  StopAcquisition QuerySteps(HistoryInterval interval, SensorCallback<StepCountInterval> completion) override {
    if (!HasUsageDescription(@"NSMotionUsageDescription")) {
      completion(SensorResult<StepCountInterval>::Failure(Error(SensorErrorCode::ConfigurationMissing)));
      return {};
    }
    auto canceled = std::make_shared<std::atomic_bool>(false);
    const auto start = std::chrono::duration<double>(interval.start.time_since_epoch()).count();
    const auto end = std::chrono::duration<double>(interval.end.time_since_epoch()).count();
    [pedometer_ queryPedometerDataFromDate:[NSDate dateWithTimeIntervalSince1970:start]
                                   toDate:[NSDate dateWithTimeIntervalSince1970:end]
                              withHandler:^(CMPedometerData* data, NSError* error) {
      if (canceled->load(std::memory_order_relaxed)) return;
      if (error || !data) {
        completion(SensorResult<StepCountInterval>::Failure(MotionError(error)));
      } else {
        const auto as_time = [](NSDate* date) {
          return std::chrono::system_clock::time_point(std::chrono::duration_cast<std::chrono::system_clock::duration>(
              std::chrono::duration<double>(date.timeIntervalSince1970)));
        };
        completion(SensorResult<StepCountInterval>::Success(
            {{as_time(data.startDate), as_time(data.endDate)}, data.numberOfSteps.unsignedLongLongValue}));
      }
    }];
    return [canceled] { canceled->store(true, std::memory_order_relaxed); };
  }

private:
  SensorResult<StopAcquisition> StartAccelerometer(int rate, Receiver receive) {
    motion_.accelerometerUpdateInterval = 1.0 / rate;
    [motion_ startAccelerometerUpdatesToQueue:queue_ withHandler:^(CMAccelerometerData* reading, NSError* error) {
      if (error) { receive(SensorResult<Packet>::Failure(MotionError(error))); return; }
      if (!reading) return;
      const auto time = MeasuredTime(reading.timestamp);
      const auto acceleration = reading.acceleration;
      if (time && FiniteVector(acceleration.x, acceleration.y, acceleration.z))
        Publish(receive, AccelerometerSample{acceleration.x * apple_acceleration_scale,
                acceleration.y * apple_acceleration_scale, acceleration.z * apple_acceleration_scale, *time}, *time);
    }];
    return SensorResult<StopAcquisition>::Success([manager = motion_] { [manager stopAccelerometerUpdates]; });
  }

  SensorResult<StopAcquisition> StartGyroscope(int rate, Receiver receive) {
    motion_.gyroUpdateInterval = 1.0 / rate;
    [motion_ startGyroUpdatesToQueue:queue_ withHandler:^(CMGyroData* reading, NSError* error) {
      if (error) { receive(SensorResult<Packet>::Failure(MotionError(error))); return; }
      if (!reading) return;
      const auto time = MeasuredTime(reading.timestamp);
      const auto rotation = reading.rotationRate;
      if (time && FiniteVector(rotation.x, rotation.y, rotation.z))
        Publish(receive, GyroscopeSample{rotation.x, rotation.y, rotation.z, *time}, *time);
    }];
    return SensorResult<StopAcquisition>::Success([manager = motion_] { [manager stopGyroUpdates]; });
  }

  SensorResult<StopAcquisition> StartMagnetometer(int rate, Receiver receive) {
    motion_.magnetometerUpdateInterval = 1.0 / rate;
    [motion_ startMagnetometerUpdatesToQueue:queue_ withHandler:^(CMMagnetometerData* reading, NSError* error) {
      if (error) { receive(SensorResult<Packet>::Failure(MotionError(error))); return; }
      if (!reading) return;
      const auto time = MeasuredTime(reading.timestamp);
      const auto field = reading.magneticField;
      if (time && FiniteVector(field.x, field.y, field.z))
        Publish(receive, MagneticFieldSample{field.x, field.y, field.z, *time,
                                            MagneticFieldCalibration::Uncalibrated}, *time);
    }];
    return SensorResult<StopAcquisition>::Success([manager = motion_] { [manager stopMagnetometerUpdates]; });
  }

  SensorResult<StopAcquisition> StartFused(Source source, int rate, Receiver receive) {
    auto feed = fused_;
    const auto requested = RequiredFrame(source);
    if (requested) {
      const auto direction = std::ranges::find_if(feed->consumers, [](const auto& pair) {
        return RequiredFrame(pair.first).has_value();
      });
      if (direction != feed->consumers.end() && RequiredFrame(direction->first) != requested)
        return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::ConfigurationConflict));
    }
    feed->Add(source, rate, std::move(receive));
    ConfigureFused();
    return SensorResult<StopAcquisition>::Success([this, source] {
      fused_->Remove(source);
      ConfigureFused();
    });
  }

  void ConfigureFused() {
    if (fused_->consumers.empty()) {
      fused_->Advance();
      [motion_ stopDeviceMotionUpdates];
      frame_.reset();
      return;
    }

    int rate = 1;
    CMAttitudeReferenceFrame frame = CMAttitudeReferenceFrameXArbitraryZVertical;
    for (const auto& [source, consumer] : fused_->consumers) {
      rate = std::max(rate, consumer.rate);
      if (const auto requested = RequiredFrame(source)) frame = *requested;
    }
    motion_.deviceMotionUpdateInterval = 1.0 / rate;
    if (frame_ == frame) return;

    const auto generation = fused_->Advance();
    if (frame_) [motion_ stopDeviceMotionUpdates];
    frame_ = frame;
    const auto feed = fused_;
    [motion_ startDeviceMotionUpdatesUsingReferenceFrame:frame toQueue:queue_
                                            withHandler:^(CMDeviceMotion* reading, NSError* error) {
      for (const auto& [source, consumer] : feed->Snapshot(generation)) {
        if (error) consumer.receiver(SensorResult<Packet>::Failure(MotionError(error)));
        else if (reading) DeliverMotion(source, consumer.receiver, reading);
      }
    }];
  }

  SensorResult<StopAcquisition> StartRelativeAltitude(Source source, Receiver receive) {
    const auto feed = relative_;
    feed->Add(source, 0, std::move(receive));
    if (feed->consumers.size() == 1) {
      const auto generation = feed->Advance();
      const auto baseline = next_baseline.fetch_add(1, std::memory_order_relaxed);
      [altitude_ startRelativeAltitudeUpdatesToQueue:queue_ withHandler:^(CMAltitudeData* reading, NSError* error) {
        for (const auto& [key, consumer] : feed->Snapshot(generation)) {
          if (error) { consumer.receiver(SensorResult<Packet>::Failure(MotionError(error))); continue; }
          if (!reading) continue;
          const auto time = MeasuredTime(reading.timestamp);
          if (!time) continue;
          if (key.kind == SensorKind::Pressure) {
            const double value = reading.pressure.doubleValue * 1000;
            if (std::isfinite(value)) Publish(consumer.receiver, PressureSample{value, *time}, *time);
          } else {
            const double value = reading.relativeAltitude.doubleValue;
            if (std::isfinite(value)) Publish(consumer.receiver, RelativeAltitudeSample{value, baseline, *time}, *time);
          }
        }
      }];
    }
    return SensorResult<StopAcquisition>::Success([this, source] {
      relative_->Remove(source);
      if (relative_->consumers.empty()) {
        relative_->Advance();
        [altitude_ stopRelativeAltitudeUpdates];
      }
    });
  }

  SensorResult<StopAcquisition> StartAbsoluteAltitude(Receiver receive) {
    [altitude_ startAbsoluteAltitudeUpdatesToQueue:queue_ withHandler:^(CMAbsoluteAltitudeData* reading, NSError* error) {
      if (error) { receive(SensorResult<Packet>::Failure(MotionError(error))); return; }
      if (!reading) return;
      const auto time = MeasuredTime(reading.timestamp);
      const auto uncertainty = reading.accuracy;
      const auto accuracy = std::isfinite(uncertainty) && uncertainty >= 0 ? std::optional{uncertainty} : std::nullopt;
      if (time && std::isfinite(reading.altitude))
        Publish(receive, AbsoluteAltitudeSample{reading.altitude, accuracy, *time}, *time);
    }];
    return SensorResult<StopAcquisition>::Success([altitude = altitude_] { [altitude stopAbsoluteAltitudeUpdates]; });
  }

  SensorResult<StopAcquisition> StartProximity(Receiver receive) {
    UIDevice* device = UIDevice.currentDevice;
    const bool enabled = device.proximityMonitoringEnabled;
    if (!enabled) device.proximityMonitoringEnabled = YES;
    if (!device.proximityMonitoringEnabled)
      return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::Unavailable));
    NSNotificationCenter* center = NSNotificationCenter.defaultCenter;
    const auto deliver = [receive, device] {
      const auto time = ObserveNow();
      Publish(receive, ProximitySample{static_cast<bool>(device.proximityState), {}, time}, time);
    };
    id observer = [center addObserverForName:UIDeviceProximityStateDidChangeNotification object:device
                                      queue:NSOperationQueue.mainQueue
                                 usingBlock:^(NSNotification*) { deliver(); }];
    deliver();
    return SensorResult<StopAcquisition>::Success([device, center, observer, enabled] {
      [center removeObserver:observer];
      if (!enabled) device.proximityMonitoringEnabled = NO;
    });
  }

  SensorResult<StopAcquisition> StartSteps(Receiver receive) {
    const auto baseline = std::make_shared<StepBaseline>();
    [pedometer_ startPedometerUpdatesFromDate:NSDate.date withHandler:^(CMPedometerData* reading, NSError* error) {
      if (error) { receive(SensorResult<Packet>::Failure(MotionError(error))); return; }
      if (!reading) return;
      const auto time = ObserveNow();
      const auto steps = reading.numberOfSteps.unsignedLongLongValue;
      StepCountSample sample;
      {
        std::lock_guard lock(baseline->mutex);
        if (!baseline->origin || steps < baseline->last) {
          baseline->origin = steps;
          baseline->id = next_baseline.fetch_add(1, std::memory_order_relaxed);
        }
        baseline->last = steps;
        sample = {steps - *baseline->origin, baseline->id, time};
      }
      Publish(receive, sample, time);
    }];
    return SensorResult<StopAcquisition>::Success([pedometer = pedometer_] { [pedometer stopPedometerUpdates]; });
  }

  SensorResult<StopAcquisition> StartActivity(Receiver receive) {
    [activity_ startActivityUpdatesToQueue:queue_ withHandler:^(CMMotionActivity* reading) {
      if (!reading) {
        const auto access = Access([CMMotionActivityManager authorizationStatus]);
        if (access == SensorAccess::Denied || access == SensorAccess::Restricted)
          receive(SensorResult<Packet>::Failure(Error(SensorErrorCode::PermissionDenied)));
        return;
      }
      MotionActivityEvent event;
      if (reading.stationary) event.activities.push_back(MotionActivityKind::Stationary);
      if (reading.walking) event.activities.push_back(MotionActivityKind::Walking);
      if (reading.running) event.activities.push_back(MotionActivityKind::Running);
      if (reading.cycling) event.activities.push_back(MotionActivityKind::Cycling);
      if (reading.automotive) event.activities.push_back(MotionActivityKind::Automotive);
      switch (reading.confidence) {
        case CMMotionActivityConfidenceLow: event.confidence = ActivityConfidence::Low; break;
        case CMMotionActivityConfidenceMedium: event.confidence = ActivityConfidence::Medium; break;
        case CMMotionActivityConfidenceHigh: event.confidence = ActivityConfidence::High; break;
      }
      const auto time = ObserveNow();
      event.observed_at = time;
      Publish(receive, std::move(event), time);
    }];
    return SensorResult<StopAcquisition>::Success([activity = activity_] { [activity stopActivityUpdates]; });
  }

  CMMotionManager* motion_;
  CMAltimeter* altitude_;
  CMPedometer* pedometer_;
  CMMotionActivityManager* activity_;
  NSOperationQueue* queue_;
  std::shared_ptr<ReceiverSet> fused_ = std::make_shared<ReceiverSet>();
  std::shared_ptr<ReceiverSet> relative_ = std::make_shared<ReceiverSet>();
  std::optional<CMAttitudeReferenceFrame> frame_;
};

} // namespace

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime&) {
  return std::make_shared<IosBackend>();
}

} // namespace huxerui::sensors::detail
