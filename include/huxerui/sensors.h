#pragma once

/// @file
/// @brief Typed device sensor readings, capability snapshots, and application-owned subscriptions.
///
/// Include <huxerui/sensors.h> and link HuxerUI::Sensors, or import Sensors. Register Install() as an application
/// hook before calling UseSensors(). Query and subscribe from the application thread outside composition.
/// Applications own any required platform declarations and authorization flow. Registering the library does not
/// start a sensor or request access.

#include <any>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include <huxerui/app.h>
#include <huxerui/data.h>

namespace huxerui::sensors {

/// @brief Identifies a sensor capability independently of the current platform or source selection.
enum class SensorKind {
  /// Device-frame acceleration in metres per second squared, including the gravitational response.
  Accelerometer,
  /// Device-frame angular velocity in radians per second.
  Gyroscope,
  /// Gravity contribution to the acceleration reading in metres per second squared.
  Gravity,
  /// Acceleration excluding gravity in metres per second squared.
  LinearAcceleration,
  /// Device-frame magnetic field in microteslas.
  MagneticField,
  /// Device-to-reference rotation expressed as a normalized quaternion.
  Attitude,
  /// Clockwise heading in degrees relative to the selected north reference.
  Heading,
  /// Ambient pressure in pascals.
  Pressure,
  /// Height change in metres from the source's acquisition baseline.
  RelativeAltitude,
  /// Height above sea level in metres.
  AbsoluteAltitude,
  /// Ambient light in lux.
  Illuminance,
  /// Surrounding air temperature in degrees Celsius.
  AmbientTemperature,
  /// Relative humidity as a percentage.
  RelativeHumidity,
  /// Near or far state with an optional physical distance.
  Proximity,
  /// Angle between two parts of the device in degrees.
  HingeAngle,
  /// Platform-reported presence state.
  HumanPresence,
  /// Cumulative steps relative to a reported acquisition baseline.
  StepCount,
  /// The platform detected an individual step.
  StepDetected,
  /// The platform reported a change to its activity classification.
  MotionActivity,
  /// The platform detected movement that may indicate a change of location.
  SignificantMotion,
  /// The platform detected a transition from stillness to motion.
  MotionDetected,
  /// The platform detected a transition to stillness.
  StationaryDetected,
};

/// @brief Delivery modes listed by a capability snapshot.
enum class SensorMode {
  Latest, ///< The most recent periodic sample or on-change state.
  Batches, ///< Ordered periodic samples delivered in bounded batches.
  Events, ///< Ordered discrete events, including loss information.
  OneShot, ///< A single trigger that completes the subscription.
  Historical, ///< An explicit query for data the platform has already recorded.
};

/// @brief Support and current hardware availability of the selected source.
enum class SensorAvailability {
  Available, ///< The platform reports an available source.
  Unavailable, ///< The backend supports the source, but the device cannot currently supply it.
  Unknown, ///< The backend cannot determine availability without acquiring the source.
  UnsupportedPlatform, ///< This platform has no sensor backend.
  UnsupportedSensor, ///< This backend does not implement the requested kind.
  UnsupportedConfiguration, ///< This backend does not implement the requested source selection.
};

/// @brief Current authorization, independent of source availability.
enum class SensorAccess {
  NotRequired, ///< The operation has no runtime authorization requirement.
  NotDetermined, ///< The user has not made an authorization decision.
  Granted, ///< The platform reports current access.
  Denied, ///< The user or a platform setting has denied access.
  Restricted, ///< Platform policy restricts access.
  Unknown, ///< The backend cannot determine authorization.
};

/// @brief A snapshot of the selected source before acquisition.
struct SensorCapabilities {
  /// Support and availability. Check access separately before presenting an authorization action.
  SensorAvailability availability = SensorAvailability::Unknown;
  /// The authorization state observed during the query.
  SensorAccess access = SensorAccess::Unknown;
  /// Fastest sampling period reported by the platform, where known.
  std::optional<std::chrono::nanoseconds> minimum_sample_period;
  /// Backend delivery modes for this selection. Unsupported sources have an empty list.
  std::vector<SensorMode> modes;
};

/// @brief A time on a monotonic clock identified within the application service.
///
/// Compare ticks only when both values belong to the same live service and have the same clock domain. Acquisition
/// timestamps are preserved from the source. Fields named observed_at instead record when the adapter saw an update.
struct SampleTime {
  /// Elapsed time from the clock's origin.
  std::chrono::nanoseconds ticks{};
  /// Opaque identifier for the clock.
  std::uint32_t clock_domain = 0;
};

/// @brief Device-frame acceleration in metres per second squared, including the gravitational response.
struct AccelerometerSample {
  /// Components along the device's right, up, and outward axes.
  double x = 0, y = 0, z = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Device-frame angular velocity in radians per second.
struct GyroscopeSample {
  /// Components along the device's right, up, and outward axes.
  double x = 0, y = 0, z = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Gravity contribution to the acceleration reading in metres per second squared.
struct GravitySample {
  /// Components along the device's right, up, and outward axes.
  double x = 0, y = 0, z = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Acceleration excluding gravity in metres per second squared.
struct LinearAccelerationSample {
  /// Components along the device's right, up, and outward axes.
  double x = 0, y = 0, z = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Requested or reported calibration of a magnetic field reading.
enum class MagneticFieldCalibration {
  PlatformDefault, ///< Use the source selected by the backend.
  Calibrated, ///< Request a platform-calibrated field.
  Uncalibrated, ///< Request a field before platform bias correction.
};

/// @brief Selects the magnetic field source by calibration.
struct MagneticFieldSourceOptions {
  /// Calibration requested of the backend.
  MagneticFieldCalibration calibration = MagneticFieldCalibration::PlatformDefault;
};

/// @brief Confidence reported by a platform magnetic field sensor.
enum class MagneticFieldAccuracy { Unreliable, Low, Medium, High };

/// @brief Device-frame magnetic field in microteslas.
struct MagneticFieldSample {
  /// Components along the device's right, up, and outward axes.
  double x = 0, y = 0, z = 0;
  /// Source measurement time.
  SampleTime timestamp;
  /// Calibration applied by the platform. An empty value means it was not reported.
  std::optional<MagneticFieldCalibration> calibration;
  /// Sensor accuracy, when supplied by the platform.
  std::optional<MagneticFieldAccuracy> accuracy;
};

/// @brief Reference frame requested for an attitude reading.
enum class AttitudeFrame {
  GravityAligned, ///< Vertical is up, with an initial yaw chosen by the platform.
  MagneticNorth, ///< The axes point east, magnetic north, and up.
};

/// @brief Selects the frame used to express device attitude.
struct AttitudeSourceOptions {
  /// The reference frame to apply during both capability lookup and acquisition.
  AttitudeFrame frame = AttitudeFrame::GravityAligned;
};

/// @brief Normalized quaternion that maps device-frame vectors into the selected reference frame.
struct AttitudeSample {
  /// Quaternion components in x, y, z, w order.
  double x = 0, y = 0, z = 0, w = 1;
  /// The reference in which the quaternion is expressed.
  AttitudeFrame frame = AttitudeFrame::GravityAligned;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief North reference requested for a heading reading.
enum class HeadingReference { MagneticNorth, TrueNorth };

/// @brief Selects the north reference for a heading source.
struct HeadingSourceOptions {
  /// True north can require additional platform support and authorization.
  HeadingReference reference = HeadingReference::MagneticNorth;
};

/// @brief Clockwise angle from the requested north reference.
struct HeadingSample {
  /// Angle in the range [0, 360) degrees.
  double degrees = 0;
  /// Whether the heading is measured from magnetic or true north.
  HeadingReference reference = HeadingReference::MagneticNorth;
  /// Platform-reported angular uncertainty in degrees, when available.
  std::optional<double> accuracy_degrees;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Ambient pressure in pascals.
struct PressureSample {
  /// Measured value in the unit named by the field.
  double pascals = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Height change in metres from the source's acquisition baseline.
struct RelativeAltitudeSample {
  /// Height change in metres from the current acquisition baseline.
  double metres = 0;
  /// Changes when the platform establishes a new relative-altitude baseline.
  std::uint64_t baseline = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Height above sea level in metres.
struct AbsoluteAltitudeSample {
  /// Measured value in the unit named by the field.
  double metres = 0;
  /// Estimated uncertainty in metres, when supplied by the platform.
  std::optional<double> accuracy_metres;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Ambient light in lux.
struct IlluminanceSample {
  /// Measured value in the unit named by the field.
  double lux = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Surrounding air temperature in degrees Celsius.
struct AmbientTemperatureSample {
  /// Measured value in the unit named by the field.
  double celsius = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Relative humidity as a percentage.
struct RelativeHumiditySample {
  /// Measured value in the unit named by the field.
  double percent = 0;
  /// Source measurement time.
  SampleTime timestamp;
};

/// @brief Near/far state and any physical distance supplied by the platform.
struct ProximitySample {
  /// True when the platform reports that an object is near.
  bool near = false;
  /// Estimated distance in metres. Binary sensors leave this empty.
  std::optional<double> distance_metres;
  /// Time the platform adapter observed the state.
  SampleTime observed_at;
};

/// @brief Angle of the default hinge reported by the platform.
struct HingeAngleSample {
  /// Measured angle in degrees from the platform hinge's zero position.
  double degrees = 0;
  /// Time the platform adapter observed the state.
  SampleTime observed_at;
};

/// @brief Human presence classification supplied by a platform sensor.
enum class HumanPresenceState { Unknown, Absent, Present };

/// @brief Latest human presence state.
struct HumanPresenceSample {
  /// The platform classification. Unknown is a reported state.
  HumanPresenceState state = HumanPresenceState::Unknown;
  /// Time the platform adapter observed the state.
  SampleTime observed_at;
};

/// @brief Step count since the source established its current baseline.
struct StepCountSample {
  /// Cumulative steps since the first reading in this baseline.
  std::uint64_t steps = 0;
  /// Changes when the acquisition restarts or the reported counter resets.
  std::uint64_t baseline = 0;
  /// Time the platform adapter observed the count.
  SampleTime observed_at;
};

/// @brief The platform detected an individual step.
struct StepDetectedEvent {
  /// Source event time, when the platform supplies a measurement timestamp.
  std::optional<SampleTime> measured_at;
  /// Time the platform adapter observed the event.
  SampleTime observed_at;
};

/// @brief A classification provided by the platform's activity detector.
enum class MotionActivityKind { Stationary, Walking, Running, Cycling, Automotive, Other };

/// @brief Platform confidence in the activity classification.
enum class ActivityConfidence { Low, Medium, High };

/// @brief Current activity labels, which may overlap.
struct MotionActivityEvent {
  /// The set of labels reported together. Empty means the classifier reported no known activity.
  std::vector<MotionActivityKind> activities;
  /// Confidence, when supplied by the platform.
  std::optional<ActivityConfidence> confidence;
  /// Time the platform adapter observed the classification.
  SampleTime observed_at;
};

/// @brief The platform detected movement that may indicate a change of location.
struct SignificantMotionEvent {
  /// Source event time, when the platform supplies a measurement timestamp.
  std::optional<SampleTime> measured_at;
  /// Time the platform adapter observed the event.
  SampleTime observed_at;
};

/// @brief The platform detected a transition from stillness to motion.
struct MotionDetectedEvent {
  /// Source event time, when the platform supplies a measurement timestamp.
  std::optional<SampleTime> measured_at;
  /// Time the platform adapter observed the event.
  SampleTime observed_at;
};

/// @brief The platform detected a transition to stillness.
struct StationaryDetectedEvent {
  /// Source event time, when the platform supplies a measurement timestamp.
  std::optional<SampleTime> measured_at;
  /// Time the platform adapter observed the event.
  SampleTime observed_at;
};

namespace detail {

enum class Reporting { Periodic, OnChange, Event, Trigger };

template <class Value, Reporting Mode, class Options = std::monostate>
struct SensorTraitsFor {
  using Reading = Value;
  using SourceOptions = Options;
  static constexpr Reporting reporting = Mode;
};

template <SensorKind Kind> struct SensorTraits;

template <> struct SensorTraits<SensorKind::Accelerometer>
    : SensorTraitsFor<AccelerometerSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::Gyroscope>
    : SensorTraitsFor<GyroscopeSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::Gravity>
    : SensorTraitsFor<GravitySample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::LinearAcceleration>
    : SensorTraitsFor<LinearAccelerationSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::MagneticField>
    : SensorTraitsFor<MagneticFieldSample, Reporting::Periodic, MagneticFieldSourceOptions> {};
template <> struct SensorTraits<SensorKind::Attitude>
    : SensorTraitsFor<AttitudeSample, Reporting::Periodic, AttitudeSourceOptions> {};
template <> struct SensorTraits<SensorKind::Heading>
    : SensorTraitsFor<HeadingSample, Reporting::Periodic, HeadingSourceOptions> {};
template <> struct SensorTraits<SensorKind::Pressure>
    : SensorTraitsFor<PressureSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::RelativeAltitude>
    : SensorTraitsFor<RelativeAltitudeSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::AbsoluteAltitude>
    : SensorTraitsFor<AbsoluteAltitudeSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::Illuminance>
    : SensorTraitsFor<IlluminanceSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::AmbientTemperature>
    : SensorTraitsFor<AmbientTemperatureSample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::RelativeHumidity>
    : SensorTraitsFor<RelativeHumiditySample, Reporting::Periodic> {};
template <> struct SensorTraits<SensorKind::Proximity>
    : SensorTraitsFor<ProximitySample, Reporting::OnChange> {};
template <> struct SensorTraits<SensorKind::HingeAngle>
    : SensorTraitsFor<HingeAngleSample, Reporting::OnChange> {};
template <> struct SensorTraits<SensorKind::HumanPresence>
    : SensorTraitsFor<HumanPresenceSample, Reporting::OnChange> {};
template <> struct SensorTraits<SensorKind::StepCount>
    : SensorTraitsFor<StepCountSample, Reporting::OnChange> {};
template <> struct SensorTraits<SensorKind::StepDetected>
    : SensorTraitsFor<StepDetectedEvent, Reporting::Event> {};
template <> struct SensorTraits<SensorKind::MotionActivity>
    : SensorTraitsFor<MotionActivityEvent, Reporting::Event> {};
template <> struct SensorTraits<SensorKind::SignificantMotion>
    : SensorTraitsFor<SignificantMotionEvent, Reporting::Trigger> {};
template <> struct SensorTraits<SensorKind::MotionDetected>
    : SensorTraitsFor<MotionDetectedEvent, Reporting::Trigger> {};
template <> struct SensorTraits<SensorKind::StationaryDetected>
    : SensorTraitsFor<StationaryDetectedEvent, Reporting::Trigger> {};

template <SensorKind Kind> concept PeriodicSensor = SensorTraits<Kind>::reporting == Reporting::Periodic;
template <SensorKind Kind> concept OnChangeSensor = SensorTraits<Kind>::reporting == Reporting::OnChange;
template <SensorKind Kind> concept EventSensor = SensorTraits<Kind>::reporting == Reporting::Event;
template <SensorKind Kind> concept TriggerSensor = SensorTraits<Kind>::reporting == Reporting::Trigger;

} // namespace detail

/// @brief A strongly typed sensor kind and its source selection.
///
/// Use a named constant such as Accelerometer to select the default source. With() preserves the reading type
/// while selecting platform capabilities such as an attitude reference frame.
template <SensorKind Kind>
class SensorKey {
public:
  /// Reading delivered through subscriptions to this key.
  using Reading = typename detail::SensorTraits<Kind>::Reading;
  /// Options used to select the source, or an empty type if there is no selection.
  using SourceOptions = typename detail::SensorTraits<Kind>::SourceOptions;

  /// Kind used in dynamic capability queries and diagnostics.
  static constexpr SensorKind kind = Kind;

  /// Selects the default source for this kind.
  constexpr SensorKey() = default;

  /// @brief Copies the key with the selected source options.
  /// @param options Source options to use in subsequent queries and subscriptions.
  constexpr SensorKey With(SourceOptions options) const
    requires (!std::is_same_v<SourceOptions, std::monostate>)
  {
    SensorKey selected;
    selected.options_ = options;
    return selected;
  }

private:
  int Selection() const noexcept {
    if constexpr (Kind == SensorKind::Attitude) return static_cast<int>(options_.frame);
    else if constexpr (Kind == SensorKind::Heading) return static_cast<int>(options_.reference);
    else if constexpr (Kind == SensorKind::MagneticField) return static_cast<int>(options_.calibration);
    else return 0;
  }

  SourceOptions options_{};
  friend class Sensors;
};

/// Device-frame acceleration in metres per second squared, including the gravitational response.
inline constexpr SensorKey<SensorKind::Accelerometer> Accelerometer{};
/// Device-frame angular velocity in radians per second.
inline constexpr SensorKey<SensorKind::Gyroscope> Gyroscope{};
/// Gravity contribution to the acceleration reading in metres per second squared.
inline constexpr SensorKey<SensorKind::Gravity> Gravity{};
/// Acceleration excluding gravity in metres per second squared.
inline constexpr SensorKey<SensorKind::LinearAcceleration> LinearAcceleration{};
/// Device-frame magnetic field in microteslas.
inline constexpr SensorKey<SensorKind::MagneticField> MagneticField{};
/// Device-to-reference rotation expressed as a normalized quaternion.
inline constexpr SensorKey<SensorKind::Attitude> Attitude{};
/// Clockwise heading in degrees relative to the selected north reference.
inline constexpr SensorKey<SensorKind::Heading> Heading{};
/// Ambient pressure in pascals.
inline constexpr SensorKey<SensorKind::Pressure> Pressure{};
/// Height change in metres from the source's acquisition baseline.
inline constexpr SensorKey<SensorKind::RelativeAltitude> RelativeAltitude{};
/// Height above sea level in metres.
inline constexpr SensorKey<SensorKind::AbsoluteAltitude> AbsoluteAltitude{};
/// Ambient light in lux.
inline constexpr SensorKey<SensorKind::Illuminance> Illuminance{};
/// Surrounding air temperature in degrees Celsius.
inline constexpr SensorKey<SensorKind::AmbientTemperature> AmbientTemperature{};
/// Relative humidity as a percentage.
inline constexpr SensorKey<SensorKind::RelativeHumidity> RelativeHumidity{};
/// Near or far state with an optional physical distance.
inline constexpr SensorKey<SensorKind::Proximity> Proximity{};
/// Angle between two parts of the device in degrees.
inline constexpr SensorKey<SensorKind::HingeAngle> HingeAngle{};
/// Platform-reported presence state.
inline constexpr SensorKey<SensorKind::HumanPresence> HumanPresence{};
/// Cumulative steps relative to a reported acquisition baseline.
inline constexpr SensorKey<SensorKind::StepCount> StepCount{};
/// The platform detected an individual step.
inline constexpr SensorKey<SensorKind::StepDetected> StepDetected{};
/// The platform reported a change to its activity classification.
inline constexpr SensorKey<SensorKind::MotionActivity> MotionActivity{};
/// The platform detected movement that may indicate a change of location.
inline constexpr SensorKey<SensorKind::SignificantMotion> SignificantMotion{};
/// The platform detected a transition from stillness to motion.
inline constexpr SensorKey<SensorKind::MotionDetected> MotionDetected{};
/// The platform detected a transition to stillness.
inline constexpr SensorKey<SensorKind::StationaryDetected> StationaryDetected{};

/// @brief Requested sampling and delivery cadence for a periodic stream.
struct SamplingOptions {
  /// Target frequency in hertz. Valid values range from 1 to 100.
  int rate_hz = 30;
};

/// @brief Bounded delivery of periodic samples.
struct BatchOptions {
  /// Sampling cadence requested of the source and used to pace this subscription.
  SamplingOptions sampling;
  /// Largest number of readings in one callback.
  std::size_t max_samples = 32;
  /// Largest number of readings the subscription can retain, from max_samples through 4096.
  std::size_t capacity = 256;
  /// Maximum batching wait on the application scheduler, from zero through one minute.
  std::chrono::milliseconds max_latency{50};
};

/// @brief Bounded delivery of discrete events.
struct EventOptions {
  /// Largest number of events retained while delivery is pending, from 1 through 4096.
  std::size_t capacity = 64;
};

/// @brief Loss or discontinuity before the next group of readings.
struct SensorGap {
  /// Number discarded by the library. Empty indicates an unknown quantity.
  std::optional<std::size_t> dropped;
  /// The source restarted, changed its clock domain, or paused in the background.
  bool discontinuity = false;
};

/// @brief A delivered group owns its readings and any loss information.
template <class Reading>
struct SensorBatch {
  /// Readings in source order, with gaps described separately.
  std::vector<Reading> readings;
  /// A pending loss or discontinuity before these readings.
  std::optional<SensorGap> gap;
};

/// @brief An interval on the system calendar for querying historical measurements.
struct HistoryInterval {
  /// Inclusive beginning of the requested interval.
  std::chrono::system_clock::time_point start;
  /// End of the requested interval, later than start.
  std::chrono::system_clock::time_point end;
};

/// @brief Step count for an interval returned by the platform.
struct StepCountInterval {
  /// Time range described by the returned count.
  HistoryInterval interval;
  /// Step count in that interval.
  std::uint64_t steps = 0;
};

/// @brief Stable categories for failed queries, admission, or acquisition.
enum class SensorErrorCode {
  InvalidArgument, ///< The key, options, callback, or query interval is invalid.
  Closed, ///< The application service has shut down.
  QueryFailed, ///< A capability query failed.
  UnsupportedPlatform, ///< No backend implements sensors on this platform.
  UnsupportedSensor, ///< The backend does not implement this sensor kind.
  UnsupportedConfiguration, ///< The backend does not implement this source selection.
  UnsupportedMode, ///< The configured source does not implement the requested delivery mode.
  Unavailable, ///< The required hardware or device-specific source is missing or temporarily unavailable.
  PermissionRequired, ///< The application must obtain authorization before acquiring the source.
  PermissionDenied, ///< Access has been denied or restricted.
  ConfigurationMissing, ///< A required application setting, declaration, or usage description is missing.
  ConfigurationConflict, ///< An active platform stream uses an incompatible source configuration.
  StartFailed, ///< The platform failed to start acquisition.
  ReadFailed, ///< The platform failed while acquiring readings or providing a query result.
};

/// @brief Category and diagnostic for an operation failure.
struct SensorError {
  /// Stable category for application logic.
  SensorErrorCode code;
  /// Diagnostic text for logs.
  std::string message;
};

/// @brief An owned value or a SensorError.
template <class T> using SensorResult = huxerui::Result<T, SensorError>;

/// @brief Receives a value or one terminal acquisition error on the application thread.
template <class Reading> using SensorCallback = std::function<void(SensorResult<Reading>)>;

namespace detail {

class Service;

struct Delivery {
  std::any reading;
  std::vector<std::any> batch;
  std::optional<SensorGap> gap;
};

using DeliveryCallback = SensorCallback<Delivery>;

} // namespace detail

/// @brief Move-only ownership of an admitted subscription.
///
/// Handle operations and destruction belong to the application's thread. Stopping a subscription invalidates even
/// callbacks that have been enqueued. A terminal error, a completed trigger, or runtime shutdown retires the subscription.
class Subscription {
public:
  /// An empty handle, useful in a model that can start and stop repeatedly.
  Subscription() = default;
  /// Stops the subscription if it is still active.
  ~Subscription();
  /// Transfers ownership of delivery.
  Subscription(Subscription&& other) noexcept;
  /// Stops any previously owned subscription and transfers delivery.
  Subscription& operator=(Subscription&& other) noexcept;
  Subscription(const Subscription&) = delete;
  Subscription& operator=(const Subscription&) = delete;

  /// Stops delivery immediately. Repeated calls and empty handles are safe.
  void Stop() noexcept;

private:
  Subscription(std::weak_ptr<detail::Service> service, std::uint64_t id);

  std::weak_ptr<detail::Service> service_;
  std::uint64_t id_ = 0;
  friend class detail::Service;
};

/// @brief Application sensor service held through a lightweight handle.
///
/// Failed admission returns synchronously for invalid options, unimplemented platform capabilities, and a closed
/// service. After admission, delivery always starts asynchronously. Hardware, permission, host configuration, and
/// acquisition failures are delivered once through the callback even when already known on admission.
class Sensors {
public:
  /// @brief Queries the source selected by a typed key without sampling or prompting.
  /// @param key Sensor key, including any selection made with SensorKey::With().
  template <SensorKind Kind>
  SensorResult<SensorCapabilities> GetCapabilities(SensorKey<Kind> key) const {
    return Query(Kind, key.Selection());
  }

  /// @brief Queries the default selection for a kind without acquiring it.
  /// @param kind A catalog kind, for example one chosen by a diagnostic view.
  /// @return Capability and access snapshot, or a failed query. Unsupported sources are snapshot values.
  SensorResult<SensorCapabilities> GetCapabilities(SensorKind kind) const;

  /// @brief Subscribes to the latest periodic reading at a requested cadence.
  /// @param key Typed key for a periodic source.
  /// @param on_sample Receives a reading or one terminal error on the application thread.
  /// @param options Requested sampling and delivery cadence.
  template <SensorKind Kind>
    requires detail::PeriodicSensor<Kind>
  SensorResult<Subscription> Subscribe(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<typename SensorKey<Kind>::Reading>> on_sample,
      SamplingOptions options = {}) const {
    return Start(Kind, key.Selection(), SensorMode::Latest, options.rate_hz, {},
                 EraseReading(std::move(on_sample)));
  }

  /// @brief Subscribes to the latest state of an on-change source.
  /// @param key Typed key for an on-change source.
  /// @param on_change Receives the initial state when available, changes, or a terminal error.
  template <SensorKind Kind>
    requires detail::OnChangeSensor<Kind>
  SensorResult<Subscription> Subscribe(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<typename SensorKey<Kind>::Reading>> on_change) const {
    return Start(Kind, key.Selection(), SensorMode::Latest, 0, {}, EraseReading(std::move(on_change)));
  }

  /// @brief Subscribes to ordered periodic readings with bounded buffering.
  /// @param key Typed key for a periodic source whose capabilities include Batches.
  /// @param on_batch Receives a group of readings, loss information, or a terminal error.
  /// @param options Cadence, capacity, and batching limits.
  template <SensorKind Kind>
    requires detail::PeriodicSensor<Kind>
  SensorResult<Subscription> SubscribeBatches(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<SensorBatch<typename SensorKey<Kind>::Reading>>> on_batch,
      BatchOptions options = {}) const {
    return Start(Kind, key.Selection(), SensorMode::Batches, options.sampling.rate_hz, options,
                 EraseBatch(std::move(on_batch)));
  }

  /// @brief Subscribes to ordered discrete events. Overflow is reported as a gap.
  /// @param key Typed key for an event source.
  /// @param on_events Receives groups of events or a terminal error.
  /// @param options Buffer limit while delivery is pending.
  template <SensorKind Kind>
    requires detail::EventSensor<Kind>
  SensorResult<Subscription> SubscribeEvents(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<SensorBatch<typename SensorKey<Kind>::Reading>>> on_events,
      EventOptions options = {}) const {
    const BatchOptions limits{.max_samples = options.capacity, .capacity = options.capacity, .max_latency = {}};
    return Start(Kind, key.Selection(), SensorMode::Events, 0, limits, EraseBatch(std::move(on_events)));
  }

  /// @brief Arms a trigger that delivers one event and completes.
  /// @param key Typed key for a one-shot source.
  /// @param on_trigger Receives the event or a terminal error. Call Watch() again to re-arm.
  template <SensorKind Kind>
    requires detail::TriggerSensor<Kind>
  SensorResult<Subscription> Watch(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<typename SensorKey<Kind>::Reading>> on_trigger) const {
    return Start(Kind, key.Selection(), SensorMode::OneShot, 0, {}, EraseReading(std::move(on_trigger)));
  }

  /// @brief Queries recorded step counts for a system time interval.
  /// @param key The step count key. Check its Historical capability before presenting the action.
  /// @param interval The requested range, with an end later than its start.
  /// @return Lazy task delivering a result on the application thread. Canceling suppresses completion.
  Task<SensorResult<StepCountInterval>> QueryHistory(SensorKey<SensorKind::StepCount> key,
                                                    HistoryInterval interval) const;

private:
  explicit Sensors(std::weak_ptr<detail::Service> service) : service_(std::move(service)) {}

  SensorResult<SensorCapabilities> Query(SensorKind kind, int selection) const;
  SensorResult<Subscription> Start(SensorKind kind, int selection, SensorMode mode, int rate_hz,
                                   BatchOptions limits, detail::DeliveryCallback callback) const;

  template <class Reading>
  static detail::DeliveryCallback EraseReading(SensorCallback<Reading> callback) {
    if (!callback) return {};
    return [callback = std::move(callback)](SensorResult<detail::Delivery> result) {
      if (result.Succeeded()) {
        callback(SensorResult<Reading>::Success(std::any_cast<Reading>(std::move(result.Value().reading))));
      } else {
        callback(SensorResult<Reading>::Failure(std::move(result).Error()));
      }
    };
  }

  template <class Reading>
  static detail::DeliveryCallback EraseBatch(SensorCallback<SensorBatch<Reading>> callback) {
    if (!callback) return {};
    return [callback = std::move(callback)](SensorResult<detail::Delivery> result) {
      if (result.Succeeded()) {
        auto& delivery = result.Value();
        SensorBatch<Reading> batch{.gap = delivery.gap};
        batch.readings.reserve(delivery.batch.size());
        for (auto& reading : delivery.batch) batch.readings.push_back(std::any_cast<Reading>(std::move(reading)));
        callback(SensorResult<SensorBatch<Reading>>::Success(std::move(batch)));
      } else {
        callback(SensorResult<SensorBatch<Reading>>::Failure(std::move(result).Error()));
      }
    };
  }

  std::weak_ptr<detail::Service> service_;
  friend Sensors UseSensors();
};

/// @brief Retrieves the current application's sensor handle, including during composition.
/// @return A handle whose operations report Closed after runtime shutdown.
Sensors UseSensors();

/// @brief Installs the application sensor service and the current platform's module factory.
/// @param context The application hook context. Include Install in application_hooks once.
void Install(ApplicationContext& context);

} // namespace huxerui::sensors
