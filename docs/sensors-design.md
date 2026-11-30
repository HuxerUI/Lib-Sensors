# Lib-Sensors Design

Lib-Sensors is an opt-in HuxerUI library for device motion, orientation, environmental measurements, device state, and activity signals. The catalog covers 22 application-facing capabilities. Each capability has its own sources, delivery modes, and runtime availability. The initial Android and iOS/iPadOS milestone in issue #185 qualifies two of those capabilities, accelerometer and gyroscope. [HuxerUI issue #185](https://github.com/HuxerUI/HuxerUI/issues/185)

## Sensor catalog

The catalog defines application-facing capabilities. A kind can represent a physical sensor, a platform-fused reading, an on-change state, or a trigger. The platform APIs below are candidates that must pass the same semantic and hardware tests before shipping. A dash means the design has no eligible source identified for that target. A named API or driver is evidence of a possible integration. A runtime capability query establishes whether the application can use it.

### Inertial motion, attitude, and heading

| Kind | Reading and units | Android | iOS/iPadOS | Other target candidates |
| --- | --- | --- | --- | --- |
| `Accelerometer` | Device-frame acceleration in `m/s²`, including its gravitational response. | `TYPE_ACCELEROMETER` | Raw `CMAccelerometerData` | Windows Accelerometer, Linux IIO, Web Accelerometer |
| `Gyroscope` | Device-frame angular velocity in `rad/s`. | `TYPE_GYROSCOPE` | Raw `CMGyroData` | Windows Gyrometer, Linux IIO, Web Gyroscope |
| `Gravity` | Device-frame gravity contribution in `m/s²`. | `TYPE_GRAVITY` | `CMDeviceMotion.gravity`, with sign and unit normalization | Windows `AccelerometerReadingType::Gravity`, Web GravitySensor |
| `LinearAcceleration` | Device-frame acceleration excluding gravity, in `m/s²`. | `TYPE_LINEAR_ACCELERATION` | `CMDeviceMotion.userAcceleration`, with unit and axis normalization | Windows `AccelerometerReadingType::Linear`, Web LinearAccelerationSensor |
| `MagneticField` | Device-frame magnetic field in `µT`, with calibration status and accuracy where reported. | `TYPE_MAGNETIC_FIELD` and explicit uncalibrated streams | Raw `CMMagnetometerData` or calibrated `CMDeviceMotion.magneticField` | Windows Magnetometer, Linux IIO, Web Magnetometer |
| `Attitude` | Normalized device-to-reference quaternion in `x, y, z, w` order. | Game, standard, or geomagnetic rotation vector, according to the requested frame and source | `CMAttitude` from device motion with a matching reference frame | Windows OrientationSensor, Web AbsoluteOrientationSensor and RelativeOrientationSensor |
| `Heading` | Clockwise angle in `[0°, 360°)`, referenced to magnetic or true north, with accuracy if supplied. | Magnetic-aligned orientation where qualified, or `TYPE_HEADING` for true north | Core Location `CLHeading` | Windows Compass |

Define `Gravity` as the contribution included in the public acceleration reading. For a common estimate, acceleration is approximately linear acceleration plus gravity. A gravity-aligned relative attitude frame has +Z up and a platform-chosen yaw. A magnetic attitude frame has +X east, +Y magnetic north, and +Z up. Normalize the quaternion from each source so it maps a device-frame vector into that reference frame. Advertise actual frame support and calibration status. A source change that resets the heading reference reports a discontinuity where the delivery mode supports one. True and magnetic heading are separately requestable. Any location permission needed for true heading belongs to the host's authorization flow. [Android motion sensors](https://developer.android.com/develop/sensors-and-location/sensors/sensors_motion) · [Android position sensors](https://developer.android.com/develop/sensors-and-location/sensors/sensors_position) · [Android SensorEvent](https://developer.android.com/reference/android/hardware/SensorEvent) · [Apple device motion](https://developer.apple.com/documentation/coremotion/getting-processed-device-motion-data) · [Apple magnetic field](https://developer.apple.com/documentation/coremotion/cmmagnetometerdata/magneticfield) · [Apple CLHeading](https://developer.apple.com/documentation/corelocation/clheading) · [Windows sensors](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors) · [Web accelerometer family](https://www.w3.org/TR/accelerometer/) · [Web orientation sensors](https://www.w3.org/TR/orientation-sensor/)

### Environment and device state

| Kind | Reading and units | Android | iOS/iPadOS | Other target candidates |
| --- | --- | --- | --- | --- |
| `Pressure` | Ambient pressure in pascals. Convert Android hectopascals and Apple kilopascals. | `TYPE_PRESSURE` | `CMAltitudeData.pressure` | Windows Barometer, Linux IIO |
| `RelativeAltitude` | Height change in metres relative to the baseline established by the source. | — | `CMAltimeter` relative altitude | Windows Altimeter |
| `AbsoluteAltitude` | Height in metres above sea level, with a source-reported accuracy estimate when available. | — | `CMAltimeter` absolute altitude on supported devices | — |
| `Illuminance` | Ambient visible light level in lux. | `TYPE_LIGHT` | — | Windows LightSensor, Linux Sensor Proxy or IIO, Web AmbientLightSensor |
| `AmbientTemperature` | Surrounding air temperature in degrees Celsius. | `TYPE_AMBIENT_TEMPERATURE` | — | Linux IIO with a verified ambient channel |
| `RelativeHumidity` | Relative humidity in percent, from 0 to 100. | `TYPE_RELATIVE_HUMIDITY` | — | Linux IIO with a verified humidity channel |
| `Proximity` | Near or far state. Include distance in metres only when the source reports meaningful physical distance. | `TYPE_PROXIMITY`, often binary | `UIDevice.proximityState` | Windows ProximitySensor, Linux Sensor Proxy |
| `HingeAngle` | Angle between device parts, in degrees. Publish the zero point and range of the chosen hinge. | `TYPE_HINGE_ANGLE` | — | Windows HingeAngleSensor |
| `HumanPresence` | Present, absent, or unknown, as reported by the source. | — | — | Windows HumanPresenceSensor, subject to its access policy |

A new relative-altitude baseline is observable. A pressure reading alone does not establish an absolute altitude, and a component temperature cannot stand in for ambient air temperature. Proximity, hinge angle, and human presence are on-change signals. For providers with an initial state, deliver it after subscription. iOS proximity monitoring changes application-wide state, so acquire and release it explicitly and preserve a monitoring state owned by the host. Apple's SensorKit ambient-light API requires a research entitlement and is a separate integration. [Android environment sensors](https://developer.android.com/develop/sensors-and-location/sensors/sensors_environment) · [Android proximity and hinge readings](https://developer.android.com/reference/android/hardware/SensorEvent) · [Apple CMAltimeter](https://developer.apple.com/documentation/coremotion/cmaltimeter) · [Apple proximity monitoring](https://developer.apple.com/documentation/uikit/uidevice/isproximitymonitoringenabled) · [Apple SensorKit entitlement](https://developer.apple.com/documentation/bundleresources/entitlements/com.apple.developer.sensorkit.reader.allow) · [Windows sensors](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors) · [Linux IIO ABI](https://www.kernel.org/doc/Documentation/ABI/testing/sysfs-bus-iio) · [Linux Sensor Proxy](https://hadess.pages.freedesktop.org/iio-sensor-proxy/gdbus-net.hadess.SensorProxy.html) · [Web Ambient Light Sensor](https://www.w3.org/TR/ambient-light/)

### Activity and triggers

| Kind | Reading or event | Android | iOS/iPadOS | Other target candidates |
| --- | --- | --- | --- | --- |
| `StepCount` | Session-relative cumulative step count with an explicit baseline identity. Historical interval counts have their own query. | `TYPE_STEP_COUNTER` | `CMPedometer` updates and supported historical intervals | Windows Pedometer |
| `StepDetected` | One event per step detected by the platform. | `TYPE_STEP_DETECTOR` | — | — |
| `MotionActivity` | Platform-reported activity classifications such as stationary, walking, running, cycling, or in a vehicle. Preserve concurrent labels and confidence when supplied. | Optional Play services activity transitions. Qualify the transition semantics separately. | `CMMotionActivityManager` | Windows ActivitySensor |
| `SignificantMotion` | One-shot trigger for movement that may indicate a change in location. | `TYPE_SIGNIFICANT_MOTION` | — | — |
| `MotionDetected` | One-shot transition from stillness to motion. | `TYPE_MOTION_DETECT` on hardware with the required reporting mode | — | — |
| `StationaryDetected` | One-shot transition to stillness. | `TYPE_STATIONARY_DETECT` on hardware with the required reporting mode | — | — |

Start each live step-count baseline at the first observed value. Change its identity after a reset or a new acquisition session so a consumer can identify the discontinuity even when it receives only the latest value. Per-step events require timing from the platform for each detected step. An activity classifier can expose an unknown state and can deliver a transition without supplying the current state. Live counts use latest-value delivery. Step and activity changes use ordered event delivery. Trigger subscriptions complete after one event and require a new subscription to re-arm. [Android motion sensors](https://developer.android.com/develop/sensors-and-location/sensors/sensors_motion) · [Android Sensor types](https://developer.android.com/reference/android/hardware/Sensor) · [Android reporting modes](https://source.android.com/docs/core/interaction/sensors/report-modes) · [Android Activity Recognition Transition API](https://developer.android.com/develop/sensors-and-location/location/transitions) · [Apple CMPedometer](https://developer.apple.com/documentation/coremotion/cmpedometer) · [Apple CMMotionActivity](https://developer.apple.com/documentation/coremotion/cmmotionactivity) · [Windows sensors](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors)

### Specialized integration boundaries

| Capability | Integration design |
| --- | --- |
| Partial-axis and uncalibrated readings | Evaluate opt-in motion profiles with a valid-axis mask and optional bias estimate. Use a distinct profile contract for hardware that exposes only one or two axes. The default three-axis sample represents three measured axes. [Android SensorEvent profiles](https://developer.android.com/reference/android/hardware/SensorEvent) |
| Wearable and body sensors | Evaluate heart rate, heartbeat, off-body state, skin temperature, oxygen saturation, and ECG as health or wearable capabilities. Use the platform's health access and history model with an explicit per-reading permission and provenance contract. [Android sensor types](https://developer.android.com/reference/android/hardware/Sensor) · [Apple HealthKit](https://developer.apple.com/documentation/healthkit) |
| External instruments | Discover and connect devices through the transport library, such as Lib-Bluetooth. A sensor adapter owns the measurement format, device identity, units, and remote clock mapping before exposing a typed reading. |
| Spatial pose and platform interaction | Head tracking and six-degrees-of-freedom pose belong to the spatial session that defines their coordinate frames. Fold posture and display orientation belong to the window or device configuration, while Lib-Sensors can provide a measured hinge angle. |
| Location and media | Use the platform location provider for GNSS positions and raw satellite observations. Use Lib-Camera and Lib-AudioCapture for camera and microphone data. Their stream formats, permissions, and lifetimes follow those domains. |

## Public C++ contract

Register `huxerui::sensors::Install` in `AppOptions::application_hooks`. CMake consumers link `HuxerUI::Sensors` and include `<huxerui/sensors.h>`. mcpp consumers use `import Sensors;` from the module generated from the same public header. `UseSensors()` acquires a lightweight application handle during or outside composition. A missing installer follows HuxerUI's `UseService` error behavior.

### Typed sensor keys

Each catalog kind has one public `constexpr` key. Its `SensorKind` template argument fixes the reading type and the set of operations accepted by C++. The header defines that mapping once. A kind names the capability in tables and diagnostics. The typed key also carries any source selection. The declarations below omit the internal trait specializations and the reading definitions.

```cpp
namespace huxerui::sensors {

enum class SensorKind {
  Accelerometer,
  Gyroscope,
  Gravity,
  LinearAcceleration,
  MagneticField,
  Attitude,
  Heading,
  Pressure,
  RelativeAltitude,
  AbsoluteAltitude,
  Illuminance,
  AmbientTemperature,
  RelativeHumidity,
  Proximity,
  HingeAngle,
  HumanPresence,
  StepCount,
  StepDetected,
  MotionActivity,
  SignificantMotion,
  MotionDetected,
  StationaryDetected,
};

enum class AttitudeFrame { GravityAligned, MagneticNorth };
enum class HeadingReference { MagneticNorth, TrueNorth };
enum class MagneticFieldCalibration { PlatformDefault, Calibrated, Uncalibrated };

struct AttitudeSourceOptions {
  AttitudeFrame frame = AttitudeFrame::GravityAligned;
};

struct HeadingSourceOptions {
  HeadingReference reference = HeadingReference::MagneticNorth;
};

struct MagneticFieldSourceOptions {
  MagneticFieldCalibration calibration = MagneticFieldCalibration::PlatformDefault;
};

namespace detail {

template <SensorKind Kind> struct SensorTraits;

} // namespace detail

template <SensorKind Kind>
class SensorKey {
public:
  using Reading = typename detail::SensorTraits<Kind>::Reading;
  using SourceOptions = typename detail::SensorTraits<Kind>::SourceOptions;

  static constexpr SensorKind kind = Kind;

  constexpr SensorKey() = default;
  constexpr SensorKey With(SourceOptions options) const
    requires (!std::is_same_v<SourceOptions, std::monostate>)
  {
    SensorKey selected;
    selected.source_options_ = options;
    return selected;
  }

private:
  friend class Sensors;

  SourceOptions source_options_{};
};

inline constexpr SensorKey<SensorKind::Accelerometer> Accelerometer{};
inline constexpr SensorKey<SensorKind::Gyroscope> Gyroscope{};
inline constexpr SensorKey<SensorKind::Gravity> Gravity{};
inline constexpr SensorKey<SensorKind::LinearAcceleration> LinearAcceleration{};
inline constexpr SensorKey<SensorKind::MagneticField> MagneticField{};
inline constexpr SensorKey<SensorKind::Attitude> Attitude{};
inline constexpr SensorKey<SensorKind::Heading> Heading{};
inline constexpr SensorKey<SensorKind::Pressure> Pressure{};
inline constexpr SensorKey<SensorKind::RelativeAltitude> RelativeAltitude{};
inline constexpr SensorKey<SensorKind::AbsoluteAltitude> AbsoluteAltitude{};
inline constexpr SensorKey<SensorKind::Illuminance> Illuminance{};
inline constexpr SensorKey<SensorKind::AmbientTemperature> AmbientTemperature{};
inline constexpr SensorKey<SensorKind::RelativeHumidity> RelativeHumidity{};
inline constexpr SensorKey<SensorKind::Proximity> Proximity{};
inline constexpr SensorKey<SensorKind::HingeAngle> HingeAngle{};
inline constexpr SensorKey<SensorKind::HumanPresence> HumanPresence{};
inline constexpr SensorKey<SensorKind::StepCount> StepCount{};
inline constexpr SensorKey<SensorKind::StepDetected> StepDetected{};
inline constexpr SensorKey<SensorKind::MotionActivity> MotionActivity{};
inline constexpr SensorKey<SensorKind::SignificantMotion> SignificantMotion{};
inline constexpr SensorKey<SensorKind::MotionDetected> MotionDetected{};
inline constexpr SensorKey<SensorKind::StationaryDetected> StationaryDetected{};

} // namespace huxerui::sensors
```

`With()` returns a copy of the key with the selected source options. It is available for `Attitude`, `Heading`, and `MagneticField`, whose source selections are part of capability queries and stream matching. Keys with a single source configuration use an empty internal options type. Keep the key constant and the reading type stable as backends and delivery modes are added.

### Operations and reading types

| Operation | Typed keys | Delivered value |
| --- | --- | --- |
| `Subscribe(key, callback, sampling)` | `Accelerometer`, `Gyroscope`, `Gravity`, `LinearAcceleration`, `MagneticField`, `Attitude`, `Heading`, `Pressure`, `RelativeAltitude`, `AbsoluteAltitude`, `Illuminance`, `AmbientTemperature`, `RelativeHumidity` | Latest typed sample. `SamplingOptions` defaults to `30 Hz` and accepts `1–100 Hz` in the initial continuous API. |
| `Subscribe(key, callback)` | `Proximity`, `HingeAngle`, `HumanPresence`, `StepCount` | Latest typed state from the source's on-change updates. Deliver an initial state when available. |
| `SubscribeEvents(key, callback, options)` | `StepDetected`, `MotionActivity` | Ordered, bounded groups of typed events, with gaps reported when events are lost. |
| `Watch(key, callback)` | `SignificantMotion`, `MotionDetected`, `StationaryDetected` | One typed trigger event, after which the subscription is complete. |
| `SubscribeBatches(key, callback, options)` | Periodic keys whose selected source advertises `Batches` | Ordered batches of the key's sample type, with bounded size, latency, and gap reporting. |
| `QueryHistory(key, interval)` | `StepCount` when the backend advertises `Historical` | A cancellable task yielding the typed result for the interval and any reported coverage limits. |

Name each latest-value reading `<Kind>Sample` and each event or trigger `<Kind>Event`. Their fields and units follow the catalog. Batches and ordered events use `SensorBatch<Reading>`, which owns the readings and optional gap information. A periodic sample carries the source's `SampleTime timestamp`. An on-change reading or event can carry `observed_at` and, when supplied, a separate source measurement time. `ProximitySample`, for example, carries the near/far state, optional distance in metres, and observation time. The API rejects a callback for the wrong reading type or an operation outside the key's reporting contract at compile time. Platform support for operations allowed by the key is determined at runtime.

```cpp
namespace huxerui::sensors {

enum class SensorMode { Latest, Batches, Events, OneShot, Historical };

enum class SensorAvailability {
  Available,
  Unavailable,
  Unknown,
  UnsupportedPlatform,
  UnsupportedSensor,
  UnsupportedConfiguration,
};

enum class SensorAccess {
  NotRequired,
  NotDetermined,
  Granted,
  Denied,
  Restricted,
  Unknown,
};

struct SensorCapabilities {
  SensorAvailability availability;
  SensorAccess access;
  std::optional<std::chrono::nanoseconds> minimum_sample_period;
  std::vector<SensorMode> modes;
};

struct SampleTime {
  std::chrono::nanoseconds ticks;
  std::uint32_t clock_domain;
};

struct AccelerometerSample {
  double x, y, z;
  SampleTime timestamp;
};

struct GyroscopeSample {
  double x, y, z;
  SampleTime timestamp;
};

struct PressureSample {
  double pascals;
  SampleTime timestamp;
};

struct ProximitySample {
  bool near;
  std::optional<double> distance_metres;
  SampleTime observed_at;
};

struct SignificantMotionEvent {
  std::optional<SampleTime> measured_at;
  SampleTime observed_at;
};

struct SamplingOptions {
  int rate_hz = 30;
};

enum class SensorErrorCode {
  InvalidArgument,
  Closed,
  QueryFailed,
  UnsupportedPlatform,
  UnsupportedSensor,
  UnsupportedConfiguration,
  UnsupportedMode,
  Unavailable,
  PermissionRequired,
  PermissionDenied,
  ConfigurationMissing,
  ConfigurationConflict,
  StartFailed,
  ReadFailed,
};

struct SensorError {
  SensorErrorCode code;
  std::string message;
};

template <class T> using SensorResult = huxerui::Result<T, SensorError>;
template <class Reading> using SensorCallback = std::function<void(SensorResult<Reading>)>;

template <class Reading> struct SensorBatch;
struct BatchOptions;
struct EventOptions;
struct HistoryInterval;
struct StepCountInterval;

class Subscription {
public:
  ~Subscription();
  Subscription(Subscription&&) noexcept;
  Subscription& operator=(Subscription&&) noexcept;
  Subscription(const Subscription&) = delete;
  Subscription& operator=(const Subscription&) = delete;

  void Stop() noexcept;
};

class Sensors {
public:
  SensorResult<SensorCapabilities> GetCapabilities(SensorKind kind) const;

  template <SensorKind Kind>
  SensorResult<SensorCapabilities> GetCapabilities(SensorKey<Kind> key) const;

  template <SensorKind Kind>
    requires detail::PeriodicSensor<Kind>
  SensorResult<Subscription> Subscribe(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<typename SensorKey<Kind>::Reading>> on_sample,
      SamplingOptions options = {}) const;

  template <SensorKind Kind>
    requires detail::OnChangeSensor<Kind>
  SensorResult<Subscription> Subscribe(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<typename SensorKey<Kind>::Reading>> on_change) const;

  template <SensorKind Kind>
    requires detail::PeriodicSensor<Kind>
  SensorResult<Subscription> SubscribeBatches(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<SensorBatch<typename SensorKey<Kind>::Reading>>> on_batch,
      BatchOptions options) const;

  template <SensorKind Kind>
    requires detail::EventSensor<Kind>
  SensorResult<Subscription> SubscribeEvents(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<SensorBatch<typename SensorKey<Kind>::Reading>>> on_events,
      EventOptions options) const;

  template <SensorKind Kind>
    requires detail::TriggerSensor<Kind>
  SensorResult<Subscription> Watch(
      SensorKey<Kind> key,
      std::type_identity_t<SensorCallback<typename SensorKey<Kind>::Reading>> on_trigger) const;

  Task<SensorResult<StepCountInterval>> QueryHistory(
      SensorKey<SensorKind::StepCount> key, HistoryInterval interval) const;
};

void Install(ApplicationContext& context);
Sensors UseSensors();

} // namespace huxerui::sensors
```

### Capability snapshots

`GetCapabilities(SensorKind)` uses the default selection for a dynamic catalog or diagnostics. `GetCapabilities(key)` examines the selection stored in that typed key. It runs on the application thread outside composition and performs no sampling or authorization prompt. The snapshot describes support and current availability independently of access. It can report hardware present while authorization is denied. A hardware probe that cannot determine availability reports `Unknown`. A supported capability whose hardware is absent or currently unavailable reports `Unavailable`. Unsupported platforms, kinds, and source selections are ordinary availability values. The mode list describes support for the selected source. Use an empty list for unsupported selections. The optional minimum sample period is a platform-reported limit, subject to runtime constraints.

The query result reports `InvalidArgument` for an invalid kind or selection value, `Closed` for a retired service, and `QueryFailed` for a failed platform query. Applications can decide whether to show a setting or request access directly from a successful snapshot. A capability snapshot can change before a later subscription starts.

The same selected key can be used for both calls. For example, a view can query the magnetic reference frame during committed setup and use that selection when the user starts streaming.

```cpp
const auto sensors = UseSensors();
const auto magnetic_attitude = Attitude.With({.frame = AttitudeFrame::MagneticNorth});

auto acceleration_capabilities = sensors.GetCapabilities(Accelerometer);
auto attitude_capabilities = sensors.GetCapabilities(magnetic_attitude);

auto tilt = sensors.Subscribe(Accelerometer, OnAcceleration, {.rate_hz = 30});
auto pressure = sensors.Subscribe(Pressure, OnPressure);
auto attitude = sensors.Subscribe(magnetic_attitude, OnAttitude);
auto proximity = sensors.Subscribe(Proximity, OnProximityChanged);
auto motion = sensors.Watch(SignificantMotion, OnSignificantMotion);
```

### Subscription admission and errors

`Subscribe`, `SubscribeEvents`, `SubscribeBatches`, and `Watch` admit work on the application thread outside composition. All use the same error boundary. The return value describes admission. After admission, the callback starts asynchronously on the application thread. Its first successful value confirms that the source has delivered data. A callback failure is terminal and ends the subscription. A history query delivers its result when the returned task runs.

| Delivery | Error categories |
| --- | --- |
| Synchronous return | `InvalidArgument` for an empty callback, an invalid source selection, or delivery options outside their contract. `Closed` for a retired service. `UnsupportedPlatform`, `UnsupportedSensor`, `UnsupportedConfiguration`, and `UnsupportedMode` for a platform or backend that does not implement the requested capability, valid source selection, or delivery mode. |
| Asynchronous terminal callback | `Unavailable` when hardware or a device-specific source is missing or temporarily unavailable. `PermissionRequired` when the application must request access. `PermissionDenied` for a confirmed denial or restriction. `ConfigurationMissing` for missing host declarations. `ConfigurationConflict` when a live source configuration prevents the requested stream from starting. `StartFailed` or `ReadFailed` for other acquisition failures. |

Hardware, access, host configuration, and acquisition failures follow the asynchronous path even when their outcome is already known at admission. Platform implementation support determines synchronous unsupported errors. A backend that implements a source selection or mode delivers `Unavailable` asynchronously if the hardware required for it is absent. Failed admissions have no callback. A subscription stopped before a queued error is delivered receives no callback.

`Subscription` is move-only. `Stop()` is idempotent and suppresses pending delivery. Destruction and replacement by move assignment stop the previous subscription. Use and destroy live subscriptions on the application thread. A callback may stop itself or another subscription. Runtime shutdown invalidates the handles and closes delivery.

A mounted component can subscribe during committed `Lifecycle` setup and release the handle in cleanup. A page or application model can hold a subscription across events. Closing a window releases its subscriptions. Retain an admitted handle for as long as the application needs updates.

## Coordinate, unit, and time conventions

- **Device frame.** Use right-handed device coordinates. With the device in the platform's reference orientation and the screen facing the observer, +X points right, +Y points up, and +Z points out of the screen. UI rotation leaves the frame unchanged. A device's reference orientation can be landscape. Positive angular velocity follows the right-hand rule. [Android SensorEvent](https://developer.android.com/reference/android/hardware/SensorEvent) · [Apple CMMotionManager](https://developer.apple.com/documentation/coremotion/cmmotionmanager)
- **Acceleration.** Report acceleration with its gravitational response in `m/s²`. A device resting screen-up reads approximately `+9.81 m/s²` on Z. Android already reports this convention. For iOS, the proposed transform multiplies each raw Core Motion component by `-9.80665`. Apple's Core Motion documentation establishes the unit, and its earlier accelerometer documentation gives the resting sign. Confirm the transform on Core Motion hardware using all six faces. [Android acceleration readings](https://developer.android.com/reference/android/hardware/SensorEvent) · [Apple raw accelerometer events](https://developer.apple.com/documentation/coremotion/getting-raw-accelerometer-events) · [Apple UIAcceleration](https://developer.apple.com/documentation/uikit/uiacceleration)
- **Angular velocity.** Report each axis in `rad/s`. Android's gyroscope and iOS's raw `CMGyroData.rotationRate` already use this unit. Confirm the axis signs with positive and negative rotations on each platform. [Android gyroscope readings](https://developer.android.com/reference/android/hardware/SensorEvent) · [Apple raw gyroscope events](https://developer.apple.com/documentation/coremotion/getting-raw-gyroscope-events)
- **Sample time.** Preserve the platform's recorded acquisition time. Keep Android's timestamp in integer nanoseconds and convert Core Motion's boot-relative seconds to integer nanoseconds with range checks. `clock_domain` is opaque and scoped to one live application service. Compare ticks only within a matching domain, and share a domain across sensor kinds only when the backend establishes a common clock. A shared domain permits comparison, while synchronization and timestamp precision remain platform properties. Each subscription receives strictly increasing timestamps within a domain. Drop invalid, duplicate, and out-of-order samples. An observed source clock reset starts a new domain. [Android SensorEvent.timestamp](https://developer.android.com/reference/android/hardware/SensorEvent#timestamp) · [Apple CMLogItem.timestamp](https://developer.apple.com/documentation/coremotion/cmlogitem/timestamp)

Event and counter APIs that lack an acquisition time use a separately named observation time or the source's documented measurement interval. A reading's arrival time therefore remains distinguishable from a hardware sample timestamp.

## Service ownership and scheduling

`Install` provides one private service through `ApplicationContext::Provide` and registers a typed, application-scoped `PlatformModule` factory taking `Runtime&`. Open the module lazily during the first capability query or subscription, outside composition. The service owns the module, source configuration, and subscribers. Public handles hold weak references. The service captures its `UseApplicationTaskScope()` handle on the application thread. Platform callbacks can use that handle's `Post()` from their own queue. This also supports application-owned consumers when no window is attached. [HuxerUI platform modules](https://github.com/HuxerUI/HuxerUI/blob/main/skills/huxerui-app-development/references/platform-modules.md) · [HuxerUI application task scope](https://github.com/HuxerUI/HuxerUI/blob/main/skills/huxerui-app-development/references/fundamentals.md)

A logical continuous source is keyed by sensor kind and options that change the reading, such as the attitude reference frame. Equivalent subscriptions share it. Different kinds can share one platform stream. For example, iOS gravity, linear acceleration, and attitude can come from one device-motion update. Request the highest eligible sampling rate across active consumers of the platform stream, then pace delivery independently for each subscriber. Advance delivery deadlines on the source clock, skipping missed periods. Rate expresses a request to the device and a target for delivery. If an admitted subscription conflicts with a configuration already in use, deliver `ConfigurationConflict` to the new subscriber and preserve the existing stream. Release each logical source when its final subscriber stops. Stop the platform stream when its final logical consumer releases it.

Assign a generation each time a source starts or restarts. Discard callbacks and errors from invalidated generations. The application thread owns the subscription registry and checks subscription validity immediately before calling user code. Callbacks run outside locks. A terminal error closes only the affected subscriptions and takes priority over their queued samples. At shutdown, stop accepting samples, invalidate pending deliveries, release platform registrations, and join any sensor worker outside delivery locks. HuxerUI cancels application-scope posts during retirement.

## Delivery modes

| Mode | Contract |
| --- | --- |
| Latest value | The default for continuous UI streams. Each source keeps one latest sample and at most one terminal error. The service has at most one queued drain, with one additional drain scheduled after the current one if new usable data arrives. Dispatch at most one sample per subscriber per drain, subject to its requested pace. A slow consumer may skip samples and sees recent data when it catches up. |
| Ordered batches | An additive typed API for consumers that need sequences. Each subscription has explicit sample and latency limits. Report the effective source rate when the backend can establish it, preserve order within the subscription, and deliver bounded batches. On overflow, drop the oldest pending samples and mark the next batch with a gap. Report a count when known. Report source resets, clock changes, and background pauses as discontinuities. |
| Discrete events | Use bounded, ordered delivery for events where each occurrence matters, such as step detection. Expose a gap on overflow. On-change state such as proximity uses latest-value delivery with an initial state when the platform provides one. |
| One-shot triggers | Share a platform trigger among subscribers in the same armed generation. When it fires, close that generation to new subscribers and deliver the event once to its enrolled subscribers that are still active. A later subscriber joins a new generation. |
| Historical queries | Return typed, time-bounded results for data the operating system already stores, such as a supported step-count interval. The result identifies the requested interval and any known coverage limits. This is an explicit request with cancellation and a bounded result, independent of live subscriptions. |

Batch delivery and hardware batching are separate capabilities. A batch consumer can share a low-latency source with a latest-value consumer when latency and rate are compatible. If hardware batching delays that source, the tighter latency governs the shared registration. An explicitly requested high-rate or hardware-batched mode requires an advertised capability. Use source-specific counters in diagnostics to distinguish expected coalescing, ordered-stream overflow, and platform-reported loss. [Android sensor batching](https://source.android.com/docs/core/interaction/sensors/batching) · [Apple CMBatchedSensorManager](https://developer.apple.com/documentation/coremotion/cmbatchedsensormanager)

## Authorization and background execution

Validate host configuration before starting a source. Map an explicit denial by the user, operating system, or browser policy to `PermissionDenied`. Report `PermissionRequired` when an explicit authorization step is available, and `ConfigurationMissing` when the application lacks a required manifest declaration or usage description. An unclassified platform error or silence alone leaves authorization unknown. Diagnostics can include the platform error code. [Apple Core Motion errors](https://developer.apple.com/documentation/coremotion/cmerror) · [Android sensors overview](https://developer.android.com/develop/sensors-and-location/sensors/sensors_overview)

The application owns the timing and presentation of explicit authorization requests. When an operating system or browser requires a user gesture, initiate its authorization request directly from that gesture and complete it asynchronously. Use HuxerUI's permission service when it supports the permission. Otherwise expose an explicit sensor access operation only for a backend with a defined request path. Recheck authorization after the application returns from Settings and when resuming an affected source. Reports and prompts remain independent of the actual sampling call wherever the platform provides separate APIs. [HuxerUI permissions](https://github.com/HuxerUI/HuxerUI/blob/main/skills/huxerui-app-development/references/fundamentals.md) · [W3C Device Orientation and Motion](https://www.w3.org/TR/orientation-event/)

The initial 100 Hz request ceiling stays below the standard Android listener threshold of 200 Hz. Higher-rate acquisition may need additional declarations and support checks. [Android sensor rate limits](https://developer.android.com/develop/sensors-and-location/sensors/sensors_overview#sensors-rate-limiting)

Ordinary subscriptions follow application lifecycle. `Background` pauses acquisition, clears pending samples, and invalidates the active generation. While the application is visible, `Inactive` still permits sampling. Returning to the foreground resumes subscriptions that remain valid, subject to fresh capability and authorization checks. Web backends also observe document visibility and browser policy. A future background mode requires an explicit application-owned session and an acquisition mechanism supported by the operating system. On Android, evaluate continuous capture against foreground-service declarations and start restrictions. On Apple platforms, qualify each background use case independently and use historical data maintained by the operating system where available. Background suspension never starts a new permission prompt. [Android background sensor restrictions](https://developer.android.com/develop/sensors-and-location/sensors/sensors_overview) · [Android foreground-service restrictions](https://developer.android.com/develop/background-work/services/fgs/restrictions-bg-start) · [Apple CMPedometer](https://developer.apple.com/documentation/coremotion/cmpedometer)

The service retains only pending delivery data and timestamps needed for ordering and rate control. Storage, networking, and export belong to the application. Library diagnostics report state, counts, and platform error codes. Applications supply purpose strings, declarations, and user-facing permission explanations.

## Platform integration

| Platform | Implementation path and qualification |
| --- | --- |
| Android | Start with NDK `ASensorManager`, one worker running `ALooper_pollOnce`, and one event queue per active sensor. Keep registration, reads, and queue cleanup on that worker. Respect `ASensor_getMinDelay()` and link `libandroid`. Use `android::GetPlatformEnv(runtime)` to read the application package name for `ASensorManager_getInstanceForPackage` on API 26 and above. Preserve API 23–25 using the legacy entry point without a load-time dependency on the API 26 symbol. Add a Java platform module only when a later capability requires Android APIs outside the NDK. [Android NDK sensors](https://developer.android.com/ndk/reference/group/sensor) · [Android NDK looper](https://developer.android.com/ndk/reference/group/looper) |
| iOS/iPadOS | Use one `CMMotionManager` for all continuous motion streams. An Objective-C++ backend receives callbacks on a serial operation queue and forwards normalized values to the service. Independently check sensor availability and add the host's `NSMotionUsageDescription`. On versions that lack a direct motion authorization query, use the authorization information exposed by the relevant API and map any confirmed denial during startup. Each additional Core Motion API has its own availability check and deployment constraints. [Apple CMMotionManager](https://developer.apple.com/documentation/coremotion/cmmotionmanager) · [Apple motion usage description](https://developer.apple.com/documentation/bundleresources/information-property-list/nsmotionusagedescription) |
| Windows | Use C++/WinRT `Windows.Devices.Sensors` on the HuxerUI application COM apartment. Resolve each periodic source independently and respect its minimum report interval. Continuous readings require a platform performance count. Use the asynchronous factories for proximity, hinge angle, human presence, and activity detection. [Windows sensor APIs](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors) · [Sensor coordinates](https://learn.microsoft.com/en-us/windows/apps/develop/devices-sensors/sensor-orientation) · [Accelerometer performance count](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors.accelerometerreading.performancecount) |
| Web | Qualify available browser interfaces on physical devices in secure contexts. Test top-level and embedded permissions policies, visibility, and transient activation. Prefer Generic Sensor interfaces when available. A DeviceMotion fallback needs a separately validated mapping for units, axes, and timing. Advertise continuous capabilities only when the browser path can meet their contracts. [W3C Generic Sensor API](https://www.w3.org/TR/generic-sensor/) · [W3C Device Orientation and Motion](https://www.w3.org/TR/orientation-event/) |
| Linux | Use timestamped Industrial I/O (IIO) buffers for motion and environmental measurements. Use the system SensorProxy D-Bus service for binary proximity. [Linux IIO buffers](https://docs.kernel.org/driver-api/iio/buffers.html) · [Linux IIO ABI](https://www.kernel.org/doc/Documentation/ABI/testing/sysfs-bus-iio) · [SensorProxy interface](https://hadess.pages.freedesktop.org/iio-sensor-proxy/gdbus-net.hadess.SensorProxy.html) |
| macOS | Use IOKit HID input values from standard Sensor usage collections with compatible units. Discover candidates without opening a device. Open a nonexclusive connection for acquisition and use the application run loop for input and removal notifications. [Apple IOHIDManager](https://developer.apple.com/documentation/iokit/iohidmanager_h) · [Apple IOHIDDevice](https://developer.apple.com/documentation/iokit/iohiddevice_h_user-space) · [USB HID sensor usages](https://www.usb.org/sites/default/files/hutrr39b_0.pdf) |

Platform support depends on the sensor kind, source selection, delivery mode, and host environment. Report unimplemented capabilities in snapshots and admission results. Report missing hardware in a snapshot or through the terminal callback of an admitted subscription. The public keys and package entry points are shared by all platforms.

Keep platform APIs and linker flags private to their target conditions. CMake and mcpp select the same adapter. Windows uses `runtimeobject`, Linux uses GIO and threads, and macOS uses IOKit and CoreFoundation. iOS selects its Objective-C++ source, ARC, and both CoreMotion and CoreLocation. An iOS Xcode shell that links the application archive directly must include CoreMotion in its framework list, as the Preview shell does. Keep the library graph-only configuration usable for platform discovery and package generation.

### Windows acquisition

Continuous sources use Universal API Contract v5 and a reading's nullable performance count. The adapter converts the count to nanoseconds in a common system clock domain. A device that supplies no count for an acquired reading completes the subscription with `Unavailable`. Accelerometer readings use the fixed device frame, with the sign adjusted from the platform's face-up convention. Gyroscope angles convert from degrees to radians, pressure converts from hectopascals to pascals, and relative altitude uses the first measurement in each acquisition as its baseline. Magnetic field uses the platform-selected calibration. Heading uses magnetic north and the platform's fixed device reference. [Windows sensors](https://learn.microsoft.com/en-us/windows/apps/develop/devices-sensors/sensors) · [Windows sensor orientation](https://learn.microsoft.com/en-us/windows/apps/develop/devices-sensors/sensor-orientation)

A capability query for a source with an asynchronous factory reports `Unknown` until acquisition resolves the device. Hinge angle and presence require the runtime class for that capability. Proximity selects an accessible device in device ID order and reports distance when supplied. Activity detection subscribes to the classifications the sensor supports. An acquisition restores its report interval when it still owns the configured value. Access can depend on the operating system's sensors and activity privacy settings. The build with the full adapter requires a C++/WinRT projection containing the presence APIs, such as the Windows SDK 10.0.26100. HuxerUI Windows 7 compatibility builds report `UnsupportedPlatform`. [ProximitySensor](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors.proximitysensor) · [HingeAngleSensor](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors.hingeanglesensor) · [HumanPresenceSensor](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors.humanpresencesensor) · [ActivitySensor](https://learn.microsoft.com/en-us/uwp/api/windows.devices.sensors.activitysensor)

### Linux acquisition

The IIO adapter requires a compatible scalar scan format, a published scale, and a timestamp channel on the monotonic, boot-time, or monotonic raw clock. Each of those clocks has its own clock domain. Vector sources also require a right-handed mount matrix for the board's device frame. The adapter reads scans from `/dev/iio:deviceN` and applies the channel offset, scale, and public unit conversion. The temperature channel must identify ambient temperature. Light requires a timestamped lux channel. SensorProxy light notifications lack the measurement timestamp needed by that stream. [Linux IIO ABI](https://www.kernel.org/doc/Documentation/ABI/testing/sysfs-bus-iio) · [Linux IIO scan layout](https://docs.kernel.org/driver-api/iio/buffers.html) · [SensorProxy light level](https://hadess.pages.freedesktop.org/iio-sensor-proxy/gdbus-net.hadess.SensorProxy.html)

The first acquisition for an IIO device takes an advisory lock on its device node and snapshots the scan channel enables. IIO exposes the first buffer through `buffer0` on the per-buffer interface and through `buffer` and `scan_elements` on the older interface. The Linux host controls access to the node and its attributes. An externally enabled or locked buffer remains in use by its owner. Acquisition uses the device's configured sample rate and trigger. [Linux IIO ABI](https://www.kernel.org/doc/Documentation/ABI/testing/sysfs-bus-iio) · [Linux IIO device buffers](https://docs.kernel.org/iio/iio_devbuf.html)

Sensors that select the same IIO input buffer share a reader. Each scan carries one acquisition timestamp and can produce separate accelerometer, gyroscope, or other typed readings. The adapter associates fields with each sensor, lays out their union in scan-index order with the required padding, and reads the timestamp after the data fields. Each subscription keeps its own delivery cadence and batching policy. [Linux IIO buffers](https://docs.kernel.org/driver-api/iio/buffers.html)

Adding a sensor whose fields are already enabled attaches its receiver without interrupting acquisition. When more channels are needed, the adapter prepares a layout from the live receivers and the new request. The application thread keeps the device lock, joins the reader, disables the buffer, and drains queued scans before applying the new mask. The adapter clears unused channels before enabling new ones because a driver can validate intermediate masks. The reader starts again after the driver accepts the mask. The first resumed batch on each existing subscription reports a discontinuity with an unknown loss count. Batches do not combine scans from before and after a restart. Device timestamps and each subscription's delivery cadence are preserved.

A conflict that can be detected from the descriptors leaves the active stream running. If a control write or buffer enable fails, the adapter restores the previous layout and restarts delivery. Only the new subscription receives the configuration error when recovery succeeds. A driver rejection of a combined mask reports `ConfigurationConflict`. If the previous layout cannot be restored, existing subscriptions receive terminal `ReadFailed` errors and the adapter releases the lock after attempting to restore the initial controls.

Stopping one sensor removes its receiver and leaves the installed mask in use for the other sensors. Unused channels remain enabled until a later layout change or the final stop. This keeps surviving streams running when a consumer stops and allows a new consumer to reuse the retained channels immediately. A later expansion removes unused channels from the negotiated mask. On the final stop, the adapter joins the reader, disables the buffer, drains remaining scans, restores the original channel enables, and releases the device lock. Restoration is best effort if the device disappears or rejects a cleanup write.

SensorProxy capability discovery checks the system bus without activating the service. Acquisition may activate it and holds its proximity claim on a dedicated connection. Proximity readings carry observation time. Stopping closes the connection and releases the claim. [SensorProxy proximity methods](https://hadess.pages.freedesktop.org/iio-sensor-proxy/gdbus-net.hadess.SensorProxy.html)

### macOS acquisition

A supported HID source exposes one absolute measurement field in its standard sensor collection. The adapter applies logical and physical ranges and the decimal exponent with the usage's default unit. Devices with explicit unit overrides or ambiguous fields require separate qualification. The timestamp comes from the IOKit input value's monotonic Mach clock. Human presence uses the standard Boolean state, stamped at observation. The adapter uses the device's existing reporting configuration. Built-in devices and attached peripherals count as available when they expose a compatible public HID interface. [USB HID sensor usages](https://www.usb.org/sites/default/files/hutrr39b_0.pdf) · [Apple IOHIDValueGetTimeStamp](https://developer.apple.com/documentation/iokit/1438383-iohidvaluegettimestamp)

## Release sequence and acceptance

| Release increment | Entry and exit criteria |
| --- | --- |
| Mobile motion foundation | Deliver the two independently queryable latest-value streams and the shared Preview. Build independent CMake and mcpp consumers and verify that header inclusion and module import expose the same keys and operations. Validate units, six-face acceleration, three-axis rotations, timestamps, changing display orientation, and startup and shutdown on physical Android and iOS devices. Exercise the Android API 23–25 path and the iOS host link and privacy description. |
| Motion and navigation | Qualify gravity, linear acceleration, magnetic field, attitude, and heading. Verify shared fusion sources, per-kind support, axis transforms, heading reference, and accuracy reporting. |
| Environment and device state | Qualify pressure, altitude, illuminance, temperature, humidity, proximity, hinge angle, and presence independently. Verify units, initial state and baselines, and any platform side effects. |
| Activity and triggers | Qualify live counters, per-step events, classifications, and one-shot motion triggers. Verify authorization, counter resets, event loss, and trigger cancellation and re-arming. |
| Additional platform backends | Qualify Windows, Linux, macOS, and Web capability by capability. Verify source discovery, measurement units, clocks and device frames with supported hardware. Publish delivery modes, operating system and browser requirements, and host permissions. |
| Ordered delivery and extended acquisition | Ship bounded batches on platforms with a demonstrated use case and measurable timing. Add higher-rate acquisition, platform-supported background sessions, or historical activity queries independently, after validating their resource, authorization, and lifecycle guarantees. |

Use a controllable backend to verify capability snapshots for unsupported platforms, absent hardware, unsupported source selections, and denied permission. Test that invalid options and unimplemented modes fail synchronously, while absent hardware, host configuration failures, and permission denial produce the same asynchronous result when known at admission or detected later. Cover rate arbitration, reconfiguration, and stopping before a queued error. Block the application dispatcher while producing samples and assert a bounded number of queued callbacks and the expected latest value or batch gap. Exercise stopping another subscription during delivery, rapid stop and restart, background transitions, and shutdown with callbacks in flight. Verify that the platform queues, listeners, and workers are released after stop and shutdown. Compare idle, active, and background resource use on real devices before enabling high-rate or background modes.

The Preview should show capability and authorization status for each sensor, start and stop each stream independently, display readings with units and timestamps, and show the effective or observed rate and delivery loss where measurable. Update the Preview's `State<T>` on the application thread. Read its current value through conversion to `T` or access a member through `state->member` where supported. Use the same Preview to exercise unavailable devices, simulators, and supported configurations during release qualification.

## Implementation coverage

The public header defines typed keys and readings for all 22 catalog entries. Capability queries and admission report unsupported combinations explicitly. The current adapters provide the following source coverage, subject to hardware, platform version, and access.

| Target | Implemented sources |
| --- | --- |
| Android | Accelerometer, gyroscope, gravity, linear acceleration, magnetic field, attitude, heading, pressure, illuminance, ambient temperature, relative humidity, proximity, hinge angle, step count, step detection, and the three motion triggers. |
| iOS/iPadOS | Accelerometer, gyroscope, gravity, linear acceleration, magnetic field, attitude, heading, pressure, relative and absolute altitude, proximity, step count, and motion activity. Step count supports historical queries. |
| Web | Accelerometer, gyroscope, gravity, linear acceleration, magnetic field, attitude, magnetic heading, and illuminance through Generic Sensor interfaces exposed by the browser. |
| Windows | Accelerometer, gyroscope, gravity, linear acceleration, magnetic field, magnetic heading, pressure, relative altitude, illuminance, proximity, hinge angle, human presence, and motion activity. |
| Linux | Accelerometer, gyroscope, magnetic field, pressure, illuminance, ambient temperature, and relative humidity through IIO. Binary proximity through SensorProxy. |
| macOS | Pressure, illuminance, ambient temperature, relative humidity, and human presence through IOKit HID. |

Periodic sources support the library's ordered batching on these adapters. The call requests a sampling cadence and bounds application buffering. Hardware FIFO batching is an independent capability reserved for additional qualification.

The Android host must declare and obtain `ACTIVITY_RECOGNITION` before starting step streams on API 29 and above. The iOS host supplies `NSMotionUsageDescription`. On iOS, true-north heading also requires the host's location usage description and access. An iOS Xcode shell that links the application archive directly must link `CoreMotion`, as the Preview shell does. Web applications use a secure context and allow the relevant features through their embedding permissions policy.

Enable the platform-independent contract suite with `-DHUXERUI_SENSORS_BUILD_TESTS=ON` in a host CMake build. Run `ctest --test-dir <build-directory> --output-on-failure` to verify synchronous and asynchronous errors, bounded delivery, sharing, batch overflow, discontinuities, trigger re-arming, backgrounding, and shutdown. The Linux build also runs `sensors_linux_iio_tests` against a simulated IIO input buffer with both scan-control directory schemes.

### Desktop capability and hardware verification

“Hardware pending” indicates an implemented acquisition path that still needs verification with a physical source. “Unsupported” indicates that capability lookup returns `UnsupportedSensor` and subscription admission returns the matching error. A missing compatible device for an implemented capability follows the asynchronous error boundary. On Windows and Linux, the magnetic field selection is `PlatformDefault`. Windows supports magnetic north for heading. Other selections on those implemented paths return `UnsupportedConfiguration`.

| Capability | Windows | Linux | macOS |
| --- | --- | --- | --- |
| Accelerometer | Hardware pending | Hardware pending | Unsupported |
| Gyroscope | Hardware pending | Hardware pending | Unsupported |
| Gravity | Hardware pending | Unsupported | Unsupported |
| Linear acceleration | Hardware pending | Unsupported | Unsupported |
| Magnetic field | Hardware pending | Hardware pending | Unsupported |
| Attitude | Unsupported | Unsupported | Unsupported |
| Heading | Magnetic north, hardware pending | Unsupported | Unsupported |
| Pressure | Hardware pending | Hardware pending | Hardware pending |
| Relative altitude | Hardware pending | Unsupported | Unsupported |
| Absolute altitude | Unsupported | Unsupported | Unsupported |
| Illuminance | Hardware pending | Hardware pending | Hardware pending |
| Ambient temperature | Unsupported | Hardware pending | Hardware pending |
| Relative humidity | Unsupported | Hardware pending | Hardware pending |
| Proximity | Hardware pending | Hardware pending | Unsupported |
| Hinge angle | Hardware pending | Unsupported | Unsupported |
| Human presence | Hardware pending | Unsupported | Hardware pending |
| Step count | Unsupported | Unsupported | Unsupported |
| Step detection | Unsupported | Unsupported | Unsupported |
| Motion activity | Event delivery, hardware pending | Unsupported | Unsupported |
| Significant motion | Unsupported | Unsupported | Unsupported |
| Motion detected | Unsupported | Unsupported | Unsupported |
| Stationary detected | Unsupported | Unsupported | Unsupported |

The macOS ARM64 build passed the CMake Preview link, the delivery contract suite, and an independent mcpp consumer using `import Sensors`. On the test Mac, capability queries covered all 22 entries. The five implemented sources reported unavailable and delivered asynchronous terminal errors when subscribed. The host could not create a virtual HID sensor, so input reports still require a compatible device.

The Debian 13 ARM64 guest passed the CMake build and delivery contract suite with HuxerUI SDK 0.5.5. A platform smoke test queried all 22 entries and checked asynchronous missing-hardware and missing-service errors. The Linux IIO suite exercised both scan-control interfaces, accelerometer and gyroscope subscription order, shared timestamps, scan decoding, channel-mask transitions, partial stop, and rollback after permission or driver errors. It also covered failed recovery and discarded scans from the previous layout. Public subscription tests verified callback thread, asynchronous conflict delivery, and the first resumed batch gap. The suite passed 30 consecutive runs and passed with AddressSanitizer and UndefinedBehaviorSanitizer. A D-Bus fixture exercised discovery, initial state, changes, duplicate suppression, claim release, and service loss. Linux mcpp packaging and physical IIO and proximity devices still need verification.

The Windows adapter compiled to x64 and ARM64 COFF objects using the Microsoft Windows SDK 10.0.26100 projection. The x64 Windows 7 compatibility branch also compiled. Windows linking, runtime activation, and physical measurements still need verification.
