# Lib-Sensors

Lib-Sensors is the device sensor library for [HuxerUI](https://github.com/HuxerUI/HuxerUI). It provides a typed C++ API for motion, orientation, environmental measurements, device state, and activity signals. The catalog contains 22 capabilities across Android, iOS and iPadOS, Windows, Linux, macOS, and Web.

Link `HuxerUI::Sensors` and include [`<huxerui/sensors.h>`](include/huxerui/sensors.h), or use `import Sensors;` in an mcpp project. The API lives in `huxerui::sensors`.

## Integration

Use the [HuxerUI SDK](https://github.com/HuxerUI/HuxerUI/blob/v0.5.5/docs/guide/getting-started.md) and its toolchain for the target platform. The CMake integration uses CMake 3.20 or newer and C++20. The mcpp package uses C++23. HuxerUI SDK 0.5.5 is the verified integration baseline.

### CMake

Add one `huxerui_use_library` declaration after creating your application target. Replace `my_app` with that target's name. Remote acquisition takes an HTTPS Git URL and exactly one revision selector. Select a revision that contains the library's CMake project and defines `HuxerUI::Sensors`.

#### Use a release tag

Set `LIB_SENSORS_TAG` to a published tag from the library repository, for example through `-DLIB_SENSORS_TAG=...` at configure time. Use the bare tag name, such as `vX.Y.Z`.

```cmake
huxerui_use_library(my_app
    TARGET HuxerUI::Sensors
    URL "https://github.com/HuxerUI/Lib-Sensors.git"
    TAG "${LIB_SENSORS_TAG}"
)
```

#### Pin a commit

Set `LIB_SENSORS_COMMIT` to the full 40-character hexadecimal SHA of a commit in the library repository, for example through `-DLIB_SENSORS_COMMIT=...` at configure time. A commit pin fixes the source revision for reproducible builds.

```cmake
huxerui_use_library(my_app
    TARGET HuxerUI::Sensors
    URL "https://github.com/HuxerUI/Lib-Sensors.git"
    COMMIT "${LIB_SENSORS_COMMIT}"
)
```

#### Use a local checkout

```cmake
huxerui_use_library(my_app
    TARGET HuxerUI::Sensors
    PATH "${CMAKE_CURRENT_SOURCE_DIR}/../Lib-Sensors"
)
```

The helper links the library privately by default. Add `PUBLIC` if the consumer exposes sensor types in its own public headers. Keep the declaration visible in HuxerUI's library graph so the SDK can discover packaged platform dependencies. [HuxerUI CMake integration guide](https://github.com/HuxerUI/HuxerUI/blob/v0.5.5/docs/guide/getting-started.md#libraries)

### mcpp

Add the library checkout to the application's `mcpp.toml` and set the package standard to `c++23`.

```toml
[dependencies]
Sensors = { path = "../Lib-Sensors" }
```

Use the module import in your C++ source. The application hook and operations are the same for both build systems.

```cpp
import Sensors;
```

## Quick start

Register `huxerui::sensors::Install` in the application's hooks and obtain its service with `UseSensors()`. The example checks the accelerometer after the root view mounts, displays the latest reading or error, and stops the subscription when the view unmounts.

```cpp
#include <huxerui/huxerui.h>
#include <huxerui/sensors.h>

#include <memory>
#include <string>
#include <utility>

namespace sensors = huxerui::sensors;

huxerui::View App() {
  const auto service = sensors::UseSensors();
  const auto label = huxerui::UseState(std::string{"Waiting for acceleration"});

  huxerui::Lifecycle([service, label] {
    auto subscription = std::make_shared<sensors::Subscription>();
    const auto capability = service.GetCapabilities(sensors::Accelerometer);
    if (!capability.Succeeded()) {
      label = capability.Error().message;
    } else if (const auto availability = capability.Value().availability;
               availability == sensors::SensorAvailability::Available ||
               availability == sensors::SensorAvailability::Unknown) {
      auto started = service.Subscribe(
          sensors::Accelerometer,
          [label](sensors::SensorResult<sensors::AccelerometerSample> result) {
            if (!result.Succeeded()) {
              label = result.Error().message;
              return;
            }
            const auto& sample = result.Value();
            label = std::to_string(sample.x) + ", " + std::to_string(sample.y) + ", " +
                    std::to_string(sample.z) + " m/s²";
          },
          {.rate_hz = 30});
      if (started.Succeeded()) {
        *subscription = std::move(started).Value();
      } else {
        label = started.Error().message;
      }
    } else {
      label = "Accelerometer unavailable";
    }

    return [subscription] { subscription->Stop(); };
  });

  const std::string text = label;
  return huxerui::Text(text);
}

const huxerui::Application application{
    App,
    {.application_hooks = {sensors::Install}},
};
```

Perform capability queries and subscription operations on the application thread, outside composition. Use a committed lifecycle callback or an application event handler. Keep the move-only `Subscription` for as long as you need readings. `Stop()` and destruction end delivery, including callbacks that are still queued. Ordinary subscriptions pause in the background and recheck availability and access when the application returns to the foreground.

## API

| Operation | Use |
| --- | --- |
| `GetCapabilities(key)` | Read availability, access, supported delivery modes, and any reported minimum sample period for the selected source. Use `GetCapabilities(SensorKind)` for a dynamic catalog. |
| `Subscribe(key, callback, options)` | Receive the latest periodic sample at a requested cadence. The on-change overload delivers state updates and an initial value when available. |
| `SubscribeBatches(key, callback, options)` | Receive ordered periodic readings in bounded batches with optional loss or discontinuity information. |
| `SubscribeEvents(key, callback, options)` | Receive ordered events such as individual step detections and changes in activity classification. |
| `Watch(key, callback)` | Arm a trigger that completes after one event. Call `Watch()` again to re-arm it. |
| `QueryHistory(StepCount, interval)` | Get a cancellable task for recorded steps on a source that advertises `Historical`. |

Use the selected typed key for both capability queries and acquisition. For example, `Heading.With({.reference = HeadingReference::TrueNorth})` selects a true-north heading source. The runtime capability snapshot describes which selections the current platform can provide.

Subscription calls return a `SensorResult<Subscription>` immediately. Invalid arguments, unsupported operations, and a closed service fail during admission. Once admitted, readings and terminal errors arrive asynchronously on the application thread. Missing hardware, denied access, and acquisition failures follow that callback path. Check `Succeeded()` before reading `Value()` or `Error()`.

The default periodic cadence is 30 Hz. Requests range from 1 to 100 Hz, subject to device and platform limits. Acceleration is reported in metres per second squared and angular velocity in radians per second along the device axes. Periodic readings carry monotonic acquisition timestamps. Compare ticks only when the readings belong to the same live service and share a clock domain.

## Platform support

These are implemented source families. Use `GetCapabilities(key)` for the current device, source selection, and delivery modes.

| Platform | Implemented sources |
| --- | --- |
| Android | Motion and heading, pressure, light, ambient temperature and humidity, proximity, hinge angle, step count and detection, and motion triggers. |
| iOS and iPadOS | Motion and heading, pressure, relative and absolute altitude, proximity, live and historical step counts, and motion activity. |
| Windows | Accelerometer, gyroscope, gravity, linear acceleration, magnetic field and magnetic heading, pressure, relative altitude, light, proximity, hinge angle, presence, and motion activity. |
| Linux | Accelerometer, gyroscope, magnetic field, pressure, light, ambient temperature, and humidity through IIO. Proximity through SensorProxy. |
| macOS | Pressure, light, ambient temperature, humidity, and presence on compatible devices exposing standard IOKit HID sensor reports. |
| Web | Motion, magnetic field, magnetic heading, attitude, and light through the browser's Generic Sensor interfaces. |

- **Android** requires the host to declare and obtain `ACTIVITY_RECOGNITION` for step streams on API 29 and newer.
- **iOS and iPadOS** require `NSMotionUsageDescription` for motion access. True-north heading also requires the host's location usage description and authorization. A custom Xcode shell that links the application archive directly must link CoreMotion, as the Preview does.
- **Windows** uses the C++/WinRT sensor projection. Windows SDK 10.0.26100 provides the projection used for verification.
- **Linux** uses GIO for SensorProxy. Buffered IIO acquisition requires access to the device node and its scan controls. Accelerometer and gyroscope share a reader when they select the same IIO buffer and the driver accepts their combined scan layout.
- **Web** requires a secure context and the relevant features to be allowed by the browser's Permissions Policy.

See [the design and verification record](docs/sensors-design.md#implementation-coverage) for individual capabilities, acquisition semantics, and hardware validation status.

## Preview and tests

From the library checkout, run the [Sensors Preview](examples/preview) on a platform supported by your SDK installation. The Preview lists all 22 capabilities and displays access status, readings, timestamps, and observed rates.

```sh
cd examples/preview
huxerui run macos
```

To build and run the contract tests, start in the library root and point `HUXERUI_HOME` at your SDK installation.

```sh
cmake -S . -B build -DHUXERUI_HOME="$HUXERUI_HOME" -DHUXERUI_SENSORS_BUILD_TESTS=ON
cmake --build build --config Debug
ctest --test-dir build --build-config Debug --output-on-failure
```

The tests cover admission and callback delivery, bounded buffering, subscription lifetime, and backgrounding. Linux also tests shared scan layouts, cancellation, and configuration rollback against a simulated IIO device.

## License

Lib-Sensors is licensed under the [MIT License](LICENSE).
