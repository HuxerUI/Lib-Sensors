#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <huxerui/huxerui.h>
#include <huxerui/sensors.h>

using namespace huxerui;
using namespace huxerui::sensors;

namespace {

struct ReadingStatus {
  std::string capability = "Checking availability";
  std::string reading;
  std::string activity = "Stopped";
  bool available = false;
  bool running = false;

  bool operator==(const ReadingStatus&) const = default;
};

struct PreviewRow {
  explicit PreviewRow(std::string title) : name(std::move(title)) {}

  std::string name;
  State<ReadingStatus> state{ReadingStatus{}};
  Subscription subscription;
  std::optional<SampleTime> previous;
  std::function<void(PreviewRow&)> refresh;
  std::function<void(const std::shared_ptr<PreviewRow>&)> start;

  void Stop() {
    subscription.Stop();
    const ReadingStatus current = state;
    auto next = current;
    next.running = false;
    next.activity = "Stopped";
    state = std::move(next);
    previous.reset();
  }
};

std::string_view AvailabilityLabel(SensorAvailability availability) {
  switch (availability) {
    case SensorAvailability::Available: return "Available";
    case SensorAvailability::Unavailable: return "Sensor unavailable";
    case SensorAvailability::Unknown: return "Availability unknown";
    case SensorAvailability::UnsupportedPlatform: return "Platform unsupported";
    case SensorAvailability::UnsupportedSensor: return "Sensor unsupported";
    case SensorAvailability::UnsupportedConfiguration: return "Source selection unsupported";
  }
  return "Availability unknown";
}

std::string_view AccessLabel(SensorAccess access) {
  switch (access) {
    case SensorAccess::NotRequired: return "No authorization required";
    case SensorAccess::NotDetermined: return "Access not determined";
    case SensorAccess::Granted: return "Access granted";
    case SensorAccess::Denied: return "Access denied";
    case SensorAccess::Restricted: return "Access restricted";
    case SensorAccess::Unknown: return "Access unknown";
  }
  return "Access unknown";
}

template <class Reading>
void FormatValue(std::ostream& out, const Reading& reading) {
  if constexpr (requires { reading.w; }) {
    out << reading.x << ", " << reading.y << ", " << reading.z << ", " << reading.w << " (x, y, z, w)";
  } else if constexpr (requires { reading.x; }) {
    out << reading.x << ", " << reading.y << ", " << reading.z;
    if constexpr (std::same_as<Reading, GyroscopeSample>) out << " rad/s";
    else if constexpr (std::same_as<Reading, MagneticFieldSample>) out << " µT";
    else out << " m/s²";
  } else if constexpr (requires { reading.pascals; }) {
    out << reading.pascals << " Pa";
  } else if constexpr (requires { reading.metres; }) {
    out << reading.metres << " m";
    if constexpr (requires { reading.baseline; }) out << " · baseline " << reading.baseline;
  } else if constexpr (requires { reading.lux; }) {
    out << reading.lux << " lx";
  } else if constexpr (requires { reading.celsius; }) {
    out << reading.celsius << " °C";
  } else if constexpr (requires { reading.percent; }) {
    out << reading.percent << " % RH";
  } else if constexpr (requires { reading.degrees; }) {
    out << reading.degrees << "°";
  } else if constexpr (requires { reading.near; }) {
    out << (reading.near ? "Near" : "Far");
    if (reading.distance_metres) out << " · " << *reading.distance_metres << " m";
  } else if constexpr (requires { reading.steps; }) {
    out << reading.steps << " steps · baseline " << reading.baseline;
  } else if constexpr (requires { reading.state; }) {
    if (reading.state == HumanPresenceState::Present) out << "Present";
    else if (reading.state == HumanPresenceState::Absent) out << "Absent";
    else out << "Unknown";
  } else if constexpr (requires { reading.activities; }) {
    const auto label = [](MotionActivityKind activity) -> std::string_view {
      switch (activity) {
        case MotionActivityKind::Stationary: return "stationary";
        case MotionActivityKind::Walking: return "walking";
        case MotionActivityKind::Running: return "running";
        case MotionActivityKind::Cycling: return "cycling";
        case MotionActivityKind::Automotive: return "in a vehicle";
        case MotionActivityKind::Other: return "other";
      }
      return "unknown";
    };
    if (reading.activities.empty()) out << "Unknown activity";
    for (std::size_t i = 0; i < reading.activities.size(); ++i) {
      if (i) out << ", ";
      out << label(reading.activities[i]);
    }
  } else {
    out << "Event detected";
  }
}

template <class Reading>
void ShowReading(PreviewRow& row, ReadingStatus& status, const Reading& reading) {
  std::ostringstream text;
  text << std::fixed << std::setprecision(2);
  FormatValue(text, reading);
  const auto time = [&] {
    if constexpr (requires { reading.timestamp; }) return reading.timestamp;
    else return reading.observed_at;
  }();
  text << "\n" << time.ticks.count() << " ns";
  if (row.previous && row.previous->clock_domain == time.clock_domain && row.previous->ticks < time.ticks) {
    const auto elapsed = std::chrono::duration<double>(time.ticks - row.previous->ticks).count();
    text << " · " << 1.0 / elapsed << " Hz observed";
  }
  row.previous = time;
  status.reading = std::move(text).str();
}

template <class Reading>
void ApplyResult(const std::weak_ptr<PreviewRow>& weak, SensorResult<Reading> result, bool one_shot = false) {
  const auto row = weak.lock();
  if (!row) return;
  const ReadingStatus current = row->state;
  auto next = current;
  if (!result.Succeeded()) {
    row->subscription.Stop();
    next.activity = result.Error().message;
    next.running = false;
  } else {
    next.activity = one_shot ? "Triggered" : "Receiving";
    next.running = !one_shot;
    if constexpr (requires { result.Value().readings; }) {
      const auto& batch = result.Value();
      if (!batch.readings.empty()) ShowReading(*row, next, batch.readings.back());
      if (batch.gap) {
        next.activity += batch.gap->dropped ? " · lost " + std::to_string(*batch.gap->dropped) : " · gap";
      }
    } else {
      ShowReading(*row, next, result.Value());
    }
  }
  row->state = std::move(next);
}

template <class Key>
std::shared_ptr<PreviewRow> MakeRow(Sensors sensors, Key key, std::string name) {
  auto row = std::make_shared<PreviewRow>(std::move(name));
  row->refresh = [sensors, key](PreviewRow& current) {
    const ReadingStatus status = current.state;
    auto next = status;
    const auto queried = sensors.GetCapabilities(key);
    if (!queried.Succeeded()) {
      next.capability = queried.Error().message;
      next.available = false;
    } else {
      const auto& capabilities = queried.Value();
      next.capability = std::string(AvailabilityLabel(capabilities.availability)) + " · " +
                        std::string(AccessLabel(capabilities.access));
      next.available = capabilities.availability == SensorAvailability::Available ||
                       capabilities.availability == SensorAvailability::Unknown;
    }
    current.state = std::move(next);
  };

  row->start = [sensors, key](const std::shared_ptr<PreviewRow>& current) {
    using Reading = typename Key::Reading;
    const std::weak_ptr<PreviewRow> weak = current;
    auto update = [weak](SensorResult<Reading> result) { ApplyResult(weak, std::move(result)); };
    auto subscribed = [&] {
      if constexpr (requires { sensors.Subscribe(key, update); }) {
        return sensors.Subscribe(key, update);
      } else if constexpr (requires { sensors.Watch(key, update); }) {
        return sensors.Watch(key, [weak](SensorResult<Reading> result) { ApplyResult(weak, std::move(result), true); });
      } else {
        return sensors.SubscribeEvents(key, [weak](SensorResult<SensorBatch<Reading>> result) {
          ApplyResult(weak, std::move(result));
        });
      }
    }();
    const ReadingStatus status = current->state;
    auto next = status;
    current->previous.reset();
    next.reading.clear();
    next.running = subscribed.Succeeded();
    next.activity = subscribed.Succeeded() ? "Waiting for readings" : subscribed.Error().message;
    if (subscribed.Succeeded()) current->subscription = std::move(subscribed).Value();
    current->state = std::move(next);
  };
  return row;
}

using Rows = std::vector<std::shared_ptr<PreviewRow>>;

Rows MakeRows(Sensors sensors) {
  return {
      MakeRow(sensors, Accelerometer, "Accelerometer"),
      MakeRow(sensors, Gyroscope, "Gyroscope"),
      MakeRow(sensors, Gravity, "Gravity"),
      MakeRow(sensors, LinearAcceleration, "Linear acceleration"),
      MakeRow(sensors, Attitude, "Attitude"),
      MakeRow(sensors, Heading, "Magnetic heading"),
      MakeRow(sensors, MagneticField, "Magnetic field"),
      MakeRow(sensors, Pressure, "Pressure"),
      MakeRow(sensors, RelativeAltitude, "Relative altitude"),
      MakeRow(sensors, AbsoluteAltitude, "Absolute altitude"),
      MakeRow(sensors, Illuminance, "Illuminance"),
      MakeRow(sensors, AmbientTemperature, "Ambient temperature"),
      MakeRow(sensors, RelativeHumidity, "Relative humidity"),
      MakeRow(sensors, Proximity, "Proximity"),
      MakeRow(sensors, HingeAngle, "Hinge angle"),
      MakeRow(sensors, HumanPresence, "Human presence"),
      MakeRow(sensors, StepCount, "Step count"),
      MakeRow(sensors, StepDetected, "Step detection"),
      MakeRow(sensors, MotionActivity, "Motion activity"),
      MakeRow(sensors, SignificantMotion, "Significant motion"),
      MakeRow(sensors, MotionDetected, "Motion detection"),
      MakeRow(sensors, StationaryDetected, "Stationary detection"),
  };
}

[[huxerui::composable]]
View SensorRow(const std::shared_ptr<PreviewRow>& row) {
  const ReadingStatus status = row->state;
  return Column {
    Row {
      Text(row->name, TextRole::Title).With(Grow()),
      Button(status.running ? "Stop" : "Start").OnClick([row, running = status.running] {
        if (running) row->Stop();
        else row->start(row);
      }).With(Enabled{status.running || status.available}),
    }.With(Spacing(12.0F), CrossAlign(CrossAxisAlignment::Center)),
    Text(status.capability, TextRole::Label).With(Foreground(UseTheme().colors.on_surface_variant)),
    Text(status.activity, TextRole::Label),
    status.reading.empty() ? View{} : Text(status.reading),
  }.With(Padding(14.0F), Spacing(5.0F), CrossAlign(CrossAxisAlignment::Stretch),
         Background(UseTheme().colors.surface_container));
}

} // namespace

View App() {
  const auto sensors = UseSensors();
  const auto rows_state = UseState(std::shared_ptr<Rows>{});
  Lifecycle([sensors, rows_state] {
    auto rows = std::make_shared<Rows>(MakeRows(sensors));
    for (const auto& row : *rows) row->refresh(*row);
    rows_state = rows;
    return [rows] {
      for (const auto& row : *rows) row->Stop();
    };
  });

  const std::shared_ptr<Rows> rows = rows_state;
  return Column {
    TopAppBar("Sensors Preview"),
    rows ? View(ScrollView(Column {
      Button("Refresh capabilities").OnClick([rows] {
        for (const auto& row : *rows) row->refresh(*row);
      }),
      ForEach(*rows, [](const auto& row) { return SensorRow(row).Key(row->name); }),
    }.With(Padding(16.0F), Spacing(12.0F), CrossAlign(CrossAxisAlignment::Stretch))).With(Grow()))
         : Text("Checking sensors…"),
  }.With(CrossAlign(CrossAxisAlignment::Stretch), Background(UseTheme().colors.background));
}

const Application application{
    App,
    {
        .window = {.title = "Sensors Preview"},
        .application_hooks = {huxerui::sensors::Install},
    }
};
