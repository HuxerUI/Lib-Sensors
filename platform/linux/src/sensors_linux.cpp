#include "sensors_linux.h"
#include "sensor_proxy.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <locale>
#include <map>
#include <mutex>
#include <set>
#include <thread>

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <unistd.h>

namespace huxerui::sensors::detail {
namespace {

namespace fs = std::filesystem;
using Availability = SensorAvailability;
using Code = SensorErrorCode;
constexpr std::uint32_t boottime_clock = 3;
constexpr std::uint32_t monotonic_raw_clock = 4;

struct ChannelNames {
  const char* type;
  std::array<const char*, 3> channels;
  double unit_factor;
};

std::optional<ChannelNames> Channels(SensorKind kind) {
  switch (kind) {
    case SensorKind::Accelerometer:
      return ChannelNames{"in_accel", {"in_accel_x", "in_accel_y", "in_accel_z"}, 1};
    case SensorKind::Gyroscope:
      return ChannelNames{"in_anglvel", {"in_anglvel_x", "in_anglvel_y", "in_anglvel_z"}, 1};
    case SensorKind::MagneticField:
      return ChannelNames{"in_magn", {"in_magn_x", "in_magn_y", "in_magn_z"}, 100};
    case SensorKind::Pressure:
      return ChannelNames{"in_pressure", {"in_pressure"}, 1000};
    case SensorKind::Illuminance:
      return ChannelNames{"in_illuminance", {"in_illuminance"}, 1};
    case SensorKind::AmbientTemperature:
      return ChannelNames{"in_temp_ambient", {"in_temp_ambient"}, 0.001};
    case SensorKind::RelativeHumidity:
      return ChannelNames{"in_humidityrelative", {"in_humidityrelative"}, 0.001};
    default:
      return std::nullopt;
  }
}

std::ifstream ReadAttribute(const fs::path& path) {
  std::ifstream input(path);
  input.imbue(std::locale::classic());
  return input;
}

template <class T>
std::optional<T> Read(const fs::path& path) {
  auto input = ReadAttribute(path);
  T value{};
  if (!(input >> value)) return std::nullopt;
  input >> std::ws;
  if (!input.eof()) return std::nullopt;
  return value;
}

int WriteAttribute(const fs::path& path, int value) {
  const int fd = open(path.c_str(), O_WRONLY | O_TRUNC | O_CLOEXEC);
  if (fd < 0) return errno;
  const char bytes[] = {static_cast<char>('0' + value), '\n'};
  ssize_t written;
  do {
    written = write(fd, bytes, sizeof(bytes));
  } while (written < 0 && errno == EINTR);
  const int error = written < 0 ? errno : written == static_cast<ssize_t>(sizeof(bytes)) ? 0 : EIO;
  const int closed = close(fd);
  return error ? error : closed == 0 ? 0 : errno;
}

/// Decodes a scalar field according to the scan element's _type attribute. Each scan is aligned by storage
/// width, including fields whose meaningful bits are narrower than the field in the device buffer.
struct Field {
  bool big_endian;
  bool signed_value;
  int bits;
  int bytes;
  int shift;
  size_t offset = 0;
  double scale = 1;
  double bias = 0;

  std::uint64_t Bits(const std::uint8_t* scan) const {
    std::uint64_t value = 0;
    for (int i = 0; i < bytes; ++i) {
      const int index = big_endian ? i : bytes - 1 - i;
      value = (value << 8) | scan[offset + index];
    }
    value >>= shift;
    const auto mask = ~std::uint64_t{} >> (64 - bits);
    value &= mask;
    if (signed_value && (value & (std::uint64_t{1} << (bits - 1)))) value |= ~mask;
    return value;
  }

  double Measure(const std::uint8_t* scan) const {
    const auto value = Bits(scan);
    const double raw = signed_value ? static_cast<double>(std::bit_cast<std::int64_t>(value))
                                    : static_cast<double>(value);
    return (raw + bias) * scale;
  }
};

std::optional<Field> ParseType(const std::string& type) {
  // The ABI also permits floating-point and repeated elements. This adapter selects integer scalars.
  if (!type.starts_with("le:") && !type.starts_with("be:")) return std::nullopt;
  char sign = '\0';
  int bits = 0, storage = 0, shift = 0, length = 0;
  if (std::sscanf(type.c_str() + 3, "%c%2d/%2d%n", &sign, &bits, &storage, &length) != 3)
    return std::nullopt;
  if (const char* suffix = type.c_str() + 3 + length; *suffix) {
    if (std::sscanf(suffix, ">>%2d%n", &shift, &length) != 1 || suffix[length]) return std::nullopt;
  }
  if ((sign != 's' && sign != 'u') || (storage != 8 && storage != 16 && storage != 32 && storage != 64) ||
      bits < 1 || shift < 0 || bits + shift > storage)
    return std::nullopt;
  return Field{type.front() == 'b', sign == 's', bits, storage / 8, shift};
}

using Matrix = std::array<double, 9>;

/// The IIO mount matrix describes the rotation from chip axes to the device axes, with one row per output
/// axis. A board without a declared rotation cannot establish the public device frame.
std::optional<Matrix> ReadMountMatrix(const fs::path& path) {
  auto input = ReadAttribute(path);
  Matrix result{};
  for (size_t i = 0; i < result.size(); ++i) {
    char delimiter = '\0';
    if (!(input >> result[i]) || !std::isfinite(result[i])) return std::nullopt;
    if (i + 1 < result.size() && (!(input >> delimiter) || delimiter != (i % 3 == 2 ? ';' : ',')))
      return std::nullopt;
  }
  input >> std::ws;
  if (!input.eof()) return std::nullopt;
  constexpr double tolerance = 0.01;
  for (size_t row = 0; row < 3; ++row) {
    for (size_t other = 0; other <= row; ++other) {
      double dot = 0;
      for (size_t i = 0; i < 3; ++i) dot += result[row * 3 + i] * result[other * 3 + i];
      if (std::abs(dot - (row == other ? 1 : 0)) > tolerance) return std::nullopt;
    }
  }
  const auto& m = result;
  const double determinant = m[0] * (m[4] * m[8] - m[5] * m[7]) -
                             m[1] * (m[3] * m[8] - m[5] * m[6]) +
                             m[2] * (m[3] * m[7] - m[4] * m[6]);
  if (std::abs(determinant - 1) > tolerance) return std::nullopt;
  return result;
}

struct ScanField {
  const char* name = nullptr;
  int index = -1;
  Field format{};
};

struct SourceLayout {
  std::array<ScanField, 3> fields{};
  std::optional<Matrix> mount;
};

struct Layout {
  std::map<SensorKind, SourceLayout> sources;
  std::set<std::string_view> channels;
  Field timestamp{};
  size_t bytes = 0;
};

struct Device {
  fs::path path;
  fs::path scan;
  fs::path enable;
  Field timestamp;
  std::uint32_t clock;
};

struct Candidate {
  Device device;
  SourceLayout source;
};

size_t Align(size_t offset, size_t alignment) {
  return (offset + alignment - 1) / alignment * alignment;
}

std::optional<double> ChannelAttribute(const fs::path& root, const char* channel, const char* type,
                                       std::string_view suffix, std::optional<double> default_value = std::nullopt) {
  std::error_code error;
  const auto specific = root / (std::string(channel) + std::string(suffix));
  if (fs::exists(specific, error) || error) return Read<double>(specific);
  const auto shared = root / (std::string(type) + std::string(suffix));
  if (fs::exists(shared, error) || error) return Read<double>(shared);
  return default_value;
}

std::optional<ScanField> DescribeField(const fs::path& scan, const char* name) {
  const auto base = (scan / name).string();
  const auto index = Read<int>(base + "_index");
  const auto type = Read<std::string>(base + "_type");
  const auto format = type ? ParseType(*type) : std::nullopt;
  if (!index || *index < 0 || !format || !fs::exists(base + "_en")) return std::nullopt;
  return ScanField{name, *index, *format};
}

std::optional<Device> DescribeDevice(const fs::path& path) {
  const auto clock = Read<std::string>(path / "current_timestamp_clock");
  if (!clock || (*clock != "monotonic" && *clock != "boottime" && *clock != "monotonic_raw"))
    return std::nullopt;
  const auto domain = *clock == "monotonic" ? platform_clock :
                      *clock == "boottime" ? boottime_clock : monotonic_raw_clock;

  // Both directory schemes describe the first input buffer read from the device node.
  const auto modern = path / "buffer0";
  const bool per_buffer = fs::exists(modern / "in_timestamp_en");
  auto scan = per_buffer ? modern : path / "scan_elements";
  auto enable = (per_buffer ? modern : path / "buffer") / "enable";
  const auto timestamp = DescribeField(scan, "in_timestamp");
  if (!timestamp || timestamp->format.bits != 64 || !timestamp->format.signed_value || !fs::exists(enable))
    return std::nullopt;
  return Device{path, std::move(scan), std::move(enable), timestamp->format, domain};
}

std::optional<SourceLayout> DescribeSource(const Device& device, const ChannelNames& names) {
  SourceLayout source;
  if (names.channels[1]) {
    source.mount = ReadMountMatrix(device.path / (std::string(names.type) + "_mount_matrix"));
    if (!source.mount) source.mount = ReadMountMatrix(device.path / "mount_matrix");
    if (!source.mount) return std::nullopt;
  }
  for (size_t i = 0; i < names.channels.size() && names.channels[i]; ++i) {
    const auto* name = names.channels[i];
    auto field = DescribeField(device.scan, name);
    const auto scale = ChannelAttribute(device.path, name, names.type, "_scale");
    const auto bias = ChannelAttribute(device.path, name, names.type, "_offset", 0.0);
    if (!field || !scale || !std::isfinite(*scale) || *scale <= 0 || !bias || !std::isfinite(*bias))
      return std::nullopt;
    field->format.scale = *scale * names.unit_factor;
    field->format.bias = *bias;
    source.fields[i] = *field;
  }
  return source;
}

/// Derives byte offsets from the complete set of requested channels in kernel scan-index order.
/// The driver still has to accept the resulting channel mask when the buffer is enabled.
std::optional<Layout> MakeLayout(std::map<SensorKind, SourceLayout> sources, Field timestamp) {
  Layout layout;
  layout.sources = std::move(sources);
  layout.timestamp = timestamp;
  layout.channels.insert("in_timestamp");
  std::map<int, ScanField*> order;
  for (auto& [kind, source] : layout.sources) {
    for (auto& field : source.fields) {
      if (!field.name) continue;
      if (!order.emplace(field.index, &field).second || !layout.channels.insert(field.name).second)
        return std::nullopt;
    }
  }
  size_t alignment = timestamp.bytes;
  for (const auto& [index, field] : order) {
    auto& format = field->format;
    format.offset = Align(layout.bytes, format.bytes);
    layout.bytes = format.offset + format.bytes;
    alignment = std::max(alignment, static_cast<size_t>(format.bytes));
  }
  // The kernel appends the timestamp after the data channels, independently of its scan index.
  layout.timestamp.offset = Align(layout.bytes, timestamp.bytes);
  layout.bytes = Align(layout.timestamp.offset + timestamp.bytes, alignment);
  return layout;
}

/// Checks candidates in stable device order without opening a device node or changing a control.
std::optional<Candidate> FindCandidate(const fs::path& root, SensorKind kind, const ChannelNames& names) {
  std::vector<fs::path> devices;
  std::error_code error;
  for (fs::directory_iterator entry(root, error), end; !error && entry != end; entry.increment(error)) {
    if (entry->path().filename().string().starts_with("iio:device")) devices.push_back(entry->path());
  }
  std::ranges::sort(devices);
  for (const auto& path : devices) {
    auto device = DescribeDevice(path);
    if (!device) continue;
    auto source = DescribeSource(*device, names);
    if (source && MakeLayout({{kind, *source}}, device->timestamp))
      return Candidate{std::move(*device), std::move(*source)};
  }
  return std::nullopt;
}

bool Deliver(SensorKind kind, const SourceLayout& layout, const Receiver& receiver, const std::uint8_t* scan,
             SampleTime time, bool discontinuity) {
  std::array<double, 3> values{};
  if (layout.mount) {
    const auto& m = *layout.mount;
    const auto x = layout.fields[0].format.Measure(scan), y = layout.fields[1].format.Measure(scan),
               z = layout.fields[2].format.Measure(scan);
    for (size_t i = 0; i < 3; ++i) values[i] = m[3 * i] * x + m[3 * i + 1] * y + m[3 * i + 2] * z;
  } else {
    values[0] = layout.fields[0].format.Measure(scan);
  }
  const auto [x, y, z] = values;
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
  switch (kind) {
    case SensorKind::Accelerometer: Publish(receiver, AccelerometerSample{x, y, z, time}, time, discontinuity); break;
    case SensorKind::Gyroscope: Publish(receiver, GyroscopeSample{x, y, z, time}, time, discontinuity); break;
    case SensorKind::MagneticField: Publish(receiver, MagneticFieldSample{x, y, z, time, std::nullopt, std::nullopt}, time, discontinuity); break;
    case SensorKind::Pressure: Publish(receiver, PressureSample{x, time}, time, discontinuity); break;
    case SensorKind::Illuminance: Publish(receiver, IlluminanceSample{x, time}, time, discontinuity); break;
    case SensorKind::AmbientTemperature: Publish(receiver, AmbientTemperatureSample{x, time}, time, discontinuity); break;
    case SensorKind::RelativeHumidity: Publish(receiver, RelativeHumiditySample{x, time}, time, discontinuity); break;
    default: return false;
  }
  return true;
}

Code IioError(int error, Code fallback, bool expanding = false) {
  if (error == EACCES || error == EPERM) return Code::PermissionDenied;
  if (error == ENOENT || error == ENODEV) return Code::Unavailable;
  if (error == EBUSY || (expanding && error == EINVAL)) return Code::ConfigurationConflict;
  return fallback;
}

/// Owns one input buffer, its original channel mask, and one reader. The application thread owns
/// configuration and the advisory lock. The reader sees a fixed layout and synchronizes only
/// receiver registration and delivery. Receivers enqueue data without invoking application callbacks.
class IioBuffer final : public std::enable_shared_from_this<IioBuffer> {
public:
  IioBuffer(Device device, fs::path node, IioAttributeWriter write)
      : device_(std::move(device)), node_(std::move(node)), write_(std::move(write)) {}

  ~IioBuffer() { Release(); }

  bool IsOpen() const { return fd_ >= 0; }

  SensorResult<StopAcquisition> Attach(SensorKind kind, SourceLayout source, Receiver receiver) {
    using Result = SensorResult<StopAcquisition>;
    const auto id = next_id_++;
    StopAcquisition stop = [buffer = shared_from_this(), kind, id] { buffer->Detach(kind, id); };
    std::optional<Layout> proposed;
    {
      std::lock_guard lock(mutex_);
      if (faulted_) return Result::Failure(Error(Code::ReadFailed));
      if (routes_.contains(kind)) return Result::Failure(Error(Code::ConfigurationConflict));
      if (!layout_.sources.contains(kind)) {
        // An expansion already needs a restart, so it can retire channels whose receivers stopped.
        // Those channels must not prevent a driver from accepting the newly requested combination.
        std::map<SensorKind, SourceLayout> sources;
        for (const auto& [active, route] : routes_) {
          if (route.receiver) sources.emplace(active, layout_.sources.at(active));
        }
        sources.emplace(kind, std::move(source));
        proposed = MakeLayout(std::move(sources), device_.timestamp);
        if (!proposed) return Result::Failure(Error(Code::ConfigurationConflict));
      }
      routes_.emplace(kind, Route{id, std::move(receiver)});
    }

    if (proposed) {
      if (const auto failure = ReplaceLayout(kind, *proposed)) {
        Detach(kind, id);
        return Result::Failure(Error(*failure));
      }
      layout_ = std::move(*proposed);
    }
    return Result::Success(std::move(stop));
  }

private:
  struct Route {
    std::uint64_t id;
    Receiver receiver;
    bool discontinuity = false;
  };

  struct Control {
    fs::path path;
    std::string channel;
    int original;
  };

  std::optional<Code> Open() {
    fd_ = open(node_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) return IioError(errno, Code::Unavailable);
    if (flock(fd_, LOCK_EX | LOCK_NB) != 0) return IioError(errno, Code::ConfigurationConflict);
    const auto enabled = Read<int>(device_.enable);
    if (!enabled) return Code::StartFailed;
    if (*enabled != 0) return Code::ConfigurationConflict;

    std::vector<Control> controls;
    std::error_code error;
    for (fs::directory_iterator entry(device_.scan, error), end; !error && entry != end; entry.increment(error)) {
      const auto path = entry->path();
      auto name = path.filename().string();
      if (!name.ends_with("_en")) continue;
      name.resize(name.size() - 3);
      const auto value = Read<int>(path);
      if (!value || (*value != 0 && *value != 1)) return Code::StartFailed;
      controls.push_back({path, std::move(name), *value});
    }
    if (error || controls.empty()) return Code::StartFailed;
    std::ranges::sort(controls, {}, &Control::channel);
    controls_ = std::move(controls);
    return std::nullopt;
  }

  int SetControl(const fs::path& path, int value) {
    if (Read<int>(path) == value) return 0;
    if (const int error = write_(path, value)) return error;
    return Read<int>(path) == value ? 0 : EIO;
  }

  int EnableLayout(const Layout& layout) {
    const auto selected = [&](const Control& control) { return layout.channels.contains(control.channel); };
    if (static_cast<size_t>(std::ranges::count_if(controls_, selected)) != layout.channels.size()) return EINVAL;
    // Drivers may validate each _en write. Clear unwanted channels before enabling a new one to
    // avoid a transient mask that the driver could reject even if the final combination is valid.
    for (int value : {0, 1}) {
      for (const auto& control : controls_) {
        if (selected(control) == value) {
          if (const int error = SetControl(control.path, value)) return error;
        }
      }
    }
    return SetControl(device_.enable, 1);
  }

  /// Some IIO buffers retain unread scans after disable. Empty the queue before changing the
  /// decoder, including when reactivation would use the same number of bytes per scan.
  int DiscardScans() const {
    std::array<std::uint8_t, 16 * 1024> data;
    for (int attempt = 0; attempt < 256; ++attempt) {
      const auto count = read(fd_, data.data(), data.size());
      if (count == 0 || (count < 0 && errno == EAGAIN)) return 0;
      if (count < 0 && errno != EINTR) return errno;
    }
    return EIO;
  }

  std::optional<Code> ReplaceLayout(SensorKind added, const Layout& proposed) {
    if (!IsOpen()) {
      if (const auto failure = Open()) return failure;
      if (const int error = DiscardScans()) return IioError(error, Code::StartFailed);
      if (const int error = EnableLayout(proposed)) return IioError(error, Code::StartFailed);
      return StartReader(proposed);
    }

    // Quiesce the old decoder while retaining the device lock and all existing receivers.
    StopReader();
    {
      std::lock_guard lock(mutex_);
      if (faulted_) return Code::ReadFailed;
      for (auto& [kind, route] : routes_) {
        if (kind != added) route.discontinuity = true;
      }
    }

    int error = SetControl(device_.enable, 0);
    if (!error) error = DiscardScans();
    const bool mask_may_have_changed = error == 0;
    if (!error) error = EnableLayout(proposed);
    const auto failure = error ? std::optional{IioError(error, Code::StartFailed, mask_may_have_changed)} :
                                 StartReader(proposed);
    if (!failure) return std::nullopt;

    // Only the new receiver sees the configuration rejection. The existing receivers either resume
    // on the previous layout or receive a terminal read error if that layout cannot be restored.
    if (mask_may_have_changed) {
      error = SetControl(device_.enable, 0);
      if (!error) error = DiscardScans();
      if (!error) error = EnableLayout(layout_);
    } else {
      error = SetControl(device_.enable, 1);
    }
    if (error || StartReader(layout_)) {
      {
        std::lock_guard lock(mutex_);
        routes_.at(added).receiver = {};
      }
      Release();
      FailAll({Code::ReadFailed, "The previous IIO scan configuration could not be restored."});
    }
    return failure;
  }

  void Detach(SensorKind kind, std::uint64_t id) {
    bool empty;
    {
      std::lock_guard lock(mutex_);
      const auto found = routes_.find(kind);
      if (found == routes_.end() || found->second.id != id) return;
      routes_.erase(found);
      empty = routes_.empty();
    }
    // Retaining the installed mask avoids interrupting a surviving stream or reconfiguring on
    // rate changes for one kind. Only the last receiver releases the original buffer settings.
    if (empty) Release();
  }

  void Release() {
    StopReader();
    if (!controls_.empty()) {
      const auto error = SetControl(device_.enable, 0);
      if (!error || Read<int>(device_.enable) == 0) {
        DiscardScans();
        for (int value : {0, 1}) {
          for (const auto& control : controls_) {
            if (control.original == value) SetControl(control.path, value);
          }
        }
      }
      controls_.clear();
    }
    if (fd_ >= 0) close(std::exchange(fd_, -1));
  }

  std::optional<Code> StartReader(const Layout& layout) {
    if (pipe2(wakeup_.data(), O_CLOEXEC | O_NONBLOCK) != 0) return Code::StartFailed;
    try {
      std::vector<std::uint8_t> bytes(layout.bytes * 64);
      worker_ = std::jthread([this, layout, bytes = std::move(bytes)](std::stop_token stop) mutable {
        ReadScans(layout, bytes, stop);
      });
    } catch (const std::exception&) {
      StopReader();
      return Code::StartFailed;
    }
    return std::nullopt;
  }

  void StopReader() {
    worker_.request_stop();
    if (worker_.joinable()) worker_.join();
    for (auto& fd : wakeup_) {
      if (fd >= 0) close(std::exchange(fd, -1));
    }
  }

  void ReadScans(const Layout& layout, std::vector<std::uint8_t>& bytes, std::stop_token stop) {
    std::stop_callback wake(stop, [this] {
      const char value = 0;
      while (write(wakeup_[1], &value, sizeof(value)) < 0 && errno == EINTR) {}
    });
    std::array<pollfd, 2> descriptors{{{fd_, POLLIN, 0}, {wakeup_[0], POLLIN, 0}}};
    while (!stop.stop_requested()) {
      const int ready = poll(descriptors.data(), descriptors.size(), -1);
      if (stop.stop_requested()) return;
      if (ready < 0 && errno == EINTR) continue;
      if (ready < 0 || !(descriptors[0].revents & POLLIN) ||
          (descriptors[0].revents & (POLLERR | POLLHUP | POLLNVAL)))
        break;
      const auto count = read(fd_, bytes.data(), bytes.size());
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (count <= 0 || static_cast<size_t>(count) % layout.bytes != 0) break;
      for (size_t offset = 0; offset < static_cast<size_t>(count); offset += layout.bytes) {
        if (stop.stop_requested()) return;
        const auto* scan = bytes.data() + offset;
        const auto ticks = std::bit_cast<std::int64_t>(layout.timestamp.Bits(scan));
        if (ticks < 0) {
          if (!stop.stop_requested()) FailAll(Error(Code::ReadFailed));
          return;
        }
        if (ticks <= last_ticks_) continue;
        last_ticks_ = ticks;
        Dispatch(layout, scan, {std::chrono::nanoseconds(ticks), device_.clock});
      }
    }
    if (!stop.stop_requested()) FailAll(Error(Code::ReadFailed));
  }

  void Dispatch(const Layout& layout, const std::uint8_t* scan, SampleTime time) {
    std::lock_guard lock(mutex_);
    for (const auto& [kind, source] : layout.sources) {
      const auto found = routes_.find(kind);
      if (found == routes_.end() || !found->second.receiver) continue;
      auto& route = found->second;
      if (!Deliver(kind, source, route.receiver, scan, time, std::exchange(route.discontinuity, false)))
        FailRoute(route, Error(Code::ReadFailed));
    }
  }

  static void FailRoute(Route& route, const SensorError& error) {
    if (auto receive = std::exchange(route.receiver, {}))
      receive(SensorResult<Packet>::Failure(error));
  }

  void FailAll(const SensorError& error) {
    std::lock_guard lock(mutex_);
    faulted_ = true;
    for (auto& [kind, route] : routes_) FailRoute(route, error);
  }

  Device device_;
  fs::path node_;
  IioAttributeWriter write_;
  Layout layout_;
  std::vector<Control> controls_;
  int fd_ = -1;
  std::array<int, 2> wakeup_{-1, -1};
  std::jthread worker_;
  std::int64_t last_ticks_ = -1;  // Only the reader writes this value, across layout changes.
  std::uint64_t next_id_ = 1;
  std::mutex mutex_;
  std::map<SensorKind, Route> routes_;
  bool faulted_ = false;
};

class LinuxBackend final : public PlatformBackend {
public:
  LinuxBackend(fs::path devices, fs::path nodes, IioAttributeWriter write)
      : devices_(std::move(devices)), nodes_(std::move(nodes)), write_(std::move(write)) {}

  SensorResult<SensorCapabilities> Query(Source source) override {
    using Result = SensorResult<SensorCapabilities>;
    if (source.kind == SensorKind::Proximity) return proxy_.Query();
    const auto names = Channels(source.kind);
    if (!names) return Result::Success(Unsupported(Availability::UnsupportedSensor));
    if (source.selection != 0) return Result::Success(Unsupported(Availability::UnsupportedConfiguration));
    const auto candidate = FindCandidate(devices_, source.kind, *names);
    auto capability = Capability(candidate ? Availability::Available : Availability::Unavailable,
                                 SensorAccess::Unknown, SensorMode::Latest);
    capability.modes.push_back(SensorMode::Batches);
    return Result::Success(std::move(capability));
  }

  SensorResult<StopAcquisition> Start(Source source, int, Receiver receiver) override {
    using Result = SensorResult<StopAcquisition>;
    if (source.kind == SensorKind::Proximity) return proxy_.Start(std::move(receiver));
    const auto names = Channels(source.kind);
    if (!names) return Result::Failure(Error(Code::UnsupportedSensor));
    if (source.selection != 0) return Result::Failure(Error(Code::UnsupportedConfiguration));
    auto candidate = FindCandidate(devices_, source.kind, *names);
    if (!candidate) return Result::Failure(Error(Code::Unavailable));

    std::erase_if(buffers_, [](const auto& entry) { return entry.second.expired(); });
    auto& current = buffers_[candidate->device.path];
    auto buffer = current.lock();
    if (!buffer || !buffer->IsOpen()) {
      const auto node = nodes_ / candidate->device.path.filename();
      buffer = std::make_shared<IioBuffer>(std::move(candidate->device), node, write_);
      current = buffer;
    }
    return buffer->Attach(source.kind, std::move(candidate->source), std::move(receiver));
  }

private:
  SensorProxy proxy_;
  fs::path devices_;
  fs::path nodes_;
  IioAttributeWriter write_;
  std::map<fs::path, std::weak_ptr<IioBuffer>> buffers_;
};

} // namespace

std::shared_ptr<PlatformBackend> CreateLinuxBackend(fs::path devices, fs::path nodes, IioAttributeWriter write) {
  if (!write) write = WriteAttribute;
  return std::make_shared<LinuxBackend>(std::move(devices), std::move(nodes), std::move(write));
}

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime&) {
  return CreateLinuxBackend("/sys/bus/iio/devices", "/dev");
}

} // namespace huxerui::sensors::detail
