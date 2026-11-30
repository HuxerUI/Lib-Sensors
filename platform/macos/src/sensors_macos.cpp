#include "../../../src/platform_backend.h"

#include <cmath>
#include <limits>

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <IOKit/hid/IOHIDManager.h>
#include <IOKit/hid/IOHIDUsageTables.h>
#include <mach/mach_time.h>

namespace huxerui::sensors::detail {
namespace {

using Availability = SensorAvailability;
using Code = SensorErrorCode;

struct ReleaseCF {
  void operator()(CFTypeRef value) const { CFRelease(value); }
};

template <class Ref> using CFHandle = std::unique_ptr<std::remove_pointer_t<Ref>, ReleaseCF>;

struct Usage {
  std::uint32_t collection;
  std::uint32_t field;
  double conversion;
  bool on_change = false;
};

/// HID Sensor usages define default units even when the report descriptor omits the Unit item.
std::optional<Usage> FindUsage(SensorKind kind) {
  switch (kind) {
    case SensorKind::Pressure:
      return Usage{kHIDUsage_Snsr_Environmental_AtmosphericPressure,
                   kHIDUsage_Snsr_Data_Environmental_AtmosphericPressure, 100000};
    case SensorKind::AmbientTemperature:
      return Usage{kHIDUsage_Snsr_Environmental_Temperature, kHIDUsage_Snsr_Data_Environmental_Temperature, 1};
    case SensorKind::RelativeHumidity:
      return Usage{kHIDUsage_Snsr_Environmental_Humidity, kHIDUsage_Snsr_Data_Environmental_RelativeHumidity, 1};
    case SensorKind::Illuminance:
      return Usage{kHIDUsage_Snsr_Light_AmbientLight, kHIDUsage_Snsr_Data_Light_Illuminance, 1};
    case SensorKind::HumanPresence:
      return Usage{kHIDUsage_Snsr_Biometric_HumanPresence, kHIDUsage_Snsr_Data_Biometric_HumanPresence, 1, true};
    default:
      return std::nullopt;
  }
}

bool InSensorCollection(IOHIDElementRef element, std::uint32_t usage) {
  for (auto parent = IOHIDElementGetParent(element); parent; parent = IOHIDElementGetParent(parent)) {
    if (IOHIDElementGetUsagePage(parent) == kHIDPage_Sensor && IOHIDElementGetUsage(parent) == usage) return true;
  }
  return false;
}

struct Binding {
  CFHandle<IOHIDElementRef> element;
  double scale;
  double offset;
};

/// Select one absolute input element from the expected sensor collection. Explicit unit overrides and
/// ambiguous descriptors need an independent normalization before they can be used with the public API.
std::optional<Binding> Bind(IOHIDDeviceRef device, Usage usage) {
  const CFHandle<CFArrayRef> elements(IOHIDDeviceCopyMatchingElements(device, nullptr, kIOHIDOptionsTypeNone));
  if (!elements) return std::nullopt;
  std::optional<Binding> binding;
  for (CFIndex index = 0; index < CFArrayGetCount(elements.get()); ++index) {
    const auto element = static_cast<IOHIDElementRef>(const_cast<void*>(CFArrayGetValueAtIndex(elements.get(), index)));
    if (IOHIDElementGetType(element) != kIOHIDElementTypeInput_Misc ||
        IOHIDElementGetUsagePage(element) != kHIDPage_Sensor || IOHIDElementGetUsage(element) != usage.field ||
        IOHIDElementIsRelative(element) || IOHIDElementIsArray(element) || !InSensorCollection(element, usage.collection))
      continue;
    if (binding || IOHIDElementGetUnit(element) != 0) return std::nullopt;
    const auto lower = static_cast<double>(IOHIDElementGetLogicalMin(element));
    const auto upper = static_cast<double>(IOHIDElementGetLogicalMax(element));
    if (upper <= lower || IOHIDElementGetReportSize(element) > 32) return std::nullopt;
    // HID encodes the decimal exponent as a four-bit signed integer.
    const auto exponent_bits = IOHIDElementGetUnitExponent(element) & 0xF;
    const int exponent = static_cast<int>(exponent_bits) - (exponent_bits >= 8 ? 16 : 0);
    if (usage.on_change && (lower != 0 || upper != 1 || exponent != 0)) return std::nullopt;
    const auto physical_lower = static_cast<double>(IOHIDElementGetPhysicalMin(element));
    const auto physical_upper = static_cast<double>(IOHIDElementGetPhysicalMax(element));
    const double units = std::pow(10.0, exponent) * usage.conversion;
    double scale = units;
    double offset = 0;
    if (!usage.on_change && (physical_lower != 0 || physical_upper != 0)) {
      if (physical_upper <= physical_lower) return std::nullopt;
      scale *= (physical_upper - physical_lower) / (upper - lower);
      offset = physical_lower * units - lower * scale;
    }
    CFRetain(element);
    binding.emplace(Binding{CFHandle<IOHIDElementRef>(element), scale, offset});
  }
  return binding;
}

CFHandle<IOHIDDeviceRef> FindDevice(Usage usage) {
  const CFHandle<IOHIDManagerRef> manager(IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone));
  if (!manager) return {};
  const int page = kHIDPage_Sensor;
  const CFHandle<CFNumberRef> number(CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &page));
  const void* keys[] = {CFSTR(kIOHIDDeviceUsagePageKey)};
  const void* values[] = {number.get()};
  const CFHandle<CFDictionaryRef> match(CFDictionaryCreate(kCFAllocatorDefault, keys, values, 1,
                                  &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks));
  IOHIDManagerSetDeviceMatching(manager.get(), match.get());
  const CFHandle<CFSetRef> devices(IOHIDManagerCopyDevices(manager.get()));
  if (!devices) return {};
  std::vector<const void*> entries(static_cast<size_t>(CFSetGetCount(devices.get())));
  if (entries.empty()) return {};
  CFSetGetValues(devices.get(), entries.data());

  // Open an independent handle only during acquisition. Keep selection stable across enumeration order.
  std::uint64_t selected_id = std::numeric_limits<std::uint64_t>::max();
  io_service_t selected = IO_OBJECT_NULL;
  for (auto entry : entries) {
    const auto device = static_cast<IOHIDDeviceRef>(const_cast<void*>(entry));
    const auto service = IOHIDDeviceGetService(device);
    std::uint64_t id = 0;
    if (!service || IORegistryEntryGetRegistryEntryID(service, &id) != KERN_SUCCESS || id >= selected_id ||
        !Bind(device, usage))
      continue;
    selected_id = id;
    selected = service;
  }
  return CFHandle<IOHIDDeviceRef>(selected ? IOHIDDeviceCreate(kCFAllocatorDefault, selected) : nullptr);
}

SensorError HIDError(IOReturn result, Code fallback) {
  auto code = fallback;
  if (result == kIOReturnNotPermitted || result == kIOReturnNotPrivileged) code = Code::PermissionDenied;
  if (result == kIOReturnNoDevice || result == kIOReturnOffline) code = Code::Unavailable;
  if (result == kIOReturnExclusiveAccess) code = Code::ConfigurationConflict;
  auto error = Error(code);
  error.message += " IOKit result " + std::to_string(result) + ".";
  return error;
}

/// Owns a nonexclusive HID connection and its callbacks on the application run loop. No descriptor
/// properties or reporting settings are changed by the library.
struct Acquisition {
  Acquisition(SensorKind kind, CFHandle<IOHIDDeviceRef> device, Binding binding, Receiver receiver)
      : kind(kind), device(std::move(device)), binding(std::move(binding)), receiver(std::move(receiver)) {}

  SensorKind kind;
  CFHandle<IOHIDDeviceRef> device;
  Binding binding;
  Receiver receiver;
  mach_timebase_info_data_t clock{};
  std::optional<bool> last_presence;
  bool open = false;

  ~Acquisition() { Stop(); }

  void Stop() {
    if (!std::exchange(open, false)) return;
    IOHIDDeviceUnscheduleFromRunLoop(device.get(), CFRunLoopGetMain(), kCFRunLoopCommonModes);
    IOHIDDeviceClose(device.get(), kIOHIDOptionsTypeNone);
  }

  void Read(IOHIDValueRef value) {
    const auto element = IOHIDValueGetElement(value);
    if (!CFEqual(element, binding.element.get())) return;
    const auto raw = IOHIDValueGetIntegerValue(value);
    if (raw < IOHIDElementGetLogicalMin(element) || raw > IOHIDElementGetLogicalMax(element)) return;
    if (kind == SensorKind::HumanPresence) {
      const bool present = raw != 0;
      if (last_presence && present == *last_presence) return;
      last_presence = present;
      const auto now = ObserveNow();
      Publish(receiver, HumanPresenceSample{present ? HumanPresenceState::Present : HumanPresenceState::Absent, now},
              now);
      return;
    }
    // IOHIDValue timestamps are in mach absolute time units. Convert the source timestamp without
    // substituting the time at which the application run loop handles the report.
    const auto ticks = static_cast<unsigned __int128>(IOHIDValueGetTimeStamp(value)) * clock.numer / clock.denom;
    if (ticks == 0 || ticks > std::numeric_limits<std::int64_t>::max()) {
      receiver(SensorResult<Packet>::Failure(Error(Code::ReadFailed)));
      return;
    }
    const SampleTime time{std::chrono::nanoseconds(static_cast<std::int64_t>(ticks)), platform_clock};
    const double measure = static_cast<double>(raw) * binding.scale + binding.offset;
    switch (kind) {
      case SensorKind::Pressure: Publish(receiver, PressureSample{measure, time}, time); break;
      case SensorKind::AmbientTemperature: Publish(receiver, AmbientTemperatureSample{measure, time}, time); break;
      case SensorKind::RelativeHumidity: Publish(receiver, RelativeHumiditySample{measure, time}, time); break;
      case SensorKind::Illuminance: Publish(receiver, IlluminanceSample{measure, time}, time); break;
      default: break;
    }
  }
};

class MacOSBackend final : public PlatformBackend {
public:
  SensorResult<SensorCapabilities> Query(Source source) override {
    const auto usage = FindUsage(source.kind);
    if (!usage) return SensorResult<SensorCapabilities>::Success(Unsupported(Availability::UnsupportedSensor));
    auto capability = Capability(FindDevice(*usage) ? Availability::Available : Availability::Unavailable,
                                 SensorAccess::Unknown, SensorMode::Latest);
    if (!usage->on_change) capability.modes.push_back(SensorMode::Batches);
    return SensorResult<SensorCapabilities>::Success(std::move(capability));
  }

  SensorResult<StopAcquisition> Start(Source source, int, Receiver receiver) override {
    using Result = SensorResult<StopAcquisition>;
    const auto usage = FindUsage(source.kind);
    if (!usage) return Result::Failure(Error(Code::UnsupportedSensor));
    auto device = FindDevice(*usage);
    if (!device) return Result::Failure(Error(Code::Unavailable));
    auto binding = Bind(device.get(), *usage);
    if (!binding) return Result::Failure(Error(Code::Unavailable));
    auto acquisition = std::make_shared<Acquisition>(source.kind, std::move(device), std::move(*binding),
                                                     std::move(receiver));
    if (mach_timebase_info(&acquisition->clock) != KERN_SUCCESS || acquisition->clock.denom == 0)
      return Result::Failure(Error(Code::StartFailed));
    const auto opened = IOHIDDeviceOpen(acquisition->device.get(), kIOHIDOptionsTypeNone);
    if (opened != kIOReturnSuccess) return Result::Failure(HIDError(opened, Code::StartFailed));
    acquisition->open = true;
    IOHIDDeviceRegisterRemovalCallback(acquisition->device.get(), +[](void* context, IOReturn, void*) {
      auto& stream = *static_cast<Acquisition*>(context);
      stream.receiver(SensorResult<Packet>::Failure(Error(Code::Unavailable)));
    }, acquisition.get());
    IOHIDDeviceRegisterInputValueCallback(acquisition->device.get(),
        +[](void* context, IOReturn result, void*, IOHIDValueRef value) {
          auto& stream = *static_cast<Acquisition*>(context);
          if (result == kIOReturnSuccess && value) stream.Read(value);
          else stream.receiver(SensorResult<Packet>::Failure(HIDError(result, Code::ReadFailed)));
        }, acquisition.get());
    IOHIDDeviceScheduleWithRunLoop(acquisition->device.get(), CFRunLoopGetMain(), kCFRunLoopCommonModes);
    if (usage->on_change) {
      IOHIDValueRef initial = nullptr;
      if (IOHIDDeviceGetValue(acquisition->device.get(), acquisition->binding.element.get(), &initial) ==
          kIOReturnSuccess && initial && IOHIDValueGetTimeStamp(initial) > 0)
        acquisition->Read(initial);
    }
    return Result::Success([acquisition = std::move(acquisition)] { acquisition->Stop(); });
  }
};

} // namespace

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime&) {
  return std::make_shared<MacOSBackend>();
}

} // namespace huxerui::sensors::detail
