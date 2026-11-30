#include "platform_backend.h"

#include <algorithm>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>

#include <huxerui/platform_registry.h>

#if defined(__APPLE__)
#include <TargetConditionals.h>
#endif

namespace huxerui::sensors::detail {

namespace {

constexpr char platform_module[] = "sensors/Platform";
constexpr std::size_t maximum_capacity = 4096;
constexpr auto maximum_latency = std::chrono::minutes(1);

bool ValidSource(Source source) {
  if (source.kind < SensorKind::Accelerometer || source.kind > SensorKind::StationaryDetected) return false;
  switch (source.kind) {
    case SensorKind::Attitude:
    case SensorKind::Heading:
      return source.selection >= 0 && source.selection <= 1;
    case SensorKind::MagneticField:
      return source.selection >= 0 && source.selection <= 2;
    default:
      return source.selection == 0;
  }
}

std::optional<SensorErrorCode> UnsupportedError(const SensorCapabilities& capabilities, SensorMode mode) {
  switch (capabilities.availability) {
    case SensorAvailability::UnsupportedPlatform: return SensorErrorCode::UnsupportedPlatform;
    case SensorAvailability::UnsupportedSensor: return SensorErrorCode::UnsupportedSensor;
    case SensorAvailability::UnsupportedConfiguration: return SensorErrorCode::UnsupportedConfiguration;
    default: break;
  }
  if (std::ranges::find(capabilities.modes, mode) == capabilities.modes.end())
    return SensorErrorCode::UnsupportedMode;
  return {};
}

std::optional<SensorErrorCode> AccessError(const SensorCapabilities& capabilities) {
  if (capabilities.availability == SensorAvailability::Unavailable) return SensorErrorCode::Unavailable;
  if (capabilities.access == SensorAccess::Denied || capabilities.access == SensorAccess::Restricted)
    return SensorErrorCode::PermissionDenied;
  return {};
}

void RecordLoss(std::optional<SensorGap>& gap, std::optional<std::size_t> lost) {
  if (!gap) {
    gap = SensorGap{.dropped = lost};
  } else if (gap->dropped && lost) {
    *gap->dropped += *lost;
  } else {
    gap->dropped.reset();
  }
}

struct PendingDelivery {
  std::optional<Packet> latest;
  std::deque<Packet> ordered;
  std::optional<SensorError> error;
  std::size_t dropped = 0;
  bool discontinuity = false;
};

/// Owns a bounded slot per active generation. Platform callbacks never access subscribers or wait for the application
/// thread. The posted drain flag and slots share a lock so arriving data cannot miss a wake-up.
class Mailbox {
public:
  explicit Mailbox(std::function<void()> schedule) : schedule_(std::move(schedule)) {}

  void Open(std::uint64_t generation, SensorMode mode, bool periodic) {
    std::lock_guard lock(mutex_);
    slots_.emplace(generation, Slot{.one_shot = mode == SensorMode::OneShot, .periodic = periodic});
  }

  void Configure(std::uint64_t generation, bool latest, std::size_t capacity) {
    std::lock_guard lock(mutex_);
    auto& slot = slots_.at(generation);
    slot.latest = latest;
    slot.capacity = capacity;
    if (!latest) slot.pending.latest.reset();
    Trim(slot);
  }

  bool Completed(std::uint64_t generation) const {
    std::lock_guard lock(mutex_);
    const auto found = slots_.find(generation);
    return found == slots_.end() || found->second.completed;
  }

  void Close(std::uint64_t generation) {
    std::lock_guard lock(mutex_);
    slots_.erase(generation);
  }

  void Submit(std::uint64_t generation, SensorResult<Packet> result) {
    bool schedule = false;
    {
      std::lock_guard lock(mutex_);
      const auto found = slots_.find(generation);
      if (found == slots_.end() || found->second.completed) return;
      auto& slot = found->second;
      if (!result.Succeeded()) {
        slot.pending = PendingDelivery{.error = std::move(result).Error()};
        slot.completed = true;
      } else {
        auto packet = std::move(result).Value();
        if (slot.periodic) {
          if (slot.last_sample && packet.time.clock_domain == slot.last_sample->clock_domain &&
              packet.time.ticks <= slot.last_sample->ticks) return;
          slot.last_sample = packet.time;
        }
        if (slot.latest) slot.pending.latest = packet;
        if (slot.capacity) {
          if (packet.discontinuity) {
            slot.pending.ordered.clear();
            slot.pending.dropped = 0;
            slot.pending.discontinuity = true;
          }
          slot.pending.ordered.push_back(std::move(packet));
          Trim(slot);
        }
        slot.completed = slot.one_shot;
      }
      schedule = !std::exchange(drain_pending_, true);
    }
    if (schedule) schedule_();
  }

  std::vector<std::pair<std::uint64_t, PendingDelivery>> Drain() {
    std::lock_guard lock(mutex_);
    drain_pending_ = false;
    std::vector<std::pair<std::uint64_t, PendingDelivery>> ready;
    for (auto& [generation, slot] : slots_) {
      auto& pending = slot.pending;
      if (pending.error || pending.latest || !pending.ordered.empty())
        ready.emplace_back(generation, std::exchange(pending, {}));
    }
    return ready;
  }

private:
  struct Slot {
    PendingDelivery pending;
    bool one_shot = false;
    bool periodic = false;
    std::optional<SampleTime> last_sample;
    bool completed = false;
    bool latest = false;
    std::size_t capacity = 0;
  };

  static void Trim(Slot& slot) {
    while (slot.pending.ordered.size() > slot.capacity) {
      slot.pending.ordered.pop_front();
      if (slot.capacity) ++slot.pending.dropped;
    }
    if (!slot.capacity) {
      slot.pending.dropped = 0;
      slot.pending.discontinuity = false;
    }
  }

  std::function<void()> schedule_;
  mutable std::mutex mutex_;
  std::map<std::uint64_t, Slot> slots_;
  bool drain_pending_ = false;
};

struct Subscriber {
  Source source;
  SensorMode mode;
  int rate_hz;
  BatchOptions limits;
  std::shared_ptr<DeliveryCallback> callback;
  std::uint64_t generation = 0;
  std::optional<SampleTime> last_sample;
  std::chrono::nanoseconds next_due{};
  std::deque<std::any> batch;
  std::optional<SensorGap> gap;
  TaskHandle timer;
  bool timer_pending = false;
  bool admission_error_pending = false;
};

struct ActiveSource {
  std::uint64_t generation;
  int rate_hz;
  StopAcquisition stop;
};

/// Preserve phase while skipping missed periods. Use platform time for pacing and reject duplicate or reversed
/// readings in the same clock domain, including when a source has been restarted for a new sampling rate.
bool AcceptSample(Subscriber& subscriber, SampleTime time) {
  if (subscriber.rate_hz == 0) return true;
  const auto spacing = std::chrono::nanoseconds(1'000'000'000) / subscriber.rate_hz;
  if (!subscriber.last_sample || subscriber.last_sample->clock_domain != time.clock_domain) {
    if (subscriber.last_sample && subscriber.mode == SensorMode::Batches) {
      subscriber.batch.clear();
      subscriber.gap = SensorGap{.discontinuity = true};
    }
    subscriber.next_due = time.ticks;
  } else if (time.ticks <= subscriber.last_sample->ticks || time.ticks < subscriber.next_due) {
    return false;
  }
  subscriber.last_sample = time;
  subscriber.next_due += ((time.ticks - subscriber.next_due) / spacing + 1) * spacing;
  return true;
}

} // namespace

SensorError Error(SensorErrorCode code) {
  switch (code) {
    case SensorErrorCode::InvalidArgument: return {code, "Invalid sensor argument."};
    case SensorErrorCode::Closed: return {code, "The application sensor service has closed."};
    case SensorErrorCode::QueryFailed: return {code, "The platform sensor query failed."};
    case SensorErrorCode::UnsupportedPlatform: return {code, "Sensors are unsupported on this platform."};
    case SensorErrorCode::UnsupportedSensor: return {code, "This sensor kind is unsupported."};
    case SensorErrorCode::UnsupportedConfiguration: return {code, "The sensor source selection is unsupported."};
    case SensorErrorCode::UnsupportedMode: return {code, "The sensor delivery mode is unsupported."};
    case SensorErrorCode::Unavailable: return {code, "The required sensor is unavailable."};
    case SensorErrorCode::PermissionRequired: return {code, "The application must obtain sensor authorization."};
    case SensorErrorCode::PermissionDenied: return {code, "Sensor access was denied or restricted."};
    case SensorErrorCode::ConfigurationMissing: return {code, "The application is missing a sensor declaration."};
    case SensorErrorCode::ConfigurationConflict: return {code, "A sensor stream is already using another configuration."};
    case SensorErrorCode::StartFailed: return {code, "The platform could not start the sensor."};
    case SensorErrorCode::ReadFailed: return {code, "The platform could not read the sensor."};
  }
  return {code, "Unknown sensor error."};
}

SensorCapabilities Unsupported(SensorAvailability status) {
  return {.availability = status};
}

SensorCapabilities Capability(SensorAvailability status, SensorAccess access, SensorMode mode) {
  return {.availability = status, .access = access, .modes = {mode}};
}

StopAcquisition PlatformBackend::QuerySteps(HistoryInterval, SensorCallback<StepCountInterval> completion) {
  completion(SensorResult<StepCountInterval>::Failure(Error(SensorErrorCode::UnsupportedMode)));
  return {};
}

#if !defined(__ANDROID__) && !defined(__EMSCRIPTEN__) && !defined(_WIN32) && !defined(__linux__) && \
    !(defined(__APPLE__) && (TARGET_OS_IOS || TARGET_OS_OSX))
namespace {
class UnsupportedBackend final : public PlatformBackend {
public:
  SensorResult<SensorCapabilities> Query(Source) override {
    return SensorResult<SensorCapabilities>::Success(Unsupported(SensorAvailability::UnsupportedPlatform));
  }

  SensorResult<StopAcquisition> Start(Source, int, Receiver) override {
    return SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::UnsupportedPlatform));
  }
};
} // namespace

std::shared_ptr<PlatformBackend> CreatePlatformBackend(Runtime&) {
  return std::make_shared<UnsupportedBackend>();
}
#endif

class Service final : public std::enable_shared_from_this<Service> {
public:
  explicit Service(TaskScope tasks)
      : tasks_(std::move(tasks)), thread_(std::this_thread::get_id()) {}

  ~Service() {
    for (auto& [id, subscriber] : subscribers_) subscriber.timer.Cancel();
    while (!active_.empty()) CloseSource(active_.begin()->first);
  }

  void Initialize() {
    mailbox_ = std::make_shared<Mailbox>([tasks = tasks_, weak = weak_from_this()] {
      tasks.Post([weak] {
        if (auto service = weak.lock()) service->Drain();
      });
    });
  }

  SensorResult<SensorCapabilities> Query(Source source) {
    RequireThread();
    if (!ValidSource(source))
      return SensorResult<SensorCapabilities>::Failure(Error(SensorErrorCode::InvalidArgument));
    try {
      if (!backend_) backend_ = OpenPlatformModule<std::shared_ptr<PlatformBackend>>(platform_module);
      return backend_->Query(backend_->CanonicalSource(source));
    } catch (const std::exception& error) {
      return SensorResult<SensorCapabilities>::Failure({SensorErrorCode::QueryFailed, error.what()});
    }
  }

  SensorResult<Subscription> Admit(Source source, SensorMode mode, int rate, BatchOptions limits,
                                   DeliveryCallback callback) {
    RequireThread();
    if (!callback || !ValidSource(source) || rate < 0 || rate > 100 ||
        (IsPeriodic(source.kind) && rate == 0) ||
        limits.max_samples == 0 || limits.max_samples > limits.capacity || limits.capacity > maximum_capacity ||
        limits.max_latency.count() < 0 || limits.max_latency > maximum_latency)
      return SensorResult<Subscription>::Failure(Error(SensorErrorCode::InvalidArgument));

    const auto capabilities = Query(source);
    if (capabilities.Succeeded()) {
      if (const auto unsupported = UnsupportedError(capabilities.Value(), mode))
        return SensorResult<Subscription>::Failure(Error(*unsupported));
    }

    if (backend_) source = backend_->CanonicalSource(source);
    const auto id = next_id_++;
    auto& subscriber = subscribers_.emplace(
        id, Subscriber{source, mode, rate, limits, std::make_shared<DeliveryCallback>(std::move(callback))})
        .first->second;
    const auto unavailable = capabilities.Succeeded() ? AccessError(capabilities.Value()) : std::nullopt;
    if (unavailable) {
      // An admitted failure owns a subscription until its queued callback runs. Keep it out of any live generation.
      subscriber.admission_error_pending = true;
      tasks_.Post([weak = weak_from_this(), id, error = Error(*unavailable)] {
        if (auto service = weak.lock()) service->Fail(id, error);
      });
    } else {
      const auto found = active_.find(source);
      if (found != active_.end() && !mailbox_->Completed(found->second.generation))
        subscriber.generation = found->second.generation;
      ScheduleReconcile();
    }
    return SensorResult<Subscription>::Success(Subscription(weak_from_this(), id));
  }

  void Remove(std::uint64_t id) noexcept {
    if (std::this_thread::get_id() != thread_) std::terminate();
    const auto found = subscribers_.find(id);
    if (found == subscribers_.end()) return;
    const auto source = found->second.source;
    found->second.timer.Cancel();
    subscribers_.erase(found);
    const auto active = active_.find(source);
    if (active != active_.end() && std::ranges::none_of(subscribers_, [&](const auto& entry) {
          return entry.second.generation == active->second.generation;
        })) CloseSource(source);
    ScheduleReconcile();
  }

  void OnLifecycle(ApplicationLifecycleState state) {
    const bool background = state == ApplicationLifecycleState::Background;
    if (background == background_) return;
    background_ = background;
    if (background) {
      while (!active_.empty()) {
        const auto source = active_.begin()->first;
        Discontinue(active_.begin()->second.generation);
        CloseSource(source);
      }
    } else {
      ScheduleReconcile();
    }
  }

  StopAcquisition StartHistory(HistoryInterval interval, SensorCallback<StepCountInterval> completion) {
    if (interval.start >= interval.end) {
      completion(SensorResult<StepCountInterval>::Failure(Error(SensorErrorCode::InvalidArgument)));
      return {};
    }
    const auto capabilities = Query({SensorKind::StepCount});
    if (!capabilities.Succeeded()) {
      completion(SensorResult<StepCountInterval>::Failure(capabilities.Error()));
      return {};
    }
    auto error = UnsupportedError(capabilities.Value(), SensorMode::Historical);
    if (!error) error = AccessError(capabilities.Value());
    if (error) {
      completion(SensorResult<StepCountInterval>::Failure(Error(*error)));
      return {};
    }
    return backend_->QuerySteps(interval, std::move(completion));
  }

private:
  void RequireThread() const {
    if (std::this_thread::get_id() != thread_)
      throw std::logic_error("Sensor service operations require the application thread.");
  }

  static bool IsPeriodic(SensorKind kind) {
    return kind >= SensorKind::Accelerometer && kind <= SensorKind::RelativeHumidity;
  }

  void ScheduleReconcile() {
    if (background_ || reconcile_pending_ || subscribers_.empty()) return;
    reconcile_pending_ = true;
    tasks_.Post([weak = weak_from_this()] {
      if (auto service = weak.lock()) {
        service->reconcile_pending_ = false;
        service->Reconcile();
      }
    });
  }

  void Reconcile() {
    OnLifecycle(UseApplication().LifecycleState());
    if (background_) return;
    std::set<Source> sources;
    for (const auto& [id, subscriber] : subscribers_) sources.insert(subscriber.source);
    for (Source source : sources) ReconcileSource(source);
  }

  std::vector<std::uint64_t> Members(std::uint64_t generation) const {
    std::vector<std::uint64_t> ids;
    for (const auto& [id, subscriber] : subscribers_)
      if (subscriber.generation == generation) ids.push_back(id);
    return ids;
  }

  void ReconcileSource(Source source) {
    std::vector<std::uint64_t> ids;
    int rate = 0;
    bool latest = false;
    std::size_t capacity = 0;
    for (const auto& [id, subscriber] : subscribers_) {
      if (subscriber.source != source || subscriber.admission_error_pending) continue;
      ids.push_back(id);
      rate = std::max(rate, subscriber.rate_hz);
      if (subscriber.mode == SensorMode::Latest || subscriber.mode == SensorMode::OneShot) latest = true;
      else capacity = std::max(capacity, subscriber.limits.capacity);
    }
    if (ids.empty()) return;

    if (const auto active = active_.find(source); active != active_.end()) {
      if (mailbox_->Completed(active->second.generation)) return;
      if (active->second.rate_hz == rate) {
        for (auto id : ids) subscribers_.at(id).generation = active->second.generation;
        mailbox_->Configure(active->second.generation, latest, capacity);
        return;
      }
      Discontinue(active->second.generation);
      CloseSource(source);
    }

    const auto generation = next_generation_++;
    for (auto id : ids) subscribers_.at(id).generation = generation;

    const auto capabilities = Query(source);
    if (!capabilities.Succeeded()) {
      FailGeneration(generation, {SensorErrorCode::StartFailed, capabilities.Error().message});
      return;
    }
    if (const auto error = AccessError(capabilities.Value())) {
      FailGeneration(generation, Error(*error));
      return;
    }
    for (auto id : ids) {
      const auto found = subscribers_.find(id);
      if (found == subscribers_.end()) continue;
      if (const auto unsupported = UnsupportedError(capabilities.Value(), found->second.mode))
        Fail(id, Error(*unsupported));
    }
    ids = Members(generation);
    if (ids.empty()) return;

    mailbox_->Open(generation, subscribers_.at(ids.front()).mode, IsPeriodic(source.kind));
    mailbox_->Configure(generation, latest, capacity);
    active_.emplace(source, ActiveSource{generation, rate, {}});
    auto receiver = [weak = std::weak_ptr<Mailbox>(mailbox_), generation](SensorResult<Packet> result) {
      if (auto mailbox = weak.lock()) mailbox->Submit(generation, std::move(result));
    };

    auto result = SensorResult<StopAcquisition>::Failure(Error(SensorErrorCode::StartFailed));
    try {
      result = backend_->Start(source, rate, std::move(receiver));
    } catch (const std::exception& error) {
      result = SensorResult<StopAcquisition>::Failure({SensorErrorCode::StartFailed, error.what()});
    }
    if (result.Succeeded()) {
      active_.at(source).stop = std::move(result).Value();
    } else {
      CloseSource(source);
      FailGeneration(generation, result.Error());
    }
  }

  void CloseSource(Source source) noexcept {
    auto entry = active_.extract(source);
    if (entry.empty()) return;
    mailbox_->Close(entry.mapped().generation);
    if (auto& stop = entry.mapped().stop) stop();
  }

  void Discontinue(std::uint64_t generation) {
    for (auto& [id, subscriber] : subscribers_) {
      if (subscriber.generation != generation) continue;
      subscriber.generation = 0;
      subscriber.timer.Cancel();
      subscriber.timer_pending = false;
      subscriber.next_due = subscriber.last_sample ? subscriber.last_sample->ticks : std::chrono::nanoseconds{};
      subscriber.batch.clear();
      if (subscriber.mode == SensorMode::Batches || subscriber.mode == SensorMode::Events)
        subscriber.gap = SensorGap{.discontinuity = true};
    }
  }

  void Drain() {
    auto ready = mailbox_->Drain();
    OnLifecycle(UseApplication().LifecycleState());
    if (background_) return;
    for (auto& [generation, delivery] : ready) {
      auto ids = Members(generation);
      for (auto id : ids) {
        const auto found = subscribers_.find(id);
        if (found == subscribers_.end() || found->second.generation != generation) continue;
        if (delivery.error) {
          Fail(id, *delivery.error);
        } else if (found->second.mode == SensorMode::OneShot && delivery.latest) {
          auto callback = found->second.callback;
          Remove(id);
          (*callback)(SensorResult<Delivery>::Success(Delivery{.reading = delivery.latest->reading}));
        } else if (found->second.mode == SensorMode::Latest) {
          if (delivery.latest && AcceptSample(found->second, delivery.latest->time)) {
            auto callback = found->second.callback;
            (*callback)(SensorResult<Delivery>::Success(Delivery{.reading = delivery.latest->reading}));
          }
        } else {
          DeliverOrdered(id, delivery);
        }
      }
    }
  }

  void DeliverOrdered(std::uint64_t id, const PendingDelivery& pending) {
    auto& subscriber = subscribers_.at(id);
    if (pending.discontinuity) {
      subscriber.timer.Cancel();
      subscriber.timer_pending = false;
      subscriber.batch.clear();
      subscriber.gap = SensorGap{.discontinuity = true};
    }
    if (pending.dropped)
      RecordLoss(subscriber.gap, subscriber.mode == SensorMode::Events
                                    ? std::optional{pending.dropped} : std::nullopt);
    for (const auto& packet : pending.ordered) {
      if (!AcceptSample(subscriber, packet.time)) continue;
      if (subscriber.batch.size() == subscriber.limits.capacity) {
        subscriber.batch.pop_front();
        RecordLoss(subscriber.gap, 1);
      }
      subscriber.batch.push_back(packet.reading);
    }

    Flush(id, false);
    const auto found = subscribers_.find(id);
    if (found != subscribers_.end() && !found->second.batch.empty() && !found->second.timer_pending) {
      found->second.timer_pending = true;
      found->second.timer = tasks_.Launch(FlushAfter(weak_from_this(), id, found->second.limits.max_latency));
    }
  }

  static Task<void> FlushAfter(std::weak_ptr<Service> weak, std::uint64_t id, std::chrono::milliseconds delay) {
    co_await Delay(delay);
    if (auto service = weak.lock()) {
      service->OnLifecycle(UseApplication().LifecycleState());
      service->Flush(id, true);
    }
  }

  void Flush(std::uint64_t id, bool timed) {
    while (true) {
      const auto found = subscribers_.find(id);
      if (found == subscribers_.end()) return;
      auto& subscriber = found->second;
      if (timed) subscriber.timer_pending = false;
      if (subscriber.batch.empty()) return;
      if (!timed && subscriber.limits.max_latency.count() != 0 &&
          subscriber.batch.size() < subscriber.limits.max_samples) return;

      if (!timed && subscriber.timer_pending) {
        subscriber.timer.Cancel();
        subscriber.timer_pending = false;
      }
      Delivery delivery{.gap = std::exchange(subscriber.gap, {})};
      const auto count = std::min(subscriber.batch.size(), subscriber.limits.max_samples);
      delivery.batch.reserve(count);
      for (std::size_t i = 0; i < count; ++i) {
        delivery.batch.push_back(std::move(subscriber.batch.front()));
        subscriber.batch.pop_front();
      }
      auto callback = subscriber.callback;
      (*callback)(SensorResult<Delivery>::Success(std::move(delivery)));
    }
  }

  void Fail(std::uint64_t id, SensorError error) {
    const auto found = subscribers_.find(id);
    if (found == subscribers_.end()) return;
    auto callback = found->second.callback;
    Remove(id);
    (*callback)(SensorResult<Delivery>::Failure(std::move(error)));
  }

  void FailGeneration(std::uint64_t generation, const SensorError& error) {
    for (auto id : Members(generation)) Fail(id, error);
  }

  TaskScope tasks_;
  std::thread::id thread_;
  std::shared_ptr<Mailbox> mailbox_;
  std::shared_ptr<PlatformBackend> backend_;
  std::map<std::uint64_t, Subscriber> subscribers_;
  std::map<Source, ActiveSource> active_;
  std::uint64_t next_id_ = 1;
  std::uint64_t next_generation_ = 1;
  bool background_ = false;
  bool reconcile_pending_ = false;
};

Task<SensorResult<StepCountInterval>> ReadHistory(std::weak_ptr<Service> weak, HistoryInterval interval) {
  co_return co_await AwaitCallback<SensorResult<StepCountInterval>>(
      [weak, interval](auto completion) -> StopAcquisition {
        if (auto service = weak.lock()) {
          return service->StartHistory(interval, [completion](auto result) { completion.Complete(std::move(result)); });
        }
        completion.Complete(SensorResult<StepCountInterval>::Failure(Error(SensorErrorCode::Closed)));
        return {};
      });
}

void InstallService(ApplicationContext& context, PlatformFactory factory) {
  context.RegisterPlatformModule<std::shared_ptr<PlatformBackend>>(platform_module, std::move(factory));
  auto service = std::make_shared<Service>(UseApplicationTaskScope());
  service->Initialize();
  context.Provide(service);
  context.OnLifecycleChanged([weak = std::weak_ptr<Service>(service)](ApplicationLifecycleState state) {
    if (auto current = weak.lock()) current->OnLifecycle(state);
  });
}

} // namespace huxerui::sensors::detail

namespace huxerui::sensors {

Subscription::Subscription(std::weak_ptr<detail::Service> service, std::uint64_t id)
    : service_(std::move(service)), id_(id) {}

Subscription::~Subscription() { Stop(); }

Subscription::Subscription(Subscription&& other) noexcept
    : service_(std::move(other.service_)), id_(std::exchange(other.id_, 0)) {}

Subscription& Subscription::operator=(Subscription&& other) noexcept {
  if (this == &other) return *this;
  Stop();
  service_ = std::move(other.service_);
  id_ = std::exchange(other.id_, 0);
  return *this;
}

void Subscription::Stop() noexcept {
  const auto id = std::exchange(id_, 0);
  if (id != 0) {
    if (auto service = service_.lock()) service->Remove(id);
    service_.reset();
  }
}

SensorResult<SensorCapabilities> Sensors::GetCapabilities(SensorKind kind) const {
  return Query(kind, 0);
}

SensorResult<SensorCapabilities> Sensors::Query(SensorKind kind, int selection) const {
  if (auto service = service_.lock()) return service->Query({kind, selection});
  return SensorResult<SensorCapabilities>::Failure(detail::Error(SensorErrorCode::Closed));
}

SensorResult<Subscription> Sensors::Start(SensorKind kind, int selection, SensorMode mode, int rate_hz,
                                         BatchOptions limits, detail::DeliveryCallback callback) const {
  if (auto service = service_.lock()) return service->Admit({kind, selection}, mode, rate_hz, limits,
                                                            std::move(callback));
  return SensorResult<Subscription>::Failure(detail::Error(SensorErrorCode::Closed));
}

Task<SensorResult<StepCountInterval>> Sensors::QueryHistory(SensorKey<SensorKind::StepCount>,
                                                           HistoryInterval interval) const {
  return detail::ReadHistory(service_, interval);
}

void Install(ApplicationContext& context) {
  detail::InstallService(context, detail::CreatePlatformBackend);
}

Sensors UseSensors() { return Sensors(UseService<detail::Service>()); }

} // namespace huxerui::sensors
