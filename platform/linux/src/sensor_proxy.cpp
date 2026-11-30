#include "sensor_proxy.h"

#include <thread>

#include <gio/gio.h>

namespace huxerui::sensors::detail {
namespace {

using Code = SensorErrorCode;
constexpr auto service = "net.hadess.SensorProxy";
constexpr auto path = "/net/hadess/SensorProxy";
constexpr auto properties = "org.freedesktop.DBus.Properties";
constexpr auto bus = "org.freedesktop.DBus";
constexpr auto bus_path = "/org/freedesktop/DBus";
constexpr int timeout_ms = 500;

struct DBusError {
  GError* value = nullptr;
  ~DBusError() { g_clear_error(&value); }

  bool Denied() const {
    return g_error_matches(value, G_DBUS_ERROR, G_DBUS_ERROR_ACCESS_DENIED) ||
           g_error_matches(value, G_IO_ERROR, G_IO_ERROR_PERMISSION_DENIED);
  }

  bool NoOwner() const {
    return g_error_matches(value, G_DBUS_ERROR, G_DBUS_ERROR_NAME_HAS_NO_OWNER) ||
           g_error_matches(value, G_DBUS_ERROR, G_DBUS_ERROR_SERVICE_UNKNOWN);
  }

  bool Missing() const {
    return NoOwner() ||
           g_error_matches(value, G_DBUS_ERROR, G_DBUS_ERROR_UNKNOWN_PROPERTY) ||
           g_error_matches(value, G_DBUS_ERROR, G_DBUS_ERROR_UNKNOWN_METHOD) ||
           g_error_matches(value, G_IO_ERROR, G_IO_ERROR_NOT_FOUND) ||
           g_error_matches(value, G_IO_ERROR, G_IO_ERROR_CONNECTION_REFUSED);
  }

  SensorError AsSensorError(Code fallback) const {
    auto error = Error(Denied() ? Code::PermissionDenied : Missing() ? Code::Unavailable : fallback);
    if (value) error.message += " " + std::string(value->message);
    return error;
  }
};

struct UnrefObject {
  void operator()(GDBusConnection* object) const { g_object_unref(object); }
};

using Connection = std::unique_ptr<GDBusConnection, UnrefObject>;
using Variant = std::unique_ptr<GVariant, decltype(&g_variant_unref)>;

Variant Call(GDBusConnection* connection, const char* name, const char* object,
             const char* interface, const char* method, GVariant* arguments,
             const GVariantType* reply, DBusError& error, GCancellable* cancel = nullptr,
             GDBusCallFlags flags = G_DBUS_CALL_FLAGS_NO_AUTO_START) {
  return {g_dbus_connection_call_sync(connection, name, object, interface, method, arguments, reply,
                                     flags, timeout_ms, cancel, &error.value),
          g_variant_unref};
}

std::optional<bool> ReadProperty(GDBusConnection* connection, const char* name, const char* property,
                                 DBusError& error, GCancellable* cancel = nullptr,
                                 GDBusCallFlags flags = G_DBUS_CALL_FLAGS_NO_AUTO_START) {
  const auto reply = Call(connection, name, path, properties, "Get", g_variant_new("(ss)", service, property),
                          G_VARIANT_TYPE("(v)"), error, cancel, flags);
  if (!reply) return std::nullopt;
  GVariant* content = nullptr;
  g_variant_get(reply.get(), "(v)", &content);
  const Variant value(content, g_variant_unref);
  if (!g_variant_is_of_type(value.get(), G_VARIANT_TYPE_BOOLEAN)) return std::nullopt;
  return g_variant_get_boolean(value.get()) != FALSE;
}

/// A dedicated connection owns the claim. Closing it releases the claim even after a failed startup or
/// an unexpected disconnect. GDBus dispatches subscribed signals on the subscribing thread's context.
struct Claim {
  Connection connection;
  Receiver receiver;
  guint state_signal = 0;
  guint owner_signal = 0;
  gulong closed_signal = 0;
  std::optional<bool> last;

  ~Claim() {
    if (!connection) return;
    if (state_signal) g_dbus_connection_signal_unsubscribe(connection.get(), state_signal);
    if (owner_signal) g_dbus_connection_signal_unsubscribe(connection.get(), owner_signal);
    if (closed_signal) g_signal_handler_disconnect(connection.get(), closed_signal);
    g_dbus_connection_close_sync(connection.get(), nullptr, nullptr);
  }

  void PublishState(bool near) {
    if (last && *last == near) return;
    last = near;
    const auto now = ObserveNow();
    Publish(receiver, ProximitySample{near, std::nullopt, now}, now);
  }

  void Failed(Code code) { receiver(SensorResult<Packet>::Failure(Error(code))); }
};

} // namespace

SensorResult<SensorCapabilities> SensorProxy::Query() {
  DBusError error;
  Connection connection(g_bus_get_sync(G_BUS_TYPE_SYSTEM, nullptr, &error.value));
  const auto available = connection ? ReadProperty(connection.get(), service, "HasProximity", error) : std::nullopt;
  if (!available && !error.Missing() && !error.Denied())
    return SensorResult<SensorCapabilities>::Failure(error.AsSensorError(Code::QueryFailed));
  using Availability = SensorAvailability;
  return SensorResult<SensorCapabilities>::Success(
      Capability(error.Denied() || error.NoOwner() ? Availability::Unknown
                                                   : available.value_or(false) ? Availability::Available
                                                                               : Availability::Unavailable,
                 error.Denied() ? SensorAccess::Denied : SensorAccess::Unknown, SensorMode::Latest));
}

namespace {

/// Dispatches this stream's D-Bus callbacks independently of the GTK event loop. The stop token cancels
/// pending commands and wakes the context when it is waiting for a property change.
struct DispatchContext {
  GMainContext* context = g_main_context_new();
  GCancellable* cancellable = g_cancellable_new();

  DispatchContext() { g_main_context_push_thread_default(context); }

  ~DispatchContext() {
    g_main_context_pop_thread_default(context);
    g_main_context_unref(context);
    g_object_unref(cancellable);
  }

  void Cancel() {
    g_cancellable_cancel(cancellable);
    g_main_context_wakeup(context);
  }
};

std::optional<SensorError> StartClaim(Claim& claim, GCancellable* cancel) {
  DBusError error;
  const std::unique_ptr<gchar, decltype(&g_free)> address(
      g_dbus_address_get_for_bus_sync(G_BUS_TYPE_SYSTEM, cancel, &error.value), g_free);
  if (!address) return error.AsSensorError(Code::StartFailed);
  claim.connection.reset(g_dbus_connection_new_for_address_sync(address.get(),
      static_cast<GDBusConnectionFlags>(G_DBUS_CONNECTION_FLAGS_AUTHENTICATION_CLIENT |
                                        G_DBUS_CONNECTION_FLAGS_MESSAGE_BUS_CONNECTION),
      nullptr, cancel, &error.value));
  auto* connection = claim.connection.get();
  if (!connection) return error.AsSensorError(Code::StartFailed);
  g_dbus_connection_set_exit_on_close(connection, FALSE);

  // Activation is permitted only during acquisition. Pin the owner so a daemon restart cannot
  // silently hand the subscription to a different source.
  const auto available = ReadProperty(connection, service, "HasProximity", error, cancel, G_DBUS_CALL_FLAGS_NONE);
  if (!available) return error.AsSensorError(Code::StartFailed);
  if (!*available) return Error(Code::Unavailable);
  const auto reply = Call(connection, bus, bus_path, bus, "GetNameOwner", g_variant_new("(s)", service),
                          G_VARIANT_TYPE("(s)"), error, cancel);
  if (!reply) return error.AsSensorError(Code::StartFailed);
  const char* owner = nullptr;
  g_variant_get(reply.get(), "(&s)", &owner);
  claim.state_signal = g_dbus_connection_signal_subscribe(connection, owner, properties, "PropertiesChanged",
      path, service, G_DBUS_SIGNAL_FLAGS_NONE,
      +[](GDBusConnection*, const gchar*, const gchar*, const gchar*, const gchar*, GVariant* signal, gpointer data) {
        auto& claim = *static_cast<Claim*>(data);
        const Variant values(g_variant_get_child_value(signal, 1), g_variant_unref);
        gboolean value = FALSE;
        if (g_variant_lookup(values.get(), "HasProximity", "b", &value) && !value) {
          claim.Failed(Code::Unavailable);
          return;
        }
        if (g_variant_lookup(values.get(), "ProximityNear", "b", &value)) claim.PublishState(value != FALSE);
      }, &claim, nullptr);
  claim.owner_signal = g_dbus_connection_signal_subscribe(connection, bus, bus, "NameOwnerChanged",
      bus_path, service, G_DBUS_SIGNAL_FLAGS_NONE,
      +[](GDBusConnection*, const gchar*, const gchar*, const gchar*, const gchar*, GVariant*, gpointer data) {
        static_cast<Claim*>(data)->Failed(Code::Unavailable);
      }, &claim, nullptr);
  claim.closed_signal = g_signal_connect(connection, "closed",
      G_CALLBACK(+[](GDBusConnection*, gboolean, GError*, gpointer data) {
        static_cast<Claim*>(data)->Failed(Code::Unavailable);
      }), &claim);

  const auto started = Call(connection, owner, path, service, "ClaimProximity", nullptr,
                            G_VARIANT_TYPE("()"), error, cancel);
  if (!started) return error.AsSensorError(Code::StartFailed);
  const auto initial = ReadProperty(connection, owner, "ProximityNear", error, cancel);
  if (!initial) return error.AsSensorError(Code::StartFailed);
  claim.PublishState(*initial);
  return std::nullopt;
}

void RunClaim(Receiver receiver, std::stop_token stop) {
  DispatchContext dispatch;
  std::stop_callback cancel(stop, [&dispatch] { dispatch.Cancel(); });
  Claim claim;
  claim.receiver = std::move(receiver);
  if (const auto failure = StartClaim(claim, dispatch.cancellable)) {
    if (!stop.stop_requested()) claim.receiver(SensorResult<Packet>::Failure(*failure));
    return;
  }
  while (!stop.stop_requested()) g_main_context_iteration(dispatch.context, TRUE);
}

} // namespace

SensorResult<StopAcquisition> SensorProxy::Start(Receiver receiver) {
  auto worker = std::make_shared<std::jthread>(
      [receiver = std::move(receiver)](std::stop_token stop) { RunClaim(receiver, stop); });
  return SensorResult<StopAcquisition>::Success([worker = std::move(worker)] {
    worker->request_stop();
    if (worker->joinable()) worker->join();
  });
}

} // namespace huxerui::sensors::detail
