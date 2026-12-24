/* What keyboard-le.h uses of libdbus 1.12, as the Q2's rootfs has it (Q2 Pod's patch/mpris.c
 * declares it the same way), so a build needs no D-Bus headers. The structs a caller allocates are
 * laid out as libdbus's own on 32 and 64 bits. */
typedef unsigned dbus_bool_t;
typedef struct DBusConnection DBusConnection;
typedef struct DBusMessage DBusMessage;
typedef struct {
    void *dummy1, *dummy2;
    unsigned dummy3;
    int dummy4[9];
    void *pad2, *pad3;
} DBusMessageIter;
typedef struct {
    const char *name, *message;
    unsigned dummy;
    void *padding1;
} DBusError;
typedef int (*DBusHandleMessageFunction)(DBusConnection *, DBusMessage *, void *);
enum { DBUS_BUS_SYSTEM = 1 };
enum { DBUS_HANDLED = 0, DBUS_NOT_HANDLED = 1 };
enum { DBUS_DATA_REMAINS = 0 };
enum { DBUS_METHOD_RETURN = 2, DBUS_ERROR = 3, DBUS_SIGNAL = 4 };
DBusConnection *dbus_bus_get_private(int, DBusError *);
void dbus_bus_add_match(DBusConnection *, const char *, DBusError *);
void dbus_connection_set_exit_on_disconnect(DBusConnection *, dbus_bool_t);
dbus_bool_t dbus_connection_add_filter(DBusConnection *, DBusHandleMessageFunction, void *,
                                       void (*)(void *));
dbus_bool_t dbus_connection_get_unix_fd(DBusConnection *, int *);
dbus_bool_t dbus_connection_get_is_connected(DBusConnection *);
dbus_bool_t dbus_connection_read_write(DBusConnection *, int);
int dbus_connection_dispatch(DBusConnection *);
dbus_bool_t dbus_connection_send(DBusConnection *, DBusMessage *, unsigned *);
void dbus_connection_flush(DBusConnection *);
void dbus_connection_close(DBusConnection *);
void dbus_connection_unref(DBusConnection *);
void dbus_error_init(DBusError *);
void dbus_error_free(DBusError *);
DBusMessage *dbus_message_new_method_call(const char *, const char *, const char *, const char *);
void dbus_message_unref(DBusMessage *);
int dbus_message_get_type(DBusMessage *);
unsigned dbus_message_get_reply_serial(DBusMessage *);
const char *dbus_message_get_sender(DBusMessage *);
const char *dbus_message_get_path(DBusMessage *);
const char *dbus_message_get_error_name(DBusMessage *);
dbus_bool_t dbus_message_is_signal(DBusMessage *, const char *, const char *);
dbus_bool_t dbus_message_iter_init(DBusMessage *, DBusMessageIter *);
void dbus_message_iter_init_append(DBusMessage *, DBusMessageIter *);
int dbus_message_iter_get_arg_type(DBusMessageIter *);
int dbus_message_iter_get_element_type(DBusMessageIter *);
void dbus_message_iter_get_basic(DBusMessageIter *, void *);
void dbus_message_iter_get_fixed_array(DBusMessageIter *, void *, int *);
dbus_bool_t dbus_message_iter_next(DBusMessageIter *);
void dbus_message_iter_recurse(DBusMessageIter *, DBusMessageIter *);
dbus_bool_t dbus_message_iter_open_container(DBusMessageIter *, int, const char *,
                                             DBusMessageIter *);
dbus_bool_t dbus_message_iter_close_container(DBusMessageIter *, DBusMessageIter *);
