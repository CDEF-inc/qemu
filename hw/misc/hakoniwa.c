/*
 * Hakoniwa asset bridge
 *
 * Runs the guest as a Hakoniwa (箱庭) asset: the guest's virtual time
 * advances in lock step with the Hakoniwa simulation time, and two PDU
 * channels connect it with the other assets.
 *
 * Needs -icount shift=N,sleep=off, so that virtual time only moves with
 * the instructions the guest executes. delta-us is the guest step; the
 * Hakoniwa conductor and the other assets must use delta-us / 2 (see
 * hako_on_manual_timing_control).
 *
 * The PDUs reach the guest in two ways, which can be combined:
 *
 * - Through the board's own devices, so that the guest sees only the
 *   hardware of the board. Each entry of "in-map", "OFFSET=PATH/PROP",
 *   sets the integer property PROP of the object at PATH to the int32 at
 *   OFFSET of the in-channel PDU, after every step: an A/D converter's
 *   input voltage, say. Each entry of "out-duty", "OFFSET=PATH/NAME[N]",
 *   takes the output gpio line NAME[N] of the device at PATH, which must
 *   not be connected yet, and puts the time it was high in the step just
 *   ended, in parts per million, as an int32 at OFFSET of the out-channel
 *   PDU: the duty of a PWM pin. A line counts as low until it first
 *   changes. For example, with the JSON form of -device:
 *     "in-map": ["0=/machine/mcu/adc/an0-uv"],
 *     "out-duty": ["0=/machine/mcu/port/pin[245]"]
 *
 * - Through an MMIO window at "addr", if set. The guest reads the
 *   in-channel PDU and writes the out-channel PDU itself; out-duty entries
 *   overwrite their words of the latter.
 *
 * Register map of the window (little endian, 32-bit accesses):
 *   0x000 TIME_LO   Hakoniwa simulation time in usec, low word (RO)
 *   0x004 TIME_HI   high word (RO)
 *   0x008 STEP      number of completed Hakoniwa steps (RO)
 *   0x100 IN[]      last PDU read from in-channel (RO)
 *   0x200 OUT[]     PDU written to out-channel at the next step (RW)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "exec/icount.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "system/runstate.h"
#include "hako_asset.h"

#define TYPE_HAKONIWA_ASSET "hakoniwa-asset"
OBJECT_DECLARE_SIMPLE_TYPE(HakoniwaAssetState, HAKONIWA_ASSET)

#define HAKO_REG_TIME_LO    0x000
#define HAKO_REG_TIME_HI    0x004
#define HAKO_REG_STEP       0x008
#define HAKO_REG_IN         0x100
#define HAKO_REG_OUT        0x200
#define HAKO_PDU_MAX        0x100
#define HAKO_MMIO_SIZE      0x300
#define HAKO_NO_ADDR        UINT64_MAX
#define PPM                 1000000

/* An in-map entry: PDU word -> integer property */
typedef struct HakoInMap {
    uint32_t offset;
    Object *obj;
    char *prop;
    bool warned;
} HakoInMap;

/* An out-duty entry: the high time of a gpio line -> PDU word */
typedef struct HakoDuty {
    uint32_t offset;
    bool level;
    /* Since the start of the step: the time high until `since_ns`. */
    int64_t since_ns;
    int64_t high_ns;
} HakoDuty;

struct HakoniwaAssetState {
    DeviceState parent_obj;

    MemoryRegion mmio;
    QEMUTimer *timer;
    /* Virtual time of the next step boundary, step * delta_us exactly. */
    int64_t deadline_ns;
    QemuThread thread;
    /* QEMU -> asset thread: the guest has run up to the step boundary. */
    QemuSemaphore guest_done;
    /* asset thread -> QEMU: Hakoniwa time moved on, PDUs exchanged. */
    QemuSemaphore step_go;
    bool stopped;

    uint64_t sim_time_us;
    uint32_t step;
    uint8_t in[HAKO_PDU_MAX];
    uint8_t out[HAKO_PDU_MAX];
    /* The start of the step just run, for the duties */
    int64_t step_start_ns;
    HakoInMap *in_maps;
    HakoDuty *duties;

    char *asset;
    char *config;
    char *robot;
    uint64_t addr;
    uint32_t delta_us;
    uint32_t in_channel;
    uint32_t out_channel;
    uint32_t in_size;
    uint32_t out_size;
    uint32_t nr_in_map;
    char **in_map;
    uint32_t nr_out_duty;
    char **out_duty;
};

/* hako_asset callbacks take no user pointer; there is one bridge per QEMU. */
static HakoniwaAssetState *hako_state;

static int hako_on_initialize(hako_asset_context_t *ctx)
{
    return 0;
}

static int hako_on_reset(hako_asset_context_t *ctx)
{
    return 0;
}

/*
 * One loop per guest step of delta_us, which is two Hakoniwa steps of
 * delta_us / 2. Hakoniwa time is a barrier: no asset gets past time t
 * until every asset has called usleep() after reaching t - delta. With one
 * barrier per step, a reader could see the PDU from either side of the
 * writer's update. So every asset writes in the first half step and reads
 * in the second:
 *
 *   write OUT | barrier | read IN | barrier | (next step) write OUT ...
 *
 * and every read sees exactly the writes of the same step.
 */
static int hako_on_manual_timing_control(hako_asset_context_t *ctx)
{
    HakoniwaAssetState *s = hako_state;
    hako_time_t half = s->delta_us / 2;

    for (;;) {
        qemu_sem_wait(&s->guest_done);
        hako_asset_pdu_write(s->robot, s->out_channel, (char *)s->out,
                             s->out_size);
        /* After "hako-cmd stop" this returns only once reset follows. */
        if (hako_asset_usleep(half) != 0) {
            break;
        }
        hako_asset_pdu_read(s->robot, s->in_channel, (char *)s->in,
                            s->in_size);
        if (hako_asset_usleep(half) != 0) {
            break;
        }
        s->sim_time_us = hako_asset_simulation_time();
        s->step++;
        qemu_sem_post(&s->step_go);
    }
    s->stopped = true;
    qemu_sem_post(&s->step_go);
    return 0;
}

static hako_asset_callbacks_t hako_callbacks = {
    .on_initialize = hako_on_initialize,
    .on_manual_timing_control = hako_on_manual_timing_control,
    .on_reset = hako_on_reset,
};

static void *hako_thread_fn(void *opaque)
{
    HakoniwaAssetState *s = opaque;

    if (hako_asset_register(s->asset, s->config, &hako_callbacks,
                            s->delta_us / 2,
                            HAKO_ASSET_MODEL_CONTROLLER) != 0) {
        error_report("hakoniwa: hako_asset_register(%s) failed: %s",
                     s->asset, hako_asset_last_error());
        s->stopped = true;
        qemu_sem_post(&s->step_go);
        return NULL;
    }
    /* Blocks until the simulation is started, then runs the callbacks. */
    hako_asset_start();
    return NULL;
}

static void hako_duty_in(void *opaque, int n, int level)
{
    HakoniwaAssetState *s = opaque;
    HakoDuty *d = &s->duties[n];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (d->level) {
        d->high_ns += now - d->since_ns;
    }
    d->since_ns = now;
    d->level = level;
}

/* The duties of the step that ends now, into the out-channel PDU */
static void hako_put_duties(HakoniwaAssetState *s, int64_t now)
{
    int64_t len = now - s->step_start_ns;

    for (uint32_t i = 0; i < s->nr_out_duty; i++) {
        HakoDuty *d = &s->duties[i];
        int64_t high = d->high_ns + (d->level ? now - d->since_ns : 0);

        stl_le_p(&s->out[d->offset], len > 0 ? muldiv64(high, PPM, len) : 0);
        d->high_ns = 0;
        d->since_ns = now;
    }
    s->step_start_ns = now;
}

/* The in-channel PDU just read, to the properties of in-map */
static void hako_apply_in_map(HakoniwaAssetState *s)
{
    for (uint32_t i = 0; i < s->nr_in_map; i++) {
        HakoInMap *m = &s->in_maps[i];
        int32_t val = ldl_le_p(&s->in[m->offset]);
        Error *err = NULL;

        if (!object_property_set_int(m->obj, m->prop, val, &err)) {
            if (!m->warned) {
                warn_report_err(err);
                m->warned = true;
            } else {
                error_free(err);
            }
        }
    }
}

/*
 * Fires on QEMU_CLOCK_VIRTUAL every delta_us. It runs with the BQL held, so
 * the vCPU cannot move on while we wait for Hakoniwa. The out-channel PDU
 * gets the duties of the step just ended, and the in-map properties the
 * in-channel PDU of the same step, before the guest runs the next one.
 */
static void hako_timer_cb(void *opaque)
{
    HakoniwaAssetState *s = opaque;

    hako_put_duties(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    qemu_sem_post(&s->guest_done);
    qemu_sem_wait(&s->step_go);
    if (s->stopped) {
        qemu_system_shutdown_request(SHUTDOWN_CAUSE_HOST_UI);
        return;
    }
    hako_apply_in_map(s);
    /*
     * icount rounds the vCPU budget up to whole instructions, so the timer
     * can fire a little late. Step from the deadline, not from now, so that
     * the lateness does not add up while Hakoniwa moves by exactly delta.
     */
    s->deadline_ns += (int64_t)s->delta_us * SCALE_US;
    timer_mod(s->timer, s->deadline_ns);
}

static uint64_t hako_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    HakoniwaAssetState *s = opaque;

    switch (addr) {
    case HAKO_REG_TIME_LO:
        return (uint32_t)s->sim_time_us;
    case HAKO_REG_TIME_HI:
        return s->sim_time_us >> 32;
    case HAKO_REG_STEP:
        return s->step;
    case HAKO_REG_IN ... HAKO_REG_IN + HAKO_PDU_MAX - 4:
        return ldl_le_p(&s->in[addr - HAKO_REG_IN]);
    case HAKO_REG_OUT ... HAKO_REG_OUT + HAKO_PDU_MAX - 4:
        return ldl_le_p(&s->out[addr - HAKO_REG_OUT]);
    default:
        return 0;
    }
}

static void hako_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    HakoniwaAssetState *s = opaque;

    if (addr >= HAKO_REG_OUT && addr <= HAKO_REG_OUT + HAKO_PDU_MAX - 4) {
        stl_le_p(&s->out[addr - HAKO_REG_OUT], val);
    }
}

static const MemoryRegionOps hako_mmio_ops = {
    .read = hako_mmio_read,
    .write = hako_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/*
 * Splits an entry "OFFSET=PATH/NAME" of the property `what` into the PDU
 * offset (a word within `size`), the object at PATH and NAME, which must
 * be a property of it.
 */
static bool hako_parse_entry(const char *what, const char *entry,
                             uint32_t size, uint32_t *offset, Object **obj,
                             char **name, Error **errp)
{
    const char *eq = strchr(entry, '=');
    const char *slash = strrchr(entry, '/');
    g_autofree char *num = NULL;
    g_autofree char *path = NULL;
    unsigned int off;

    if (!eq || !slash || slash < eq) {
        error_setg(errp, "%s entry '%s' is not OFFSET=PATH/NAME", what, entry);
        return false;
    }
    num = g_strndup(entry, eq - entry);
    if (qemu_strtoui(num, NULL, 0, &off) < 0 || off % 4 || size < 4 ||
        off > size - 4) {
        error_setg(errp, "%s entry '%s': the offset must be a word in the "
                   "%u-byte PDU", what, entry, size);
        return false;
    }
    path = g_strndup(eq + 1, slash - eq - 1);
    *obj = object_resolve_path(path, NULL);
    if (!*obj) {
        error_setg(errp, "%s entry '%s': no object at '%s'", what, entry,
                   path);
        return false;
    }
    if (!object_property_find(*obj, slash + 1)) {
        error_setg(errp, "%s entry '%s': '%s' has no property '%s'", what,
                   entry, path, slash + 1);
        return false;
    }
    *offset = off;
    *name = g_strdup(slash + 1);
    return true;
}

static bool hako_realize_in_map(HakoniwaAssetState *s, Error **errp)
{
    s->in_maps = g_new0(HakoInMap, s->nr_in_map);
    for (uint32_t i = 0; i < s->nr_in_map; i++) {
        HakoInMap *m = &s->in_maps[i];

        if (!hako_parse_entry("in-map", s->in_map[i], s->in_size, &m->offset,
                              &m->obj, &m->prop, errp)) {
            return false;
        }
    }
    return true;
}

/* Connects each out-duty line NAME[N] to our gpio input "duty" i. */
static bool hako_realize_out_duty(HakoniwaAssetState *s, Error **errp)
{
    DeviceState *dev = DEVICE(s);

    if (!s->nr_out_duty) {
        return true;
    }
    s->duties = g_new0(HakoDuty, s->nr_out_duty);
    qdev_init_gpio_in_named(dev, hako_duty_in, "duty", s->nr_out_duty);
    for (uint32_t i = 0; i < s->nr_out_duty; i++) {
        const char *entry = s->out_duty[i];
        g_autofree char *line = NULL;
        g_autofree char *gpio = NULL;
        DeviceState *src;
        Object *obj;
        const char *end;
        char *bracket;
        unsigned int n;

        if (!hako_parse_entry("out-duty", entry, s->out_size,
                              &s->duties[i].offset, &obj, &line, errp)) {
            return false;
        }
        bracket = strchr(line, '[');
        src = (DeviceState *)object_dynamic_cast(obj, TYPE_DEVICE);
        if (!src || !bracket ||
            qemu_strtoui(bracket + 1, &end, 10, &n) < 0 || strcmp(end, "]")) {
            error_setg(errp, "out-duty entry '%s' is not "
                       "OFFSET=PATH/NAME[N] of a device's gpio line", entry);
            return false;
        }
        gpio = g_strndup(line, bracket - line);
        if (qdev_get_gpio_out_connector(src, gpio, n)) {
            error_setg(errp, "out-duty entry '%s': the line is connected "
                       "already", entry);
            return false;
        }
        qdev_connect_gpio_out_named(src, gpio, n,
                                    qdev_get_gpio_in_named(dev, "duty", i));
    }
    return true;
}

static void hako_realize(DeviceState *dev, Error **errp)
{
    HakoniwaAssetState *s = HAKONIWA_ASSET(dev);

    if (hako_state) {
        error_setg(errp, "only one %s is supported", TYPE_HAKONIWA_ASSET);
        return;
    }
    if (!icount_enabled()) {
        error_setg(errp, "%s needs -icount shift=N,sleep=off",
                   TYPE_HAKONIWA_ASSET);
        return;
    }
    if (!s->asset || !s->config || !s->robot) {
        error_setg(errp, "asset, config and robot must be set");
        return;
    }
    if (s->delta_us < 2 || s->delta_us % 2) {
        error_setg(errp, "delta-us must be even");
        return;
    }
    if (s->in_size > HAKO_PDU_MAX || s->out_size > HAKO_PDU_MAX) {
        error_setg(errp, "PDU size must be at most %d", HAKO_PDU_MAX);
        return;
    }
    if (!hako_realize_in_map(s, errp) || !hako_realize_out_duty(s, errp)) {
        return;
    }
    hako_state = s;

    if (s->addr != HAKO_NO_ADDR) {
        memory_region_init_io(&s->mmio, OBJECT(dev), &hako_mmio_ops, s,
                              TYPE_HAKONIWA_ASSET, HAKO_MMIO_SIZE);
        memory_region_add_subregion(get_system_memory(), s->addr, &s->mmio);
    }

    qemu_sem_init(&s->guest_done, 0);
    qemu_sem_init(&s->step_go, 0);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, hako_timer_cb, s);
    /* The first step waits at time 0, before the guest runs at all. */
    s->deadline_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_mod(s->timer, s->deadline_ns);
    qemu_thread_create(&s->thread, "hakoniwa", hako_thread_fn, s,
                       QEMU_THREAD_DETACHED);
}

static const Property hako_props[] = {
    DEFINE_PROP_STRING("asset", HakoniwaAssetState, asset),
    DEFINE_PROP_STRING("config", HakoniwaAssetState, config),
    DEFINE_PROP_STRING("robot", HakoniwaAssetState, robot),
    DEFINE_PROP_UINT64("addr", HakoniwaAssetState, addr, HAKO_NO_ADDR),
    DEFINE_PROP_UINT32("delta-us", HakoniwaAssetState, delta_us, 1000),
    DEFINE_PROP_UINT32("in-channel", HakoniwaAssetState, in_channel, 0),
    DEFINE_PROP_UINT32("out-channel", HakoniwaAssetState, out_channel, 1),
    DEFINE_PROP_UINT32("in-size", HakoniwaAssetState, in_size, 8),
    DEFINE_PROP_UINT32("out-size", HakoniwaAssetState, out_size, 8),
    DEFINE_PROP_ARRAY("in-map", HakoniwaAssetState, nr_in_map, in_map,
                      qdev_prop_string, char *),
    DEFINE_PROP_ARRAY("out-duty", HakoniwaAssetState, nr_out_duty, out_duty,
                      qdev_prop_string, char *),
};

/*
 * The Hakoniwa session outside QEMU cannot be saved or rewound with the
 * guest, so migration and snapshots would silently break the simulation.
 */
static const VMStateDescription vmstate_hako = {
    .name = TYPE_HAKONIWA_ASSET,
    .unmigratable = 1,
};

static void hako_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = hako_realize;
    dc->vmsd = &vmstate_hako;
    device_class_set_props(dc, hako_props);
    dc->desc = "Hakoniwa asset bridge";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo hako_info = {
    .name = TYPE_HAKONIWA_ASSET,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(HakoniwaAssetState),
    .class_init = hako_class_init,
};

static void hako_register_types(void)
{
    type_register_static(&hako_info);
}

type_init(hako_register_types)
