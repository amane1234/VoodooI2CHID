// Simulated environment for VoodooI2CHIDCore.c in the host tests: the I2C transport with scripted failures, a
// queue of reports the device returns, the command gate with a device that acknowledges a RESET after a
// delay (or never), timers, the interrupt source, the two input buffers, the HID stack, fake time and an
// event trace. The same environment backs the C core (through i2chid_ops) and the transcribed original C++
// (HIDReference.hpp), so their behavior can be compared event by event.

#ifndef FAKE_HID_H
#define FAKE_HID_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "VoodooI2CHIDCore.h"

#pragma clang diagnostic ignored "-Wunused-function"

#define HF_BUF 600
#define HF_TRACE_MAX 100000
#define HF_QUEUE 32
#define HF_LOG_MAX 64

typedef struct {
    char k;
    uint32_t a, b;
} hf_ev;

typedef struct hfake {
    /* configuration */
    uint16_t capacity;
    unsigned writes_to_fail;       /* the next N writes fail */
    uint32_t write_fail_code;
    unsigned reads_to_fail;
    uint32_t read_fail_code;
    int ack_mode;                  /* 0: the device acknowledges a RESET after ack_delay; 1: never; 2: the sleep is interrupted */
    uint64_t ack_delay;
    bool alloc_prev_fails;
    int deliver_status;
    int read_hook;                 /* 0: none; 1: the interrupt is stopped while a read is under way (sleep or teardown) */
    int power_wait_mode;           /* what sleeping on reset_in_progress does: 0 the RESET finishes, 2 interrupted */

    /* state */
    uint64_t now;
    uint8_t buf[2][HF_BUF];
    int cur;
    bool has_prev;
    uint8_t queue[HF_QUEUE][HF_BUF];
    uint16_t qlen[HF_QUEUE];
    int qhead, qtail;
    const void* ev_pending;
    const void* ev_inprogress;
    bool woken;
    bool in_interrupt;

    /* the driver under test */
    void* drv;
    void (*cb_interrupt)(void*);
    void (*cb_release_reset)(void*);
    void (*cb_stop_interrupt)(void*);

    /* observation */
    hf_ev* trace;
    size_t trace_n;
    bool trace_overflow;
    unsigned sleeps, writes, reads, delivered, alloc_prev_calls;
    char logs[HF_LOG_MAX][160];
    int log_n;
} hfake;

static void hf_rec(hfake* f, char k, uint32_t a, uint32_t b) {
    if (f->trace_n >= HF_TRACE_MAX) {
        f->trace_overflow = true;
        return;
    }
    f->trace[f->trace_n].k = k;
    f->trace[f->trace_n].a = a;
    f->trace[f->trace_n].b = b;
    f->trace_n++;
}

static uint32_t hf_hash(const uint8_t* p, size_t n) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++)
        h = (h ^ p[i]) * 16777619u;
    return h;
}

static void hf_init(hfake* f, uint16_t capacity) {
    hf_ev* trace = f->trace;
    memset(f, 0, sizeof(*f));
    if (!trace)
        trace = (hf_ev*) calloc(HF_TRACE_MAX, sizeof(hf_ev));
    f->trace = trace;
    f->capacity = capacity;
    f->write_fail_code = 0xE00002C7;
    f->read_fail_code = 0xE00002CA;
    f->ack_delay = 30000000ull;
    f->now = 5000000000ull;
}

static void hf_free(hfake* f) {
    free(f->trace);
    f->trace = NULL;
}

/* queue one report the device will return on the next input read (length field included) */
static void hf_queue_report(hfake* f, const uint8_t* bytes, uint16_t n) {
    int slot = f->qtail % HF_QUEUE;
    if (f->qtail - f->qhead >= HF_QUEUE)
        return;
    memset(f->queue[slot], 0xFF, HF_BUF);
    memcpy(f->queue[slot], bytes, n < HF_BUF ? n : HF_BUF);
    f->qlen[slot] = n;
    f->qtail++;
}

static void hf_queue_payload(hfake* f, const uint8_t* payload, uint16_t n) {
    uint8_t tmp[HF_BUF];
    uint16_t total = (uint16_t) (n + 2);
    tmp[0] = (uint8_t) (total & 0xFF);
    tmp[1] = (uint8_t) (total >> 8);
    memcpy(tmp + 2, payload, n);
    hf_queue_report(f, tmp, total);
}

static int hf_write(hfake* f, const uint8_t* data, uint16_t length) {
    hf_rec(f, 'W', hf_hash(data, length), length);
    f->writes++;
    if (f->writes_to_fail) {
        f->writes_to_fail--;
        return (int) f->write_fail_code;
    }
    return 0;
}

/* The device's answer lands in buffer obj; a read hook models the work loop gate opening during the transfer */
static int hf_read(hfake* f, int obj) {
    hf_rec(f, 'r', (uint32_t) obj, 0);
    f->reads++;
    if (f->read_hook == 1 && f->cb_stop_interrupt)
        f->cb_stop_interrupt(f->drv);
    if (f->read_hook == 2) {   /* the gate opens during the transfer and another interrupt arrives */
        f->read_hook = 3;
        f->cb_interrupt(f->drv);
    }
    if (f->reads_to_fail) {
        f->reads_to_fail--;
        return (int) f->read_fail_code;
    }
    memset(f->buf[obj], 0xFF, HF_BUF);
    if (f->qhead < f->qtail) {
        int slot = f->qhead % HF_QUEUE;
        memcpy(f->buf[obj], f->queue[slot], f->capacity < HF_BUF ? f->capacity : HF_BUF);
        f->qhead++;
    } else {
        f->buf[obj][0] = 0;
        f->buf[obj][1] = 0;
    }
    return 0;
}

static int hf_event_id(const hfake* f, const void* event) {
    return event == f->ev_pending ? 1 : (event == f->ev_inprogress ? 2 : 0);
}

static int hf_sleep(hfake* f, const void* event, uint64_t timeout_ns) {
    int id = hf_event_id(f, event);
    hf_rec(f, 'Z', (uint32_t) id, (uint32_t) timeout_ns);
    f->sleeps++;
    f->woken = false;
    if (id == 1) {
        if (f->ack_mode == 2)
            return I2CHID_SLEEP_OTHER;
        if (f->ack_mode == 0 && f->ack_delay <= timeout_ns) {
            f->now += f->ack_delay;
            const uint8_t ack[2] = {0, 0};
            hf_queue_report(f, ack, 2);
            f->in_interrupt = true;
            f->cb_interrupt(f->drv);
            f->in_interrupt = false;
            if (f->woken)
                return I2CHID_SLEEP_AWAKENED;
            f->now += timeout_ns - f->ack_delay;
            return I2CHID_SLEEP_TIMED_OUT;
        }
        f->now += timeout_ns;
        return I2CHID_SLEEP_TIMED_OUT;
    }
    if (id == 2) {
        if (f->power_wait_mode == 2)
            return I2CHID_SLEEP_OTHER;
        f->cb_release_reset(f->drv);
        return f->woken ? I2CHID_SLEEP_AWAKENED : I2CHID_SLEEP_OTHER;
    }
    return I2CHID_SLEEP_OTHER;
}

static void hf_wakeup(hfake* f, const void* event) {
    hf_rec(f, 'K', (uint32_t) hf_event_id(f, event), 0);
    f->woken = true;
}

static void hf_msleep(hfake* f, uint32_t ms) {
    hf_rec(f, 'M', ms, 0);
    f->now += (uint64_t) ms * 1000000ull;
}

static void hf_source(hfake* f, bool enable) { hf_rec(f, enable ? 'E' : 'e', 0, 0); }
static void hf_timer(hfake* f, char kind, bool fallback, uint32_t ms) { hf_rec(f, kind, fallback, ms); }

static int hf_deliver(hfake* f, const uint8_t* payload, uint16_t length) {
    hf_rec(f, 'D', hf_hash(payload, length), length);
    f->delivered++;
    return f->deliver_status;
}

static void hf_log(hfake* f, const char* text) {
    hf_rec(f, 'L', hf_hash((const uint8_t*) text, strlen(text)), 0);
    if (f->log_n < HF_LOG_MAX) {
        strncpy(f->logs[f->log_n], text, sizeof(f->logs[0]) - 1);
        f->logs[f->log_n][sizeof(f->logs[0]) - 1] = 0;
        f->log_n++;
    }
}

static bool hf_logged(const hfake* f, const char* needle) {
    for (int i = 0; i < f->log_n; i++)
        if (strstr(f->logs[i], needle))
            return true;
    return false;
}

static bool hf_alloc_prev(hfake* f) {
    hf_rec(f, 'P', 0, 0);
    f->alloc_prev_calls++;
    if (f->alloc_prev_fails)
        return false;
    f->has_prev = true;
    memset(f->buf[1 - f->cur], 0, HF_BUF);
    return true;
}

static void hf_swap(hfake* f) {
    /* not traced: the original swaps pointers, which only shows in which buffer the next read lands in */
    f->cur ^= 1;
}

/* ---- the C core on this fake ---- */

static int c_write(void* c, const uint8_t* d, uint16_t n) { return hf_write((hfake*) c, d, n); }
static int c_read(void* c) { hfake* f = (hfake*) c; return hf_read(f, f->cur); }
static const uint8_t* c_input(void* c) { hfake* f = (hfake*) c; return f->buf[f->cur]; }
static const uint8_t* c_prev(void* c) { hfake* f = (hfake*) c; return f->has_prev ? f->buf[1 - f->cur] : NULL; }
static bool c_alloc(void* c) { return hf_alloc_prev((hfake*) c); }
static void c_swap(void* c) { hf_swap((hfake*) c); }
static int c_deliver(void* c, const uint8_t* p, uint16_t n) { return hf_deliver((hfake*) c, p, n); }
static int c_sleep(void* c, const void* e, uint64_t t) { return hf_sleep((hfake*) c, e, t); }
static void c_wakeup(void* c, const void* e) { hf_wakeup((hfake*) c, e); }
static void c_msleep(void* c, uint32_t ms) { hf_msleep((hfake*) c, ms); }
static uint64_t c_now(void* c) { return ((hfake*) c)->now; }
static void c_src_on(void* c) { hf_source((hfake*) c, true); }
static void c_src_off(void* c) { hf_source((hfake*) c, false); }
static void c_timer_start(void* c, bool fb, uint32_t ms) { hf_timer((hfake*) c, 'T', fb, ms); }
static void c_timer_arm(void* c, bool fb, uint32_t ms) { hf_timer((hfake*) c, 'A', fb, ms); }
static void c_timer_stop(void* c, bool fb) { hf_timer((hfake*) c, 'X', fb, 0); }
static void c_log(void* c, const char* m, uint32_t arg) {
    char text[160], full[200];
    snprintf(text, sizeof(text), m, arg);
    snprintf(full, sizeof(full), "dev::hid %s", text);
    hf_log((hfake*) c, full);
}

static const struct i2chid_ops hf_core_ops = {
    c_write, c_read, c_input, c_prev, c_alloc, c_swap, c_deliver, c_sleep, c_wakeup, c_msleep, c_now,
    c_src_on, c_src_off, c_timer_start, c_timer_arm, c_timer_stop, c_log,
};

static void c_cb_interrupt(void* d) { i2chid_interrupt_occurred((i2chid_core*) d); }
static void c_cb_release_reset(void* d) {
    i2chid_core* core = (i2chid_core*) d;
    core->reset_in_progress = false;
    core->ops->gate_wakeup(core->ctx, &core->reset_in_progress);
}
static void c_cb_stop(void* d) {
    i2chid_core* core = (i2chid_core*) d;
    i2chid_stop_interrupt(core);
}

static void hf_attach_core(hfake* f, i2chid_core* core) {
    i2chid_core_init(core, &hf_core_ops, f);
    core->input_capacity = f->capacity;
    core->command_register = 0x0005;
    core->has_input_storage = true;
    f->drv = core;
    f->cb_interrupt = c_cb_interrupt;
    f->cb_release_reset = c_cb_release_reset;
    f->cb_stop_interrupt = c_cb_stop;
    f->ev_pending = &core->reset_pending;
    f->ev_inprogress = &core->reset_in_progress;
}

#endif
