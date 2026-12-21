// Differential test: the original C++ life cycle (HIDReference.hpp) and the C core (VoodooI2CHIDCore.c) run
// the same random sequences of events on identical simulated environments (FakeHID.h), and every system call
// either makes, every return value and the state have to match after each step.

#include <stdio.h>
#include <stdlib.h>

#include "HIDReference.hpp"

struct Rng {
    uint64_t s;
    uint32_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (uint32_t) (s >> 16); }
    uint32_t below(uint32_t n) { return n ? next() % n : 0; }
    bool chance(uint32_t pct) { return below(100) < pct; }
};

static unsigned long failures = 0;
#define MISMATCH(...) do { if (failures++ < 12) { fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } while (0)

static bool same_trace(const hfake& a, const hfake& b, size_t from) {
    if (a.trace_n != b.trace_n) return false;
    for (size_t i = from; i < a.trace_n; i++)
        if (a.trace[i].k != b.trace[i].k || a.trace[i].a != b.trace[i].a || a.trace[i].b != b.trace[i].b) return false;
    return true;
}

static void dump(const hfake& f, size_t from) {
    for (size_t i = from; i < f.trace_n && i < from + 14; i++)
        fprintf(stderr, "   %c %08x %u\n", f.trace[i].k, f.trace[i].a, f.trace[i].b);
}

static unsigned long ops_run = 0, resets = 0, timeouts = 0, fallbacks = 0, delivered_total = 0, aborted = 0, swaps = 0;

static void scenario(uint64_t seed) {
    Rng rng{seed * 0x9E3779B97F4A7C15ull + 12345};
    static hfake fr, fc;
    hf_init(&fr, 0);
    hf_init(&fc, 0);
    uint16_t capacity = (uint16_t) (rng.chance(10) ? 2 + rng.below(6) : 8 + rng.below(120));
    fr.capacity = fc.capacity = capacity;

    static const uint16_t vendors[] = {0x0911, 0x2386, 0x044E, 0x06cb, 0x0488, 0x27c6, 0x1234, 0x04f3, 0x048d, 0x6243, 0x0488};
    static const uint16_t products[] = {0x5288, 0x3118, 0x0001, 0x7a13, 0x1063, 0x0d42, 0x0002, 0x0003, 0x837a, 0x0004, 0xd0c1};
    unsigned vi = rng.below(11);
    uint16_t vendor = vendors[vi], product = rng.chance(70) ? products[vi] : (uint16_t) rng.next();
    unsigned mode = rng.below(4);   // 0 simulator, 1 interrupt source, 2 source + fallback timer, 3 neither

    RefHID ref;
    i2chid_core core;
    IOTimerEventSource sim_t{false}, fb_t{true};
    IOInterruptEventSource src;

    g_hf = &fr;
    ref.hid_descriptor.wVendorID = vendor;
    ref.hid_descriptor.wProductID = product;
    ref.hid_descriptor.wCommandRegister = 0x0005;
    ref.input_capacity = capacity;
    g_buffers[0].obj = 0; g_buffers[0].data = fr.buf[0]; g_buffers[0].refs = 1;
    ref.input_storage = &g_buffers[0];
    if (mode == 0) ref.interrupt_simulator = &sim_t;
    if (mode == 1 || mode == 2) ref.interrupt_source = &src;
    if (mode == 2) ref.fallback_timer = &fb_t;
    ref.lookupQuirks();
    fr.drv = &ref;
    fr.cb_interrupt = [](void* d) { static_cast<RefHID*>(d)->interruptOccured(); };
    fr.cb_release_reset = [](void* d) { auto* r = static_cast<RefHID*>(d); r->reset_in_progress = false; r->command_gate->commandWakeup(&r->reset_in_progress); };
    fr.cb_stop_interrupt = [](void* d) { static_cast<RefHID*>(d)->stopInterrupt(); };
    fr.ev_pending = &ref.reset_pending;
    fr.ev_inprogress = &ref.reset_in_progress;

    hf_attach_core(&fc, &core);
    core.has_interrupt_simulator = mode == 0;
    core.has_interrupt_source = mode == 1 || mode == 2;
    core.has_fallback_timer = mode == 2;
    core.quirks = i2chid_lookup_quirks(vendor, product);
    if (mode == 0) { fc.has_prev = true; fr.has_prev = true; g_buffers[1].obj = 1; g_buffers[1].data = fr.buf[1]; ref.previous_input = &g_buffers[1]; }

    ref.ready_for_input = true;
    core.ready_for_input = true;
    g_hf = &fr; ref.startInterrupt();
    i2chid_start_interrupt(&core);
    if (ref.quirks != core.quirks) MISMATCH("seed %llu: quirks %x vs %x", (unsigned long long) seed, ref.quirks, core.quirks);

    unsigned steps = 4 + rng.below(40);
    for (unsigned step = 0; step < steps; step++) {
        size_t from = fr.trace_n;
        unsigned op = rng.below(13);
        int rr = 0, rc = 0;
        bool hasret = false;
        // identical stimulus for both
        uint8_t pay[HF_BUF];
        uint16_t pn = 0;
        uint32_t aux = rng.next();
        bool corrupt = false;
        if (op == 4 || op == 5) {
            pn = (uint16_t) rng.below(capacity < 4 ? 3 : capacity);
            for (uint16_t i = 0; i < pn; i++) pay[i] = (uint8_t) (rng.chance(60) ? (aux & 3) : rng.next());
            corrupt = rng.chance(15);
        }
        uint32_t fault = rng.below(20);
        // a timer only fires while it is armed
        bool fbk = mode == 2 && (aux & 1);
        bool can_fire = fbk ? fb_t.armed : (mode == 0 && sim_t.armed);
        if (op == 2 && !can_fire) op = 11;
        auto both = [&](auto&& fn) { g_hf = &fr; fn(0); g_hf = &fc; fn(1); };

        both([&](int w) {
            hfake* f = w ? &fc : &fr;
            switch (op) {
                case 0: case 1:
                    if (w) i2chid_interrupt_occurred(&core); else ref.interruptOccured();
                    break;
                case 2: {
                    if (w) i2chid_simulate_interrupt(&core, fbk); else ref.simulateInterrupt(fbk ? &fb_t : &sim_t);
                    break;
                }
                case 3:
                    if (w) rc = i2chid_reset(&core); else rr = ref.resetHIDDeviceGated();
                    hasret = true; resets++;
                    break;
                case 4: case 5:
                    if (corrupt) {
                        uint8_t bad[HF_BUF];
                        uint16_t n = (uint16_t) (2 + pn);
                        bad[0] = (uint8_t) (aux >> 3); bad[1] = (uint8_t) (aux >> 11);
                        memcpy(bad + 2, pay, pn);
                        hf_queue_report(f, bad, n);
                    } else {
                        hf_queue_payload(f, pay, pn);
                    }
                    if (op == 5) { if (w) i2chid_interrupt_occurred(&core); else ref.interruptOccured(); }
                    break;
                case 6: case 7:
                    if (w) rc = i2chid_set_power_state(&core, op == 6 ? 0 : 1); else rr = ref.setPowerStateGated(op == 6 ? 0 : 1);
                    hasret = true;
                    break;
                case 8:
                    if (w) i2chid_stop_interrupt(&core); else ref.stopInterrupt();
                    break;
                case 9:
                    if (w) i2chid_start_interrupt(&core); else ref.startInterrupt();
                    break;
                case 10:   // faults for the following steps
                    f->writes_to_fail = fault < 3 ? 1 + fault : (fault == 3 ? 99 : 0);
                    f->reads_to_fail = (fault >= 5 && fault < 7) ? 1 : 0;
                    f->ack_mode = fault >= 8 && fault < 12 ? 1 : (fault == 12 && (aux & 8) ? 2 : 0);
                    f->ack_delay = (aux % 40) * 1000000ull;
                    f->power_wait_mode = fault == 12 ? 2 : 0;
                    f->deliver_status = fault == 13 ? (int) 0xE00002C7 : 0;
                    f->alloc_prev_fails = fault == 14;
                    f->read_hook = fault == 15 ? 1 : 0;
                    break;
                case 11:
                    f->now += (uint64_t) (aux % 3000) * 1000000ull;
                    break;
                case 12:   // the device is in the middle of a RESET when the power state changes
                    if (w) { if (!core.reset_in_progress && (aux & 1)) core.reset_in_progress = true; }
                    else { if (!ref.reset_in_progress && (aux & 1)) ref.reset_in_progress = true; }
                    break;
            }
        });
        ops_run++;
        if (op == 3 && fr.ack_mode == 1) timeouts++;
        if (rr == I2CHID_ABORTED) aborted++;
        if (ref.fallback_active) fallbacks++;

        // the stuck-reset stimulus clears itself once something waits on it (cb_release_reset), mirrored in both

        fr.cur = ref.input_storage == &g_buffers[0] ? 0 : 1;
        bool ok = same_trace(fr, fc, from);
        if (hasret && rr != rc) { ok = false; MISMATCH("seed %llu step %u op %u: returned %d vs %d", (unsigned long long) seed, step, op, rr, rc); }
        if (ref.awake != core.awake || ref.ready_for_input != core.ready_for_input || ref.reset_pending != core.reset_pending ||
            ref.reset_in_progress != core.reset_in_progress || ref.is_interrupt_started != core.is_interrupt_started ||
            ref.fallback_active != core.fallback_active || ref.fallback_wanted != core.fallback_wanted || ref.interrupt_seen != core.interrupt_seen ||
            ref.previous_length != core.previous_length || ref.polling_activity != core.polling_activity ||
            ref.input_generation != core.input_generation || ref.input_read_active != core.input_read_active ||
            fr.now != fc.now || fr.cur != fc.cur || fr.delivered != fc.delivered || fr.log_n != fc.log_n) {
            ok = false;
            MISMATCH("seed %llu step %u op %u: state differs (awake %d/%d ready %d/%d pend %d/%d prog %d/%d started %d/%d fb %d/%d seen %d/%d plen %u/%u gen %u/%u now %llu/%llu del %u/%u logs %d/%d)",
                     (unsigned long long) seed, step, op, ref.awake, core.awake, ref.ready_for_input, core.ready_for_input,
                     ref.reset_pending, core.reset_pending, ref.reset_in_progress, core.reset_in_progress,
                     ref.is_interrupt_started, core.is_interrupt_started, ref.fallback_active, core.fallback_active,
                     ref.interrupt_seen, core.interrupt_seen, ref.previous_length, core.previous_length,
                     ref.input_generation, core.input_generation, (unsigned long long) fr.now, (unsigned long long) fc.now,
                     fr.delivered, fc.delivered, fr.log_n, fc.log_n);
        }
        if (!ok) {
            if (failures <= 12) { fprintf(stderr, " seed %llu step %u op %u mode %u\n  ref:\n", (unsigned long long) seed, step, op, mode); dump(fr, from); fprintf(stderr, "  core:\n"); dump(fc, from); }
            break;
        }
        for (int i = 0; i < fr.log_n; i++) if (strcmp(fr.logs[i], fc.logs[i])) { MISMATCH("seed %llu: log '%s' vs '%s'", (unsigned long long) seed, fr.logs[i], fc.logs[i]); break; }
        if (fr.trace_overflow || fc.trace_overflow) break;
    }
    delivered_total += fr.delivered;
    swaps += fc.cur;
    // the teardown
    g_hf = &fr; ref.teardown();
    g_hf = &fc; i2chid_core_teardown(&core);
    if (!same_trace(fr, fc, 0)) MISMATCH("seed %llu: teardown trace differs", (unsigned long long) seed);
    hf_free(&fr); hf_free(&fc);
}

int main(int argc, char** argv) {
    unsigned long n = argc > 1 ? strtoul(argv[1], 0, 10) : 20000;
    for (unsigned long s = 1; s <= n; s++) scenario(s);
    printf("scenarios %lu steps %lu resets %lu timeouts %lu fallback-active-steps %lu aborted %lu swaps %lu delivered %lu\n",
           n, ops_run, resets, timeouts, fallbacks, aborted, swaps, delivered_total);
    if (failures) { printf("FAILED: %lu mismatches\n", failures); return 1; }
    printf("All scenarios identical to the original\n");
    return 0;
}
