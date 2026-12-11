// libFuzzer target: drives the C core with an arbitrary byte stream of events, faults and reports, with the
// simulated device underneath, and checks the invariants the driver relies on.

#include "FakeHID.h"

static void run(const uint8_t* data, size_t size) {
    if (size < 4) return;
    static hfake f;
    static i2chid_core core;
    hf_init(&f, (uint16_t) (2 + (data[0] % 120)));
    hf_attach_core(&f, &core);
    unsigned mode = data[1] & 3;
    core.has_interrupt_simulator = mode == 0;
    core.has_interrupt_source = mode == 1 || mode == 2;
    core.has_fallback_timer = mode == 2;
    if (mode == 0) f.has_prev = true;
    core.quirks = (data[2] & 0xF) << 4 | (data[2] & 2);
    core.quirks &= I2C_HID_QUIRK_NO_IRQ_AFTER_RESET | I2C_HID_QUIRK_RESET_ON_RESUME | I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND | I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME;
    core.ready_for_input = true;
    i2chid_start_interrupt(&core);

    size_t i = 3;
    unsigned steps = 0;
    while (i < size && steps++ < 400) {
        uint8_t op = data[i++] % 13;
        uint8_t arg = i < size ? data[i++] : 0;
        switch (op) {
            case 0: i2chid_interrupt_occurred(&core); break;
            case 1: if (core.fallback_active || core.has_interrupt_simulator) i2chid_simulate_interrupt(&core, core.fallback_active); break;
            case 2: i2chid_reset(&core); break;
            case 3: i2chid_set_power_state(&core, arg & 1); break;
            case 4: i2chid_stop_interrupt(&core); break;
            case 5: i2chid_start_interrupt(&core); break;
            case 6: {
                uint8_t n = arg % 60;
                uint8_t buf[HF_BUF];
                for (uint8_t k = 0; k < n; k++) buf[k] = i < size ? data[i++] : 0;
                hf_queue_report(&f, buf, n);
                break;
            }
            case 7: f.writes_to_fail = arg % 4 == 3 ? 99 : arg % 4; break;
            case 8: f.reads_to_fail = arg & 1; break;
            case 9: f.ack_mode = arg % 3; f.ack_delay = (arg >> 2) * 1000000ull; break;
            case 10: f.alloc_prev_fails = arg & 1; f.deliver_status = (arg & 2) ? -1 : 0; break;
            case 11: f.read_hook = arg & 1; break;
            case 12: if (core.reset_in_progress == false && (arg & 1)) core.reset_in_progress = true; f.power_wait_mode = (arg >> 1) & 2; break;
        }
        if (f.trace_overflow) break;
        /* invariants */
        if (core.fallback_active && !core.is_interrupt_started) __builtin_trap();
        if (core.input_read_active) __builtin_trap();
    }
    i2chid_core_teardown(&core);
    if (core.is_interrupt_started || core.fallback_active || core.awake || core.ready_for_input) __builtin_trap();
    hf_free(&f);
}

#ifdef FUZZ_REPLAY
int main(int argc, char** argv) {
    /* A replay driver for compilers without libFuzzer: random inputs from a seed, plus any files named */
    unsigned long n = argc > 1 ? strtoul(argv[1], 0, 10) : 100000;
    uint64_t s = 88172645463325252ull;
    for (unsigned long k = 0; k < n; k++) {
        uint8_t buf[200];
        size_t len = 4 + (s % 190);
        for (size_t j = 0; j < len; j++) { s ^= s << 13; s ^= s >> 7; s ^= s << 17; buf[j] = (uint8_t) (s >> 24); }
        run(buf, len);
    }
    for (int a = 2; a < argc; a++) {
        FILE* fp = fopen(argv[a], "rb");
        if (!fp) continue;
        uint8_t buf[4096];
        size_t len = fread(buf, 1, sizeof(buf), fp);
        fclose(fp);
        run(buf, len);
    }
    printf("fuzz_core replay: %lu inputs OK\n", n);
    return 0;
}
#else
int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) { run(data, size); return 0; }
#endif
