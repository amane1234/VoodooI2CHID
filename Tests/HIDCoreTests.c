// Unit tests for VoodooI2CHIDCore.c with explicit expectations (the differential test covers equivalence with
// the original; these pin down the behavior the driver depends on).

#include "FakeHID.h"

static int checks = 0, fails = 0;
#define CHECK(cond) do { checks++; if (!(cond)) { fails++; fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

static unsigned count_ev(const hfake* f, char k) { unsigned n = 0; for (size_t i = 0; i < f->trace_n; i++) n += f->trace[i].k == k; return n; }

typedef struct { hfake f; i2chid_core c; } env;

static void setup(env* e, int mode, uint16_t cap) {
    memset(e, 0, sizeof(*e));
    hf_init(&e->f, cap);
    hf_attach_core(&e->f, &e->c);
    e->c.has_interrupt_simulator = mode == 0;
    e->c.has_interrupt_source = mode == 1 || mode == 2;
    e->c.has_fallback_timer = mode == 2;
    if (mode == 0) { e->f.has_prev = true; }
    e->c.ready_for_input = true;
}
static void done(env* e) { hf_free(&e->f); }

static void test_quirks(void) {
    CHECK(i2chid_lookup_quirks(0x0911, 0x5288) == (I2C_HID_QUIRK_NO_IRQ_AFTER_RESET | I2C_HID_QUIRK_BAD_INPUT_SIZE));
    CHECK(i2chid_lookup_quirks(0x048d, 0x837a) == I2C_HID_QUIRK_BAD_INPUT_SIZE);
    CHECK(i2chid_lookup_quirks(0x048d, 0x83db) == I2C_HID_QUIRK_NO_IRQ_AFTER_RESET);
    CHECK(i2chid_lookup_quirks(0x103c, 0x184f) == I2C_HID_QUIRK_NO_IRQ_AFTER_RESET);
    CHECK(i2chid_lookup_quirks(0x0488, 0xd0c1) == I2C_HID_QUIRK_NO_IRQ_AFTER_RESET);
    CHECK(i2chid_lookup_quirks(0x36b6, 0xc001) == I2C_HID_QUIRK_NO_IRQ_AFTER_RESET);
    CHECK(i2chid_lookup_quirks(0x6243, 0x0001) == I2C_HID_QUIRK_RE_POWER_ON);
    CHECK(i2chid_lookup_quirks(0x04f3, 0x1234) == I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET);
    CHECK(i2chid_lookup_quirks(0x0911, 0x5289) == 0);
    CHECK(i2chid_lookup_quirks(0x2386, 0x3118) == I2C_HID_QUIRK_NO_IRQ_AFTER_RESET);
    CHECK(i2chid_lookup_quirks(0x044E, 0x1234) == I2C_HID_QUIRK_RESET_ON_RESUME);
    CHECK(i2chid_lookup_quirks(0x06cb, 0x7a13) == I2C_HID_QUIRK_RESET_ON_RESUME);
    CHECK(i2chid_lookup_quirks(0x06cb, 0x0000) == 0);
    CHECK(i2chid_lookup_quirks(0x0488, 0x1063) == I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND);
    CHECK(i2chid_lookup_quirks(0x27c6, 0x0d42) == I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME);
    CHECK(i2chid_lookup_quirks(0, 0) == 0);
}

static void test_reset_acknowledged(void) {
    env e; setup(&e, 1, 64);
    i2chid_start_interrupt(&e.c);
    CHECK(count_ev(&e.f, 'E') == 1);
    CHECK(i2chid_reset(&e.c) == 0);
    CHECK(count_ev(&e.f, 'W') == 3);              /* SET_POWER on, RESET, SET_POWER on (Linux sends it after the reset) */
    CHECK(!e.c.reset_pending && !e.c.reset_in_progress && e.c.ready_for_input);
    CHECK(e.c.interrupt_seen);
    CHECK(count_ev(&e.f, 'D') == 0);              /* the empty ack is not a report */
    CHECK(count_ev(&e.f, 'K') == 2);              /* ack wakeup and the in-progress wakeup */
    done(&e);
}

static void test_reset_timeout_continues(void) {
    env e; setup(&e, 1, 64);
    e.f.ack_mode = 1;
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_reset(&e.c) == 0);
    CHECK(hf_logged(&e.f, "Timeout waiting for device"));
    CHECK(e.c.ready_for_input && !e.c.fallback_active);       /* no fallback timer on this configuration */
    CHECK(e.f.now >= 5000000000ull + 12000000000ull);
    done(&e);
    setup(&e, 2, 64);
    e.f.ack_mode = 1;
    e.c.previous_length = 7;                                   /* stale: the fallback compares from scratch */
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_reset(&e.c) == 0);
    CHECK(e.c.fallback_active && e.c.previous_length == 0);                                /* never saw an interrupt: poll as well */
    CHECK(e.f.alloc_prev_calls == 1 && count_ev(&e.f, 'T') == 1);
    e.f.ack_mode = 0;
    i2chid_interrupt_occurred(&e.c);
    CHECK(!e.c.fallback_active && hf_logged(&e.f, "polling fallback stopped"));
    {   /* a fallback timer that fires after the fallback was stopped does nothing */
        unsigned reads = e.f.reads;
        i2chid_simulate_interrupt(&e.c, true);
        CHECK(e.f.reads == reads && count_ev(&e.f, 'A') == 0);
    }
    done(&e);
    setup(&e, 2, 64);
    e.f.ack_mode = 1;
    e.c.interrupt_seen = true;                                 /* interrupts are known to work: no fallback */
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_reset(&e.c) == 0 && !e.c.fallback_active);
    done(&e);
    setup(&e, 2, 64);
    e.f.ack_mode = 1;
    e.f.alloc_prev_fails = true;
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_reset(&e.c) == 0 && !e.c.fallback_active);    /* allocation failure: no polling, still not fatal */
    done(&e);
}

static void test_fallback_after_sleep(void) {
    env e; setup(&e, 2, 64);                                   /* the pin never fires: the fallback resumes after wake */
    e.f.ack_mode = 1;
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_reset(&e.c) == 0 && e.c.fallback_active);
    CHECK(i2chid_set_power_state(&e.c, 0) == 0 && !e.c.fallback_active);
    CHECK(i2chid_set_power_state(&e.c, 1) == 0 && e.c.fallback_active && e.c.awake);
    const uint8_t payload[3] = {4, 5, 6};
    unsigned delivered = e.f.delivered;
    hf_queue_payload(&e.f, payload, 3);
    i2chid_simulate_interrupt(&e.c, true);
    CHECK(e.f.delivered == delivered + 1);
    i2chid_interrupt_occurred(&e.c);                           /* interrupts work after all: no fallback from here on */
    CHECK(!e.c.fallback_active);
    CHECK(i2chid_set_power_state(&e.c, 0) == 0 && i2chid_set_power_state(&e.c, 1) == 0 && !e.c.fallback_active);
    done(&e);
    setup(&e, 2, 64);                                          /* a wake that fails leaves nothing running */
    e.f.ack_mode = 1;
    i2chid_start_interrupt(&e.c);
    i2chid_reset(&e.c);
    i2chid_set_power_state(&e.c, 0);
    e.f.writes_to_fail = 99;
    CHECK(i2chid_set_power_state(&e.c, 1) != 0 && !e.c.fallback_active && !e.c.is_interrupt_started);
    done(&e);
}

static void test_reset_failures(void) {
    env e; setup(&e, 1, 64);
    e.f.writes_to_fail = 99;
    i2chid_start_interrupt(&e.c);
    int r = i2chid_reset(&e.c);
    CHECK(r == (int) 0xE00002C7);
    CHECK(count_ev(&e.f, 'W') == 5 + 5);           /* SET_POWER on retried 5 times, then SET_POWER sleep 5 times */
    CHECK(!e.c.awake && !e.c.ready_for_input && !e.c.is_interrupt_started && !e.c.reset_in_progress);
    CHECK(hf_logged(&e.f, "HID reset failed"));
    done(&e);

    setup(&e, 1, 64);
    e.f.writes_to_fail = 1;                        /* the first SET_POWER attempt fails, the retry works */
    CHECK(i2chid_reset(&e.c) == 0);
    CHECK(count_ev(&e.f, 'M') >= 2);               /* each attempt sleeps 100 ms */
    done(&e);

    setup(&e, 1, 64);
    e.f.ack_mode = 2;                              /* the wait is interrupted */
    CHECK(i2chid_reset(&e.c) == I2CHID_ABORTED);
    CHECK(!e.c.awake);
    done(&e);

    setup(&e, 1, 64);
    e.c.reset_in_progress = true;
    CHECK(i2chid_reset(&e.c) == I2CHID_BUSY);
    CHECK(e.c.reset_in_progress && count_ev(&e.f, 'W') == 0);
    done(&e);

    setup(&e, 1, 64);
    e.c.quirks = I2C_HID_QUIRK_NO_IRQ_AFTER_RESET;  /* no ack is waited for, just 100 ms */
    e.f.ack_mode = 1;
    CHECK(i2chid_reset(&e.c) == 0);
    CHECK(e.f.sleeps == 0 && !hf_logged(&e.f, "Timeout"));
    done(&e);
}

static void test_reset_no_wakeup_quirk(void) {
    env e; setup(&e, 1, 64);
    e.c.quirks = I2C_HID_QUIRK_NO_WAKEUP_AFTER_RESET;
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_reset(&e.c) == 0);
    CHECK(count_ev(&e.f, 'W') == 2);              /* SET_POWER on, RESET: nothing after it */
    done(&e);
}

static void test_input_bad_size(void) {
    env e; setup(&e, 1, 16);
    e.c.quirks = I2C_HID_QUIRK_BAD_INPUT_SIZE;
    i2chid_start_interrupt(&e.c);
    const uint8_t p[3] = {1, 2, 3};
    /* a right length is delivered as it is */
    hf_queue_payload(&e.f, p, 3);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 1);
    /* too long for the buffer: the whole read is taken (16 bytes, 14 of them payload) */
    uint8_t big[20] = {0};
    hf_queue_payload(&e.f, big, 20);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 2);
    /* a length below the 2-byte header is taken the same way */
    const uint8_t tiny[2] = {1, 0};
    hf_queue_report(&e.f, tiny, 2);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 3);
    /* the empty report is still no report */
    const uint8_t none[2] = {0, 0};
    hf_queue_report(&e.f, none, 2);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 3);
    done(&e);
}

static void test_input(void) {
    env e; setup(&e, 1, 16);
    i2chid_start_interrupt(&e.c);
    const uint8_t p[3] = {1, 2, 3};
    hf_queue_payload(&e.f, p, 3);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 1);
    /* too long for the buffer */
    uint8_t big[20] = {0};
    hf_queue_payload(&e.f, big, 20);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 1);
    /* length below the 2-byte header */
    const uint8_t tiny[2] = {1, 0};
    hf_queue_report(&e.f, tiny, 2);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 1);
    /* a failed read delivers nothing */
    e.f.reads_to_fail = 1;
    hf_queue_payload(&e.f, p, 3);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 1);
    /* not ready: the device is read (a reset ack could be there) but nothing is delivered */
    e.c.ready_for_input = false;
    hf_queue_payload(&e.f, p, 3);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 1);
    e.c.ready_for_input = true;
    /* delivery failure is logged */
    e.f.deliver_status = (int) 0xE0000001;
    hf_queue_payload(&e.f, p, 3);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 2 && hf_logged(&e.f, "Error handling input report: 0xe0000001"));
    /* asleep and no reset pending: not read at all */
    e.c.awake = false;
    unsigned reads = e.f.reads;
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.reads == reads);
    /* asleep but waiting for a reset ack: read */
    e.c.reset_pending = true;
    e.f.qhead = e.f.qtail;                          /* drop what is left queued: the ack is an empty report */
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.reads == reads + 1 && !e.c.reset_pending);
    done(&e);

    /* the interrupt stopped while the read was in flight: discarded */
    setup(&e, 1, 16);
    i2chid_start_interrupt(&e.c);
    e.f.read_hook = 1;
    hf_queue_payload(&e.f, p, 3);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.delivered == 0 && e.c.input_generation == 1 && !e.c.input_read_active);
    done(&e);

    /* a second interrupt arriving while a read is under way does not start a nested read */
    setup(&e, 1, 16);
    i2chid_start_interrupt(&e.c);
    e.f.read_hook = 2;
    hf_queue_payload(&e.f, p, 3);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.reads == 1 && e.f.delivered == 1 && !e.c.input_read_active);
    done(&e);

    /* interrupt before start: ignored */
    setup(&e, 1, 16);
    i2chid_interrupt_occurred(&e.c);
    CHECK(e.f.reads == 0 && e.c.interrupt_seen);
    done(&e);
}

static void test_polling(void) {
    env e; setup(&e, 0, 32);
    i2chid_start_interrupt(&e.c);
    CHECK(count_ev(&e.f, 'T') == 1 && e.c.is_interrupt_started);
    const uint8_t p[2] = {9, 9};
    hf_queue_payload(&e.f, p, 2);
    i2chid_simulate_interrupt(&e.c, false);
    CHECK(e.f.delivered == 1 && e.c.previous_length == 4 && e.f.cur == 1);   /* buffers swapped on change */
    hf_queue_payload(&e.f, p, 2);
    i2chid_simulate_interrupt(&e.c, false);
    CHECK(e.f.delivered == 2 && e.f.cur == 1);                               /* identical report: no swap */
    CHECK(count_ev(&e.f, 'A') == 2);
    i2chid_stop_interrupt(&e.c);
    CHECK(count_ev(&e.f, 'X') == 1 && !e.c.is_interrupt_started);
    unsigned reads = e.f.reads;
    i2chid_simulate_interrupt(&e.c, false);                                   /* a late timer after stop does nothing */
    CHECK(e.f.reads == reads);
    done(&e);
}

static void test_power(void) {
    env e; setup(&e, 1, 64);
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_set_power_state(&e.c, 0) == 0);
    CHECK(!e.c.awake && !e.c.ready_for_input && !e.c.is_interrupt_started && e.c.input_generation == 1);
    CHECK(i2chid_set_power_state(&e.c, 0) == 0 && count_ev(&e.f, 'W') == 1);  /* already asleep */
    CHECK(!i2chid_can_transfer_report(&e.c));
    CHECK(i2chid_set_power_state(&e.c, 1) == 0);
    CHECK(e.c.awake && e.c.ready_for_input && e.c.is_interrupt_started && count_ev(&e.f, 'W') == 2);
    CHECK(i2chid_can_transfer_report(&e.c));
    CHECK(i2chid_set_power_state(&e.c, 1) == 0 && count_ev(&e.f, 'W') == 2);
    done(&e);

    setup(&e, 1, 64);                               /* the provider may power down even if the command failed */
    e.f.writes_to_fail = 99;
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_set_power_state(&e.c, 0) == (int) 0xE00002C7);
    CHECK(!e.c.awake && !e.c.is_interrupt_started);
    CHECK(i2chid_set_power_state(&e.c, 1) == (int) 0xE00002C7);              /* wake fails: stays asleep, interrupt off */
    CHECK(!e.c.awake && !e.c.is_interrupt_started);
    done(&e);

    setup(&e, 1, 64);                               /* NO_SLEEP_ON_SUSPEND: no command, still stopped */
    e.c.quirks = I2C_HID_QUIRK_NO_SLEEP_ON_SUSPEND;
    i2chid_start_interrupt(&e.c);
    CHECK(i2chid_set_power_state(&e.c, 0) == 0 && count_ev(&e.f, 'W') == 0 && !e.c.awake);
    done(&e);

    setup(&e, 1, 64);                               /* DELAY_WAKEUP and RESET_ON_RESUME */
    e.c.quirks = I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME | I2C_HID_QUIRK_RESET_ON_RESUME;
    e.c.awake = false;
    uint64_t before = e.f.now;
    CHECK(i2chid_set_power_state(&e.c, 1) == 0);
    CHECK(e.f.now - before >= 1500000000ull && e.c.awake && e.c.ready_for_input);
    CHECK(count_ev(&e.f, 'W') == 3);                                          /* SET_POWER on, RESET, SET_POWER on */
    CHECK(count_ev(&e.f, 'E') == 1);                                          /* interrupt armed before the reset */
    done(&e);

    setup(&e, 1, 64);                               /* a reset in progress is waited for; interrupted wait aborts */
    e.c.reset_in_progress = true;
    e.f.power_wait_mode = 2;
    CHECK(i2chid_set_power_state(&e.c, 0) == I2CHID_ABORTED && e.c.awake);
    done(&e);
    setup(&e, 1, 64);
    e.c.reset_in_progress = true;
    CHECK(i2chid_set_power_state(&e.c, 0) == 0 && !e.c.awake);
    done(&e);
}

static void test_teardown(void) {
    env e; setup(&e, 2, 64);
    e.f.ack_mode = 1;
    i2chid_start_interrupt(&e.c);
    i2chid_reset(&e.c);
    CHECK(e.c.fallback_active);
    i2chid_core_teardown(&e.c);
    CHECK(!e.c.fallback_active && !e.c.is_interrupt_started && !e.c.awake && !e.c.ready_for_input);
    CHECK(count_ev(&e.f, 'X') == 1 && count_ev(&e.f, 'e') == 1);
    i2chid_core_teardown(&e.c);
    CHECK(count_ev(&e.f, 'X') == 1 && count_ev(&e.f, 'e') == 1);              /* idempotent */
    done(&e);
}

int main(void) {
    test_quirks();
    test_reset_no_wakeup_quirk();
    test_input_bad_size();
    test_reset_acknowledged();
    test_reset_timeout_continues();
    test_fallback_after_sleep();
    test_reset_failures();
    test_input();
    test_polling();
    test_power();
    test_teardown();
    printf("hid_core unit: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
