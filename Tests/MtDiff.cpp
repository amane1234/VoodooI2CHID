// Differential test of VoodooI2CHIDMultitouchCore (Rust) against the code it replaced (MtReference.hpp).
// Small domains are enumerated completely, the large ones sampled with boundary values and a fixed-seed generator.

#include <stdio.h>
#include <initializer_list>
#include <stdlib.h>
#include <string.h>

#include "MtReference.hpp"
#include "VoodooI2CHIDMultitouchCore.h"

static unsigned long long checks = 0;
static unsigned long long failures = 0;

#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; if (failures < 20) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint64_t rng_state = 0x9E3779B97F4A7C15ull;
static uint32_t rnd() {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (uint32_t) (rng_state >> 16);
}

static const uint32_t edge32[] = {0, 1, 2, 3, 9, 10, 11, 99, 100, 254, 255, 256, 257, 1000, 65535, 65536, 0x7FFFFFFF, 0x80000000u, 0x80000001u, 0xFFFFFFFEu, 0xFFFFFFFFu, 16909060u};
static const unsigned n_edge32 = sizeof(edge32) / sizeof(edge32[0]);

static uint32_t sample32() {
    switch (rnd() % 4) {
        case 0: return edge32[rnd() % n_edge32];
        case 1: return rnd() % 4096;
        default: return rnd() ^ (rnd() << 16);
    }
}

static void test_physical_max() {
    const uint32_t units[] = {0x00, 0x01, 0x11, 0x12, 0x13, 0x14, 0xE1, 0xFFFFFFFFu};
    // every exponent byte (and high bits that must be ignored), several maxima, every unit
    for (uint32_t exp = 0; exp < 256; exp++) {
        for (uint32_t u : units) {
            for (unsigned i = 0; i < 40; i++) {
                uint32_t pm = i < n_edge32 ? edge32[i] : sample32();
                uint32_t e = exp | ((i % 3 == 0) ? (rnd() & 0xFFFFFF00u) : 0);
                CHECK(i2chid_mt_physical_max(pm, e, u) == ref::parseElementPhysicalMax(pm, e, u), "physical_max pm=%u exp=0x%x unit=0x%x", pm, e, u);
            }
        }
    }
    for (unsigned i = 0; i < 2000000; i++) {
        uint32_t pm = sample32(), e = sample32(), u = (rnd() % 3) ? units[rnd() % 8] : sample32();
        CHECK(i2chid_mt_physical_max(pm, e, u) == ref::parseElementPhysicalMax(pm, e, u), "physical_max pm=%u exp=0x%x unit=0x%x", pm, e, u);
    }
}

static void test_calibrate() {
    unsigned long long done = 0;
    for (unsigned i = 0; i < 3000000; i++) {
        int32_t lo = (int32_t) sample32(), hi = (int32_t) sample32(), pct = (int32_t) sample32();
        if (i % 3 == 0) pct = (int32_t) (rnd() % 201) - 100;
        // (hi - lo) * pct must not overflow 64 bits: the original is undefined behavior beyond that
        __int128 prod = (__int128) ((int64_t) hi - lo) * pct;
        if (prod > INT64_MAX || prod < INT64_MIN) continue;
        int32_t a = 0, b = 0, ra = 0, rb = 0;
        i2chid_mt_calibrate_range(lo, hi, pct, &a, &b);
        ref::calibrate(lo, hi, pct, &ra, &rb);
        CHECK(a == ra && b == rb, "calibrate %d %d %d: %d %d vs %d %d", lo, hi, pct, a, b, ra, rb);
        done++;
    }
    CHECK(done > 1000000, "calibrate sampled only %llu cases", done);
}

static void test_plan_step() {
    // every finger count against every contact count up to 600 and sampled large ones
    for (unsigned fc = 0; fc < 256; fc++) {
        for (unsigned n = 0; n < 700; n++) {
            uint32_t cc = n < 600 ? n : sample32();
            // start from values that are not the defaults, to see that nothing is touched for contact_count 0
            ref::Digitiser d;
            d.current_contact_count = 55;
            d.report_count = 88;
            ref::plan(d, cc, (uint8_t) fc);
            uint8_t cur = 55, rc = 88;
            bool changed = i2chid_mt_report_plan(cc, (uint8_t) fc, &cur, &rc);
            CHECK(changed == (cc != 0), "plan changed cc=%u fc=%u", cc, fc);
            CHECK(cur == d.current_contact_count && rc == d.report_count, "plan cc=%u fc=%u: %u %u vs %u %u", cc, fc, cur, rc, d.current_contact_count, d.report_count);
        }
    }
    // the step over every pair
    for (unsigned c = 0; c < 256; c++) {
        for (unsigned r = 0; r < 256; r++) {
            ref::Digitiser d;
            d.current_report = (uint8_t) c;
            d.report_count = (uint8_t) r;
            uint8_t cur = (uint8_t) c;
            bool fwd = i2chid_mt_report_step(&cur, (uint8_t) r);
            uint8_t before = d.current_report;
            bool rfwd = ref::step(d);
            CHECK(fwd == rfwd, "step %u/%u", c, r);
            if (!rfwd) CHECK(cur == d.current_report, "step advance %u/%u", c, r);
            else CHECK(cur == before, "step must not change current_report when it forwards (%u/%u)", c, r);
        }
    }
}

static void test_frame() {
    // no finger collections: the driver does not run this code
    const uint32_t values[] = {0, 1, 2, 4, 5, 7, 9, 10, 11, 20, 255, 256, 257, 0x10000, 0xFFFFFFFFu};
    for (uint32_t fingers = 1; fingers < 300; fingers++)
        for (uint32_t element_value : values)
            for (uint32_t logical_max : values) {
                const ref::Frame want = ref::frame(element_value, logical_max, fingers);
                const uint8_t maximum = i2chid_mt_contact_maximum(element_value, logical_max, fingers, 10);
                const uint32_t kept = i2chid_mt_finger_count(maximum, fingers);
                CHECK(maximum == want.contact_count_maximum && kept == want.fingers &&
                          i2chid_mt_wrapper_count(maximum, kept) == (uint32_t) want.wrapper_count,
                      "frame value=%u max=%u fingers=%u", element_value, logical_max, fingers);
            }
    CHECK(i2chid_mt_wrapper_count(5, 0) == 0, "no finger collections");
}

static void test_field() {
    static const char* const names[] = {"NONE", "X", "Y", "Z", "BUTTON", "IDENTIFIER", "TIP_SWITCH", "IN_RANGE", "CONFIDENCE", "PRESSURE", "X_TILT", "Y_TILT", "AZIMUTH", "ALTITUDE", "TWIST", "WIDTH", "HEIGHT", "DATA_VALID", "BARREL_PRESSURE", "BARREL_SWITCH", "BATTERY", "ERASER", "INVERT"};
    static_assert(sizeof(names) / sizeof(names[0]) == I2CHID_MT_FIELD_INVERT + 1, "one name per field");
    for (uint32_t page = 0; page < 0x110; page++)
        for (uint32_t usage = 0; usage < 0x200; usage++) {
            const uint32_t field = i2chid_mt_field(page, usage);
            CHECK(field <= I2CHID_MT_FIELD_INVERT && !strcmp(names[field], ref::transducer_case(page, usage)),
                  "field page=%u usage=%u", page, usage);
        }
    CHECK(i2chid_mt_field(0x1000D, 0x42) == I2CHID_MT_FIELD_NONE, "page is not truncated");
}

static void test_wrapper_index() {
    for (unsigned fc = 1; fc < 256; fc++)
        for (unsigned first = 0; first < 256; first++)
            CHECK(i2chid_mt_wrapper_index((uint8_t) first, (uint8_t) fc) == ref::wrapper_index((uint8_t) first, (uint8_t) fc), "wrapper_index %u %u", first, fc);
    CHECK(i2chid_mt_wrapper_index(9, 0) == 0, "wrapper_index with no fingers");
}

static void test_buttons() {
    // usage 0 is excluded: the original shifted by usage - 2 there (undefined)
    for (uint32_t usage = 1; usage < 70000; usage += (usage < 300 ? 1 : 97)) {
        for (unsigned start = 0; start < 8; start++) {
            for (uint32_t value : {0u, 1u, 2u, 0x80000000u}) {
                ref::Buttons rb;
                rb.physical.value = rb.physical.last = (uint16_t) (start * 0x1111);
                rb.external.value = rb.external.last = (uint16_t) (start * 0x0F0F);
                ref::setButtonStateForUsage(rb, usage, value);

                uint16_t phys = (uint16_t) (start * 0x1111), ext = (uint16_t) (start * 0x0F0F);
                bool secondary = false;
                uint32_t bit = 0;
                switch (i2chid_mt_button_target(usage, &bit)) {
                    case I2CHID_MT_BUTTON_PHYSICAL: phys = i2chid_mt_button_apply(phys, bit, value); break;
                    case I2CHID_MT_BUTTON_EXTERNAL: secondary = true; ext = i2chid_mt_button_apply(ext, bit, value); break;
                    default: break;
                }
                CHECK(phys == rb.physical.value && ext == rb.external.value && secondary == rb.has_secondary_button, "buttons usage=%u value=%u start=%u", usage, value, start);
            }
        }
    }
    // the bit of every direct caller (tip switch 0, barrel switch 1, eraser 2) and a 16-bit value
    // (the original is defined for every bit below 32; only the low 16 bits fit the value)
    for (uint32_t bit = 0; bit < 32; bit++)
        for (uint32_t v = 0; v < 65536; v += 7)
            for (uint32_t value : {0u, 1u}) {
                ref::ButtonState s;
                s.value = s.last = (uint16_t) v;
                ref::setButtonState(s, bit, value);
                CHECK(i2chid_mt_button_apply((uint16_t) v, bit, value) == s.value, "apply bit=%u v=%u", bit, v);
            }
    // usage 0 is ignored (and bits above 31 do nothing)
    uint32_t bit = 123;
    CHECK(i2chid_mt_button_target(0, &bit) == I2CHID_MT_BUTTON_NONE && bit == 123, "usage 0");
    CHECK(i2chid_mt_button_apply(0x1234, 32, 1) == 0x1234 && i2chid_mt_button_apply(0x1234, 0xFFFFFFFEu, 0) == 0x1234, "bit above 31");
}

int main() {
    test_physical_max();
    test_calibrate();
    test_plan_step();
    test_frame();
    test_field();
    test_wrapper_index();
    test_buttons();
    printf("multitouch core: %llu checks, %llu failures\n", checks, failures);
    return failures ? 1 : 0;
}
