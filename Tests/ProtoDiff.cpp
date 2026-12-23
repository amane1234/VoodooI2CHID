// Compares the Rust protocol helpers (proto.rs) with the original C ones (ProtocolReference.h) on random and
// boundary inputs. Build and run with `make test-rust` in this directory.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "VoodooI2CHIDProtocol.h"

namespace ref {
#include "ProtocolReference.h"
}

static uint64_t state = 0x9E3779B97F4A7C15ULL;
static uint64_t rnd() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
}

static long checks;
#define CHECK(c) do { ++checks; if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

static void command() {
    VoodooI2CHIDDeviceHIDDescriptor d;
    for (size_t i = 0; i < sizeof(d); ++i)
        reinterpret_cast<uint8_t*>(&d)[i] = (uint8_t) rnd();
    if (rnd() & 1) d.bcdVersion = 0x0100;
    if (rnd() & 1) d.wHIDDescLength = sizeof(d);
    CHECK(i2chid_descriptor_valid(&d) == ref::i2chid_descriptor_valid(&d));
    for (unsigned id = 0; id < 256; ++id) {
        const uint8_t opcode = (uint8_t) rnd(), type = (uint8_t) rnd();
        uint8_t a[I2CHID_MAX_REPORT_COMMAND_LENGTH], b[I2CHID_MAX_REPORT_COMMAND_LENGTH];
        memset(a, 0xA5, sizeof(a));
        memset(b, 0xA5, sizeof(b));
        const uint16_t la = i2chid_encode_report_command(a, &d, opcode, type, (uint8_t) id);
        CHECK(la == ref::i2chid_encode_report_command(b, &d, opcode, type, (uint8_t) id));
        CHECK(!memcmp(a, b, sizeof(a)));
    }
}

static void lengths() {
    const uint16_t a = rnd() & 1 ? (uint16_t) rnd() : (uint16_t) (rnd() % 8);
    const uint16_t b = rnd() & 1 ? (uint16_t) rnd() : (uint16_t) (rnd() % 8);
    const uint32_t c = rnd() & 1 ? (uint32_t) rnd() : (uint32_t) (rnd() % 8);
    const uint8_t bytes[2] = {(uint8_t) a, (uint8_t) (a >> 8)};
    CHECK(i2chid_le16(bytes) == ref::i2chid_le16(bytes));
    CHECK(i2chid_valid_input_length(a, b) == ref::i2chid_valid_input_length(a, b));
    CHECK(i2chid_valid_response_length(a, c) == ref::i2chid_valid_response_length(a, c));
    CHECK(i2chid_set_report_capacity(a, (uint8_t) b, c) == ref::i2chid_set_report_capacity(a, (uint8_t) b, c));
    const uint64_t limits[] = {0, 250000000ULL, 1500000000ULL, ~0ULL};
    const uint64_t idle = rnd() & 1 ? rnd() % 3000000000ULL : limits[rnd() % 4] - (rnd() % 2);
    const bool pending = rnd() & 1, change = rnd() & 1;
    CHECK(i2chid_polling_interval_ms(pending, change, idle) == ref::i2chid_polling_interval_ms(pending, change, idle));
}

static void frame() {
    uint8_t header[I2CHID_MAX_REPORT_COMMAND_LENGTH];
    const uint16_t header_length = (uint16_t) (rnd() % (sizeof(header) + 1));
    for (size_t i = 0; i < sizeof(header); ++i)
        header[i] = (uint8_t) rnd();
    const uint8_t report_id = rnd() % 3 ? (uint8_t) rnd() : 0;
    uint32_t report_length = (uint32_t) (rnd() % 64);
    if (rnd() % 64 == 0)
        report_length = I2CHID_MAX_SET_REPORT_LENGTH - 2 + (uint32_t) (rnd() % 5);
    uint32_t capacity = ref::i2chid_set_report_capacity(header_length, report_id, report_length);
    if (rnd() % 8 == 0)
        capacity += rnd() & 1 ? 1 : (capacity ? (uint32_t) -1 : 0);
    // exact size, so AddressSanitizer sees an access past either end
    uint8_t* a = (uint8_t*) malloc(capacity ? capacity : 1);
    uint8_t* b = (uint8_t*) malloc(capacity ? capacity : 1);
    for (uint32_t i = 0; i < capacity; ++i)
        a[i] = b[i] = (uint8_t) rnd();
    if (report_id && report_length && report_length <= capacity && (rnd() & 1))
        a[capacity - report_length] = b[capacity - report_length] = report_id;
    i2chid_wire_span sa = {7, 7}, sb = {7, 7};
    const bool ra = i2chid_frame_set_report(a, capacity, header, header_length, report_length, report_id, &sa);
    CHECK(ra == ref::i2chid_frame_set_report(b, capacity, header, header_length, report_length, report_id, &sb));
    CHECK(sa.offset == sb.offset && sa.length == sb.length);
    CHECK(!memcmp(a, b, capacity));
    free(a);
    free(b);
}

int main() {
    for (int i = 0; i < 2000; ++i)
        command();
    for (int i = 0; i < 2000000; ++i)
        lengths();
    for (int i = 0; i < 100000; ++i)
        frame();
    printf("protocol helpers: %ld checks, 0 failures\n", checks);
    return 0;
}
