/* I2C-HID wire protocol helpers used by VoodooI2CHIDDevice: the HID descriptor, GET_REPORT/SET_REPORT
 * command encoding, length checks on device replies and the polling interval policy.
 *
 * Plain C with no IOKit dependency, so the kext (which includes it from C++), the C core and the host tests
 * and fuzzers under Tests/ compile the same code. Everything a device returns is treated as untrusted. */

#ifndef VoodooI2CHIDProtocol_h
#define VoodooI2CHIDProtocol_h

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
#define I2CHID_STATIC_ASSERT(cond, message) static_assert(cond, message)
#else
#define I2CHID_STATIC_ASSERT(cond, message) _Static_assert(cond, message)
#endif

/* Polling intervals (ms) when the device has no usable interrupt */
#define INTERRUPT_SIMULATOR_TIMEOUT 5
#define INTERRUPT_SIMULATOR_TIMEOUT_BUSY 2
#define INTERRUPT_SIMULATOR_TIMEOUT_IDLE 50

typedef union {
    uint8_t data[4];
    struct __attribute__((__packed__)) cmd {
        uint16_t reg;
        uint8_t report_type_id;
        uint8_t opcode;
    } c;
} VoodooI2CHIDDeviceCommand;

typedef struct __attribute__((__packed__)) {
    uint16_t wHIDDescLength;
    uint16_t bcdVersion;
    uint16_t wReportDescLength;
    uint16_t wReportDescRegister;
    uint16_t wInputRegister;
    uint16_t wMaxInputLength;
    uint16_t wOutputRegister;
    uint16_t wMaxOutputLength;
    uint16_t wCommandRegister;
    uint16_t wDataRegister;
    uint16_t wVendorID;
    uint16_t wProductID;
    uint16_t wVersionID;
    uint32_t reserved;
} VoodooI2CHIDDeviceHIDDescriptor;

I2CHID_STATIC_ASSERT(sizeof(VoodooI2CHIDDeviceCommand) == 4, "I2C-HID command header is 4 bytes");
I2CHID_STATIC_ASSERT(sizeof(VoodooI2CHIDDeviceHIDDescriptor) == 30, "I2C-HID descriptor is 30 bytes");

/* Report types in the command's report_type_id field */
#define I2CHID_REPORT_TYPE_INPUT   0x01
#define I2CHID_REPORT_TYPE_OUTPUT  0x02
#define I2CHID_REPORT_TYPE_FEATURE 0x03

/* Opcodes */
#define I2CHID_OPCODE_RESET        0x01
#define I2CHID_OPCODE_GET_REPORT   0x02
#define I2CHID_OPCODE_SET_REPORT   0x03
#define I2CHID_OPCODE_SET_POWER    0x08

/* Command register, type/ID, opcode, optional extended ID and data register */
#define I2CHID_MAX_REPORT_COMMAND_LENGTH (sizeof(VoodooI2CHIDDeviceCommand) + 3)

/* Largest report a GET_REPORT/SET_REPORT may carry: the 16-bit length fields must also hold the
 * 2-byte size prefix, plus command, extended ID and data register for SET_REPORT */
#define I2CHID_MAX_GET_REPORT_LENGTH (0xFFFFu - 2)
#define I2CHID_MAX_SET_REPORT_LENGTH (0xFFFFu - 10)

static inline uint16_t i2chid_le16(const uint8_t* p) {
    return (uint16_t) (p[0] | (p[1] << 8));
}

/* Only version 1.00 descriptors of the expected size are accepted */
static inline bool i2chid_descriptor_valid(const VoodooI2CHIDDeviceHIDDescriptor* descriptor) {
    return descriptor->bcdVersion == 0x0100 && descriptor->wHIDDescLength == sizeof(VoodooI2CHIDDeviceHIDDescriptor);
}

/* Encode the command part of GET_REPORT / SET_REPORT into bytes (at least I2CHID_MAX_REPORT_COMMAND_LENGTH).
 * Report IDs of 15 and above do not fit the 4-bit field; they are sent as 0xF plus an extra byte. */
static inline uint16_t i2chid_encode_report_command(uint8_t* bytes, const VoodooI2CHIDDeviceHIDDescriptor* descriptor,
                                                    uint8_t opcode, uint8_t report_type, uint8_t report_id) {
    VoodooI2CHIDDeviceCommand command;
    command.c.reg = descriptor->wCommandRegister;
    command.c.report_type_id = (uint8_t) ((report_type << 4) | (report_id < 0x0F ? report_id : 0x0F));
    command.c.opcode = opcode;
    memcpy(bytes, command.data, sizeof(command));

    uint16_t length = sizeof(command);
    if (report_id >= 0x0F)
        bytes[length++] = report_id;
    bytes[length++] = (uint8_t) (descriptor->wDataRegister & 0xFF);
    bytes[length++] = (uint8_t) (descriptor->wDataRegister >> 8);
    return length;
}

/* An input report read from the input register starts with its total length (including the 2 length
 * bytes). 0 is the reset acknowledgement or "no report"; a usable report has payload and fits the buffer. */
static inline bool i2chid_valid_input_length(uint16_t length, uint16_t capacity) {
    return length > 2 && length <= capacity;
}

/* A GET_REPORT reply into read_length bytes: its length field covers the 2 length bytes and must fit */
static inline bool i2chid_valid_response_length(uint16_t response_length, uint32_t read_length) {
    return response_length >= 2 && response_length <= read_length;
}

/* SET_REPORT framing.
 *
 * The caller allocates i2chid_set_report_capacity() bytes and reads the report into the last report_length
 * bytes, so the report is copied only once. i2chid_frame_set_report() then prepends the report ID if the
 * caller left it out, the 2-byte size and the command header, and returns where the wire bytes start and how
 * many there are. Wire layout: header (command, [extended ID], data register), size (LE16), [report ID],
 * report. The size counts itself, the report ID and the report, as in the I2C-HID specification. */
static inline uint32_t i2chid_set_report_capacity(uint16_t header_length, uint8_t report_id, uint32_t report_length) {
    return header_length + 2u + (report_id != 0) + report_length;
}

typedef struct {
    uint32_t offset;
    uint32_t length;
} i2chid_wire_span;

static inline bool i2chid_frame_set_report(uint8_t* storage, uint32_t capacity, const uint8_t* header,
                                           uint16_t header_length, uint32_t report_length, uint8_t report_id,
                                           i2chid_wire_span* span) {
    if (!report_length || report_length > I2CHID_MAX_SET_REPORT_LENGTH ||
        capacity != i2chid_set_report_capacity(header_length, report_id, report_length))
        return false;
    uint8_t* payload = storage + (capacity - report_length);
    uint32_t wire_size = 2 + report_length;
    if (report_id && payload[0] != report_id) {
        --payload;
        *payload = report_id;
        ++wire_size;
    }
    uint8_t* command = payload - 2 - header_length;
    memcpy(command, header, header_length);
    command[header_length] = (uint8_t) (wire_size & 0xFF);
    command[header_length + 1] = (uint8_t) (wire_size >> 8);
    span->offset = (uint32_t) (command - storage);
    span->length = header_length + wire_size;
    return true;
}

/* Polling interval after a poll: fast while a reset is pending or the report changed in the last 250 ms,
 * back off to the idle interval after 1.5 s without a change */
static inline unsigned i2chid_polling_interval_ms(bool reset_pending, bool seen_change, uint64_t idle_ns) {
    if (reset_pending || (seen_change && idle_ns < 250000000ULL))
        return INTERRUPT_SIMULATOR_TIMEOUT_BUSY;
    if (idle_ns >= 1500000000ULL)
        return INTERRUPT_SIMULATOR_TIMEOUT_IDLE;
    return INTERRUPT_SIMULATOR_TIMEOUT;
}

#endif /* VoodooI2CHIDProtocol_h */
