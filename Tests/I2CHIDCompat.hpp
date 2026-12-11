// The C++ spelling of the protocol helpers (namespace i2chid) over the C header, so the unit tests and fuzzers
// written against the old C++ API keep exercising VoodooI2CHIDProtocol.h, now compiled as C++.

#ifndef I2CHID_TESTS_COMPAT_HPP
#define I2CHID_TESTS_COMPAT_HPP

#include "VoodooI2CHIDProtocol.h"

namespace i2chid {

static constexpr uint8_t ReportTypeInput = I2CHID_REPORT_TYPE_INPUT;
static constexpr uint8_t ReportTypeOutput = I2CHID_REPORT_TYPE_OUTPUT;
static constexpr uint8_t ReportTypeFeature = I2CHID_REPORT_TYPE_FEATURE;
static constexpr uint8_t OpcodeGetReport = I2CHID_OPCODE_GET_REPORT;
static constexpr uint8_t OpcodeSetReport = I2CHID_OPCODE_SET_REPORT;
static constexpr unsigned MaxReportCommandLength = I2CHID_MAX_REPORT_COMMAND_LENGTH;
static constexpr uint32_t MaxGetReportLength = I2CHID_MAX_GET_REPORT_LENGTH;
static constexpr uint32_t MaxSetReportLength = I2CHID_MAX_SET_REPORT_LENGTH;

typedef i2chid_wire_span WireSpan;

inline uint16_t le16(const uint8_t* p) { return i2chid_le16(p); }
inline bool descriptorValid(const VoodooI2CHIDDeviceHIDDescriptor& d) { return i2chid_descriptor_valid(&d); }
inline uint16_t encodeReportCommand(uint8_t* bytes, const VoodooI2CHIDDeviceHIDDescriptor& d, uint8_t opcode,
                                    uint8_t report_type, uint8_t report_id) {
    return i2chid_encode_report_command(bytes, &d, opcode, report_type, report_id);
}
inline bool validInputLength(uint16_t length, uint16_t capacity) { return i2chid_valid_input_length(length, capacity); }
inline bool validResponseLength(uint16_t response, uint32_t read_length) { return i2chid_valid_response_length(response, read_length); }
inline uint32_t setReportCapacity(uint16_t header_length, uint8_t report_id, uint32_t report_length) {
    return i2chid_set_report_capacity(header_length, report_id, report_length);
}
inline bool frameSetReport(uint8_t* storage, uint32_t capacity, const uint8_t* header, uint16_t header_length,
                           uint32_t report_length, uint8_t report_id, WireSpan& span) {
    return i2chid_frame_set_report(storage, capacity, header, header_length, report_length, report_id, &span);
}
inline unsigned pollingIntervalMs(bool reset_pending, bool seen_change, uint64_t idle_ns) {
    return i2chid_polling_interval_ms(reset_pending, seen_change, idle_ns);
}

} // namespace i2chid

#endif
