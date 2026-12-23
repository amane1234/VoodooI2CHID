//! The wire protocol helpers of VoodooI2CHIDProtocol.h: HID descriptor check, GET_REPORT/SET_REPORT command
//! encoding and framing, length checks on device replies and the polling interval policy. The original C is in
//! Tests/ProtocolReference.h, Tests/ProtoDiff.cpp compares the two.

pub const INTERRUPT_SIMULATOR_TIMEOUT: u32 = 5;
pub const INTERRUPT_SIMULATOR_TIMEOUT_BUSY: u32 = 2;
pub const INTERRUPT_SIMULATOR_TIMEOUT_IDLE: u32 = 50;

/// sizeof(VoodooI2CHIDDeviceHIDDescriptor); the fields are little endian on the wire and on the host
const DESCRIPTOR_LENGTH: usize = 30;
const MAX_SET_REPORT_LENGTH: u32 = 0xFFFF - 10;
/// I2CHID_MAX_REPORT_COMMAND_LENGTH
const MAX_COMMAND_LENGTH: usize = 7;

/// `i2chid_wire_span`
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct i2chid_wire_span {
    pub offset: u32,
    pub length: u32,
}

/// Only version 1.00 descriptors of the expected size are accepted
pub fn descriptor_valid(d: &[u8; DESCRIPTOR_LENGTH]) -> bool {
    u16::from_le_bytes([d[2], d[3]]) == 0x0100 && u16::from_le_bytes([d[0], d[1]]) as usize == DESCRIPTOR_LENGTH
}

/// The command part of GET_REPORT / SET_REPORT; returns how many bytes of `out` are used
pub fn encode_report_command(out: &mut [u8; MAX_COMMAND_LENGTH], d: &[u8; DESCRIPTOR_LENGTH], opcode: u8, report_type: u8, report_id: u8) -> usize {
    out[0] = d[16]; // wCommandRegister
    out[1] = d[17];
    out[2] = (report_type << 4) | report_id.min(0x0F);
    out[3] = opcode;
    let mut length = 4;
    if report_id >= 0x0F {
        out[length] = report_id;
        length += 1;
    }
    out[length] = d[18]; // wDataRegister
    out[length + 1] = d[19];
    length + 2
}

/// An input report starts with its total length (including the 2 length bytes). 0 is the reset
/// acknowledgement or "no report"; a usable report has payload and fits the buffer.
pub fn valid_input_length(length: u16, capacity: u16) -> bool {
    length > 2 && length <= capacity
}

pub fn valid_response_length(response_length: u16, read_length: u32) -> bool {
    response_length >= 2 && u32::from(response_length) <= read_length
}

pub fn set_report_capacity(header_length: u16, report_id: u8, report_length: u32) -> u32 {
    (u32::from(header_length) + 2 + u32::from(report_id != 0)).wrapping_add(report_length)
}

/// Frames a report that already sits in the last `report_length` bytes of `storage`: prepends the report ID if
/// the caller left it out, the size and the header. None (nothing written) if the sizes do not match.
pub fn frame_set_report(storage: &mut [u8], header: &[u8], report_length: u32, report_id: u8) -> Option<i2chid_wire_span> {
    let header_length = header.len() as u16;
    if report_length == 0
        || report_length > MAX_SET_REPORT_LENGTH
        || storage.len() != set_report_capacity(header_length, report_id, report_length) as usize
    {
        return None;
    }
    let mut payload = storage.len() - report_length as usize;
    let mut wire_size = 2 + report_length;
    if report_id != 0 && storage[payload] != report_id {
        payload -= 1;
        storage[payload] = report_id;
        wire_size += 1;
    }
    let command = payload - 2 - header.len();
    storage[command..command + header.len()].copy_from_slice(header);
    storage[command + header.len()..payload].copy_from_slice(&(wire_size as u16).to_le_bytes());
    Some(i2chid_wire_span { offset: command as u32, length: u32::from(header_length) + wire_size })
}

/// Fast while a reset is pending or the report changed in the last 250 ms, idle after 1.5 s without a change
pub fn polling_interval_ms(reset_pending: bool, seen_change: bool, idle_ns: u64) -> u32 {
    if reset_pending || (seen_change && idle_ns < 250_000_000) {
        return INTERRUPT_SIMULATOR_TIMEOUT_BUSY;
    }
    if idle_ns >= 1_500_000_000 {
        return INTERRUPT_SIMULATOR_TIMEOUT_IDLE;
    }
    INTERRUPT_SIMULATOR_TIMEOUT
}

// ---- C ABI ----

/// # Safety
/// `p` points to 2 readable bytes.
#[no_mangle]
pub unsafe extern "C" fn i2chid_le16(p: *const u8) -> u16 {
    // SAFETY: the caller's contract
    u16::from_le_bytes(unsafe { p.cast::<[u8; 2]>().read() })
}

/// # Safety
/// `descriptor` points to a VoodooI2CHIDDeviceHIDDescriptor.
#[no_mangle]
pub unsafe extern "C" fn i2chid_descriptor_valid(descriptor: *const [u8; DESCRIPTOR_LENGTH]) -> bool {
    // SAFETY: the caller's contract; a byte array has no alignment requirement
    descriptor_valid(unsafe { &*descriptor })
}

/// # Safety
/// `bytes` has room for I2CHID_MAX_REPORT_COMMAND_LENGTH bytes, `descriptor` points to a descriptor.
#[no_mangle]
pub unsafe extern "C" fn i2chid_encode_report_command(
    bytes: *mut u8,
    descriptor: *const [u8; DESCRIPTOR_LENGTH],
    opcode: u8,
    report_type: u8,
    report_id: u8,
) -> u16 {
    let mut out = [0; MAX_COMMAND_LENGTH];
    // SAFETY: the caller's contract
    let length = encode_report_command(&mut out, unsafe { &*descriptor }, opcode, report_type, report_id);
    // SAFETY: `bytes` holds the longest command; only the used bytes are written, as in C
    unsafe { core::ptr::copy_nonoverlapping(out.as_ptr(), bytes, length) };
    length as u16
}

#[no_mangle]
pub extern "C" fn i2chid_valid_input_length(length: u16, capacity: u16) -> bool {
    valid_input_length(length, capacity)
}

#[no_mangle]
pub extern "C" fn i2chid_valid_response_length(response_length: u16, read_length: u32) -> bool {
    valid_response_length(response_length, read_length)
}

#[no_mangle]
pub extern "C" fn i2chid_set_report_capacity(header_length: u16, report_id: u8, report_length: u32) -> u32 {
    set_report_capacity(header_length, report_id, report_length)
}

/// # Safety
/// `storage` has `capacity` writable bytes, `header` has `header_length` bytes outside of it, `span` is writable.
#[no_mangle]
pub unsafe extern "C" fn i2chid_frame_set_report(
    storage: *mut u8,
    capacity: u32,
    header: *const u8,
    header_length: u16,
    report_length: u32,
    report_id: u8,
    span: *mut i2chid_wire_span,
) -> bool {
    // SAFETY: the caller's contract
    let (storage, header) = unsafe {
        (core::slice::from_raw_parts_mut(storage, capacity as usize), core::slice::from_raw_parts(header, header_length.into()))
    };
    match frame_set_report(storage, header, report_length, report_id) {
        Some(framed) => {
            // SAFETY: the caller's contract
            unsafe { span.write(framed) };
            true
        }
        None => false,
    }
}

#[no_mangle]
pub extern "C" fn i2chid_polling_interval_ms(reset_pending: bool, seen_change: bool, idle_ns: u64) -> u32 {
    polling_interval_ms(reset_pending, seen_change, idle_ns)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polling_interval() {
        assert_eq!(polling_interval_ms(true, false, u64::MAX), 2);
        assert_eq!(polling_interval_ms(false, true, 249_999_999), 2);
        assert_eq!(polling_interval_ms(false, true, 250_000_000), 5);
        assert_eq!(polling_interval_ms(false, false, 1_499_999_999), 5);
        assert_eq!(polling_interval_ms(false, false, 1_500_000_000), 50);
    }

    #[test]
    fn input_length() {
        assert!(!valid_input_length(0, 64));
        assert!(!valid_input_length(2, 64));
        assert!(valid_input_length(3, 64));
        assert!(valid_input_length(64, 64));
        assert!(!valid_input_length(65, 64));
    }
}
