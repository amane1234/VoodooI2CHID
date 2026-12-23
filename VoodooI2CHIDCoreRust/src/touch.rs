//! The gesture state machine of VoodooI2CTouchscreenHIDEventDriver (VoodooI2CHIDTouchCore.h). Every call updates
//! the state and lists what the driver has to do; nothing calls back into C. The original C++ is in
//! Tests/TouchReference.hpp, Tests/TouchDiff.cpp compares the two.

const HOVER: u32 = 0x0;
const LEFT_CLICK: u32 = 0x1;
const RIGHT_CLICK: u32 = 0x2;
const ERASE: u32 = 0x4;

const DOUBLE_CLICK_TIME: u64 = 450_000_000;
const RIGHT_CLICK_TIME: u64 = 500_000_000;
const MULTITOUCH_TIMEOUT: u64 = 250_000_000;
const FINGER_LIFT_DELAY: u32 = 50; // ms
const DRAG_START_DELAY: u32 = 50; // ms
const FAT_FINGER_ZONE: i64 = 1500 * 1500;

// DigitiserTransducerType
const FINGER: u32 = 0;
const STYLUS: u32 = 1;

// kIOFB flags of VoodooI2CMultitouchInterface.hpp
const SWAP_AXES: u8 = 0x1;
const INVERT_X: u8 = 0x2;
const INVERT_Y: u8 = 0x4;

const DISPATCH: u8 = 0;
const ARM: u8 = 1;
const CANCEL: u8 = 2;
const CLICK_TIMER: u8 = 0;
const DRAG_TIMER: u8 = 1;
const SCROLL_TIMER: u8 = 2;

#[repr(C)]
#[derive(Default)]
pub struct i2chid_touch_state {
    pub last_multitouch_interaction_time: u64,
    pub last_interaction_time: u64,
    pub touch_start_time: u64,
    pub last_click_time: u64,
    pub last_x: i32,
    pub last_y: i32,
    pub last_stylus_x: i32,
    pub last_stylus_y: i32,
    pub last_click_x: i32,
    pub last_click_y: i32,
    pub touch_start_x: i32,
    pub touch_start_y: i32,
    pub finger_interaction: u32,
    pub stylus_buttons: u32,
    pub barrel_switch_offset: u32,
    pub eraser_switch_offset: u32,
    pub last_id: i32,
    pub rotation: u8,
    pub is_finger_down: bool,
    pub is_right_clicking: bool,
    pub moved_during_right_click: bool,
    pub is_dragging: bool,
    pub drag_start_requested: bool,
    pub is_scrolling: bool,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct i2chid_touch_contact {
    pub x: u16,
    pub y: u16,
    pub logical_max_x: i32,
    pub logical_max_y: i32,
    pub id: u16,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct i2chid_touch_pen {
    pub x: u16,
    pub y: u16,
    pub z: u16,
    pub tip_pressure: u16,
    pub tip_switch: u16,
    pub barrel_switch: u16,
    pub eraser: u16,
    pub id: u16,
    pub logical_max_x: i32,
    pub logical_max_y: i32,
    pub logical_max_z: i32,
    pub pressure_max: i32,
    pub in_range: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct i2chid_touch_action {
    pub kind: u8,
    pub timer: u8,
    pub pen: bool,
    pub milliseconds: u32,
    pub type_: u32,
    pub id: u32,
    pub buttons: u32,
    pub x: i32,
    pub y: i32,
    pub z: i32,
    pub pressure: i32,
}

/// No call produces more than 5 actions
#[repr(C)]
#[derive(Default)]
pub struct i2chid_touch_actions {
    pub count: u32,
    pub action: [i2chid_touch_action; 8],
}

impl i2chid_touch_actions {
    fn push(&mut self, action: i2chid_touch_action) {
        if let Some(slot) = self.action.get_mut(self.count as usize) {
            *slot = action;
            self.count += 1;
        }
    }

    fn dispatch(&mut self, type_: u32, id: i32, buttons: u32, x: i32, y: i32) {
        self.push(i2chid_touch_action { kind: DISPATCH, type_, id: id as u32, buttons, x, y, ..Default::default() });
    }

    fn arm(&mut self, timer: u8, milliseconds: u32) {
        self.push(i2chid_touch_action { kind: ARM, timer, milliseconds, ..Default::default() });
    }

    fn cancel(&mut self, timer: u8) {
        self.push(i2chid_touch_action { kind: CANCEL, timer, ..Default::default() });
    }
}

/// A logical value as a fraction of 65535. A value far beyond its maximum saturates.
fn scale(value: u16, logical_max: i32) -> i32 {
    ((f32::from(value) / logical_max as f32) * 65535.0) as i32
}

fn rotate(rotation: u8, mut x: i32, mut y: i32) -> (i32, i32) {
    if rotation & SWAP_AXES != 0 {
        core::mem::swap(&mut x, &mut y);
    }
    if rotation & INVERT_X != 0 {
        x = 65535i32.wrapping_sub(x);
    }
    if rotation & INVERT_Y != 0 {
        y = 65535i32.wrapping_sub(y);
    }
    (x, y)
}

/// Within fat finger distance
fn is_close_to(x: i32, y: i32, other_x: i32, other_y: i32) -> bool {
    let dx = i64::from(x) - i64::from(other_x);
    let dy = i64::from(y) - i64::from(other_y);
    // Bound before squaring, including for malformed coordinates
    let near = -1499..=1499;
    near.contains(&dx) && near.contains(&dy) && dx * dx + dy * dy < FAT_FINGER_ZONE
}

fn reset_touch(s: &mut i2chid_touch_state, out: &mut i2chid_touch_actions) {
    out.cancel(DRAG_TIMER);
    s.is_finger_down = false;
    s.is_right_clicking = false;
    s.moved_during_right_click = false;
    s.is_dragging = false;
    s.drag_start_requested = false;
}

/// Ends a single touch without a click, releasing the button if it was a drag
fn cancel_finger(s: &mut i2chid_touch_state, out: &mut i2chid_touch_actions) {
    out.cancel(CLICK_TIMER);
    // A drag holds the button down, and only the watchdog that was just cancelled would have released it
    if s.is_dragging {
        out.dispatch(FINGER, s.last_id, HOVER, s.last_x, s.last_y);
    }
    reset_touch(s, out);
}

fn finger_report(s: &mut i2chid_touch_state, out: &mut i2chid_touch_actions, now: u64, contact: Option<&i2chid_touch_contact>) -> bool {
    s.last_interaction_time = now;
    // Avoid phantom clicks happening after scrolling
    if now.wrapping_sub(s.last_multitouch_interaction_time) < MULTITOUCH_TIMEOUT {
        return false;
    }
    let Some(contact) = contact else {
        return false;
    };
    let (mut x, mut y) = rotate(s.rotation, scale(contact.x, contact.logical_max_x), scale(contact.y, contact.logical_max_y));
    let id = i32::from(contact.id);

    if is_close_to(x, y, s.last_click_x, s.last_click_y) && now.wrapping_sub(s.last_click_time) <= DOUBLE_CLICK_TIME {
        // Double click: put the pointer exactly where it clicked before
        x = s.last_click_x;
        y = s.last_click_y;
    }

    if !s.is_finger_down {
        s.is_finger_down = true;
        s.touch_start_time = now;
        s.touch_start_x = x;
        s.touch_start_y = y;
    } else if !s.is_dragging {
        let near_start = is_close_to(x, y, s.touch_start_x, s.touch_start_y);

        if !s.is_right_clicking && near_start && now.wrapping_sub(s.touch_start_time) >= RIGHT_CLICK_TIME {
            out.dispatch(FINGER, id, RIGHT_CLICK, x, y);
            out.dispatch(FINGER, id, HOVER, x, y);
            s.is_right_clicking = true;
        }

        if s.is_right_clicking {
            if near_start {
                // Stay at the start so the pointer does not stray and close the menu
                x = s.touch_start_x;
                y = s.touch_start_y;
            } else {
                // Moved after the right click: click again on release
                s.moved_during_right_click = true;
            }
        } else if !s.drag_start_requested && !near_start {
            out.arm(DRAG_TIMER, DRAG_START_DELAY);
            s.drag_start_requested = true;
        }
    }

    s.finger_interaction = if s.is_dragging { LEFT_CLICK } else { HOVER };
    out.dispatch(FINGER, id, s.finger_interaction, x, y);

    // For the finger lift event after the watchdog timeout
    s.last_x = x;
    s.last_y = y;
    s.last_id = id;

    out.arm(CLICK_TIMER, FINGER_LIFT_DELAY);
    true
}

/// The pointer goes between the two fingers when a scroll starts
fn scroll_position(s: &mut i2chid_touch_state, out: &mut i2chid_touch_actions, fingers: &[i2chid_touch_contact]) {
    let [first, second, ..] = fingers else {
        return;
    };
    let x = scale(first.x, first.logical_max_x).wrapping_add(scale(second.x, second.logical_max_x)) / 2;
    let y = scale(first.y, first.logical_max_y).wrapping_add(scale(second.y, second.logical_max_y)) / 2;
    let (x, y) = rotate(s.rotation, x, y);
    let id = i32::from(second.id);

    out.dispatch(FINGER, id, HOVER, x, y);
    s.last_x = x;
    s.last_y = y;
    s.last_id = id;
    s.is_scrolling = true;
}

fn multi_finger(
    s: &mut i2chid_touch_state,
    out: &mut i2chid_touch_actions,
    now: u64,
    contact_count: u32,
    fingers: &[i2chid_touch_contact],
) {
    // Immediately cancel any outstanding click
    cancel_finger(s, out);
    s.last_multitouch_interaction_time = now;
    if contact_count == 2 {
        if !s.is_scrolling {
            scroll_position(s, out, fingers);
        }
        out.arm(SCROLL_TIMER, FINGER_LIFT_DELAY);
    }
}

fn pen_report(s: &mut i2chid_touch_state, out: &mut i2chid_touch_actions, pen: &i2chid_touch_pen) -> bool {
    let id = i32::from(pen.id);
    if !pen.in_range && s.stylus_buttons != HOVER {
        // The pen left while pressed (a quick lift can skip the hover reports). An event that is out of range does
        // not release the button, so end the press where it was.
        s.stylus_buttons = HOVER;
        out.dispatch(STYLUS, id, HOVER, s.last_stylus_x, s.last_stylus_y);
    }
    if !(pen.in_range && pen.logical_max_x > 0 && pen.logical_max_y > 0) {
        return false;
    }

    let (x, y) = rotate(s.rotation, scale(pen.x, pen.logical_max_x), scale(pen.y, pen.logical_max_y));
    let z = if pen.logical_max_z > 0 { scale(pen.z, pen.logical_max_z) } else { 0 };
    let pressure = if pen.pressure_max > 0 { scale(pen.tip_pressure, pen.pressure_max) } else { 0 };

    // The pen takes over from a finger (or the palm): without this its watchdog clicked at the old position
    if s.is_finger_down {
        cancel_finger(s, out);
    }

    s.last_stylus_x = x;
    s.last_stylus_y = y;

    let barrel = u32::from(pen.barrel_switch);
    let eraser = u32::from(pen.eraser);
    if barrel != HOVER && barrel != RIGHT_CLICK && barrel.wrapping_sub(s.barrel_switch_offset) != RIGHT_CLICK {
        s.barrel_switch_offset = barrel;
    }
    if eraser != HOVER && eraser != RIGHT_CLICK && eraser.wrapping_sub(s.eraser_switch_offset) != ERASE {
        s.eraser_switch_offset = eraser;
    }

    s.stylus_buttons = u32::from(pen.tip_switch);
    if barrel == RIGHT_CLICK || barrel.wrapping_sub(s.barrel_switch_offset) == RIGHT_CLICK {
        s.stylus_buttons = RIGHT_CLICK;
    }
    if eraser == ERASE || eraser.wrapping_sub(s.eraser_switch_offset) == ERASE {
        s.stylus_buttons = ERASE;
    }

    out.push(i2chid_touch_action {
        kind: DISPATCH,
        pen: true,
        type_: STYLUS,
        id: id as u32,
        buttons: s.stylus_buttons,
        x,
        y,
        z,
        pressure,
        ..Default::default()
    });
    true
}

fn lift(s: &mut i2chid_touch_state, out: &mut i2chid_touch_actions, now: u64) {
    if !s.is_dragging && (!s.is_right_clicking || s.moved_during_right_click) {
        out.dispatch(FINGER, s.last_id, LEFT_CLICK, s.last_x, s.last_y);
    }
    out.dispatch(FINGER, s.last_id, HOVER, s.last_x, s.last_y);

    s.last_click_x = s.last_x;
    s.last_click_y = s.last_y;
    s.last_click_time = now;

    reset_touch(s, out);
    s.is_scrolling = false;
}

fn drag(s: &mut i2chid_touch_state, out: &mut i2chid_touch_actions) {
    // Start dragging where the interaction began
    out.dispatch(FINGER, s.last_id, LEFT_CLICK, s.touch_start_x, s.touch_start_y);
    s.is_dragging = true;
}

// ---- C ABI: the pointers are those of VoodooI2CHIDTouchCore.h, valid and not aliased for the call ----

/// Empties `actions` and gives the two structs as references
///
/// # Safety
/// Both pointers are writable and distinct; `state` was zeroed before its first use.
unsafe fn begin<'a>(
    state: *mut i2chid_touch_state,
    actions: *mut i2chid_touch_actions,
) -> (&'a mut i2chid_touch_state, &'a mut i2chid_touch_actions) {
    // SAFETY: the caller's contract
    unsafe {
        actions.write(Default::default());
        (&mut *state, &mut *actions)
    }
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_touch_finger_report(
    state: *mut i2chid_touch_state,
    now_ns: u64,
    contact: *const i2chid_touch_contact,
    actions: *mut i2chid_touch_actions,
) -> bool {
    // SAFETY: the header's contract; `contact` may be NULL
    let ((state, actions), contact) = unsafe { (begin(state, actions), contact.as_ref()) };
    finger_report(state, actions, now_ns, contact)
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_touch_multi_finger(
    state: *mut i2chid_touch_state,
    now_ns: u64,
    contact_count: u32,
    fingers: *const i2chid_touch_contact,
    finger_count: u32,
    actions: *mut i2chid_touch_actions,
) {
    // SAFETY: the header's contract; `fingers` holds `finger_count` entries
    let ((state, actions), fingers) =
        unsafe { (begin(state, actions), core::slice::from_raw_parts(fingers, finger_count as usize)) };
    multi_finger(state, actions, now_ns, contact_count, fingers);
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_touch_pen_report(
    state: *mut i2chid_touch_state,
    pen: *const i2chid_touch_pen,
    actions: *mut i2chid_touch_actions,
) -> bool {
    // SAFETY: the header's contract
    let ((state, actions), pen) = unsafe { (begin(state, actions), &*pen) };
    pen_report(state, actions, pen)
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_touch_lift(state: *mut i2chid_touch_state, now_ns: u64, actions: *mut i2chid_touch_actions) {
    // SAFETY: the header's contract
    let (state, actions) = unsafe { begin(state, actions) };
    lift(state, actions, now_ns);
}

#[no_mangle]
pub unsafe extern "C" fn i2chid_touch_drag(state: *mut i2chid_touch_state, actions: *mut i2chid_touch_actions) {
    // SAFETY: the header's contract
    let (state, actions) = unsafe { begin(state, actions) };
    drag(state, actions);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tap_clicks_where_it_touched() {
        let (mut s, mut out) = (i2chid_touch_state::default(), i2chid_touch_actions::default());
        let contact = i2chid_touch_contact { x: 50, y: 100, logical_max_x: 100, logical_max_y: 100, id: 3 };
        assert!(finger_report(&mut s, &mut out, 1_000_000_000, Some(&contact)));
        out = Default::default();
        lift(&mut s, &mut out, 1_050_000_000);
        assert_eq!((out.action[0].buttons, out.action[0].x, out.action[0].y), (LEFT_CLICK, 32767, 65535));
        assert!(!s.is_finger_down);
    }
}
