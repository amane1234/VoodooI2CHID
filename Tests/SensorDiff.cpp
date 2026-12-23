// Compares the Rust sensor arithmetic (sensor.rs) with the original code of the sensor hub drivers
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "VoodooI2CHIDSensorCore.h"

// VoodooI2CSensor::setElementValue(), 0 where it gave up
static uint32_t field_length(uint32_t bits, uint32_t count) {
    if (!bits || bits > 32 || bits % 8 || !count || count > 32 / bits)
        return 0;
    return (bits / 8) * count;
}

// VoodooI2CAccelerometerSensor::handleInterruptReport()
static uint32_t orientation(int16_t x_axis_value, int16_t y_axis_value, int16_t z_axis_value) {
    enum { Rotate0 = 0x00, Rotate90 = 0x30, Rotate180 = 0x60, Rotate270 = 0x50, RotateFlat = 0x70 };
    uint16_t x_axis_absolute = x_axis_value >= 0 ? x_axis_value : -x_axis_value;
    uint16_t y_axis_absolute = y_axis_value >= 0 ? y_axis_value : -y_axis_value;
    uint16_t z_axis_absolute = z_axis_value >= 0 ? z_axis_value : -z_axis_value;

    uint32_t rotation_state = Rotate0;

    if (z_axis_absolute > 4 * x_axis_absolute && z_axis_absolute > 4 * y_axis_absolute) {
        rotation_state = RotateFlat;
    } else if (3 * y_axis_absolute > 2 * x_axis_absolute) {
        if (y_axis_value > 0)
            rotation_state = Rotate180;
        else
            rotation_state = Rotate0;
    } else {
        if (x_axis_value > 0)
            rotation_state = Rotate90;
        else
            rotation_state = Rotate270;
    }
    return rotation_state;
}

static long checks;
#define CHECK(c) do { ++checks; if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

int main() {
    for (uint32_t bits = 0; bits < 80; ++bits)
        for (uint32_t count = 0; count < 80; ++count)
            CHECK(i2chid_sensor_field_length(bits, count) == field_length(bits, count));
    CHECK(i2chid_sensor_field_length(0x80000000u, 2) == 0 && i2chid_sensor_field_length(8, 0xFFFFFFFFu) == 0);

    // the edges of the comparisons, and both ends of the range
    const int16_t edges[] = {0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 8, -8, 9, -9, 8191, 8192, -8192, 21845, -21845, 32767, -32767, -32768};
    for (int16_t x : edges)
        for (int16_t y : edges)
            for (int16_t z : edges)
                CHECK(i2chid_sensor_orientation(x, y, z) == orientation(x, y, z));
    uint32_t state = 2463534242u;
    for (int i = 0; i < 1000000; ++i) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        const int16_t x = (int16_t) state, y = (int16_t) (state >> 16), z = (int16_t) (state * 2654435761u >> 16);
        CHECK(i2chid_sensor_orientation(x, y, z) == orientation(x, y, z));
    }
    printf("sensor core: %ld checks, 0 failures\n", checks);
    return 0;
}
