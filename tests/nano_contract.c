/* Exercise the real JSON encoder and byte swapping without a physical sensor. */
#include "modules/jsonl_packer.h"

#include <assert.h>

int main(void) {
    uint8_t data[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    SwapBuffer(data, 8);
    assert(data[0] == 4 && data[3] == 1 && data[4] == 8 && data[7] == 5);

    ToFInstance sensor = {.index = 1};
    for (unsigned zone = 0; zone < TOF_ZONE_COUNT; zone++) {
        sensor.result.distance_mm[zone] = (int16_t)(1000 + zone);
        sensor.result.target_status[zone] = 5;
        sensor.result.nb_target_detected[zone] = 1;
        sensor.result.signal_per_spad[zone] = 15;
        sensor.result.ambient_per_spad[zone] = 2;
        sensor.result.range_sigma_mm[zone] = 4;
    }
    sensor.result.target_status[5] = 0;
    sensor.poll_start_us = 1234500;
    sensor.read_start_us = 1234567;
    sensor.read_end_us = 1234667;

    volatile sig_atomic_t active = 1;
    BspOutputInstance output;
    JsonlPacker packer;
    assert(!BspOutputInit(&output, JSONL_RECORD_CAPACITY, &active));
    JsonlPackerInit(&packer, &output, 7);
    assert(JsonlPackToF(&packer, &sensor) == 0);
    assert(sensor.sequence == 1);
    assert(!BspOutputDeInit(&output));
    return 0;
}
