#ifndef FLIGHT_MESSAGE_H_
#define FLIGHT_MESSAGE_H_

#include <stdbool.h>
#include <stdint.h>

// One $FLT message from the STM32
typedef struct {
    uint32_t time_ms;
    float roll;
    float pitch;
    uint16_t heading;
    float altitude;
    float vertical_speed;
    float temperature;
    float pressure;
    uint8_t status;     // bit 0 = MPU, bit 1 = BME
    uint8_t alarm;      // same order as alarm_t on the STM32
} flight_message_t;

bool flight_message_parse(const char *line, flight_message_t *message);

#endif /* FLIGHT_MESSAGE_H_ */
