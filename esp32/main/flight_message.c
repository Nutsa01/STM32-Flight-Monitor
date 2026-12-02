#include <stdio.h>
#include <string.h>
#include "flight_message.h"

static bool flight_message_is_valid(const char *line);
static int hex_value(char c);


// $FLT,time,roll,pitch,hdg,alt,vs,temp,press,status,alarm*CS
bool flight_message_parse(const char *line, flight_message_t *message)
{
    if (!flight_message_is_valid(line)) {
        return false;
    }

    int count = sscanf(line, "$FLT,%lu,%f,%f,%hu,%f,%f,%f,%f,%hhu,%hhu",
                       &message->time_ms, &message->roll, &message->pitch, &message->heading,
                       &message->altitude, &message->vertical_speed, &message->temperature,
                       &message->pressure, &message->status, &message->alarm);

    return count == 10;
}


// Helper functions

// Check the checksum, XOR of every char between $ and *
static bool flight_message_is_valid(const char *line)
{
    const char *star;
    uint8_t checksum = 0U;
    int high;
    int low;

    if (line[0] != '$') {
        return false;
    }

    star = strchr(line, '*');

    if (star == NULL) {
        return false;
    }

    for (const char *p = line + 1; p < star; p++) {
        checksum ^= (uint8_t)*p;
    }

    high = hex_value(star[1]);
    low = hex_value(star[2]);

    if ((high < 0) || (low < 0)) {
        return false;
    }

    return checksum == (uint8_t)((high << 4) | low);
}

// Convert a hex char to its value, -1 if not hex
static int hex_value(char c)
{
    if ((c >= '0') && (c <= '9')) {
        return c - '0';
    }

    if ((c >= 'A') && (c <= 'F')) {
        return c - 'A' + 10;
    }

    return -1;
}
