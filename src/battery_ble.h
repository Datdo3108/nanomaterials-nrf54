/*
 * BLE battery characteristic (separate service, so ble.c/ble.h stay untouched).
 *
 *   Service  0x1235
 *   Char     0x9001   READ | NOTIFY   2 bytes, big-endian uint16, battery voltage in mV
 *
 * Same byte order as the 3-channel data packet.
 */
#ifndef BATTERY_BLE_H
#define BATTERY_BLE_H

#include <stdint.h>

#define BATTERY_BLE_SVC_UUID   0x1235
#define BATTERY_BLE_CHAR_UUID  0x9001

/*
 * Store the new value (served to reads) and, if a connected client has
 * enabled notifications, send it. Safe to call with no connection.
 */
void battery_ble_update(uint16_t mv);

#endif /* BATTERY_BLE_H */
