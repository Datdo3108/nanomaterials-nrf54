/*
 * BLE battery characteristic. See battery_ble.h.
 */
#include "battery_ble.h"

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/sys/byteorder.h>

#include "ble.h"   /* extern struct bt_conn *default_conn */

static uint8_t batt_val[2];   /* big-endian mV */

static ssize_t read_batt(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			 void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset, batt_val, sizeof(batt_val));
}

static void batt_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	ARG_UNUSED(value);
}

/* attrs: [0] service, [1] characteristic declaration, [2] value, [3] CCC */
BT_GATT_SERVICE_DEFINE(batt_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_16(BATTERY_BLE_SVC_UUID)),
	BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_16(BATTERY_BLE_CHAR_UUID),
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ, read_batt, NULL, NULL),
	BT_GATT_CCC(batt_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

void battery_ble_update(uint16_t mv)
{
	sys_put_be16(mv, batt_val);

	/* Only notify when the client subscribed: avoids the "not subscribed" warning. */
	if (default_conn != NULL &&
	    bt_gatt_is_subscribed(default_conn, &batt_svc.attrs[2], BT_GATT_CCC_NOTIFY)) {
		bt_gatt_notify(default_conn, &batt_svc.attrs[2], batt_val, sizeof(batt_val));
	}
}
