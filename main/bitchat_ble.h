#ifndef BITCHAT_BLE_H
#define BITCHAT_BLE_H

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BITCHAT_BLE_MAX_PACKET_SIZE 520
/* messageTTLDefault upstream; a packet still at this TTL arrived directly. */
#define BITLE_ORIGIN_TTL 7

esp_err_t bitchat_ble_init(void);
esp_err_t bitchat_ble_start(void);
void bitchat_ble_poll(void);
esp_err_t bitchat_ble_send(uint16_t conn_handle, const uint8_t *data, size_t len);
bool bitchat_ble_conn_is_central(uint16_t conn_handle);
void bitchat_ble_disconnect(uint16_t conn_handle);

/* Opportunistically requests the Link-Layer PHY Update procedure toward LE
 * Coded PHY on an already-established Bitle-to-Bitle connection. This is a
 * reliability/margin improvement for a link that already exists — it does
 * NOT extend how far apart two nodes can first discover and connect to each
 * other (that still happens on legacy 1M PHY, which phone discovery also
 * requires; see start_advertising()). The request is a preference, not a
 * guarantee: either side's controller may decline it, in which case the
 * connection simply continues on whatever PHY it already had. Safe to call
 * repeatedly; internally de-duplicated per connection so it is attempted at
 * most once per link. Never call this for a phone connection. */
void bitchat_ble_request_coded_phy(uint16_t conn_handle);

#ifdef __cplusplus
}
#endif

#endif // BITCHAT_BLE_H

