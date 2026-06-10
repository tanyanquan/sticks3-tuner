/* IR transceiver for the prank easter egg (StickS3 IR: TX GPIO46, RX GPIO42). */
#pragma once

#include "esp_err.h"

/* Set up RMT IR TX + RX. RX runs continuously: on receiving the magic signature
 * it pops the music-note emoji on screen (ui_show_emoji). */
esp_err_t ir_init(void);

/* Transmit the magic signature once (called from the special "prank" mode). */
void ir_send_signature(void);
