/*
 * Sends this board's motion levels to the server over WebSocket (wss:// on Render),
 * 5 times per second, and listens for a "recalibrate" command.
 */
#pragma once
#include <stdint.h>

/* Starts the uplink if MESH_SERVER_URL is set. Call after the router connection is up. */
void uplink_start(const uint8_t self_mac[6], uint8_t channel);
