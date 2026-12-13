#ifndef LILYGO_WIFI_CONSOLE_H
#define LILYGO_WIFI_CONSOLE_H

#include <stddef.h>

/* Bring up the softAP and the TCP console bridge in their own task. Call
 * once from app_main after NVS is initialized. */
void wifi_console_init(void);

/* Copy bytes that arrived from a TCP client into out and return how many.
 * The field task drains this between its USB reads. */
size_t wifi_console_read(char *out, size_t max);

#endif
