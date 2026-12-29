#pragma once
#include <stdbool.h>

typedef struct {
    const char *wifi_ssid;
    const char *wifi_pass;
    const char *server_url;
    const char *device_id;
    const char *device_key;
} tokos_net_config_t;

void network_manager_start(const tokos_net_config_t *cfg);
const tokos_net_config_t *network_manager_get_config(void);
