#ifndef STAGE5I5_AP_NETWORK_H
#define STAGE5I5_AP_NETWORK_H

#include "esp_netif.h"

static inline esp_err_t stage5i5_configure_ap_ip(esp_netif_t *ap, const esp_netif_ip_info_t *ip)
{
    esp_err_t result = esp_netif_dhcps_stop(ap);
    if (result != ESP_OK && result != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) return result;
    esp_netif_dhcp_status_t status;
    result = esp_netif_dhcps_get_status(ap, &status);
    if (result != ESP_OK) return result;
    if (status != ESP_NETIF_DHCP_STOPPED) return ESP_ERR_ESP_NETIF_DHCP_NOT_STOPPED;
    result = esp_netif_set_ip_info(ap, ip);
    if (result != ESP_OK) return result;
    return esp_netif_dhcps_start(ap);
}

#endif
