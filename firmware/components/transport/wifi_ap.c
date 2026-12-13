#include "car_system.h"
static void check_startup_step(const char *name, esp_err_t result)
{
    printf("STAGE5I5_STARTUP_STEP name=%s result=%s code=0x%x\n",
           name, esp_err_to_name(result), (unsigned)result);
    fflush(stdout);
    ESP_ERROR_CHECK(result);
}

void initialize_nvs(void)
{
    esp_err_t result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        printf("STAGE5I5_NVS_RECOVERY initial=%s action=erase\n", esp_err_to_name(result));
        fflush(stdout);
        check_startup_step("nvs_erase", nvs_flash_erase());
        result = nvs_flash_init();
    }
    check_startup_step("nvs_init", result);
}

static void sta_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        check_startup_step("sta_connect", esp_wifi_connect());
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *event = (wifi_event_sta_disconnected_t *)data;
        printf("STAGE5I5_STA_DISCONNECTED reason=%d reconnect=1\n", event->reason);
        check_startup_step("sta_reconnect", esp_wifi_connect());
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        printf("STAGE5I5_STA_GOT_IP ip=" IPSTR " gw=" IPSTR "\n",
               IP2STR(&event->ip_info.ip), IP2STR(&event->ip_info.gw));
    }
    fflush(stdout);
}

void start_ap(void)
{
    check_startup_step("netif_init", esp_netif_init());
    check_startup_step("event_loop", esp_event_loop_create_default());
    esp_netif_t *sta = esp_netif_create_default_wifi_sta();
    check_startup_step("create_sta_netif", sta == NULL ? ESP_FAIL : ESP_OK);
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    check_startup_step("wifi_init", esp_wifi_init(&init));
    check_startup_step("wifi_storage_ram", esp_wifi_set_storage(WIFI_STORAGE_RAM));
    check_startup_step("evt_wifi", esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, sta_event_handler, NULL));
    check_startup_step("evt_ip", esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, sta_event_handler, NULL));
    wifi_config_t config = {0};
    _Static_assert(sizeof(STA_SSID) > 1 && sizeof(STA_SSID) - 1 <= sizeof(config.sta.ssid),
                   "STA SSID must contain 1 to 32 bytes");
    _Static_assert(sizeof(STA_PASSWORD) - 1 >= 8 && sizeof(STA_PASSWORD) - 1 <= sizeof(config.sta.password),
                   "STA WPA2 password must contain 8 to 64 bytes");
    memcpy(config.sta.ssid, STA_SSID, sizeof(STA_SSID) - 1);
    memcpy(config.sta.password, STA_PASSWORD, sizeof(STA_PASSWORD) - 1);
    config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    check_startup_step("wifi_mode_sta", esp_wifi_set_mode(WIFI_MODE_STA));
    check_startup_step("wifi_config_sta", esp_wifi_set_config(WIFI_IF_STA, &config));
    check_startup_step("wifi_start", esp_wifi_start());
    check_startup_step("wifi_tx_power_13dbm", esp_wifi_set_max_tx_power(AP_MAX_TX_POWER_QDBM));
    check_startup_step("wifi_ps_none", esp_wifi_set_ps(WIFI_PS_NONE));
    printf("STAGE5I5_AP_READY revision=chassis-v11-speed20-linkfix1-v9-batadc-delay5s-lidar40 mode=sta lidar_tcp=8082 imu_tcp=8084 control_tcp=8086 controller_baseline=v9 tx_power_dbm=13 nvs_phy_calibration=enabled\n");
    fflush(stdout);
}

