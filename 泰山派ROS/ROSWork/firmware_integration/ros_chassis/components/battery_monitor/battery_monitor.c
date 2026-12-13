#include "battery_monitor.h"
#include "board_config.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/adc_channel.h"

_Static_assert(ADC1_CHANNEL_7_GPIO_NUM==BATTERY_ADC_GPIO,"BAT_ADC must be GPIO8 / ADC1 channel7");
static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t calibration;
static portMUX_TYPE snapshot_lock=portMUX_INITIALIZER_UNLOCKED;
static battery_voltage_t snapshot={.raw=-1,.adc_mv=-1,.input_mv=-1,.min_input_mv=-1};

int battery_monitor_format(char *buffer, size_t capacity)
{
    battery_voltage_t copy;
    portENTER_CRITICAL(&snapshot_lock);
    copy=snapshot;
    portEXIT_CRITICAL(&snapshot_lock);
    return battery_format_voltage(buffer,capacity,&copy);
}

static void battery_task(void *argument)
{
    (void)argument;
    TickType_t wake=xTaskGetTickCount();
    TickType_t period=pdMS_TO_TICKS(BATTERY_SAMPLE_MS);
    if (period==0) period=1;
    int64_t next_print=0;
    battery_voltage_t value={.raw=-1,.adc_mv=-1,.input_mv=-1,.min_input_mv=-1,
                             .calibrated=calibration!=NULL,.reset_reason=(int)esp_reset_reason()};
    for (;;) {
        value.raw=value.adc_mv=value.input_mv=-1;
        value.valid=false; value.saturated=false;
        esp_err_t result=adc_oneshot_read(adc,ADC_CHANNEL_7,&value.raw);
        if (result==ESP_OK) {
            value.saturated=value.raw>=4090;
            if (calibration) {
                result=adc_cali_raw_to_voltage(calibration,value.raw,&value.adc_mv);
                if (result==ESP_OK) {
                    value.input_mv=battery_divider_input_mv(value.adc_mv,BATTERY_DIVIDER_TOP_OHMS,
                                                           BATTERY_DIVIDER_BOTTOM_OHMS);
                    value.valid=!value.saturated && value.input_mv>=0;
                    if (value.valid && (value.min_input_mv<0 || value.input_mv<value.min_input_mv))
                        value.min_input_mv=value.input_mv;
                } else ++value.errors;
            }
        } else { value.raw=-1; ++value.errors; }
        value.t_us=esp_timer_get_time(); ++value.seq;
        portENTER_CRITICAL(&snapshot_lock);
        snapshot=value;
        portEXIT_CRITICAL(&snapshot_lock);
        if (value.t_us>=next_print) {
            char line[384];
            if (battery_format_voltage(line,sizeof(line),&value)>0) printf("STAGE5I5_%s",line);
            fflush(stdout);
            next_print=value.t_us+1000000;
        }
        vTaskDelayUntil(&wake,period);
    }
}

esp_err_t battery_monitor_start(void)
{
    if (adc) return ESP_ERR_INVALID_STATE;
    adc_unit_t unit;
    adc_channel_t channel;
    esp_err_t result=adc_oneshot_io_to_channel(BATTERY_ADC_GPIO,&unit,&channel);
    if (result!=ESP_OK || unit!=ADC_UNIT_1 || channel!=ADC_CHANNEL_7) return ESP_ERR_INVALID_ARG;
    adc_oneshot_unit_init_cfg_t init={.unit_id=ADC_UNIT_1,.ulp_mode=ADC_ULP_MODE_DISABLE};
    result=adc_oneshot_new_unit(&init,&adc);
    if (result!=ESP_OK) return result;
    adc_oneshot_chan_cfg_t config={.atten=ADC_ATTEN_DB_12,.bitwidth=ADC_BITWIDTH_12};
    result=adc_oneshot_config_channel(adc,ADC_CHANNEL_7,&config);
    if (result!=ESP_OK) { adc_oneshot_del_unit(adc); adc=NULL; return result; }
    adc_cali_curve_fitting_config_t cal={.unit_id=ADC_UNIT_1,.chan=ADC_CHANNEL_7,
                                       .atten=ADC_ATTEN_DB_12,.bitwidth=ADC_BITWIDTH_12};
    esp_err_t calibrated=adc_cali_create_scheme_curve_fitting(&cal,&calibration);
    if (calibrated!=ESP_OK) {
        calibration=NULL;
        printf("STAGE5I5_BATTERY_CALIBRATION_FAILED result=%s raw_only=1\n",esp_err_to_name(calibrated));
    }
    if (xTaskCreatePinnedToCore(battery_task,"battery_adc",3072,NULL,2,NULL,0)!=pdPASS) {
        if (calibration) { adc_cali_delete_scheme_curve_fitting(calibration); calibration=NULL; }
        adc_oneshot_del_unit(adc); adc=NULL;
        return ESP_ERR_NO_MEM;
    }
    printf("STAGE5I5_BATTERY_ADC_READY gpio=8 unit=1 channel=7 bits=12 atten_db=12 sample_ms=%d divider_top_ohms=%d divider_bottom_ohms=%d calibrated=%d\n",
           BATTERY_SAMPLE_MS,BATTERY_DIVIDER_TOP_OHMS,BATTERY_DIVIDER_BOTTOM_OHMS,calibration!=NULL);
    fflush(stdout);
    return ESP_OK;
}
