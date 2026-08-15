#include <stdio.h>
#include "hal.h"

#include "esp_log.h"


static const char *TAG = "MAIN";

void app_main(void)
{
    while(1){
        ESP_LOGI(TAG, "Spinning");
        hal_delay_ms(1000);
    }
}