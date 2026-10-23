#include <stdint.h>

#include "board.h"
#include "freertos/FreeRTOS.h"

#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "rom/ets_sys.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "hal.h"

static const char *TAG = "HAL";

static spi_device_handle_t spi_handle;
static spi_bus_config_t spi_config;
static spi_device_interface_config_t spi_device_config;

static i2c_master_bus_handle_t bus_handle;
static i2c_master_bus_config_t i2c_mst_config;
static i2c_device_config_t i2c_dev_cfg;
static i2c_master_dev_handle_t i2c_dev_handle;


//init spi device
//spi write
//spi read


//init gpio button interrupt

void hal_init(){

    //configure SPI
    ESP_LOGI(TAG, "Initializing SPI");


    spi_config = (spi_bus_config_t){ //configure for spi communcation for led row
        .mosi_io_num = MOSI_PIN,
        .miso_io_num = MISO_PIN,
        .sclk_io_num = SCLK_PIN
    };

    spi_device_config = (spi_device_interface_config_t){
        .clock_speed_hz = SPI_SPEED, // 1MHz
        .mode = 0,
        .spics_io_num = -1, // handling CS manually
        .queue_size = 1,
    };

    ESP_LOGI(TAG, "Initializing SPI Bus");
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &spi_config, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Adding SPI Device");
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &spi_device_config, &spi_handle));

    ESP_LOGI(TAG, "Initializing I2C");
    i2c_mst_config = (i2c_master_bus_config_t){
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = IMU_SCL,
        .sda_io_num = IMU_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_new_master_bus(&i2c_mst_config, &bus_handle);

    i2c_dev_cfg = (i2c_device_config_t){
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x68,
        .scl_speed_hz = 100000,
    };

    i2c_master_bus_add_device(bus_handle, &i2c_dev_cfg, &i2c_dev_handle);

    ESP_LOGI(TAG, "Initializing GPIO Pins");

    //configure spi related gpios
    gpio_set_direction(MATRIX_CS_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(MATRIX_CS_PIN, 1);
    gpio_set_direction(ICM_CS_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(ICM_CS_PIN, 1);

    //configure button 1
    gpio_reset_pin(BUT_1_PIN);
    gpio_set_direction(BUT_1_PIN, GPIO_MODE_INPUT);

    gpio_pullup_en(BUT_1_PIN);
    gpio_pulldown_dis(BUT_1_PIN);

    gpio_set_intr_type(BUT_1_PIN, GPIO_INTR_NEGEDGE);

    //configure button 2
    gpio_reset_pin(BUT_2_PIN);
    gpio_set_direction(BUT_2_PIN, GPIO_MODE_INPUT);

    gpio_pullup_en(BUT_2_PIN);
    gpio_pulldown_dis(BUT_2_PIN);

    gpio_set_intr_type(BUT_2_PIN, GPIO_INTR_NEGEDGE);

    gpio_install_isr_service(0);

}

void hal_gpio_register_callback(uint8_t pin, void *callback, void *args){
    //set callback functions for button interrupts
    gpio_isr_handler_add(pin, callback, args);
    gpio_intr_enable(pin);
}

void hal_gpio_set(uint8_t pin, hal_gpio_out_t output){
    gpio_set_level(pin, output);
}

uint8_t hal_gpio_read(uint8_t pin){
    return gpio_get_level(pin);
}

// could add a multiple byte function later once everything works
void hal_spi_send_byte(uint8_t byte){
    spi_transaction_t transaction = {
        .length = 8,
        .tx_buffer = &byte,
        .rx_buffer = NULL,
    };
    spi_device_transmit(spi_handle, &transaction);
}

void hal_spi_set_icm_cs(uint8_t val){
    gpio_set_level(ICM_CS_PIN, val);
}

void hal_spi_transmit(uint8_t *data, uint16_t size){
    spi_transaction_t transaction = {
        .length = 8*size, //length in bits
        .tx_buffer = data,
        .rx_buffer = NULL,
    };
    spi_device_polling_transmit(spi_handle, &transaction);
}

void hal_spi_receive(uint8_t *data, uint16_t size){
    spi_transaction_t transaction = {
        .length = 8*size,
        .tx_buffer = NULL,
        .rx_buffer = data,
    };
    spi_device_polling_transmit(spi_handle, &transaction);
}

// send an buffer to i2c device (imu) no timeout
void hal_i2c_write(uint8_t *buf, uint16_t size){
    i2c_master_transmit(i2c_dev_handle, buf, size, -1);
}

void hal_i2c_mem_write(uint8_t mem_addr, uint8_t *buf, uint16_t size){
    i2c_master_transmit_multi_buffer_info_t mem_write_buffer[2] = {
        {.write_buffer = &mem_addr, .buffer_size = 1},
        {.write_buffer = buf, .buffer_size = size}
    };
    i2c_master_multi_buffer_transmit(i2c_dev_handle, mem_write_buffer, 2, -1);
}

//recieve from i2c device (imu) no timeout
void hal_i2c_read(uint8_t *buf, uint16_t size){
    i2c_master_receive(i2c_dev_handle, buf, size, -1 );
}

// read from memmory address on i2c device (imu). 8 bit addresses are assumed
void hal_i2c_mem_read(uint8_t mem_addr, uint8_t *buf, uint16_t size){
    i2c_master_transmit_receive(i2c_dev_handle, &mem_addr, 1, buf, size, -1);
}

//read from memory

void hal_delay_us(uint32_t us){
    ets_delay_us(us);
}

void hal_delay_ms(uint32_t ms){
    vTaskDelay(pdMS_TO_TICKS(ms));
}

uint32_t hal_get_time_ms(){

    return (uint32_t)(esp_timer_get_time() / 1000);
}
