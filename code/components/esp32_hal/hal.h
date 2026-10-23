#ifndef HAL_H
#define HAL_H
#include <stdint.h>

typedef enum {
    HAL_GPIO_LOW = 0,
    HAL_GPIO_HIGH = 1
}hal_gpio_out_t;

#define SPI_SPEED 500000

void hal_init();

//General
void hal_delay_us(uint32_t us);
void hal_delay_ms(uint32_t ms);
uint32_t hal_get_time_ms();

//GPIO
void hal_gpio_set(uint8_t pin, hal_gpio_out_t output);
uint8_t hal_gpio_read(uint8_t pin);
void hal_gpio_register_callback(uint8_t pin, void *callback, void *args);

//SPI
void hal_spi_set_icm_cs(uint8_t val);
void hal_spi_send_byte(uint8_t byte);
void hal_spi_receive(uint8_t *data, uint16_t size);
void hal_spi_transmit(uint8_t *data, uint16_t size);

//I2C
void hal_i2c_write(uint8_t *buf, uint16_t size);
void hal_i2c_mem_write(uint8_t mem_addr, uint8_t *buf, uint16_t size);
void hal_i2c_read(uint8_t *buf, uint16_t size);
void hal_i2c_mem_read(uint8_t mem_addr, uint8_t *buf, uint16_t size);

#endif /* HAL_H */
