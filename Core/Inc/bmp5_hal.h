#ifndef BMP5_HAL_H_
#define BMP5_HAL_H_

#include "main.h"
#include "spi.h"
#include "bmp5_defs.h" // 必须包含，为了 bmp5_dev 结构体

/* 定义一个结构体来管理 CS 引脚 (这比用 void* 更安全) */
typedef struct {
  SPI_HandleTypeDef* hspi; // 新增：指向要使用的 SPI 句柄 (比如 &hspi1)
  GPIO_TypeDef* cs_port; // CS 引脚的 GPIO 端口 (例如 GPIOA)
  uint16_t cs_pin;       // CS 引脚的 GPIO 编号 (例如 GPIO_PIN_4)
} Bmp5_Hal_Config_t;

int8_t bmp5_spi_read_hal(uint8_t reg_addr, uint8_t *reg_data, uint32_t length, void *intf_ptr);
int8_t bmp5_spi_write_hal(uint8_t reg_addr, const uint8_t *reg_data, uint32_t length, void *intf_ptr);
void bmp5_delay_us_hal(uint32_t period, void *intf_ptr);

#endif /* BMP5_HAL_H_ */
