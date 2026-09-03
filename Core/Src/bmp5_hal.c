#include "bmp5_hal.h"

int8_t bmp5_spi_read_hal(uint8_t reg_addr, uint8_t *reg_data, uint32_t length, void *intf_ptr)
{
    Bmp5_Hal_Config_t *config = (Bmp5_Hal_Config_t *)intf_ptr;
    uint8_t tx_buf[length + 1U];
    uint8_t rx_buf[length + 1U];
    HAL_StatusTypeDef status;
    uint32_t i;

    /* BMP580 读取：先发寄存器地址，随后发送 dummy 字节给 MISO 提供时钟。 */
    tx_buf[0] = reg_addr | 0x80U;
    for (i = 1U; i < (length + 1U); ++i) {
        tx_buf[i] = 0xFFU;
    }

    HAL_GPIO_WritePin(config->cs_port, config->cs_pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(config->hspi, tx_buf, rx_buf, length + 1U, 200U);
    HAL_GPIO_WritePin(config->cs_port, config->cs_pin, GPIO_PIN_SET);

    /* SPI 失败时不能把上一次的寄存器内容伪装成新数据交给 BMP580 驱动。 */
    if (status != HAL_OK) {
        return -1;
    }

    for (i = 0U; i < length; ++i) {
        reg_data[i] = rx_buf[i + 1U];
    }
    return 0;
}

int8_t bmp5_spi_write_hal(uint8_t reg_addr, const uint8_t *reg_data, uint32_t length, void *intf_ptr)
{
    Bmp5_Hal_Config_t *config = (Bmp5_Hal_Config_t *)intf_ptr;
    uint8_t tx_addr = reg_addr & 0x7FU;
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(config->cs_port, config->cs_pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(config->hspi, &tx_addr, 1U, 100U);
    if (status == HAL_OK) {
        status = HAL_SPI_Transmit(config->hspi, (uint8_t *)reg_data, length, 100U);
    }
    HAL_GPIO_WritePin(config->cs_port, config->cs_pin, GPIO_PIN_SET);

    return (status == HAL_OK) ? 0 : -1;
}

void bmp5_delay_us_hal(uint32_t period, void *intf_ptr)
{
    volatile uint32_t delay;

    (void)intf_ptr;

    /* 仅用于初始化：短忙等避免把亚毫秒延时截断为零。 */
    if (period < 1000U) {
        delay = period * (SystemCoreClock / 1000000U / 5U);
        while (delay-- > 0U) {
        }
    } else {
        HAL_Delay(period / 1000U);
    }
}
