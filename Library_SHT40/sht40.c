/**
 ******************************************************************************
 * @file    sht40.c
 * @brief   SHT40 temperature & humidity sensor driver for STM32 HAL.
 *
 * @author  Mohammadali Abbasi
 * @Email   m.elec76a@gmail.com
 * @date    2026
 * @license Apache-2.0
 *
 * @details Implements the public API declared in sht40.h. Includes
 *          I2C bus-stuck detection, bus recovery, CRC-8 verification,
 *          and raw-to-engineering conversion.
 ******************************************************************************
 */

#include "sht40.h"

/*==============================================================================
 *                          INTERNAL CONSTANTS
 *============================================================================*/
/** Raw 16-bit full scale. */
#define SHT40_RAW_MAX           65535.0f

/** Conversion constants per datasheet section 4.2. */
#define SHT40_TEMP_OFFSET_C     (-45.0f)
#define SHT40_TEMP_SPAN_C       175.0f
#define SHT40_HUMI_SPAN_PCT     125.0f

/*==============================================================================
 *                          BUS-STUCK DETECTION
 *============================================================================*/
bool sht40_bus_is_stuck(void)
{
    GPIO_InitTypeDef init = {0};

    /* Enable GPIO clock before reconfiguring pins. */
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Temporarily read SCL/SDA as inputs with pull-up. */
    init.Pin  = SHT40_SCL_PIN | SHT40_SDA_PIN;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(SHT40_GPIO_PORT, &init);

    bool stuck =
        (HAL_GPIO_ReadPin(SHT40_GPIO_PORT, SHT40_SDA_PIN) == GPIO_PIN_RESET) ||
        (HAL_GPIO_ReadPin(SHT40_GPIO_PORT, SHT40_SCL_PIN) == GPIO_PIN_RESET);

    /* Restore pins to the I2C alternate function. */
    init.Mode      = GPIO_MODE_AF_OD;
    init.Pull      = GPIO_PULLUP;
    init.Speed     = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = SHT40_AF;
    HAL_GPIO_Init(SHT40_GPIO_PORT, &init);

    return stuck;
}

/*==============================================================================
 *                          BUS RECOVERY
 *============================================================================*/
void sht40_bus_recover(void)
{
    GPIO_InitTypeDef init = {0};

    /* De-initialise the hardware I2C peripheral. */
    HAL_I2C_DeInit(&SHT40_I2C_HANDLE);
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Drive SCL/SDA as open-drain outputs. */
    init.Pin   = SHT40_SCL_PIN | SHT40_SDA_PIN;
    init.Mode  = GPIO_MODE_OUTPUT_OD;
    init.Pull  = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SHT40_GPIO_PORT, &init);

    /* Release both lines (idle high). */
    HAL_GPIO_WritePin(SHT40_GPIO_PORT,
                      SHT40_SCL_PIN | SHT40_SDA_PIN,
                      GPIO_PIN_SET);
    HAL_Delay(SHT40_RECOVERY_DELAY_MS);

    /* Issue up to nine SCL pulses to free SDA. */
    for (int i = 0; i < SHT40_RECOVERY_PULSES; i++)
    {
        HAL_GPIO_WritePin(SHT40_GPIO_PORT, SHT40_SCL_PIN, GPIO_PIN_RESET);
        HAL_Delay(SHT40_RECOVERY_DELAY_MS);
        HAL_GPIO_WritePin(SHT40_GPIO_PORT, SHT40_SCL_PIN, GPIO_PIN_SET);
        HAL_Delay(SHT40_RECOVERY_DELAY_MS);

        /* Stop early if SDA has been released. */
        if (HAL_GPIO_ReadPin(SHT40_GPIO_PORT, SHT40_SDA_PIN) == GPIO_PIN_SET)
        {
            break;
        }
    }

    /* Manual STOP condition: SDA low -> high while SCL is high. */
    HAL_GPIO_WritePin(SHT40_GPIO_PORT, SHT40_SDA_PIN, GPIO_PIN_RESET);
    HAL_Delay(SHT40_RECOVERY_DELAY_MS);
    HAL_GPIO_WritePin(SHT40_GPIO_PORT, SHT40_SCL_PIN, GPIO_PIN_SET);
    HAL_Delay(SHT40_RECOVERY_DELAY_MS);
    HAL_GPIO_WritePin(SHT40_GPIO_PORT, SHT40_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(SHT40_RECOVERY_DELAY_MS);

    /* Restore pins to the I2C alternate function and re-init I2C. */
    init.Mode      = GPIO_MODE_AF_OD;
    init.Pull      = GPIO_PULLUP;
    init.Speed     = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = SHT40_AF;
    HAL_GPIO_Init(SHT40_GPIO_PORT, &init);

    HAL_I2C_Init(&SHT40_I2C_HANDLE);
}

/*==============================================================================
 *                          CRC-8
 *============================================================================*/
uint8_t sht40_crc8(const uint8_t *data)
{
    uint8_t crc = SHT40_CRC_INIT;

    for (int i = 0; i < 2; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1U) ^ SHT40_CRC_POLYNOMIAL);
            }
            else
            {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return crc;
}

/*==============================================================================
 *                          INTERNAL I2C HELPERS
 *============================================================================*/
/**
 * @brief  Robust I2C write: recovers the bus if stuck, retries once on error.
 */
static HAL_StatusTypeDef sht40_i2c_write(uint8_t addr,
                                         const uint8_t *data,
                                         uint16_t len)
{
    if (sht40_bus_is_stuck())
    {
        sht40_bus_recover();
    }

    /* HAL expects an 8-bit address (7-bit address shifted left by 1). */
    HAL_StatusTypeDef ret = HAL_I2C_Master_Transmit(
        &SHT40_I2C_HANDLE,
        (uint16_t)(addr << 1),
        (uint8_t *)data,
        len,
        SHT40_TIMEOUT_MS);

    if (ret != HAL_OK && sht40_bus_is_stuck())
    {
        sht40_bus_recover();
        ret = HAL_I2C_Master_Transmit(
            &SHT40_I2C_HANDLE,
            (uint16_t)(addr << 1),
            (uint8_t *)data,
            len,
            SHT40_TIMEOUT_MS);
    }

    return ret;
}

/**
 * @brief  Robust I2C read: recovers the bus if stuck, retries once on error.
 */
static HAL_StatusTypeDef sht40_i2c_read(uint8_t addr,
                                        uint8_t *data,
                                        uint16_t len)
{
    if (sht40_bus_is_stuck())
    {
        sht40_bus_recover();
    }

    HAL_StatusTypeDef ret = HAL_I2C_Master_Receive(
        &SHT40_I2C_HANDLE,
        (uint16_t)(addr << 1),
        data,
        len,
        SHT40_TIMEOUT_MS);

    if (ret != HAL_OK && sht40_bus_is_stuck())
    {
        sht40_bus_recover();
        ret = HAL_I2C_Master_Receive(
            &SHT40_I2C_HANDLE,
            (uint16_t)(addr << 1),
            data,
            len,
            SHT40_TIMEOUT_MS);
    }

    return ret;
}

/*==============================================================================
 *                          MEASUREMENT
 *============================================================================*/
sht40_result_t sht40_read(float *temperature, float *humidity)
{
    uint8_t cmd = SHT40_CMD_MEASURE;
    uint8_t data[6] = {0};

    /* Send the measure command. */
    if (sht40_i2c_write(SHT40_I2C_ADDR, &cmd, 1U) != HAL_OK)
    {
        return SHT40_ERR_WRITE;
    }

    /* Wait for the measurement to complete. */
    HAL_Delay(SHT40_MEASURE_DELAY_MS);

    /* Read 6 bytes: temp(2)+CRC, hum(2)+CRC. */
    if (sht40_i2c_read(SHT40_I2C_ADDR, data, 6U) != HAL_OK)
    {
        return SHT40_ERR_READ;
    }

    /* Verify temperature CRC. */
    if (sht40_crc8(&data[0]) != data[2])
    {
        return SHT40_ERR_TEMP_CRC;
    }

    /* Verify humidity CRC. */
    if (sht40_crc8(&data[3]) != data[5])
    {
        return SHT40_ERR_HUMI_CRC;
    }

    /* Assemble raw 16-bit words (MSB first). */
    uint16_t raw_temp = (uint16_t)(((uint16_t)data[0] << 8U) | (uint16_t)data[1]);
    uint16_t raw_hum  = (uint16_t)(((uint16_t)data[3] << 8U) | (uint16_t)data[4]);

    /* Convert raw words to engineering units. */
    *temperature = SHT40_TEMP_OFFSET_C
                 + (SHT40_TEMP_SPAN_C * ((float)raw_temp / SHT40_RAW_MAX));
    *humidity    = SHT40_HUMI_SPAN_PCT * ((float)raw_hum / SHT40_RAW_MAX);

    return SHT40_OK;
}
