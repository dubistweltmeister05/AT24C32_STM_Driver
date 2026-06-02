#include "at24c32.h"
#include "cmsis_os.h"

static I2C_HandleTypeDef *_hi2c = NULL;  /* Set by AT24C32_Init() */

bool AT24C32_Init(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL) return false;
    _hi2c = hi2c;
    /* Probe device — confirms EEPROM is present and responsive on the bus */
    return (HAL_I2C_IsDeviceReady(_hi2c, (AT24C32_Address << 1), 3, 100) == HAL_OK);
}

void AT24C32_ReadByte(uint16_t address, uint8_t *data)
{
    if (_hi2c == NULL || data == NULL) return;

    /* HAL handles: START, device address (write), 16-bit mem address,
     * repeated START, device address (read), 1 byte, NACK, STOP       */
    HAL_I2C_Mem_Read(_hi2c,
                     (AT24C32_Address << 1),
                     address,
                     I2C_MEMADD_SIZE_16BIT,
                     data,
                     1,
                     100);
}

void AT24C32_WriteByte(uint16_t address, uint8_t data)
{
    if (_hi2c == NULL) return;

    /* HAL handles: START, device address (write), 16-bit mem address,
     * 1 data byte, STOP                                                */
    HAL_I2C_Mem_Write(_hi2c,
                      (AT24C32_Address << 1),
                      address,
                      I2C_MEMADD_SIZE_16BIT,
                      &data,
                      1,
                      100);

    /* Acknowledge polling — EEPROM holds SDA low during the internal
     * write cycle (~5 ms typ). Poll until it ACKs before returning.   */
    uint8_t retries = 0;
    while (HAL_I2C_IsDeviceReady(_hi2c, (AT24C32_Address << 1), 1, 10) != HAL_OK)
    {
        HAL_Delay(1);
        if (++retries >= 20) break;  /* Safety cap: 20 ms max */
    }
}

/**
 * AT24C32_WritePage
 * Write up to AT24C32_PAGE_SIZE bytes starting at address.
 * Automatically splits writes that cross a 32-byte page boundary.
 *
 * @param address: starting memory address
 * @param data:    pointer to source buffer
 * @param len:     number of bytes to write
 */
void AT24C32_WritePage(uint16_t address, uint8_t *data, uint16_t len)
{
    if (_hi2c == NULL || data == NULL || len == 0) return;

    while (len > 0)
    {
        /* Bytes left before the next 32-byte page boundary */
        uint16_t page_remaining = AT24C32_PAGE_SIZE - (address % AT24C32_PAGE_SIZE);
        uint16_t chunk = (len < page_remaining) ? len : page_remaining;

        HAL_I2C_Mem_Write(_hi2c,
                          (AT24C32_Address << 1),
                          address,
                          I2C_MEMADD_SIZE_16BIT,
                          data,
                          chunk,
                          100);

        /* Acknowledge polling — wait for internal write cycle to finish */
        uint8_t retries = 0;
        while (HAL_I2C_IsDeviceReady(_hi2c, (AT24C32_Address << 1), 1, 10) != HAL_OK)
        {
            HAL_Delay(1);
            if (++retries >= 20) break;  /* Safety cap: 20 ms max per page */
        }

        address += chunk;
        data    += chunk;
        len     -= chunk;
    }
}

/**
 * AT24C32_ReadPage
 * Read len bytes starting at address.
 * No page boundary restriction for reads — HAL issues one sequential read.
 *
 * @param address: starting memory address
 * @param data:    pointer to destination buffer
 * @param len:     number of bytes to read
 */
bool AT24C32_ReadPage(uint16_t address, uint8_t *data, uint16_t len)
{
    if (_hi2c == NULL || data == NULL || len == 0) return false;

    if(HAL_I2C_Mem_Read(_hi2c,
                     (AT24C32_Address << 1),
                     address,
                     I2C_MEMADD_SIZE_16BIT,
                     data,
                     len,
                     100) == HAL_ERROR) return false;
    return true;
}

/**
 * AT24C32_SelfTest
 * Validates byte and page read/write on the live device.
 * Call once from main.c after AT24C32_Init() during bring-up.
 * Uses address range 0x0F80-0x0FFF (last 128 bytes) to avoid
 * touching any real data addresses.
 *
 * @return true  all 4 tests passed
 * @return false one or more tests failed
 */
bool AT24C32_SelfTest(void)
{
    /* ------------------------------------------------------------------ */
    /* TEST 1: WriteByte / ReadByte                                        */
    /* ------------------------------------------------------------------ */
    const uint16_t BYTE_ADDR = 0x0F80;
    const uint8_t  BYTE_VAL  = 0xA5;
    uint8_t        rx_byte   = 0x00;

    AT24C32_WriteByte(BYTE_ADDR, BYTE_VAL);
    AT24C32_ReadByte(BYTE_ADDR, &rx_byte);

    if (rx_byte != BYTE_VAL) return false;   /* TEST 1 FAIL */

    /* ------------------------------------------------------------------ */
    /* TEST 2: WriteByte overwrites — write 0x00, confirm cleared         */
    /* ------------------------------------------------------------------ */
    AT24C32_WriteByte(BYTE_ADDR, 0x00);
    AT24C32_ReadByte(BYTE_ADDR, &rx_byte);

    if (rx_byte != 0x00) return false;       /* TEST 2 FAIL */

    /* ------------------------------------------------------------------ */
    /* TEST 3: WritePage / ReadPage — single page (28 bytes, no boundary) */
    /* ------------------------------------------------------------------ */
    const uint16_t PAGE_ADDR = 0x0F80;       /* starts at page boundary (0x0F80 % 32 == 0) */
    uint8_t tx_buf[28];
    uint8_t rx_buf[28];

    for (uint8_t i = 0; i < sizeof(tx_buf); i++) tx_buf[i] = i + 1;

    AT24C32_WritePage(PAGE_ADDR, tx_buf, sizeof(tx_buf));
    AT24C32_ReadPage(PAGE_ADDR,  rx_buf, sizeof(rx_buf));

    for (uint8_t i = 0; i < sizeof(tx_buf); i++)
    {
        if (rx_buf[i] != tx_buf[i]) return false;  /* TEST 3 FAIL */
    }

    /* ------------------------------------------------------------------ */
    /* TEST 4: WritePage across a page boundary (48 bytes, splits at 32)  */
    /* Starts 16 bytes before the boundary so the split is forced.        */
    /* ------------------------------------------------------------------ */
    const uint16_t CROSS_ADDR = 0x0F90;      /* 0x0F90 % 32 == 16 → 16 bytes left in page, then wraps */
    uint8_t tx_cross[48];
    uint8_t rx_cross[48];

    for (uint8_t i = 0; i < sizeof(tx_cross); i++) tx_cross[i] = 0x80 + i;

    AT24C32_WritePage(CROSS_ADDR, tx_cross, sizeof(tx_cross));
    AT24C32_ReadPage(CROSS_ADDR,  rx_cross, sizeof(rx_cross));

    for (uint8_t i = 0; i < sizeof(tx_cross); i++)
    {
        if (rx_cross[i] != tx_cross[i]) return false;  /* TEST 4 FAIL */
    }

    return true;  /* All tests passed */
}
