/*****************************************************************************/
/*                              Include Files                               */
/*****************************************************************************/
#ifndef AT24C32_H
#define AT24C32_H

#include "stm32h7xx_hal.h"           /*!< STM32 HAL library */
#include <stdint.h>                  /*!< Standard integer types */
#include <stdbool.h>                 /*!< Boolean type definitions */

/*****************************************************************************/
/*                         Exported Defines                                 */
/*****************************************************************************/

#define AT24C32_Address         0x50    //Sets the Default address as 0x50
#define AT24C32_WriteAddress    0xA0    //sets the R/W bit as 0
#define AT24C32_ReadAddress     0xA1    //sets the R/W bit as 1
#define AT24C32_PAGE_SIZE       32U
#define AT24C32_TOTAL_SIZE      4096U

/*****************************************************************************/
/*                         Function Prototypes                               */
/*****************************************************************************/

bool AT24C32_Init(I2C_HandleTypeDef *hi2c);
void AT24C32_ReadByte(uint16_t address, uint8_t *data);
void AT24C32_WriteByte(uint16_t address, uint8_t data);
void AT24C32_WritePage(uint16_t address, uint8_t *data, uint16_t len);
bool AT24C32_ReadPage(uint16_t address, uint8_t *data, uint16_t len);
bool AT24C32_SelfTest(void);

#endif /* AT24C32_H */
