#include "LcdDriver.h"
#include "task.h"
#include "cmsis_os.h"
#include "spi.h"
#include "stm32h7xx_hal_spi.h"
extern SPI_HandleTypeDef hspi5;

void StartLCDTask(void *argument);
{

}
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == hspi5.Instance)
    {
        LCD_DMA_TxCpltCallback(hspi);
    }
}
