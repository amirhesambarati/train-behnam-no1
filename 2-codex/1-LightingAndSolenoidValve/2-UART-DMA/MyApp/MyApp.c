#include "MyApp.h"
#include "STM32PrintfUART.h"

void My_App(void)
{
    static uint32_t last = 0;
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - last) >= 1000U)
    {
        last = now;
        printf("hello\r\n");
    }
}
