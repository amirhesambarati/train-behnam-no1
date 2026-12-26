#include "MyApp.h"
#include "main.h"
#include <stdio.h>
#include "DigitalOutput.h"     
#include "DigitalInput.h"

static void DI_ReportTask(void)
{
    static uint32_t lastReport = 0U;
    static uint16_t inputs = 0U;
    static unsigned int ch = 0U;  // ??? ???? ?????? ?? ??? ??? ????

    if (ch == 0U) {
        uint32_t now = HAL_GetTick();

        if ((uint32_t)(now - lastReport) < 1000U) {
            return;
        }

        lastReport = now;
        inputs = DI_ReadAll();
        ch = 1U;
    }

    printf("IN%02u = %u\r\n", ch,
           (unsigned int)((inputs >> (ch - 1U)) & 1U));

    if (++ch > DIGITAL_INPUT_COUNT) {
        ch = 0U;
    }
}


void My_App(void){
DI_ReportTask();

}

void My_App_init(void)
{

	DigitalOutput_On(1);
	DigitalOutput_On(2);
	DigitalOutput_On(3);
	DigitalOutput_On(4);
	DigitalOutput_On(5);
	DigitalOutput_On(6);
	DigitalOutput_On(7);
	DigitalOutput_On(8);
	DigitalOutput_On(9);
	DigitalOutput_On(10);
	DigitalOutput_On(11);
	DigitalOutput_On(12);
	DigitalOutput_On(13);
	DigitalOutput_On(14);
}

