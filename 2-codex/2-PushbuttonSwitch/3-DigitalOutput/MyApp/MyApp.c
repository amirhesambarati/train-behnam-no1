#include "MyApp.h"
#include "STM32PrintfUART.h"
#include "DigitalOutput.h"

void My_App(void)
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

	
	HAL_Delay(500);
	
  DigitalOutput_Off(1);
  DigitalOutput_Off(2);
	DigitalOutput_Off(3);
	DigitalOutput_Off(4);
	DigitalOutput_Off(5);
	DigitalOutput_Off(6);
	DigitalOutput_Off(7);
	DigitalOutput_Off(8);
	DigitalOutput_Off(9);
	DigitalOutput_Off(10);
	DigitalOutput_Off(11);
	DigitalOutput_Off(12);
	DigitalOutput_Off(13);
	DigitalOutput_Off(14);
	
	HAL_Delay(500);

}
