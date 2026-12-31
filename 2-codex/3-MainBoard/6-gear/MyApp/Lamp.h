#ifndef LAMP_H
#define LAMP_H

/* Call once after CANM_Init() and DIN_InitDefault(). */
void Lamp_Init(void);

/* Main context only. Call after DIN_Task(), before CANM_ProcessContinuous(). */
void Lamp_Task(void);

#endif
