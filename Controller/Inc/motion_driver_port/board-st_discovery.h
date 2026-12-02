#pragma once

/* Board hooks used by the legacy STM32F4 driver. */
#ifdef __cplusplus
extern "C" {
#endif

int Sensors_I2C_WriteRegister(unsigned char address, unsigned char reg,
                              unsigned short length, const unsigned char *data);
int Sensors_I2C_ReadRegister(unsigned char address, unsigned char reg,
                             unsigned short length, unsigned char *data);
void mdelay(unsigned long milliseconds);
void get_tick_count(unsigned long *milliseconds);

#ifdef __cplusplus
}
#endif

#ifndef __no_operation
#define __no_operation() __NOP()
#endif
