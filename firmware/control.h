#pragma once
#include <stdbool.h>
#include <stdint.h>
bool hw_adc_init(unsigned range);
bool hw_read(int *code);
bool hw_init(int park);
bool hw_write(int ch, int code);
bool hw_send(const char *data, int len);
void control_tick(uint32_t ms);
void control_input(char b);
void control_disconnect(void);
bool motor_prepare(int type,const int pins[4]);
void motor_step(int direction);
void motor_off(void);
