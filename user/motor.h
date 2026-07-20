#ifndef _MOTOR_H
#define _MOTOR_H
#include "headfile.h"

void motor_init(void);

void motorA_duty(int duty);
void motorB_duty(int duty);

extern volatile int Encoder_count1,Encoder_count2;
extern volatile int speed_now;
extern uint8_t motorA_dir,motorB_dir;
void encoder_init(void);
#endif







