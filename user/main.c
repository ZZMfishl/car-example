#include "headfile.h"

int main(void)
{
	OLED_Init();
	
	motor_init();
	encoder_init();
	// 开环占空比由 pid.c 的 MOTOR_A_OPENLOOP / MOTOR_B_OPENLOOP 控制（TIM3中断每10ms刷新，此处赋值会被覆盖）
	uart_init(UART_1,115200,0x00);    // 115200 波特率（9600 太慢，20字节/10ms 会溢出）
	
	pid_init (&motorA,DELTA_PID,10,180,0);   // 绿线：P/I回升，恢复标准增量式积分，确保能启动
	pid_init (&motorB,DELTA_PID,10,180,0);   // 蓝线：P/I回升，恢复标准增量式积分，确保能启动
	//motor_target_set(4,4); 	    // 目标相同：靠MOTOR_B_BIAS前馈补偿机械偏斜实现直走
	gray_init();
	tim_interrupt_ms_init(TIM_3,10,0);    // 10ms 中断调用 pid_control
	while (1)
	{
		// 波形发送已放到 TIM3 中断中，与 PID 同步，避免和 printf 并发导致解析错位
	} 
}
