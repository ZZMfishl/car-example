#include "headfile.h"
pid_t motorA;
pid_t motorB;


// VOFA+ FireWater 协议发送（3 通道文本：目标速度 | motorA 实际速度 | motorB 实际速度）
void datavison_sand(void)
{
    // 文本格式：ch0,ch1,ch2\n
    // 示例：8.00,0.00,0.00
    printf("%.2f,%.2f,%.2f\n",
        motorA.target,   // CH0：目标速度
        motorA.now,      // CH1：A 电机实际速度
        motorB.now);     // CH2：B 电机当前速度

}

void pid_init(pid_t *pid, uint32_t mode, float p, float i, float d)
{
	pid->pid_mode = mode;
	pid->p = p;
	pid->i = i;
	pid->d = d;
	pid->target = 0;
	pid->now = 0;
	pid->error[0] = pid->error[1] = pid->error[2] = 0;
	pid->pout = pid->iout = pid->dout = 0;
	pid->out = 0;
}


void motor_target_set(int spe1,int spe2 )
{
	if(spe1>=0)
	{
		motorA_dir=1;
		motorA.target=spe1 ;
	}else 
	{
		motorA_dir=0;
		motorA.target=-spe1 ;      // target 存绝对值（速度大小）
	}
	
	if(spe2>=0)
	{
		motorB_dir=1;
		motorB.target=spe2 ;
	}else 
	{
		motorB_dir=0;
		motorB.target=-spe2 ;      // target 存绝对值（速度大小）
	}
}

void pid_control()
{
	//1.根据灰度传感器的信息 设定目标速度
	track ();
	//2.获取当前速度（取绝对值，只关心速度大小，方向由 motor_dir 控制）
	motorA.now = Encoder_count1 > 0 ? Encoder_count1 : -Encoder_count1;
	motorB.now = Encoder_count2 > 0 ? Encoder_count2 : -Encoder_count2;
	Encoder_count1 =0;
	Encoder_count2 =0;
	//3.输入PID控制器进行计算
	pid_cal (&motorA);
	pid_cal (&motorB);
	//4.PID的输出值 输入给电机
	motorA_duty((int)motorA.out);
	motorB_duty((int)motorB.out); 
	datavison_sand();    // 在 TIM3 中断中与 PID 同步发送，避免主循环并发打断 printf
}
void pid_cal(pid_t *pid)
{
	// 计算当前偏差
	pid->error[0] = pid->target - pid->now;

	// 计算输出
	if(pid->pid_mode == DELTA_PID)  // 增量式
	{
		pid->pout = pid->p * (pid->error[0] - pid->error[1]);
		pid->iout = pid->i * pid->error[0];
		pid->dout = pid->d * (pid->error[0] - 2 * pid->error[1] + pid->error[2]);
		pid->out += pid->pout + pid->iout + pid->dout;
	}
	else if(pid->pid_mode == POSITION_PID)  // 位置式
	{
		pid->pout = pid->p * pid->error[0];
		pid->iout += pid->i * pid->error[0];
		pid->dout = pid->d * (pid->error[0] - pid->error[1]);
		pid->out = pid->pout + pid->iout + pid->dout;
	}

	// 记录前两次偏差
	pid->error[2] = pid->error[1];
	pid->error[1] = pid->error[0];

	// 输出限幅
	if(pid->out>=MAX_DUTY)	
		pid->out=MAX_DUTY;
	if(pid->out<=0)	
		pid->out=0;
	
}


