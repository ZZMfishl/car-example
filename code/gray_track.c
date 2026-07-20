#include "headfile.h"

void gray_init()
{
	gpio_init(GPIO_B, Pin_12, IU);   // D1
	gpio_init(GPIO_B, Pin_13, IU);   // D2
	gpio_init(GPIO_B, Pin_14, IU);   // D3
	gpio_init(GPIO_B, Pin_15, IU);   // D4
	gpio_init(GPIO_A, Pin_8, IU);    // D5
	gpio_init(GPIO_C, Pin_13, IU);   // D6
	gpio_init(GPIO_C, Pin_14, IU);   // D7
	gpio_init(GPIO_C, Pin_15, IU);   // D8
}

void track()                        // 传感器: D1 D2 D3 D4 | D5 D6 D7 D8, 中心在 D4/D5 之间
{                                   // 约定 motor_target_set(左轮, 右轮); 黑线=0
                                    // 线在左(D1~D4感应)→车偏右→应左转(左慢右快=小,大)
                                    // 线在右(D5~D8感应)→车偏左→应右转(左快右慢=大,小)
    static int last_L = 6, last_R = 6;   // 丢线时沿用上次方向，避免直冲出赛道
    int L = 6, R = 6;

    // —— 先判最极端（优先级最高）：整体降速，90°弯更稳 ——
    if      (D1 == 0)               { L = 2;  R = 6;  }   // 线在最左→车极右偏→强左转
    else if (D8 == 0)               { L = 6;  R = 2;  }   // 线在最右→车极左偏→强右转
    else if (D2 == 0)               { L = 3;  R = 7;  }   // 线次左→大左转
    else if (D7 == 0)               { L = 7;  R = 3;  }   // 线次右→大右转
    else if (D3 == 0)               { L = 4;  R = 8;  }   // 线左3→中左转
    else if (D6 == 0)               { L = 8;  R = 4;  }   // 线右6→中右转
    // —— 居中（两中心都黑）放中间判，不会被轻微条件抢先 ——
    else if (D4 == 0 && D5 == 0)    { L = 6;  R = 6;  }   // 两中心都黑→正居中→直行
    // —— 轻微（仅单个中心传感器）：差速小，避免左右摆动 ——
    else if (D4 == 0 && D5 != 0)    { L = 5;  R = 8;  }   // 仅D4黑(线偏左)→微左转
    else if (D5 == 0 && D4 != 0)    { L = 8;  R = 5;  }   // 仅D5黑(线偏右)→微右转
    // —— 丢线（全白）：沿用上次方向继续搜索，不突然走直 ——
    else                            { L = last_L; R = last_R; }

    last_L = L; last_R = R;
    motor_target_set(L, R);
}

unsigned char digtal(unsigned char channel)//1-8	  获取X通道数字值
{
	u8 value = 0;
	switch(channel) 
	{
		case 1:  
			if(gpio_get(GPIO_B, Pin_12) == 1) value = 1;
			else value = 0;  
			break;  
		case 2: 
			if(gpio_get(GPIO_B, Pin_13) == 1) value = 1;
			else value = 0;  
			break;  
		case 3: 
			if(gpio_get(GPIO_B, Pin_14) == 1) value = 1;
			else value = 0;  
			break;   
		case 4:  
			if(gpio_get(GPIO_B, Pin_15) == 1) value = 1;
			else value = 0;  
			break;   
		case 5:
			if(gpio_get(GPIO_A, Pin_8) == 1) value = 1;
			else value = 0;  
			break;
		case 6:  
			if(gpio_get(GPIO_C, Pin_13) == 1) value = 1;
			else value = 0;  
			break;  
		case 7: 
			if(gpio_get(GPIO_C, Pin_14) == 1) value = 1;
			else value = 0;  
			break;  
 		case 8: 
 			if(gpio_get(GPIO_C, Pin_15) == 1) value = 1;
 			else value = 0;  
 			break;   
	}
	return value; 
}

