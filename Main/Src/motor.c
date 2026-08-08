/*
 * motor.c
 */

#include <stdint.h>
#include <stdbool.h>
#include "main.h"
#include "motor.h"
#include "custom_delay.h"
#include "custom_gpio.h"
#include "custom_oled.h"
#include "custom_switch.h"
#include "drive.h"
Custom_GPIO_t motorL[4] = {
		{ Motor_L1_GPIO_Port, Motor_L1_Pin },
		{ Motor_L3_GPIO_Port, Motor_L3_Pin },
		{ Motor_L2_GPIO_Port, Motor_L2_Pin },
		{ Motor_L4_GPIO_Port, Motor_L4_Pin },
};

Custom_GPIO_t motorR[4] = {
		{ Motor_R1_GPIO_Port, Motor_R1_Pin },
		{ Motor_R3_GPIO_Port, Motor_R3_Pin },
		{ Motor_R2_GPIO_Port, Motor_R2_Pin },
		{ Motor_R4_GPIO_Port, Motor_R4_Pin },
};

// 0001, 0011, 0010, 0110, 0100, 1100, 1000, 1001
volatile static uint8_t phases[8] = { 0x01, 0x03, 0x02, 0x06, 0x04, 0x0C, 0x08, 0x09 };
uint32_t motorL_idx = 0;
uint32_t motorR_idx = 0;
const uint32_t motor_maxidx = 8;

// 주행 거리 측정용 스텝 카운터. 각 모터 ISR에서 1스텝마다 증가한다.
volatile uint32_t stepsL = 0;
volatile uint32_t stepsR = 0;

uint32_t Motor_Get_Steps(void) {
	// 커브에서는 좌우 스텝 수가 다르므로 평균을 취해 로봇 중심의 이동 거리로 삼는다.
	return (stepsL + stepsR) >> 1;
}

void Motor_Reset_Steps(void) {
	stepsL = 0;
	stepsR = 0;
}

void Motor_Start() {
	LL_TIM_EnableCounter(TIM3);
	LL_TIM_EnableIT_UPDATE(TIM3);

	LL_TIM_EnableCounter(TIM4);
	LL_TIM_EnableIT_UPDATE(TIM4);
}

void Motor_Stop() {
	LL_TIM_DisableIT_UPDATE(TIM3);
	LL_TIM_DisableCounter(TIM3);

	LL_TIM_DisableIT_UPDATE(TIM4);
	LL_TIM_DisableCounter(TIM4);
	for (int i = 0; i < 4; i++) {
		Custom_GPIO_Set_t(motorL + i, 0);
		Custom_GPIO_Set_t(motorR + i, 0);
	}
}

void Motor_L_TIM3_IRQ() {

	for (int i = 0; i < 4; i++) {
		Custom_GPIO_Set_t(motorL + i, (phases[7-motorL_idx] >> i) & 0x01);

	}
	motorL_idx++;
	motorL_idx %= motor_maxidx;
	stepsL++;
	LL_TIM_ClearFlag_UPDATE(TIM3);
// motorL
}

void Motor_R_TIM4_IRQ() {
	for (int i = 0; i < 4; i++) {

		Custom_GPIO_Set_t(motorR + i, (phases[motorR_idx] >> i) & 0x01);
	}
	motorR_idx++;
	motorR_idx %= motor_maxidx;
	stepsR++;
	LL_TIM_ClearFlag_UPDATE(TIM4);

// motorR
}

void Motor_Test_Phase() {
	/*
	 * 모터의 각 상을 잠깐씩 잡아본다.
	 * 모터에 무리를 주지 않기 위해 100ms 동안만 상을 잡은 후 바로 놓는다.
	 */
	Custom_OLED_Clear();
	uint32_t idx = 0;
	int flag = 0;
	for (;;) {
		if (flag == 0) { // 버튼을 눌렀을때 한번만 동작하도록 넣음
			Custom_OLED_Printf("/0phase:%d", idx);
			Custom_OLED_Printf("/1%2d", phases[idx]);

			for (int i = 0; i < 4; i++) {
				Custom_GPIO_Set_t(motorL + i, (phases[idx] >> i) & 0x01);
				Custom_GPIO_Set_t(motorR + i, (phases[idx] >> i) & 0x01);
			}
			Custom_Delay_ms(100);
			for (int i = 0; i < 4; i++) {
				Custom_GPIO_Set_t(motorL + i, 0);
				Custom_GPIO_Set_t(motorR + i, 0);
			}
			flag = 1;
		}

		int sw = Custom_Switch_Read();
		if (sw == CUSTOM_SW_1) {
			idx -= 1;
			flag = 0;
		}
		else if (sw == CUSTOM_SW_2) {
			idx += 1;
			flag = 0;
		}
		else if (sw == CUSTOM_SW_BOTH) return;

		idx &= 0x07;
	}
}

#define FLAG_V_UP 0
#define FLAG_V_DOWN 1

void Motor_Test_Velocity() {
	/*
	 * 모터 속도를 부드럽게 올렸다가 내리기를 반복한다.
	 */

	cv = 0.01f;
	Drive_Control_Reset();
	Motor_Start();
	LL_TIM_EnableCounter(TIM9);
	LL_TIM_EnableIT_UPDATE(TIM9);
	int flag = FLAG_V_UP;
	tv = 2;
//
	for (float v = 1.5;;) {
		tv = v;
		Custom_Delay_ms(10);
		if (flag == FLAG_V_UP) v += 0.003;
		else if (flag == FLAG_V_DOWN) v -= 0.003;
		if (v >= 3) flag = FLAG_V_DOWN;
		else if (v <= 2) flag = FLAG_V_UP;
		int sw = Custom_Switch_Read();
		if (sw == CUSTOM_SW_BOTH) break;
	}


	Motor_Stop();
	LL_TIM_DisableCounter(TIM9);
	LL_TIM_DisableIT_UPDATE(TIM9);


}
