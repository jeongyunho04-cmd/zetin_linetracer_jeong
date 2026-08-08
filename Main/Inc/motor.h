/*
 * motor.h
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

#include <stdint.h>

void Motor_Start();
void Motor_Stop();

void Motor_Test_Velocity();
void Motor_Test_Phase();
void Motor_L_TIM3_IRQ();
void Motor_R_TIM4_IRQ();

/*
 * 스텝모터는 슬립이 없는 한 스텝 수 = 이동 거리이므로 엔코더 없이 주행 거리를 잴 수 있다.
 * 1스텝 = π × 0.06m / 400 ≈ 0.4712mm (ARR 계산 상수 471.2389와 같은 출처)
 */
uint32_t Motor_Get_Steps(void);  // 좌우 평균 스텝 수 = 로봇 중심의 이동 거리 [스텝]
void Motor_Reset_Steps(void);    // 주행 시작 시 카운터 초기화

#endif /* INC_MOTOR_H_ */
