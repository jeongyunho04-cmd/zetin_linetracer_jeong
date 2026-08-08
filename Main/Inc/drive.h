/*
 * drive.h
 */

#ifndef INC_DRIVE_H_
#define INC_DRIVE_H_
int state_machine();
void state_machine_reset(void);	// 마커 상태머신 초기화 — 주행 시작 시 호출
void Drive_TIM9_IRQ();
void Drive_Control_Reset(void);	// PD/슬루 리미트 상태 초기화 — TIM9 켜기 전에 호출
extern volatile float tv;
extern volatile float cv;
void drive_first();
void drive_second();
void setting();
#endif /* INC_DRIVE_H_ */
