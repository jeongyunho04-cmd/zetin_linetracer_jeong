/*
 * sensor.h
 */

#define SENSOR_NUM 8

void Sensor_TIM5_IRQ();

void Sensor_Start();
void Sensor_Stop();

void Sensor_Calibration();

void Sensor_Test_Raw();
void Sensor_Test_Normalized();
void Sensor_Test_State();
extern volatile uint8_t state;
extern int position;
extern volatile uint8_t line_lost;	// 1이면 라인이 보이지 않는 상태
void Sensor_Test_Position();
