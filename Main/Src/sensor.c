/*
 * sensor.c
 */

#include "main.h"
#include "sensor.h"
#include "custom_delay.h"
#include "custom_gpio.h"
#include "custom_oled.h"
#include "custom_switch.h"
#include "custom_filesystem.h"
#include "custom_exception.h"

#define SMP0 Sensor_Mux0_Pin
#define SMP1 Sensor_Mux1_Pin
#define SMP2 Sensor_Mux2_Pin
#define NORM_SHIFT 16

/*
 * 라인 이탈 판정 하한선. 중앙 6개 센서의 normalized 합이 이 값 미만이면
 * "라인 안 보임"으로 판정한다. 0-나눗셈뿐 아니라 극소값 나눗셈의 노이즈 증폭도 차단한다.
 * (센서 6개 평균 normalized 10 수준. Sensor_Test_Position에서 라인 위/밖 값을 실측해 30~100 사이로 튜닝)
 */
#define SUM_NOISE_MIN 60

uint32_t SensorOrder[SENSOR_NUM] = {
		0x00 | 0x00 | 0x00,
		0x00 | 0x00 | SMP0,
		0x00 | SMP1 | 0x00,
		0x00 | SMP1 | SMP0,
		SMP2 | 0x00 | 0x00,
		SMP2 | 0x00 | SMP0,
		SMP2 | SMP1 | 0x00,
		SMP2 | SMP1 | SMP0
};
uint32_t Sensor_Mask = SMP2 | SMP1 | SMP0;
uint8_t raw_data[SENSOR_NUM] = { 0 };
uint8_t white_max[SENSOR_NUM] = { 0 };
uint8_t black_max[SENSOR_NUM] = { 0 };
int32_t normalized[SENSOR_NUM] = { 0 };
volatile uint8_t state;
uint8_t threshhold = 114;
float th = 0.45;
int weight[6] = { -10000, -6000, -2000, 2000, 6000, 10000 };
int position = 0;
int coeff[SENSOR_NUM]= {0};
volatile uint8_t line_lost = 0;			// 1이면 라인이 보이지 않는 상태

void Sensor_Start() {
	LL_ADC_Enable(ADC1);
	Custom_Delay_ms(10); // ADC를 켜고 난 후, ADC 변환을 하기 전 내부 아날로그 안정화 작업을 위해 딜레이를 준다.

	LL_TIM_EnableCounter(TIM5); // TIM5의 타이머 카운터가 증가하도록 설정한다.
	LL_TIM_EnableIT_UPDATE(TIM5); // TIM5의 인터럽트가 동작하도록 설정한다. 인터럽트가 발생하면 Core/Src/stm32f4xx_it.c 파일 내부에 있는 인터럽트 핸들러 함수가 호출된다.
}

void Sensor_Stop() {
	LL_ADC_Disable(ADC1);
	LL_TIM_DisableCounter(TIM5);
	LL_TIM_DisableIT_UPDATE(TIM5);
}

__STATIC_INLINE uint16_t Sensor_ADC_Read() {
	__disable_irq();
	LL_ADC_ClearFlag_EOCS(ADC1);
	LL_ADC_REG_StartConversionSWStart(ADC1);
	while (!LL_ADC_IsActiveFlag_EOCS(ADC1));
	uint16_t adcValue = LL_ADC_REG_ReadConversionData12(ADC1);
	LL_ADC_ClearFlag_EOCS(ADC1);
	__enable_irq();
	return adcValue;
}

void Sensor_TIM5_IRQ() {
	static uint32_t i = 0; // 현재 값을 읽을 센서 인덱스
	uint8_t raw[4];
	// Mux를 사용하여 IR LED 및 수광 센서 선택
	GPIOC->ODR = (GPIOC->ODR & ~Sensor_Mask) | SensorOrder[i];
	GPIOC->ODR |= Sensor_MuxX_Pin;
	for (int k = 0; k < 4; k++) {
		raw[k] = Sensor_ADC_Read() >> 4;
	}
	uint8_t max = (raw[1] > raw[2] && raw[1] > raw[3]) * raw[1]
			+ (raw[2] > raw[1] && raw[2] > raw[3]) * raw[2]
			+ (raw[3] > raw[1] && raw[3] > raw[2]) * raw[3];
	uint8_t min = (raw[1] < raw[2] && raw[1] < raw[3]) * raw[1]
			+ (raw[2] < raw[1] && raw[2] < raw[3]) * raw[2]
			+ (raw[3] < raw[1] && raw[3] < raw[2]) * raw[3];
	uint8_t mid = raw[1] + raw[2] + raw[3] - max - min;

	GPIOC->ODR &= ~Sensor_MuxX_Pin;
	raw_data[i] = mid;

	// normalized value 계산
	int32_t v = ((int32_t)(mid - black_max[i]) * coeff[i]) >> NORM_SHIFT;
	if (v < 0) v = 0; else if (v > 255) v = 255;     // (앞서 논의한 올바른 클램프)
	normalized[i] = v;

	if (normalized[i] < 0) normalized[i] = 0;
	else if (normalized[i] > 255) normalized[i] = 255;

	// sensor state 계산

	if (normalized[i] < threshhold) {

		state &= ~(1 << i);
	}
	else {

		state |= (1 << i);
	}

	int sum_weight = 0;
	int sum_sensor = 0;
	for (int k = 0; k < 6; k++) {
		sum_weight += weight[k] * normalized[k + 1];
		sum_sensor += normalized[k + 1];
	}
	/*
	 * 라인이 보이면 position을 계산하고, 안 보이면(합이 노이즈 하한선 미만) 0으로 두고
	 * line_lost를 세운다. 하한선을 두는 이유는 0-나눗셈뿐 아니라 극소값 나눗셈의
	 * 노이즈 증폭도 막기 위해서다. 이탈 시 조향은 주지 않으며(직진 유지),
	 * 실제 대응은 주행 루프가 line_lost를 보고 정지시킨다.
	 */
	if (sum_sensor >= SUM_NOISE_MIN) {
		position = sum_weight / sum_sensor;
		line_lost = 0;
	} else {
		position = 0;
		line_lost = 1;
	}

// 인덱스 증가
	i = (i + 1) & 0x07;
}

void Sensor_Test_Raw() {
	Sensor_Start();
// 센서의 Raw 값을 디스플레이에 출력해 확인하기
	uint8_t sw;
	Custom_OLED_Clear();
	for (;;) {
		Custom_OLED_Printf("%02x %02x %02x %02x/1%02x %02x %02x %02x",
				raw_data[0], raw_data[1],
				raw_data[2], raw_data[3], raw_data[4], raw_data[5], raw_data[6],
				raw_data[7]);
		sw = Custom_Switch_Read();
		if (sw == CUSTOM_SW_BOTH) break;
	}
// --- 코드 작성 ---
	Sensor_Stop();
}

void Sensor_Calibration() {
	Custom_OLED_Clear();
	Sensor_Start();

// Get whiteMax
	for (int i = 0; i < 8;) {
		if (white_max[i] < raw_data[i]) {
			white_max[i] = raw_data[i];
		}
		Custom_OLED_Printf("%02x %02x %02x %02x/1%02x %02x %02x %02x",
				white_max[0], white_max[1],
				white_max[2], white_max[3], white_max[4], white_max[5],
				white_max[6], white_max[7]);
		if (i == 7) i = 0;
		else i++;

		if (Custom_Switch_Read()) break;
	}
// Get blackMax
	for (int i = 0; i < SENSOR_NUM;) {
		if (black_max[i] < raw_data[i]) {
			black_max[i] = raw_data[i];
		}
		Custom_OLED_Printf("%02x %02x %02x %02x/1%02x %02x %02x %02x",
				black_max[0], black_max[1],
				black_max[2], black_max[3], black_max[4], black_max[5],
				black_max[6], black_max[7]);
		if (i == 7) i = 0;
		else i++;

		if (Custom_Switch_Read()) break;
	}

// Calculate ADC coefficients
// --- 코드 작성 ---

	for (int i = 0; i < SENSOR_NUM; i++) {
		int range = white_max[i] - black_max[i];
		if (range < 1) range = 1;                    // 0-나눗셈 방지를 여기서 한 번만
		coeff[i] = (255 << NORM_SHIFT) / range;      // 고정소수점 기울기
	}
	Sensor_Stop();
}

void Sensor_Test_Normalized() {
	Sensor_Start();
// 센서의 Normalized 값을 디스플레이에 출력해 확인하기
	uint8_t sw;
	Custom_OLED_Clear();
	for (;;) {
		Custom_OLED_Printf("%02x %02x %02x %02x/1%02x %02x %02x %02x",
				normalized[0], normalized[1],
				normalized[2], normalized[3], normalized[4], normalized[5],
				normalized[6],
				normalized[7]);

		sw = Custom_Switch_Read();
		if (sw == CUSTOM_SW_BOTH) break;

	}
}
void Sensor_Test_State() {
	Sensor_Start();
// 센서의 State 값을 디스플레이에 출력해 확인하기
	Custom_OLED_Clear();
	char state_t[9];
	state_t[8] = '\0';
	for (int i = 0; i < 8;) {
		for (int k = 0; k < 8; k++) {
			if (normalized[k] < threshhold) state_t[k] = '0';
			else state_t[k] = '1';

		}

		Custom_OLED_Printf("/0state:/1%s/2threshold:/3%f/4%02x", state_t, th,
				state);
		int sw = Custom_Switch_Read();
		if (sw == CUSTOM_SW_1) {
			th += 0.05;
			threshhold = th * 255;
		}
		else if (sw == CUSTOM_SW_2) {
			th -= 0.05;
			threshhold = th * 255;
		}
		else if (sw == CUSTOM_SW_BOTH) {
			break;
		}
		i++;
		if (i == 8) {
			i = 0;
		}

	}
	Sensor_Stop();
}
void Sensor_Test_Position() {
	Sensor_Start();
	Custom_OLED_Clear();

	/*
	 * ISR이 계산한 position(search mode 포함)을 그대로 표시한다.
	 * sum: 중앙 6개 normalized 합 — 라인 위/밖에서 이 값을 보고 SUM_NOISE_MIN을 튜닝한다.
	 * lost: 라인 이탈 판정 여부.
	 */
	for (;;) {
		int32_t sum_sensor = 0;
		for (int k = 0; k < 6; k++) {
			sum_sensor += normalized[k + 1];
		}
		Custom_OLED_Printf("/0Position/1%6d/2sum:%4d/3lost:%d",
				position, sum_sensor, line_lost);
		if (Custom_Switch_Read()) break;
	}
	Sensor_Stop();
}

