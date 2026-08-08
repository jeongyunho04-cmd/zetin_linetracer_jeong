/*
 * drive.c
 */

#define SensorL 0x80
#define SensorR 0x01
#define SensorRL 0x81
// State machine
#define IDLE 0
#define CROSS 1
#define MARK 2
#define DECISION 3

// Mark state
#define MARK_NONE		0
#define MARK_CROSS		1
#define MARK_LEFT		2
#define MARK_RIGHT		3
#define MARK_END		4
//Mark distant
#define LINE 0
#define CURVE_L 1
#define CURVE_R 2
#define INIT 3

//setting
#define INITIAL 0
#define SET_TV 1
#define SET_VAR 2

/*
 * 거리 측정 관련 상수
 * 1스텝 = π × 0.06m / 400 ≈ 0.4712mm → 1m = 2122.066스텝
 * (Drive_TIM9_IRQ의 ARR 계산 상수 471.2389 = 1e6/2122.066과 같은 출처)
 */
#define STEPS_PER_M			2122.066f
#define BRAKE_MARGIN_M		0.20f	// 커브 진입 전 여유 거리 [m] — 트랙에서 튜닝 (0.10~0.30 권장)
#define BRAKE_MARGIN_STEPS	(BRAKE_MARGIN_M * STEPS_PER_M)
#define MARK_MAX			300		// 기록 가능한 최대 구간 수

/*
 * 라인 이탈 확인 거리. 이 거리만큼 계속 라인이 안 보이면 이탈로 확정하고 정지한다.
 * 요철이나 순간 노이즈로 한두 스캔 놓치는 것을 걸러내기 위한 디바운스이며,
 * 짧을수록 이탈 시 빨리 멈춘다.
 */
#define LOST_CONFIRM_STEPS	((uint32_t)(0.03f * STEPS_PER_M))	// 3cm

// 바퀴 명령 가감속 상한 [m/s²]. 낮추면 조향이 둔해지고, 높이면 탈조 위험이 커진다.
#define WHEEL_SLEW			50.0f

// END 마크(피트인) 후 목표 제동거리 [m]. 너무 줄이면 제동 토크 한계로 탈조(제자리 떨림)가 날 수 있다.
#define PIT_IN_DIST_M		0.27f

#include <stdint.h>
#include <stdbool.h>
#include "drive.h"
#include "motor.h"
#include "sensor.h"
#include "custom_oled.h"
#include "custom_switch.h"
#include "custom_exception.h"
float accel = 4.50f;
float decel = 8.5f;

volatile float tv = 1.95f;
float bv = 1.95f;
float second_v = 3.5f;
float variable = 0.000125f;
const float pi = 3.141592f;
float corner = 24500.f;
static uint32_t Mark_dist[MARK_MAX] = { 0 };	// 1차 주행에서 기록한 직선 구간 길이 [스텝]
static int mark_count_first = 0;	// 1차 주행에서 기록한 직선 구간 개수 (2차의 인덱스 유효 범위)
volatile float cv = 0.01f;
uint32_t left = 0;
uint32_t right = 0;
uint32_t cross = 0;
float vR = 0;
float vL = 0;
uint8_t state_m = 0;
float Kd = 0.0035f;

float arr_caculate(float velocity) {
	float result = 1000000 * 2 * 0.03 * pi / 400 / velocity - 1;
	return result;
}
__STATIC_INLINE int iabs(int x) {
	return x < 0 ? -x : x;
}
__STATIC_INLINE uint32_t udiff(uint32_t a, uint32_t b) {
	return (a > b) ? (a - b) : (b - a);
}
// 제어 루프 상태. 주행 시작 시 Drive_Control_Reset()으로 초기화한다.
static int prev_err = 0;
static uint8_t was_lost = 0;
static float vL_cmd = 0.05f;	// 슬루 리미트를 거쳐 실제 모터에 나가는 명령 속도
static float vR_cmd = 0.05f;

/*
 * 튜닝 지표 J: 한 주행 동안 |position|을 매 틱 누적한 값 (스케일 1/16).
 * 같은 트랙·같은 속도의 두 주행에서 J가 작은 쪽이 라인 추종이 좋은 것이다.
 * 속도가 다른 주행끼리는 비교할 수 없다 (틱 수와 오차 크기가 함께 달라짐).
 */
static volatile uint32_t err_score = 0;

void Drive_Control_Reset(void) {
	prev_err = 0;
	was_lost = 0;
	vL_cmd = 0.05f;
	vR_cmd = 0.05f;
	err_score = 0;
}

// 500us마다 호출됨.
void Drive_TIM9_IRQ() {
	/*
	 * 이 인터럽트가 필요한 이유는 가속도 제어 때문이다.
	 * while문을 사용하면 특정 시간마다 한 번씩 제어하기가 어려운 반면(불가능한 것은 아님)
	 * 인터럽트를 사용하면 그런 작업이 쉽게 가능하다.
	 * 그러나 인터럽트 함수인 만큼 너무 많은 작업을 하면 안 된다.
	 */

	// 1) 사다리꼴 속도 프로파일
	if (tv > cv)      { cv += accel * 0.0005f; if (cv > tv) cv = tv; }
	else if (tv < cv) { cv -= decel * 0.0005f; if (cv < tv) cv = tv; }

	// 2) 오차/이탈 상태 스냅샷 (ISR 간 공유 변수는 한 번만 읽는다)
	int err = position;
	uint8_t lost = line_lost;
	err_score += iabs(err) >> 4;	// 튜닝 지표 J 누적

	// 3) PD 조향
	int derr = err - prev_err;
	prev_err = err;
	/*
	 * 이탈 시 position이 0으로 강제되고 복귀 시 실측값으로 돌아오므로, 그 전환 틱에서
	 * derr이 급변해 D항이 조향을 크게 때린다. 이탈 중과 복귀 첫 틱은 D항을 끈다.
	 */
	if (lost || was_lost) derr = 0;
	was_lost = lost;
	/*
	 * 게인 스케줄링: 기준 속도 bv를 넘는 구간에서 P 게인을 속도에 반비례해 낮춘다.
	 * 속도가 오르면 같은 steer라도 필요한 차동 속도가 커져 슬루 리미트/모터 토크 한계에
	 * 더 자주 걸리고, 센서 스캔 지연(800us)을 거리로 환산한 값도 커져 위상 지연이 늘어난다.
	 * 그래서 bv에서 최적인 게인이 고속 직선에서는 진동을 일으킨다.
	 * D항은 derr(틱당 오차 변화량) 자체가 속도에 비례해 커지므로 이미 속도 보정이
	 * 되어 있어 따로 스케일하지 않는다. (여기서 더 낮추면 고속 감쇠가 부족해진다)
	 */
	float gs = (cv > bv) ? (bv / cv) : 1.0f;
	float steer = err * (variable * gs) + derr * Kd;

	// 4) 조향 포화
	if (steer >  0.9f) steer =  0.9f;
	else if (steer < -0.9f) steer = -0.9f;

	// 5) 곡률 감속
	float fv = cv * corner / (iabs(err) + corner);

	// 6) 차동 구동
	vR = fv * (1.0f - steer);
	vL = fv * (1.0f + steer);

	// 7) 하한 클램프
	if (vL < 0.05f) vL = 0.05f;
	if (vR < 0.05f) vR = 0.05f;

	/*
	 * 8) 바퀴 명령 슬루 리미트:
	 * 이탈/재포착 순간 steer가 계단식으로 점프하면 바퀴 속도 명령이 스텝모터가
	 * 따라갈 수 없는 크기로 튀어 탈조(제자리 떨림, 토크 상실)가 발생한다.
	 * 최종 명령의 틱당 변화량을 WHEEL_SLEW로 제한해 항상 추종 가능한 램프로 만든다.
	 */
	float dmax = WHEEL_SLEW * 0.0005f;
	float d = vL - vL_cmd;
	if (d >  dmax) d =  dmax;
	else if (d < -dmax) d = -dmax;
	vL_cmd += d;
	d = vR - vR_cmd;
	if (d >  dmax) d =  dmax;
	else if (d < -dmax) d = -dmax;
	vR_cmd += d;

	TIM3->ARR = 471.2389f / vL_cmd - 1;
	TIM4->ARR = 471.2389f / vR_cmd - 1;
}


int sensor_count() { //중앙의 여섯개의 센서중 인식되는 것의 개수
	int result = 0;
	for (int j = 1; j <= 6; j++) {
		result += (state >> j) & 0x01;
	}
	return result;
}

int mark_count() { //양옆 한개씩의 마크센서가 인식되는 개수
	int result = (state & 0x01) + ((state >> 7) & 0x01);
	return result;
}




/*
 * 마커 상태머신 초기화.
 * drive_first는 END 마커를 만나면 루프 중간에 break하므로 종료 시점의 sm_state가
 * IDLE이 아니고 sm_accum에도 END 마커 비트가 남는다. 그대로 drive_second를 시작하면
 * 첫 호출에서 남은 accum으로 DECISION이 발화해 유령 마커가 나오고, Mark_dist의
 * 인덱스 k가 밀려 이후 모든 직선이 잘못된 길이를 참조한다.
 */


int state_machine() {
	static int state_m = IDLE;
	static uint8_t accum;

	static uint8_t flag = 1;

	switch (state_m) {

		case IDLE:

			accum = 0;
			if (sensor_count() >= 4) state_m = CROSS;
			else if (mark_count() == 1) state_m = MARK;
			break;
		case CROSS:
			accum |= state;
			if (sensor_count() <= 3 && mark_count() <= 0) state_m = DECISION;
			break;

		case MARK:
			accum |= state;
			if (mark_count() <= 0 && sensor_count() <= 3) state_m = DECISION;
			break;
		case DECISION:
			state_m = IDLE;
			if (accum == 0xFF) {
				flag = 0;
				return MARK_CROSS;
			}

			else if (flag && ((accum >> 7) & 0x01) && (accum & 0x01)) {
				return MARK_END;
			}
			else if (((accum & 0x01) == 1) && ~((accum >> 7) & 0x01)) {
				flag = 1;
				return MARK_LEFT;
			}

			else if ((((accum >> 7) & 0x01) == 1) && ~(accum & 0x01)) {
				flag = 1;
				return MARK_RIGHT;
			}

			break;

	}

	return MARK_NONE;

}
/*
 * 현재 속도에서 PIT_IN_DIST_M 안에 정지하기 위한 감속도.
 * WHEEL_SLEW를 넘는 감속 명령은 슬루 리미트에 막혀 실행되지 않으므로 상한을 건다.
 */
float pit_in() {
	float d = cv * cv / 2.0f / PIT_IN_DIST_M;
	if (d > WHEEL_SLEW) d = WHEEL_SLEW;
	return d;
}

void drive_first() {
	Sensor_Start();
	Custom_Delay_ms(100);
	decel = 8.0f;
	cv = 0.01f;
	vR = 0;
	vL = 0;
	tv = bv;
	Custom_OLED_Clear();
	Motor_Reset_Steps();
	Drive_Control_Reset();
	Motor_Start();
	LL_TIM_EnableCounter(TIM9);
	LL_TIM_EnableIT_UPDATE(TIM9);
	int state_result = MARK_NONE;
	int flag = 0;
	int k = 0;
	int state_dist = INIT;
	int Lmark = 0;
	int Rmark = 0;
	int Cross = 0;
	int a = 0;
	uint32_t section_start = 0;	// 구간 시작 시점의 스텝 수
	uint32_t lost_start = 0;	// 라인이 안 보이기 시작한 지점의 스텝 수
	uint8_t lost_now = 0;		// 현재 라인이 안 보이는 상태인지
	for (;;) {
		state_result = state_machine();
		if (state_result >= 2) { //state가 left right end이면 실행
			switch (state_dist) {
				case INIT:
					if (state_result == MARK_END) {
						state_dist = LINE;
						section_start = Motor_Get_Steps();

					}
					break;
				case LINE:
					// 직선 구간 길이를 스텝 수(=거리)로 기록. 시간과 달리 주행 속도에 무관하게 정확하다.
					if (k < MARK_MAX) {
						Mark_dist[k] = Motor_Get_Steps() - section_start;
						k++;
					}
					a++;
					if (state_result == MARK_LEFT) state_dist = CURVE_L;
					else if (state_result == MARK_RIGHT) state_dist = CURVE_R;
					break;
				case CURVE_L:
					if (state_result == MARK_LEFT) state_dist = LINE;
					else if (state_result == MARK_RIGHT) state_dist = CURVE_R;
					section_start = Motor_Get_Steps();
					break;
				case CURVE_R:
					if (state_result == MARK_RIGHT) state_dist = LINE;
					else if (state_result == MARK_LEFT) state_dist = CURVE_L;
					section_start = Motor_Get_Steps();
					break;

			}
		}
		if (state_result == MARK_END) {
			// 마지막 직선 구간은 위 LINE 케이스에서 이미 기록되므로 여기서는 종료만 한다.
			if (flag == 1) break;
			flag += 1;
		}
		// 라인 이탈 판정: LOST_CONFIRM_STEPS 거리 동안 계속 안 보이면 정지한다.
		if (line_lost) {
			if (!lost_now) {
				lost_now = 1;
				lost_start = Motor_Get_Steps();
			}
			else if (Motor_Get_Steps() - lost_start > LOST_CONFIRM_STEPS) break;
		}
		else lost_now = 0;
		if (state_result == MARK_LEFT) Lmark++;
		if (state_result == MARK_RIGHT) Rmark++;
		if (state_result == MARK_CROSS) Cross++;
	}
	mark_count_first = k;	// 2차 주행이 인덱스 유효 범위를 판단하는 기준
	decel = pit_in();
	tv = 0;
	while (cv > 0.1);
	Custom_Delay_ms(200);
	Motor_Stop();
	Sensor_Stop();
	LL_TIM_DisableCounter(TIM9);
	LL_TIM_DisableIT_UPDATE(TIM9);
	Custom_OLED_Clear();
	Custom_OLED_Printf("%d, %d, %d, %d/1J:%d /2dist:%d", Lmark, Rmark, Cross, a,
			(int) err_score, Motor_Get_Steps());
	while (1) {
		int sw = Custom_Switch_Read();
		if (sw != CUSTOM_SW_NONE) break;

	}
}
/*
 * 현재 속도 cv에서 bv까지 감속하는 데 필요한 제동거리 [스텝].
 * 등가속도 공식 (cv² - bv²) / (2·decel) [m]에 여유 거리를 더한다.
 * 시간 기반 accel_time()과 달리 매 순간의 실제 속도로 계산하므로
 * 가속이 덜 끝났거나 이미 감속 중이어도 항상 올바른 감속 시점이 나온다.
 */
float brake_distance_steps() {
	float d = (cv * cv - bv * bv) / (2.0f * decel);	// [m], cv <= bv면 음수 → 여유분만 남음
	return d * STEPS_PER_M + BRAKE_MARGIN_STEPS;
}

void drive_second() {
	Sensor_Start();
	Custom_Delay_ms(100);
	decel = 8.0f;
	cv = 0.01f;
	vR = 0;
	vL = 0;
	tv = bv;
	Custom_OLED_Clear();
	Motor_Reset_Steps();
	Drive_Control_Reset();

	Motor_Start();
	LL_TIM_EnableCounter(TIM9);
	LL_TIM_EnableIT_UPDATE(TIM9);
	int state_result = 0;
	int flag = 0;
	int k = 0;
	int state_second = INIT;
	uint32_t section_start = 0;	// 직선 구간 시작 시점의 스텝 수
	uint32_t section_len = 0;	// 1차 주행에서 기록한 이 구간의 길이 [스텝]
	uint32_t lost_start = 0;	// 라인이 안 보이기 시작한 지점의 스텝 수
	uint8_t lost_now = 0;		// 현재 라인이 안 보이는 상태인지
	uint8_t learn_valid = 1;	// 0이면 학습 데이터 정합성을 잃은 것 → 이후 bv로만 주행
	int resync_n = 0;			// 인덱스 재동기 횟수 (진단용)
	for (;;) {
		state_result = state_machine();
		switch (state_second) {
			case INIT:
				if (state_result == MARK_END) {
					state_second = LINE;
					tv = second_v;
					section_start = Motor_Get_Steps();
					/*
					 * 1차에서 기록한 구간 수를 넘어서면(마커 오검출로 k가 앞서 나간 경우)
					 * section_len을 0으로 두어 즉시 감속시킨다. 잘못된 길이로 가속하는 것보다
					 * bv로 완주하는 편이 안전하다. 1차를 안 돌렸으면 mark_count_first가 0이라
					 * 전 구간이 bv로 주행된다.
					 */
					section_len = (learn_valid && k < mark_count_first) ?
							Mark_dist[k] : 0;
					k++;

				}
				break;
			case LINE: {
				// 남은 거리 < 제동거리가 되는 순간 감속 시작.
				// 구간이 짧으면 가속 중에 조건이 걸려 자동으로 삼각형 프로파일이 되고,
				// 학습 데이터가 없으면(section_len=0) 즉시 감속되어 bv로만 주행한다.
				int32_t remaining = (int32_t)section_len
						- (int32_t)(Motor_Get_Steps() - section_start);
				if ((float)remaining < brake_distance_steps()) {
					tv = bv;
				}
				if (state_result == MARK_LEFT || state_result == MARK_RIGHT) {
					/*
					 * 구간 종료 — 실제 주행 거리로 인덱스 k를 검증하고 필요하면 재동기한다.
					 * 마커를 놓치거나 유령 마커가 생기면 k가 밀려 이후 모든 구간이 엉뚱한
					 * 길이를 참조하는데, 실제 길이와 기록을 비교하면 그 사실을 알 수 있고
					 * 주변에서 가장 잘 맞는 인덱스로 다시 맞출 수 있다.
					 * 단, 이번 구간 자체는 이미 지나갔으므로 구제되지 않는다.
					 * 그건 아래 커브 진입 시 tv = bv 강제가 담당한다.
					 */
					uint32_t actual = Motor_Get_Steps() - section_start;
					int used = k - 1;	// 이 구간에서 참조했던 인덱스
					if (learn_valid && used >= 0 && used < mark_count_first) {
						// 허용오차는 상대값으로. 고속 주행의 사행 때문에 좌우 평균 거리가
						// 1~3% 길게 측정되므로 절대값 고정은 긴 구간에서 오탐이 난다.
						uint32_t tol = actual / 6 + 200;	// 약 ±17% + 10cm
						if (udiff(actual, Mark_dist[used]) > tol) {
							int best = -1;
							uint32_t bestE = 0xFFFFFFFFu, secondE = 0xFFFFFFFFu;
							for (int i = used - 2; i <= used + 2; i++) {
								if (i < 0 || i >= mark_count_first) continue;
								uint32_t e = udiff(actual, Mark_dist[i]);
								if (e < bestE) {
									secondE = bestE;
									bestE = e;
									best = i;
								}
								else if (e < secondE) secondE = e;
							}
							/*
							 * 최적이 충분히 좋고 2등과 확실히 구분될 때만 재동기한다.
							 * 비슷한 길이의 직선이 여러 개면 매칭이 모호한데,
							 * 그때 잘못 맞추는 것보다 안전 모드로 가는 편이 낫다.
							 */
							if (best >= 0 && bestE <= tol && secondE > bestE + tol) {
								k = best + 1;
								resync_n++;
							}
							else learn_valid = 0;
						}
					}
					/*
					 * 커브 진입 시 목표 속도를 반드시 bv로 되돌린다.
					 * tv를 낮추는 판정은 위 제동거리 검사 한 곳뿐이라, 학습 데이터가 어긋나
					 * 감속이 걸리기 전에 커브 마커가 도착하면 이 보호가 없을 때
					 * tv가 second_v로 남아 커브 내내 계속 가속한다.
					 */
					state_second = (state_result == MARK_LEFT) ? CURVE_L : CURVE_R;
					tv = bv;
				}
				break;
			}
			case CURVE_L:

				if (state_result == MARK_LEFT) {
					state_second = LINE;
					tv = second_v;
					section_start = Motor_Get_Steps();
					section_len = (learn_valid && k < mark_count_first) ?
							Mark_dist[k] : 0;
					k++;
				}
				else if (state_result == MARK_RIGHT) state_second = CURVE_R;
				break;
			case CURVE_R:
				if (state_result == MARK_RIGHT) {
					state_second = LINE;
					tv = second_v;
					section_start = Motor_Get_Steps();
					section_len = (learn_valid && k < mark_count_first) ?
							Mark_dist[k] : 0;
					k++;

				}
				else if (state_result == MARK_LEFT) state_second = CURVE_L;
				break;

		}

		if (state_result == MARK_END) {
			if (flag == 1) break;
			flag += 1;
		}
		// 라인 이탈 판정 — drive_first와 동일
		if (line_lost) {
			if (!lost_now) {
				lost_now = 1;
				lost_start = Motor_Get_Steps();
			}
			else if (Motor_Get_Steps() - lost_start > LOST_CONFIRM_STEPS) break;
		}
		else lost_now = 0;
	}
	decel = pit_in();
	tv = 0;
	while (cv > 0.1);
	Custom_Delay_ms(200);
	Motor_Stop();
	Sensor_Stop();
	LL_TIM_DisableCounter(TIM9);
	LL_TIM_DisableIT_UPDATE(TIM9);
	Custom_OLED_Clear();
	/*
	 * k와 exp(1차의 구간 수)가 다르면 마커 인식이 랩 간에 어긋난 것이다.
	 * sync: 거리 기반 인덱스 재동기가 일어난 횟수.
	 * ok: 0이면 정합성을 잃어 남은 구간을 bv로만 주행했다는 뜻.
	 */
	Custom_OLED_Printf("/0J:%d/1dist:%d/2k:%d exp:%d/3sync:%d ok:%d",
			(int) err_score, (int) Motor_Get_Steps(), k, mark_count_first,
			resync_n, learn_valid);
	while (1) {
		int sw = Custom_Switch_Read();
		if (sw != CUSTOM_SW_NONE) break;
	}
}

void setting() {
	Custom_OLED_Clear();
	int sw;
	while (1) {
		Custom_OLED_Clear();
		Custom_OLED_Printf("bv:%02f", bv);

		while (!(sw = Custom_Switch_Read()));
		if (sw == CUSTOM_SW_1) bv -= 0.1;
		else if (sw == CUSTOM_SW_2) bv += 0.1;
		else if (sw == CUSTOM_SW_BOTH) break;

	}
	while (1) {
		Custom_OLED_Clear();
		Custom_OLED_Printf("var:%f", variable);
		while (!(sw = Custom_Switch_Read()));
		if (sw == CUSTOM_SW_1) variable -= 0.00001;
		else if (sw == CUSTOM_SW_2) variable += 0.00001;
		else if (sw == CUSTOM_SW_BOTH) break;

	}
	while (1) {
		Custom_OLED_Clear();
		Custom_OLED_Printf("corner:%f", corner);
		while (!(sw = Custom_Switch_Read()));
		if (sw == CUSTOM_SW_1) corner -= 1000;
		else if (sw == CUSTOM_SW_2) corner += 1000;
		else if (sw == CUSTOM_SW_BOTH) break;
	}
	while (1) {
		Custom_OLED_Clear();
		Custom_OLED_Printf("second_v:%f", second_v);
		while (!(sw = Custom_Switch_Read()));
		if (sw == CUSTOM_SW_1) second_v -= 0.1;
		else if (sw == CUSTOM_SW_2) second_v += 0.1;
		else if (sw == CUSTOM_SW_BOTH) break;
	}
	while (1) {
			Custom_OLED_Clear();
			Custom_OLED_Printf("kd:%f", Kd);
			while (!(sw = Custom_Switch_Read()));
			if (sw == CUSTOM_SW_1) Kd -= 0.0005f;
			else if (sw == CUSTOM_SW_2) Kd += 0.0005f;
			else if (sw == CUSTOM_SW_BOTH) break;
		}

}

