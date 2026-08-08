/*
 * init.c
 */

#include <stdio.h>
#include "init.h"
#include "motor.h"
#include "drive.h"
#include "sensor.h"
#include "custom_oled.h"
#include "custom_switch.h"
#include "custom_filesystem.h"

/*
 * syscalls.c에 있는 _io_putchar 재정의
 */
int __io_putchar(int ch)
{
	while (!LL_USART_IsActiveFlag_TXE(USART2));
	LL_USART_TransmitData8(USART2, (char) ch);
	return ch;
}

void state_machine_test() {
	Custom_OLED_Clear();
	Sensor_Start();
	// 이전 주행/테스트의 잔류 상태로 유령 마커가 뜨는 것을 막는다
	Custom_OLED_Printf("testing");
	while (1) {
		int result_state = state_machine();
		Custom_OLED_Printf("/1%02x", state);
		if (result_state == 1) {
			Custom_OLED_Clear();
			Custom_OLED_Printf("cross");
			Custom_Delay_ms(1000);
	}
		else if (result_state == 2) {
			Custom_OLED_Clear();
			Custom_OLED_Printf("Left");
			Custom_Delay_ms(1000);
		}
		else if (result_state == 3) {
			Custom_OLED_Clear();
			Custom_OLED_Printf("Right");
			Custom_Delay_ms(1000);
		}
		else if (result_state == 4) {
			Custom_OLED_Clear();
			Custom_OLED_Printf("END");
			Custom_Delay_ms(1000);
		}
		int sw = Custom_Switch_Read();
		if (sw == CUSTOM_SW_BOTH) break;
	}
}

void Init() {
	/*
	 * STM 보드와 컴퓨터 간 UART 통신을 통해 컴퓨터 터미널로 디버깅할 수 있도록 USART2를 활성화한다.
	 */
	LL_USART_Enable(USART2);

	/*
	 * 1ms 주기로 동작하는 SysTick을 초기화한다. custom_delay.h 파일의 Custom_Delay_Get_SysTick()를 호출하여
	 * 현재 SysTick이 초기화된 시점부터 경과한 시간을 구할 수 있다.
	 */
	Custom_Delay_Init_SysTick();

	/*
	 * OLED를 사용하기 전에는 Custom_OLED_Init 함수를 호출하여 여러가지 초기화를 수행해야 한다.
	 * 이 함수는 OLED 처음 쓰기 전에 딱 한 번만 호출하면 된다.
	 */
	Custom_OLED_Init();

	/*
	 * 플래시를 사용하기 전에는 Custom_FileSystem_Load 함수를 호출하여 플래시 정보를 불러와야 한다.
	 * 이 함수는 플래시를 처음 쓰기 전에 딱 한 번만 호출하면 된다.
	 */
	Custom_FileSystem_Load();

	/**
	 * Custom_OLED_Printf 함수는 C언어에서 printf와 동일하게 동작한다.
	 * 즉, %d, %f 등의 서식 문자를 사용하여 숫자를 출력할 수 있다.
	 * 다만 특수한 기능들 추가되어있는데, /0이라는 부분이 있으면 첫 번째 줄의 첫 번째 칸으로 돌아가고,
	 * /1이라는 부분이 있으면 두 번째 줄의 첫 번째 칸으로 돌아간다.
	 * 그리고 /r, /g, /b라는 부분이 있으면 각각 문자를 빨강, 초록, 파랑으로 출력한다.
	 * 즉, 아래 예제에서는 첫 번째 줄에 "Hello"를 출력한 후, 두 번째 줄의 첫 번째 칸으로 커서가 이동하고 파란색 글씨로 "ZETIN!"을 쓴다.
	 */
	Custom_OLED_Printf("/0Hello, /1/bZETIN!");
	Custom_OLED_Printf("/6/ww/rr/gg/bb/yy/cc/mm/oo/ll/tt/ss/vv/pp");
	Custom_Delay_ms(1000);

	/*
	 * 아래는 스위치를 사용하는 예제다.
	 * Custom_Switch_Read 함수 내부에는 1ms 딜레이가 존재하기 때문에, 이 함수를 주행 알고리즘 내부에 집어넣으면 성능이 크게 떨어지니 주의한.
	 */
	int8_t count = 0;

	Custom_OLED_Clear();
	for (;;) {

		Custom_OLED_Clear();
		if (count > 10) count = 0;
		if (count < 0) count = 10;

		if (count == 0)
		Custom_OLED_Printf("sensor raw");
		else if (count == 1)
		Custom_OLED_Printf("calibration");
		else if (count == 2)
		Custom_OLED_Printf("normalization");
		else if (count == 3)
		Custom_OLED_Printf("sensor state");
		else if (count == 4)
		Custom_OLED_Printf("Sensor position");
		else if (count == 5)
		Custom_OLED_Printf("phase test");
		else if (count == 6)
		Custom_OLED_Printf("velocity test");
		else if (count == 7)
		Custom_OLED_Printf("drive first");
		else if (count == 8)
		Custom_OLED_Printf("drive second ");
		else if (count == 9)
		Custom_OLED_Printf("setting");
		else if (count == 10) Custom_OLED_Printf("state machine");

		uint8_t sw;
		while (!(sw = Custom_Switch_Read()));
		if (sw == CUSTOM_SW_1) count--;
		else if (sw == CUSTOM_SW_2) count++;
		else if (sw == CUSTOM_SW_BOTH) {
			if (count == 0)
			Sensor_Test_Raw();
			else if (count == 1)
			Sensor_Calibration();
			else if (count == 2)
			Sensor_Test_Normalized();
			else if (count == 3)
			Sensor_Test_State();
			else if (count == 4)
			Sensor_Test_Position();
			else if (count == 5)
			Motor_Test_Phase();
			else if (count == 6)
			Motor_Test_Velocity();
			else if (count == 7)
			drive_first();
			else if (count == 8)
			drive_second();
			else if (count == 9)
			setting();
			else if (count == 10) state_machine_test();

		}
	}
	Custom_OLED_Clear();
	Custom_OLED_Printf("BYE!");
}
