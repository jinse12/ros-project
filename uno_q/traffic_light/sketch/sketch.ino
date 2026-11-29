// ③ LED 점등 제어 (UNO Q · MCU)
//
// Linux의 signal_node가 Bridge로 set_signal(a, b)를 호출하면 LED를 켠다.
//   값: 0 = 빨강, 1 = 노랑, 2 = 초록
//
// 배선 (각 LED에 220Ω 저항 직렬, 반대쪽은 GND)
//   신호등 A : 빨강 D5, 노랑 D6, 초록 D7   (빵판 오른쪽)
//   신호등 B : 빨강 D2, 노랑 D3, 초록 D4   (빵판 왼쪽)
#include "Arduino_RouterBridge.h"

const int PIN_A[3] = {5, 6, 7};   // R, Y, G
const int PIN_B[3] = {2, 3, 4};

void show(const int pins[3], int state) {
  for (int i = 0; i < 3; i++) {
    digitalWrite(pins[i], i == state ? HIGH : LOW);
  }
}

void set_signal(int a, int b) {
  show(PIN_A, a);
  show(PIN_B, b);
}

void setup() {
  for (int i = 0; i < 3; i++) {
    pinMode(PIN_A[i], OUTPUT);
    pinMode(PIN_B[i], OUTPUT);
  }
  set_signal(0, 0);   // 시작 시 모두 빨강 (signal_node 연결 전 안전 상태)

  Bridge.begin();
  Bridge.provide("set_signal", set_signal);
}

void loop() {
}
