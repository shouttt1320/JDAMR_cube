#include <Arduino.h>
#include "STSServoDriver.h"

STSServoDriver st;

void setup() {
  Serial.begin(115200);
  
  // STS3215 서보 통신 초기화 (GPIO 18, 19번 핀 사용)
  Serial1.begin(1000000, SERIAL_8N1, 18, 19);
  st.init(&Serial1, 1000000);

  // 좌측(1번), 우측(2번) 모터를 속도 제어(VELOCITY) 모드로 설정
  st.setMode(1, VELOCITY);
  st.setMode(2, VELOCITY);

  // 모터 속도 부여 (1000 = 회전)
  st.setTargetVelocity(1, 1000);
  st.setTargetVelocity(2, -1000);
}

void loop() {
  // 모터 속도 읽어서 콘솔 출력
  Serial.print("Left Speed: "); Serial.print(st.getCurrentSpeed(1));
  Serial.print(" | Right Speed: "); Serial.println(st.getCurrentSpeed(2));
  delay(500);
}
