#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <INA219_WE.h>
#include "IMU.h"
#include "STSServoDriver.h"

// --- 설정 및 핀 정의 ---
#define S_SCL           33
#define S_SDA           32
#define SCREEN_WIDTH    128
#define SCREEN_HEIGHT   32
#define SCREEN_ADDRESS  0x3C
#define INA219_ADDRESS  0x42

// STS3215 서보 설정 (UART1)
#define S_RX 18
#define S_TX 19

// 라즈베리파이 40핀 GPIO 시리얼 통신 설정 (UART2: GPIO 16, 17)
#define PI_RX 16
#define PI_TX 17
HardwareSerial PiSerial(2);

// --- 전역 객체 ---
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
INA219_WE ina219 = INA219_WE(INA219_ADDRESS);
STSServoDriver st;

// IMU 데이터 변수
EulerAngles stAngles;
IMU_ST_SENSOR_DATA_FLOAT stGyroRawData, stAccelRawData;
IMU_ST_SENSOR_DATA stMagnRawData;

// --- 프로토콜 및 데이터 변수 ---
String debug_line_1, debug_line_2, debug_line_3;
const byte SENSOR_PACKET_LENGTH = 29;
byte sensor_data_packet[SENSOR_PACKET_LENGTH] = {0,};
byte cmd_buf[5];

// 모터 ID 및 명령어 정의
const byte LEFT_ID = 1;
const byte RIGHT_ID = 2;
#define GO_FORWARD    1
#define GO_BACKWARD   2 
#define TURN_LEFT     3
#define TURN_RIGHT    4
#define STOP          5
#define CMD_RESET     6
uint32_t last_cmd_rx_ms = 0;

// --- 함수 정의 ---

void process_cmd_packet(size_t bytesRead, byte* buf) {
    if (bytesRead == 5 && buf[0] == 0xf5 && buf[1] == 0xf5) {
        if(buf[2] == 0x51) {
            int direction = (int)buf[3];
            int speed_raw = (int)buf[4];
            int target_speed = map(speed_raw, 0, 255, 0, 1000);
            
            // 수신 시각 갱신
            last_cmd_rx_ms = millis();

            if(direction == GO_FORWARD){
                st.setTargetVelocity(LEFT_ID, target_speed);
                st.setTargetVelocity(RIGHT_ID, -target_speed);
                debug_line_2 = "motor: FORWARD";        
            } else if(direction == GO_BACKWARD){
                st.setTargetVelocity(LEFT_ID, -target_speed);
                st.setTargetVelocity(RIGHT_ID, target_speed);
                debug_line_2 = "motor: BACKWARD";
            } else if(direction == TURN_LEFT){
                st.setTargetVelocity(LEFT_ID, target_speed);
                st.setTargetVelocity(RIGHT_ID, target_speed);
                debug_line_2 = "motor: TURN LEFT";
            } else if(direction == TURN_RIGHT){
                st.setTargetVelocity(LEFT_ID, -target_speed);
                st.setTargetVelocity(RIGHT_ID, -target_speed);
                debug_line_2 = "motor: TURN RIGHT";
            } else if(direction == STOP){
                st.setTargetVelocity(LEFT_ID, 0);
                st.setTargetVelocity(RIGHT_ID, 0);
                debug_line_2 = "motor: STOP";
                last_cmd_rx_ms = 0; 
            } else if(direction == CMD_RESET){
                ESP.restart();
            }
            update_oled_display();
        }
    }
}

// 센서 데이터 송신 (USB 및 GPIO 시리얼 둘 다 전송)
void send_sensors() {
    imuDataGet(&stAngles, &stGyroRawData, &stAccelRawData, &stMagnRawData); 
    float voltage = ina219.getBusVoltage_V(); 

    sensor_data_packet[0] = 0xf5; 
    sensor_data_packet[1] = 0xf5; 
    
    // 가속도 (ax, ay, az - QMI8658 이미 mg 단위(1000=1G)이므로 중복 곱셈 제거로 오버플로우 방지)
    int16_t ax = (int16_t)(stAccelRawData.X);
    int16_t ay = (int16_t)(stAccelRawData.Y);
    int16_t az = (int16_t)(stAccelRawData.Z);
    sensor_data_packet[2] = (ax >> 8) & 0xff; sensor_data_packet[3] = ax & 0xff;
    sensor_data_packet[4] = (ay >> 8) & 0xff; sensor_data_packet[5] = ay & 0xff;
    sensor_data_packet[6] = (az >> 8) & 0xff; sensor_data_packet[7] = az & 0xff;
    
    // 자이로 (gx, gy, gz - dps * 1000 정수화)
    int16_t gx = (int16_t)(stGyroRawData.X * 1000);
    int16_t gy = (int16_t)(stGyroRawData.Y * 1000);
    int16_t gz = (int16_t)(stGyroRawData.Z * 1000);
    sensor_data_packet[8]  = (gx >> 8) & 0xff; sensor_data_packet[9]  = gx & 0xff;
    sensor_data_packet[10] = (gy >> 8) & 0xff; sensor_data_packet[11] = gy & 0xff;
    sensor_data_packet[12] = (gz >> 8) & 0xff; sensor_data_packet[13] = gz & 0xff;

    // 지자기 (mx, my, mz)
    int16_t mx = (int16_t)(stMagnRawData.s16X);
    int16_t my = (int16_t)(stMagnRawData.s16Y);
    int16_t mz = (int16_t)(stMagnRawData.s16Z);
    sensor_data_packet[14] = (mx >> 8) & 0xff; sensor_data_packet[15] = mx & 0xff;
    sensor_data_packet[16] = (my >> 8) & 0xff; sensor_data_packet[17] = my & 0xff;
    sensor_data_packet[18] = (mz >> 8) & 0xff; sensor_data_packet[19] = mz & 0xff;

    // 모터 휠 엔코더 (Left, Right)
    int16_t l_pos = st.getCurrentPosition(LEFT_ID);
    int16_t r_pos = st.getCurrentPosition(RIGHT_ID);
    sensor_data_packet[20] = (l_pos >> 8) & 0xff; sensor_data_packet[21] = l_pos & 0xff;
    sensor_data_packet[22] = (r_pos >> 8) & 0xff; sensor_data_packet[23] = r_pos & 0xff;

    // 배터리 전압 (mV 단위)
    int16_t v_mV = (int16_t)(voltage * 1000);
    sensor_data_packet[24] = (v_mV >> 8) & 0xff; sensor_data_packet[25] = v_mV & 0xff;
    sensor_data_packet[26] = 0x00; sensor_data_packet[27] = 0x00;

    sensor_data_packet[28] = 0x00; // Checksum
    
    // USB 시리얼 및 라즈베리파이 GPIO 시리얼 동시 송신
    Serial.write(sensor_data_packet, SENSOR_PACKET_LENGTH); 
    PiSerial.write(sensor_data_packet, SENSOR_PACKET_LENGTH);
}

void update_oled_display() { 
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);  display.print(debug_line_1);
    display.setCursor(0, 10); display.print(debug_line_2);
    display.setCursor(0, 20); display.print(debug_line_3);
    display.display();
}

void InitHardware() {
    if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        Serial.println(F("OLED failed"));
    }
    display.clearDisplay();
    display.display();
    
    imuInit();
    ina219.init();
    st.init(&Serial1, 1000000);
    st.ping(LEFT_ID);  // 서보 모터 타입(STS) 1회 사전 감지 및 캐싱
    st.ping(RIGHT_ID); // 서보 모터 타입(STS) 1회 사전 감지 및 캐싱
    
    st.setMode(LEFT_ID, VELOCITY);
    st.setMode(RIGHT_ID, VELOCITY);
    st.setTorque(LEFT_ID, true);
    st.setTorque(RIGHT_ID, true);
    
    debug_line_1 = "JD-Bot READY";
    debug_line_2 = "Batt: " + String(ina219.getBusVoltage_V()) + "V";
    update_oled_display();
}

void setup() {
    Serial.begin(115200); 
    Serial1.begin(1000000, SERIAL_8N1, S_RX, S_TX);
    PiSerial.begin(115200, SERIAL_8N1, PI_RX, PI_TX); // GPIO 헤더 UART 시작
    Wire.begin(S_SDA, S_SCL); 
    delay(1000);
    InitHardware();
}

void read_and_process_serial(Stream &port) {
    while (port.available() >= 5) {
        // 첫 바이트가 0xF5가 아니면 1바이트씩 버리면서 동기화 검색
        if (port.peek() != 0xF5) {
            port.read();
            continue;
        }
        
        byte buf[5];
        if (port.readBytes(buf, 5) == 5) {
            process_cmd_packet(5, buf);
        }
    }
}

void loop() {
    // 1. USB 시리얼 명령 수신 (헤더 동기화 지원)
    read_and_process_serial(Serial);
    
    // 2. GPIO 헤더 시리얼 명령 수신 (헤더 동기화 지원)
    read_and_process_serial(PiSerial);

    // 3. 안전 워치독 (명령어가 1초 이상 끊기면 자동 안전 정지)
    if (last_cmd_rx_ms > 0 && millis() - last_cmd_rx_ms > 1000) {
        st.setTargetVelocity(LEFT_ID, 0);
        st.setTargetVelocity(RIGHT_ID, 0);
        debug_line_2 = "motor: TIMEOUT";
        last_cmd_rx_ms = 0;
        update_oled_display();
    }

    // 4. 센서 전송 (100ms 주기) 및 OLED 갱신 (1000ms 주기 - I2C/모터 신호 충돌 방지)
    static uint32_t prev_ms = 0;
    static uint32_t oled_prev_ms = 0;

    if (millis() - prev_ms > 100) {
        send_sensors();
        prev_ms = millis();
    }

    // OLED는 1초(1000ms)에 한 번만 갱신하여 I2C 모터 통신 방해 최소화
    if (millis() - oled_prev_ms > 1000) {
        debug_line_3 = "L:" + String(sensor_data_packet[20] << 8 | sensor_data_packet[21]) + " R:" + String(sensor_data_packet[22] << 8 | sensor_data_packet[23]);
        update_oled_display();
        oled_prev_ms = millis();
    }
}