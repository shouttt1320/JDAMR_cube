import serial
import time
import struct

# --- PC / 라즈베리파이 시리얼 포트 설정 ---
# PC(Windows)일 때: 'COM9' (포트 번호에 맞게 변경)
# 라즈베리파이일 때: '/dev/serial0'
PORT = 'COM9'       
BAUDRATE = 115200
SENSOR_PACKET_LENGTH = 29

# 5대 모터 명령어 정의 (속도 150 = 0x96)
CMD_FORWARD    = [0xF5, 0xF5, 0x51, 0x01, 0x96]  # 1: 전진
CMD_BACKWARD   = [0xF5, 0xF5, 0x51, 0x02, 0x96]  # 2: 후진
CMD_TURN_LEFT  = [0xF5, 0xF5, 0x51, 0x03, 0x96]  # 3: 제자리 좌회전
CMD_TURN_RIGHT = [0xF5, 0xF5, 0x51, 0x04, 0x96]  # 4: 제자리 우회전
CMD_STOP       = [0xF5, 0xF5, 0x51, 0x05, 0x00]  # 5: 즉시 정지

TEST_SEQUENCE = [
    ("🚀 1. 전진 (FORWARD)", CMD_FORWARD),
    ("🛑 2. 정지 (STOP)", CMD_STOP),
    ("🔙 3. 후진 (BACKWARD)", CMD_BACKWARD),
    ("🛑 4. 정지 (STOP)", CMD_STOP),
    ("↺ 5. 제자리 좌회전 (TURN LEFT)", CMD_TURN_LEFT),
    ("🛑 6. 정지 (STOP)", CMD_STOP),
    ("↻ 7. 제자리 우회전 (TURN RIGHT)", CMD_TURN_RIGHT),
    ("🛑 8. 정지 (STOP)", CMD_STOP),
]

def send_command_packet(ser, name, cmd_bytes):
    ser.write(bytes(cmd_bytes))
    print(f"\n==========================================")
    print(f"[명령 전송] {name} -> {[hex(b) for b in cmd_bytes]}")
    print(f"==========================================")

def update_loop(self):
    if not self.ser or not self.ser.is_open:
        return

    # 시리얼 버퍼에서 0xF5 0xF5 헤더 찾기 (동기화 보장)
    while self.ser.in_waiting >= 29:
        b1 = self.ser.read(1)
        if b1 == b'\xf5':
            b2 = self.ser.read(1)
            if b2 == b'\xf5':
                payload = self.ser.read(27)
                if len(payload) == 27:
                    packet = b'\xf5\xf5' + payload
                    data = struct.unpack('>hhhhhhhhhhhhhB', packet[2:29])
                    lf_enc, rf_enc = data[9:11]
                    v_mV = data[11]

                    # 배터리 전압 발행
                    batt_msg = Float32()
                    batt_msg.data = v_mV / 1000.0
                    self.batt_pub.publish(batt_msg)

                    # 오도메트리 실시간 연산
                    current_time = self.get_clock().now()
                    dt = (current_time - self.last_time).nanoseconds / 1e9

                    if self.prev_l_enc is not None and self.prev_r_enc is not None and dt > 0:
                        dl_counts = lf_enc - self.prev_l_enc
                        dr_counts = rf_enc - self.prev_r_enc

                        # 엔코더 16비트 롤오버 방지
                        if dl_counts > 30000: dl_counts -= 65536
                        elif dl_counts < -30000: dl_counts += 65536
                        if dr_counts > 30000: dr_counts -= 65536
                        elif dr_counts < -30000: dr_counts += 65536

                        d_left = (2.0 * math.pi * self.r * dl_counts) / self.ppr
                        d_right = (2.0 * math.pi * self.r * dr_counts) / self.ppr
                        d_center = (d_left + d_right) / 2.0
                        d_theta = (d_right - d_left) / self.L

                        self.x += d_center * math.cos(self.theta + d_theta / 2.0)
                        self.y += d_center * math.sin(self.theta + d_theta / 2.0)
                        self.theta += d_theta

                        self.publish_odometry(current_time, d_center / dt, d_theta / dt)

                    self.prev_l_enc = lf_enc
                    self.prev_r_enc = rf_enc
                    self.last_time = current_time
                    break

def main():
    try:
        ser = serial.Serial(PORT, BAUDRATE, timeout=0.1)
        print(f"Connected to ESP32 on {PORT}")
    except Exception as e:
        print(f"Error opening port {PORT}: {e}")
        return

    seq_idx = 0
    last_command_time = 0

    while True:
        try:
            current_time = time.time()

            # 2초마다 시퀀스 순서대로 동작 변경
            if current_time - last_command_time >= 2.0:
                name, cmd = TEST_SEQUENCE[seq_idx]
                send_command_packet(ser, name, cmd)
                seq_idx = (seq_idx + 1) % len(TEST_SEQUENCE)
                last_command_time = current_time

            # 실시간 센서 데이터 수신
            if ser.in_waiting >= SENSOR_PACKET_LENGTH:
                raw_packet = ser.read(SENSOR_PACKET_LENGTH)
                decode_sensor_packet(raw_packet)

            time.sleep(0.01)

        except KeyboardInterrupt:
            print("\n프로그램 종료. 모터를 정지합니다...")
            send_command_packet(ser, "🛑 정지", CMD_STOP)
            break
        except Exception as e:
            print(f"오류 발생: {e}")
            break

    if ser and ser.is_open:
        ser.close()

if __name__ == "__main__":
    main()