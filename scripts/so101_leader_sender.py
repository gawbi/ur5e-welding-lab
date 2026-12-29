"""[텔레오퍼레이션 1/2] 7축 개조 SO-ARM 리더의 모터 각도를 읽어 UDP 로 보낸다.

LeRobot 의 SO101Leader 는 모터 6개로 고정돼 있어 7축 개조 팔을 읽지 못한다.
그래서 Feetech SDK(scservo_sdk, lerobot 환경에 이미 설치됨)로 모터 7개를 직접 읽는다.
토크는 켜지 않으므로 팔은 손으로 자유롭게 움직인다.

Isaac Sim(Python 3.11)과 lerobot 환경(Python 3.12)은 섞어 쓸 수 없어서
이 프로그램이 각도를 보내고 teleop_so101.py(Isaac Sim 쪽)가 받아 OPTi3 를 움직인다.

실행 (lerobot 환경에서):
    conda activate lerobot
    cd ~/welding_robot
    python scripts/so101_leader_sender.py
"""

import argparse
import json
import socket
import time

import scservo_sdk as scs

import robot_config as cfg

PRESENT_POSITION_ADDR = 56  # STS3215 현재 위치 레지스터 주소
PRESENT_POSITION_LEN = 2  # 2바이트 (0~4095)
PROTOCOL_VERSION = 0  # STS 시리즈는 프로토콜 0
PRINT_EVERY_S = 0.5


class LeaderReader:
    """모터 원시값(0~4095)을 읽어 '연속된 각도(도)'로 바꿔 준다.

    원시값은 4095 다음에 0 으로 넘어가므로, 직전 값과 비교해 한 바퀴 넘어감을 보정(unwrap)한다.
    """

    def __init__(self, port: str, baudrate: int, motor_ids: tuple) -> None:
        self.motor_ids = motor_ids
        self.port = scs.PortHandler(port)
        if not self.port.openPort() or not self.port.setBaudRate(baudrate):
            raise RuntimeError(f"포트를 열지 못했습니다: {port} (USB 연결, dialout 그룹 확인)")
        self.packet = scs.PacketHandler(PROTOCOL_VERSION)
        self.sync_read = scs.GroupSyncRead(
            self.port, self.packet, PRESENT_POSITION_ADDR, PRESENT_POSITION_LEN
        )
        for motor_id in motor_ids:
            self.sync_read.addParam(motor_id)
        self._last_ticks: dict = {}
        self._turns: dict = {motor_id: 0 for motor_id in motor_ids}

    def read_degrees(self) -> dict:
        """모든 모터의 연속 각도(도)를 {ID: 각도} 로 반환한다. 읽기 실패 시 빈 dict."""
        if self.sync_read.txRxPacket() != scs.COMM_SUCCESS:
            return {}

        degrees = {}
        half_rev = cfg.LEADER_TICKS_PER_REV // 2
        for motor_id in self.motor_ids:
            if not self.sync_read.isAvailable(motor_id, PRESENT_POSITION_ADDR, PRESENT_POSITION_LEN):
                return {}
            ticks = self.sync_read.getData(motor_id, PRESENT_POSITION_ADDR, PRESENT_POSITION_LEN)
            last = self._last_ticks.get(motor_id)
            if last is not None:
                # 한 번에 반 바퀴 넘게 바뀌었다면 0↔4095 경계를 넘어간 것이다.
                if ticks - last > half_rev:
                    self._turns[motor_id] -= 1
                elif last - ticks > half_rev:
                    self._turns[motor_id] += 1
            self._last_ticks[motor_id] = ticks
            continuous_ticks = ticks + self._turns[motor_id] * cfg.LEADER_TICKS_PER_REV
            degrees[motor_id] = continuous_ticks * 360.0 / cfg.LEADER_TICKS_PER_REV
        return degrees

    def close(self) -> None:
        self.port.closePort()


def main() -> None:
    parser = argparse.ArgumentParser(description="7축 SO-ARM 리더 각도 UDP 송신")
    parser.add_argument("--port", default=cfg.LEADER_PORT, help="리더 팔 USB 포트")
    args = parser.parse_args()

    reader = LeaderReader(args.port, cfg.LEADER_BAUDRATE, cfg.LEADER_MOTOR_IDS)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    address = (cfg.TELEOP_UDP_HOST, cfg.TELEOP_UDP_PORT)
    period_s = 1.0 / cfg.LEADER_READ_HZ
    last_print = 0.0
    failures = 0
    print(f"[송신 시작] {args.port} → udp://{address[0]}:{address[1]}  (Ctrl+C 로 종료)", flush=True)

    try:
        while True:
            loop_start = time.perf_counter()
            degrees = reader.read_degrees()
            if degrees:
                # JSON 키는 문자열이어야 하므로 ID 를 str 로 바꿔 보낸다.
                message = {"t": time.time(), "deg": {str(k): v for k, v in degrees.items()}}
                sock.sendto(json.dumps(message).encode(), address)
            else:
                failures += 1

            if loop_start - last_print > PRINT_EVERY_S:
                line = "  ".join(f"ID{k}={v:7.1f}" for k, v in degrees.items()) or "읽기 실패"
                print(f"{line}   (실패 누적 {failures})", flush=True)
                last_print = loop_start
            time.sleep(max(0.0, period_s - (time.perf_counter() - loop_start)))
    except KeyboardInterrupt:
        print("\n[종료] Ctrl+C", flush=True)
    finally:
        reader.close()
        sock.close()


if __name__ == "__main__":
    main()
