"""7축 SO-ARM 리더의 각 축 각도를 터미널 한 화면에 실시간으로 표시한다.

관절을 하나씩 움직여 보며 어떤 모터 ID 가 어느 관절인지, 어느 방향이 + 인지 확인할 때 쓴다.
UDP 로 보내지는 않으므로 Isaac Sim 없이 단독으로 실행한다.
(USB 포트는 한 프로그램만 쓸 수 있으니 so101_leader_sender.py 와 동시에 켜지 않는다.)

실행 (lerobot 환경에서):
    conda activate lerobot
    cd ~/welding_robot
    python scripts/leader_monitor.py
종료: Ctrl + C
"""

import time

import robot_config as cfg
from so101_leader_sender import LeaderReader

REFRESH_HZ = 20.0
MOVING_THRESHOLD_DEG_PER_S = 5.0  # 이보다 빠르게 변하면 '움직이는 중' 으로 표시
BAR_HALF_WIDTH = 20  # 변화량 막대 한쪽 칸 수
BAR_DEG_PER_CELL = 9.0  # 막대 한 칸 = 9도 → 한쪽 최대 180도

# ANSI 터미널 제어 문자: 화면 지우기, 커서를 맨 위로, 커서 숨기기/보이기
CLEAR_SCREEN = "\033[2J"
CURSOR_HOME = "\033[H"
HIDE_CURSOR = "\033[?25l"
SHOW_CURSOR = "\033[?25h"


def delta_bar(delta_deg: float) -> str:
    """시작 자세 대비 변화량을 가운데(|) 기준 좌(-)/우(+) 막대로 그린다."""
    cells = max(-BAR_HALF_WIDTH, min(BAR_HALF_WIDTH, round(delta_deg / BAR_DEG_PER_CELL)))
    left = " " * (BAR_HALF_WIDTH + min(cells, 0)) + "#" * -min(cells, 0)
    right = "#" * max(cells, 0) + " " * (BAR_HALF_WIDTH - max(cells, 0))
    return f"[{left}|{right}]"


def main() -> None:
    reader = LeaderReader(cfg.LEADER_PORT, cfg.LEADER_BAUDRATE, cfg.LEADER_MOTOR_IDS)
    start_deg: dict = {}
    previous_deg: dict = {}
    previous_time = time.perf_counter()
    period_s = 1.0 / REFRESH_HZ
    print(CLEAR_SCREEN + HIDE_CURSOR, end="")

    try:
        while True:
            now = time.perf_counter()
            degrees = reader.read_degrees()
            if not degrees:
                time.sleep(period_s)
                continue
            if not start_deg:
                start_deg = dict(degrees)
            dt = max(now - previous_time, 1e-6)

            lines = [
                "7축 SO-ARM 리더 실시간 각도   (Ctrl+C 종료)",
                "",
                " ID |  현재 각도 | 시작 대비 변화 | 변화 막대 (-180 ~ +180도)                   | 상태",
                "----+------------+----------------+---------------------------------------------+------",
            ]
            for motor_id in cfg.LEADER_MOTOR_IDS:
                current = degrees[motor_id]
                delta = current - start_deg[motor_id]
                speed = abs(current - previous_deg.get(motor_id, current)) / dt
                state = "움직임" if speed > MOVING_THRESHOLD_DEG_PER_S else ""
                lines.append(
                    f" {motor_id:2d} | {current:8.1f}도 | {delta:+12.1f}도 | {delta_bar(delta)} | {state}"
                )
            # 이전 출력보다 줄이 짧아져도 흔적이 남지 않도록 줄 끝을 지운다(\033[K).
            print(CURSOR_HOME + "\n".join(line + "\033[K" for line in lines), end="", flush=True)

            previous_deg = degrees
            previous_time = now
            time.sleep(max(0.0, period_s - (time.perf_counter() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        print(SHOW_CURSOR + "\n\n[종료]", flush=True)
        reader.close()


if __name__ == "__main__":
    main()
