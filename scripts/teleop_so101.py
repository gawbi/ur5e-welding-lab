"""[텔레오퍼레이션 2/2] UDP 로 받은 리더 팔 각도로 Isaac Sim 의 OPTi3 를 움직인다.

먼저 so101_leader_sender.py 를 lerobot 환경에서 켜 둔 뒤 이 프로그램을 실행한다.
시작 순간의 리더 자세가 기준이 되므로, 리더 팔을 편한 자세로 두고 시작한다.

실행 (isaacsim 환경에서, 다른 Isaac Sim 창은 닫고):
    source ~/isaacsim_env/bin/activate
    cd ~/welding_robot
    python scripts/teleop_so101.py
옵션: --headless (창 없이), --scene 다른 장면 경로
"""

import argparse
import json
import socket
import time
import traceback
from pathlib import Path
from typing import Optional

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="7축 SO-ARM 리더 → OPTi3 텔레오퍼레이션")
parser.add_argument("--headless", action="store_true", help="GUI 창 없이 실행")
parser.add_argument("--scene", type=Path, default=None, help="장면 USD (기본: ~/posco_torch.usd)")
args, _ = parser.parse_known_args()

# SimulationApp 은 다른 isaacsim.* 모듈보다 먼저 만들어야 한다.
simulation_app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.stage import open_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

import robot_config as cfg  # noqa: E402
from teleop_mapping import LeaderToRobotMapper  # noqa: E402

PRINT_EVERY_S = 0.5


def open_udp_receiver() -> socket.socket:
    """기다리지 않는(non-blocking) UDP 수신 소켓을 연다. 렌더링을 멈추지 않기 위해서다."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((cfg.TELEOP_UDP_HOST, cfg.TELEOP_UDP_PORT))
    sock.setblocking(False)
    return sock


def receive_latest(sock: socket.socket) -> Optional[dict]:
    """쌓인 패킷을 모두 읽고 가장 최근 것만 {모터 ID: 도} 로 반환한다. 없으면 None."""
    latest = None
    while True:
        try:
            data, _ = sock.recvfrom(4096)
        except BlockingIOError:
            break
        latest = data
    if latest is None:
        return None
    message = json.loads(latest)
    return {int(motor_id): degree for motor_id, degree in message["deg"].items()}


def setup_robot(world: World) -> tuple:
    """OPTi3 를 Articulation 으로 등록하고 게인·시작 자세를 설정한다."""
    robot = SingleArticulation(prim_path=cfg.OPTI3_ROBOT_PRIM_PATH, name="opti3")
    world.scene.add(robot)
    world.reset()

    joint_indices = np.array([robot.get_dof_index(name) for name in cfg.OPTI3_JOINT_NAMES])
    # 임포트된 Drive 강성이 너무 낮아 중력에 처지므로 UR5e 때와 같은 게인을 준다.
    kps = np.full(robot.num_dof, cfg.JOINT_STIFFNESS)
    kds = np.full(robot.num_dof, cfg.JOINT_DAMPING)
    robot.get_articulation_controller().set_gains(kps=kps, kds=kds)

    start_rad = np.deg2rad(np.asarray(cfg.TELEOP_START_POSE_DEG, dtype=float))
    robot.set_joint_positions(start_rad, joint_indices=joint_indices)
    robot.set_joint_velocities(np.zeros_like(start_rad), joint_indices=joint_indices)
    # 목표값도 시작 자세로 넣어 둬야 리더 데이터가 오기 전에 0° 로 되돌아가지 않는다.
    robot.apply_action(ArticulationAction(joint_positions=start_rad, joint_indices=joint_indices))
    return robot, joint_indices


def main() -> None:
    scene = (args.scene or cfg.OPTI3_TORCH_SCENE_PATH).expanduser()
    if not scene.is_file():
        raise FileNotFoundError(f"장면이 없습니다: {scene} (먼저 scripts/attach_torch.py 실행)")
    open_stage(str(scene))

    world = World(
        physics_dt=cfg.PHYSICS_DT, rendering_dt=cfg.RENDERING_DT, stage_units_in_meters=1.0
    )
    robot, joint_indices = setup_robot(world)
    mapper = LeaderToRobotMapper()
    sock = open_udp_receiver()
    print(f"[대기] udp://{cfg.TELEOP_UDP_HOST}:{cfg.TELEOP_UDP_PORT} 에서 리더 각도를 기다립니다.", flush=True)

    last_receive = None
    last_print = 0.0
    was_torch_on = False
    while simulation_app.is_running():
        leader_deg = receive_latest(sock)
        now = time.monotonic()

        if leader_deg is not None:
            if last_receive is None:
                print("[연결] 리더 데이터 수신 시작 — 지금 자세를 기준으로 잡습니다.", flush=True)
            elif now - last_receive > cfg.TELEOP_TIMEOUT_S:
                # 오래 끊겼다 다시 오면 그 사이 리더가 움직였을 수 있으니 기준을 다시 잡는다.
                print("[재연결] 기준 자세를 다시 잡습니다.", flush=True)
                mapper.reset_reference()
            last_receive = now

            command_deg = mapper.update(leader_deg)
            robot.apply_action(
                ArticulationAction(joint_positions=np.deg2rad(command_deg), joint_indices=joint_indices)
            )
            if mapper.torch_on != was_torch_on:
                print(f"[토치] {'ON' if mapper.torch_on else 'OFF'}", flush=True)
                was_torch_on = mapper.torch_on

            if now - last_print > PRINT_EVERY_S:
                actual_deg = np.rad2deg(robot.get_joint_positions(joint_indices=joint_indices))
                # 게인 조정용: 목표와 실제의 차이 중 가장 큰 값과 그 관절 번호
                error_deg = actual_deg - command_deg
                worst = int(np.argmax(np.abs(error_deg)))
                print(
                    "  목표 " + " ".join(f"{v:7.1f}" for v in command_deg)
                    + " | 실제 " + " ".join(f"{v:7.1f}" for v in actual_deg)
                    + f" | 최대오차 joint{worst} {error_deg[worst]:+.2f}",
                    flush=True,
                )
                last_print = now
        # 데이터가 안 오면 마지막 목표를 그대로 유지한다 (apply_action 을 다시 안 해도 유지됨).

        world.step(render=not args.headless)

    sock.close()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        # simulation_app.close() 는 프로세스를 바로 끝내므로 예외를 먼저 출력한다.
        traceback.print_exc()
    finally:
        simulation_app.close()
