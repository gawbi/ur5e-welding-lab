"""OPTi3 관절을 하나씩 0° → +30° → 0° 로 움직여 각 관절의 위치와 + 방향을 보여 준다.

editor_joint_probe.py 의 터미널 실행 버전이다 (Script Editor 가 필요 없다).
리더 팔과 관절을 짝지을 때, 터미널에 지금 움직이는 관절 번호가 출력된다.

실행 (다른 Isaac Sim 창은 닫고):
    source ~/isaacsim_env/bin/activate
    cd ~/welding_robot
    python scripts/joint_probe.py              # joint0 ~ joint5 를 차례로
    python scripts/joint_probe.py --joint 2    # joint2 만 계속 반복
창을 닫으면 종료된다.
"""

import argparse
import math
import traceback

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="OPTi3 관절 위치·방향 확인")
parser.add_argument("--joint", type=int, default=None, choices=range(6), help="이 관절만 반복")
parser.add_argument("--cycles", type=int, default=2, help="관절마다 왕복 횟수")
parser.add_argument("--headless", action="store_true", help="GUI 창 없이 실행 (동작 점검용)")
args, _ = parser.parse_known_args()

# SimulationApp 은 다른 isaacsim.* 모듈보다 먼저 만들어야 한다.
simulation_app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.stage import open_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

import robot_config as cfg  # noqa: E402

PROBE_AMPLITUDE_DEG = 30.0
PROBE_PERIOD_S = 4.0  # 한 번 왕복(0 → +30 → 0)에 걸리는 시간
PAUSE_S = 1.0  # 관절 사이 쉬는 시간


def run_probe(world: World, robot: SingleArticulation, joint_indices: np.ndarray, joint: int) -> bool:
    """한 관절을 cycles 번 왕복시킨다. 창이 닫히면 False."""
    print(f"\n==> joint{joint} 움직이는 중: 0도 → +{PROBE_AMPLITUDE_DEG:.0f}도 쪽이 + 방향", flush=True)
    num_steps = int((PROBE_PERIOD_S * args.cycles + PAUSE_S) / cfg.PHYSICS_DT)
    for step in range(num_steps):
        if not simulation_app.is_running():
            return False
        elapsed_s = step * cfg.PHYSICS_DT
        phase = 2.0 * math.pi * min(elapsed_s / PROBE_PERIOD_S, args.cycles)
        # 코사인으로 0 → +30 → 0 을 부드럽게. 음수로는 가지 않아 + 방향이 분명히 보인다.
        command_deg = np.zeros(len(joint_indices))
        command_deg[joint] = PROBE_AMPLITUDE_DEG * 0.5 * (1.0 - math.cos(phase))
        robot.apply_action(
            ArticulationAction(joint_positions=np.deg2rad(command_deg), joint_indices=joint_indices)
        )
        world.step(render=not args.headless)
        if args.headless and step % int(PROBE_PERIOD_S / 4 / cfg.PHYSICS_DT) == 0:
            actual_deg = np.rad2deg(robot.get_joint_positions(joint_indices=joint_indices))
            print(f"    joint{joint} = {actual_deg[joint]:6.1f}도", flush=True)
    return True


def main() -> None:
    open_stage(str(cfg.OPTI3_TORCH_SCENE_PATH))
    world = World(physics_dt=cfg.PHYSICS_DT, rendering_dt=cfg.RENDERING_DT, stage_units_in_meters=1.0)
    robot = SingleArticulation(prim_path=cfg.OPTI3_ROBOT_PRIM_PATH, name="opti3")
    world.scene.add(robot)
    world.reset()

    joint_indices = np.array([robot.get_dof_index(name) for name in cfg.OPTI3_JOINT_NAMES])
    kps = np.full(robot.num_dof, cfg.JOINT_STIFFNESS)
    kds = np.full(robot.num_dof, cfg.JOINT_DAMPING)
    robot.get_articulation_controller().set_gains(kps=kps, kds=kds)

    joints = [args.joint] if args.joint is not None else list(range(len(joint_indices)))
    while simulation_app.is_running():
        for joint in joints:
            if not run_probe(world, robot, joint_indices, joint):
                return
        if args.joint is None:
            print("\n[완료] 모든 관절을 한 번씩 보여 줬습니다. 창을 닫으면 종료, 그대로 두면 처음부터 반복.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        # simulation_app.close() 는 프로세스를 바로 끝내므로 예외를 먼저 출력한다.
        traceback.print_exc()
    finally:
        simulation_app.close()
