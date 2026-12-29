"""[실험 1] UR5e 6개 관절을 순서대로 움직이며 현재 각도를 출력한다.

홈 자세 -> 관절을 하나씩 바꾼 여러 자세 -> 다시 홈 자세 순서로 이동한다.

실행:
    source ~/isaacsim_env/bin/activate
    cd ~/welding_robot
    python scripts/joint_motion_demo.py            # GUI 창으로 보기
    python scripts/joint_motion_demo.py --headless # 창 없이 (메모리 절약)
"""

import argparse
import sys
import traceback

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="UR5e 관절 순차 구동 데모")
parser.add_argument("--headless", action="store_true", help="GUI 창 없이 실행")
parser.add_argument("--keep-open", action="store_true", help="동작이 끝나도 창을 닫지 않음")
args, _ = parser.parse_known_args()

# SimulationApp 은 다른 isaacsim.* 모듈보다 먼저 만들어야 한다.
simulation_app = SimulationApp({"headless": args.headless})

import robot_config as cfg  # noqa: E402
import sim_utils  # noqa: E402


def main() -> None:
    world = sim_utils.create_world()
    robot = sim_utils.add_ur5e(world)
    world.reset()

    joint_indices = sim_utils.setup_robot(robot)
    print(f"[정보] 관절 순서: {robot.dof_names}", flush=True)

    sim_utils.teleport_to_pose(robot, joint_indices, cfg.HOME_POSE_DEG)
    world.step(render=True)

    for pose_name, pose_deg in cfg.DEMO_POSES_DEG:
        print(f"\n==> 자세 '{pose_name}' 로 이동: {sim_utils.format_joints(pose_deg)}", flush=True)
        reached_deg = sim_utils.move_to_pose(simulation_app, world, robot, joint_indices, pose_deg)
        if reached_deg is None:
            return
        print(f"    [도착] {sim_utils.format_joints(reached_deg)}", flush=True)

    print("\n[완료] 모든 자세 이동을 마쳤습니다.", flush=True)

    while args.keep_open and simulation_app.is_running():
        world.step(render=True)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        # close() 가 프로세스를 바로 끝내므로 에러 내용을 먼저 출력해 둔다.
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
    finally:
        simulation_app.close()
