"""[실험 2] UR5e 의 tool0 이 직선 경로를 따라가도록 한다 (직선 용접의 기초).

1. 용접 시작 자세(WELD_READY_POSE)로 이동
2. 시작점 -> 끝점 직선을 잘게 나눈 점마다 Lula IK 로 관절 각도를 계산
3. 툴 자세(orientation)는 시작 자세 그대로 유지
4. 실제 tool0 위치가 직선에서 얼마나 벗어났는지 오차를 출력

실행:
    source ~/isaacsim_env/bin/activate
    cd ~/welding_robot
    python scripts/linear_path_demo.py            # GUI 창으로 보기
    python scripts/linear_path_demo.py --headless # 창 없이 (메모리 절약)
"""

import argparse
import sys
import traceback

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="UR5e tool0 직선 경로 데모")
parser.add_argument("--headless", action="store_true", help="GUI 창 없이 실행")
parser.add_argument("--keep-open", action="store_true", help="동작이 끝나도 창을 닫지 않음")
args, _ = parser.parse_known_args()

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402

from isaacsim.core.api.objects import VisualSphere  # noqa: E402
from isaacsim.core.utils.rotations import rot_matrix_to_quat  # noqa: E402
from isaacsim.robot_motion.motion_generation import (  # noqa: E402
    ArticulationKinematicsSolver,
    LulaKinematicsSolver,
    interface_config_loader,
)

import robot_config as cfg  # noqa: E402
import sim_utils  # noqa: E402

MARKER_RADIUS_M = 0.01


def create_ik_solver(robot) -> ArticulationKinematicsSolver:
    """Isaac Sim 에 내장된 UR5e Lula 설정으로 IK 솔버를 만든다."""
    kinematics_config = interface_config_loader.load_supported_lula_kinematics_solver_config(
        cfg.LULA_ROBOT_NAME
    )
    lula_solver = LulaKinematicsSolver(**kinematics_config)

    # 로봇 베이스가 월드 원점이 아닐 수도 있으므로 실제 위치를 알려준다.
    base_position, base_orientation = robot.get_world_pose()
    lula_solver.set_robot_base_pose(base_position, base_orientation)

    return ArticulationKinematicsSolver(robot, lula_solver, cfg.END_EFFECTOR_FRAME)


def add_path_markers(world, start_m: np.ndarray, end_m: np.ndarray) -> None:
    """경로 시작(초록)/끝(빨강) 위치에 충돌 없는 작은 구를 표시한다."""
    world.scene.add(
        VisualSphere(
            prim_path="/World/Markers/line_start",
            name="line_start",
            position=start_m,
            radius=MARKER_RADIUS_M,
            color=np.array([0.0, 1.0, 0.0]),
        )
    )
    world.scene.add(
        VisualSphere(
            prim_path="/World/Markers/line_end",
            name="line_end",
            position=end_m,
            radius=MARKER_RADIUS_M,
            color=np.array([1.0, 0.0, 0.0]),
        )
    )


def distance_to_line(point: np.ndarray, start: np.ndarray, end: np.ndarray) -> float:
    """점과 선분(start-end) 사이의 최단 거리(m)."""
    line = end - start
    t = np.clip(np.dot(point - start, line) / np.dot(line, line), 0.0, 1.0)
    return float(np.linalg.norm(point - (start + t * line)))


def main() -> None:
    world = sim_utils.create_world()
    robot = sim_utils.add_ur5e(world)
    world.reset()

    joint_indices = sim_utils.setup_robot(robot)
    sim_utils.teleport_to_pose(robot, joint_indices, cfg.HOME_POSE_DEG)
    world.step(render=True)

    print("\n==> 용접 시작 자세로 이동", flush=True)
    if sim_utils.move_to_pose(simulation_app, world, robot, joint_indices, cfg.WELD_READY_POSE_DEG) is None:
        return

    ik_solver = create_ik_solver(robot)
    # compute_end_effector_pose() 는 (위치, 3x3 회전행렬)을 반환하므로 IK 용 쿼터니언(w,x,y,z)으로 바꾼다.
    tool_position, tool_rotation = ik_solver.compute_end_effector_pose()
    tool_orientation = rot_matrix_to_quat(tool_rotation)

    start_m = tool_position if cfg.LINE_START_M is None else np.asarray(cfg.LINE_START_M, dtype=float)
    end_m = start_m + np.asarray(cfg.LINE_OFFSET_M, dtype=float)
    add_path_markers(world, start_m, end_m)
    print(f"[정보] 직선 경로: {np.round(start_m, 3)} -> {np.round(end_m, 3)} (m)", flush=True)

    line_length_m = float(np.linalg.norm(end_m - start_m))
    num_steps = max(1, int(line_length_m / cfg.LINE_SPEED_M_PER_S / cfg.PHYSICS_DT))

    max_error_m = 0.0
    num_ik_failures = 0
    for step in range(num_steps + 1):
        if not simulation_app.is_running():
            return

        target_m = start_m + (end_m - start_m) * (step / num_steps)
        action, success = ik_solver.compute_inverse_kinematics(
            target_position=target_m, target_orientation=tool_orientation
        )
        if success:
            robot.apply_action(action)
        else:
            num_ik_failures += 1
        world.step(render=True)

        actual_m, _ = ik_solver.compute_end_effector_pose(position_only=True)
        error_m = distance_to_line(actual_m, start_m, end_m)
        max_error_m = max(max_error_m, error_m)

        if step % cfg.PRINT_EVERY_N_STEPS == 0:
            joints_deg = sim_utils.get_joint_positions_deg(robot, joint_indices)
            print(
                f"    [step {step:4d}] tool0={np.round(actual_m, 4)}  직선오차={error_m * 1000:6.2f} mm",
                flush=True,
            )
            print(f"                 {sim_utils.format_joints(joints_deg)}", flush=True)

    print("\n[완료] 직선 경로 이동을 마쳤습니다.", flush=True)
    print(f"    최대 직선 오차: {max_error_m * 1000:.2f} mm, IK 실패: {num_ik_failures}/{num_steps + 1}", flush=True)

    print("\n==> 홈 자세로 복귀", flush=True)
    sim_utils.move_to_pose(simulation_app, world, robot, joint_indices, cfg.HOME_POSE_DEG)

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
