"""Isaac Sim 5.1 장면 구성과 UR5e 관절 제어 헬퍼.

주의: 이 모듈은 반드시 SimulationApp 을 만든 *뒤에* import 해야 한다.
(isaacsim.core.* 모듈은 Kit 앱이 실행 중이어야 로드된다.)
"""

from typing import Optional, Sequence

import numpy as np

from isaacsim.core.api import World
from isaacsim.core.api.objects import GroundPlane
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

import robot_config as cfg


def create_world() -> World:
    """물리 스텝 설정이 들어간 World 를 만들고 바닥을 추가한다."""
    world = World(
        physics_dt=cfg.PHYSICS_DT,
        rendering_dt=cfg.RENDERING_DT,
        stage_units_in_meters=1.0,
    )
    # add_default_ground_plane() 은 온라인 에셋을 내려받으므로,
    # 로컬에서 바로 만들어지는 GroundPlane 을 사용한다.
    world.scene.add(GroundPlane(prim_path=cfg.GROUND_PRIM_PATH, size=10.0, z_position=0.0))
    return world


def add_ur5e(world: World) -> SingleArticulation:
    """UR5e USD 를 장면에 참조(reference)로 불러와 Articulation 으로 등록한다."""
    if not cfg.ROBOT_USD_PATH.is_file():
        raise FileNotFoundError(f"로봇 USD 파일이 없습니다: {cfg.ROBOT_USD_PATH}")

    add_reference_to_stage(usd_path=str(cfg.ROBOT_USD_PATH), prim_path=cfg.ROBOT_PRIM_PATH)
    robot = SingleArticulation(prim_path=cfg.ROBOT_PRIM_PATH, name="ur5e")
    world.scene.add(robot)
    return robot


def setup_robot(robot: SingleArticulation) -> np.ndarray:
    """world.reset() 이후 호출: 게인을 설정하고 관절 인덱스를 반환한다."""
    joint_indices = np.array([robot.get_dof_index(name) for name in cfg.JOINT_NAMES])

    num_dof = robot.num_dof
    kps = np.full(num_dof, cfg.JOINT_STIFFNESS)
    kds = np.full(num_dof, cfg.JOINT_DAMPING)
    robot.get_articulation_controller().set_gains(kps=kps, kds=kds)
    return joint_indices


def get_joint_positions_deg(robot: SingleArticulation, joint_indices: np.ndarray) -> np.ndarray:
    """6개 관절의 현재 각도를 도(deg) 단위로 반환한다."""
    return np.rad2deg(robot.get_joint_positions(joint_indices=joint_indices))


def format_joints(angles_deg: Sequence[float]) -> str:
    """관절 각도를 '이름=값' 형태의 한 줄 문자열로 만든다."""
    return "  ".join(
        f"{name.replace('_joint', '')}={angle:7.2f}" for name, angle in zip(cfg.JOINT_NAMES, angles_deg)
    )


def teleport_to_pose(robot: SingleArticulation, joint_indices: np.ndarray, pose_deg: Sequence[float]) -> None:
    """물리 이동 없이 관절 각도를 즉시 설정한다 (시작 자세 세팅용)."""
    pose_rad = np.deg2rad(np.asarray(pose_deg, dtype=float))
    robot.set_joint_positions(pose_rad, joint_indices=joint_indices)
    robot.set_joint_velocities(np.zeros_like(pose_rad), joint_indices=joint_indices)
    robot.apply_action(ArticulationAction(joint_positions=pose_rad, joint_indices=joint_indices))


def move_to_pose(
    simulation_app,
    world: World,
    robot: SingleArticulation,
    joint_indices: np.ndarray,
    target_deg: Sequence[float],
    duration_s: float = cfg.MOVE_DURATION_S,
    settle_timeout_s: float = 2.0,
) -> Optional[np.ndarray]:
    """현재 자세에서 목표 자세까지 목표값을 선형 보간하며 부드럽게 이동한다.

    Returns:
        도착 후 관절 각도(deg). 창을 닫아 중단되면 None.
    """
    start_deg = get_joint_positions_deg(robot, joint_indices)
    target_deg = np.asarray(target_deg, dtype=float)

    num_move_steps = max(1, int(duration_s / cfg.PHYSICS_DT))
    num_settle_steps = int(settle_timeout_s / cfg.PHYSICS_DT)

    for step in range(num_move_steps + num_settle_steps):
        if not simulation_app.is_running():
            return None

        ratio = min(1.0, (step + 1) / num_move_steps)
        command_deg = start_deg + (target_deg - start_deg) * ratio
        robot.apply_action(
            ArticulationAction(joint_positions=np.deg2rad(command_deg), joint_indices=joint_indices)
        )
        world.step(render=True)

        current_deg = get_joint_positions_deg(robot, joint_indices)
        if step % cfg.PRINT_EVERY_N_STEPS == 0:
            print(f"    [step {step:4d}] {format_joints(current_deg)}", flush=True)

        is_move_done = ratio >= 1.0
        if is_move_done and np.max(np.abs(current_deg - target_deg)) < cfg.POSITION_TOLERANCE_DEG:
            return current_deg

    print("    [경고] 허용 오차 안으로 도착하지 못했습니다 (게인 또는 자세 확인 필요)", flush=True)
    return get_joint_positions_deg(robot, joint_indices)
