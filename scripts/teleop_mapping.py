"""리더 팔 각도 → OPTi3 관절 목표 각도 변환 (Isaac Sim 없이도 동작하는 순수 계산 모듈).

상대 매핑 방식:
    첫 데이터가 들어온 순간의 리더 자세를 기준(reference)으로 저장하고,
    목표 = 시작 자세 + 부호 × (현재 리더 각도 − 기준 리더 각도)
    로 계산한다. 두 로봇의 0° 자세가 달라도 캘리브레이션 없이 쓸 수 있다.
"""

from typing import Optional, Sequence

import numpy as np

import robot_config as cfg


class LeaderToRobotMapper:
    """리더 모터 각도(도)를 받아 OPTi3 관절 목표(도)와 토치 ON/OFF 를 계산한다."""

    def __init__(
        self,
        start_pose_deg: Sequence[float] = cfg.TELEOP_START_POSE_DEG,
        joint_map: Sequence[tuple] = cfg.TELEOP_JOINT_MAP,
        torch_motor_id: int = cfg.TELEOP_TORCH_MOTOR_ID,
        torch_on_delta_deg: float = cfg.TELEOP_TORCH_ON_DELTA_DEG,
        max_step_deg: float = cfg.TELEOP_MAX_STEP_DEG,
        joint_limit_deg: float = cfg.TELEOP_JOINT_LIMIT_DEG,
    ) -> None:
        self.start_pose_deg = np.asarray(start_pose_deg, dtype=float)
        self.motor_ids = [motor_id for motor_id, _ in joint_map]
        self.signs = np.array([sign for _, sign in joint_map], dtype=float)
        self.torch_motor_id = torch_motor_id
        self.torch_on_delta_deg = torch_on_delta_deg
        self.max_step_deg = max_step_deg
        self.joint_limit_deg = joint_limit_deg

        self.reference: Optional[dict] = None
        self.command_deg = self.start_pose_deg.copy()
        self.torch_on = False

    def reset_reference(self) -> None:
        """다음에 들어오는 리더 자세를 새 기준으로 잡는다 (OPTi3 는 현재 자세 유지)."""
        self.reference = None
        self.start_pose_deg = self.command_deg.copy()

    def update(self, leader_deg: dict) -> np.ndarray:
        """리더 각도 {모터 ID: 도} 를 받아 이번 스텝의 OPTi3 관절 목표(도)를 반환한다."""
        if self.reference is None:
            self.reference = dict(leader_deg)

        leader_delta = np.array(
            [leader_deg[motor_id] - self.reference[motor_id] for motor_id in self.motor_ids]
        )
        target_deg = self.start_pose_deg + self.signs * leader_delta
        target_deg = np.clip(target_deg, -self.joint_limit_deg, self.joint_limit_deg)

        # 리더를 갑자기 크게 움직여도 OPTi3 가 튀지 않도록 한 스텝 변화량을 제한한다.
        step = np.clip(target_deg - self.command_deg, -self.max_step_deg, self.max_step_deg)
        self.command_deg = self.command_deg + step

        torch_delta = abs(leader_deg[self.torch_motor_id] - self.reference[self.torch_motor_id])
        self.torch_on = torch_delta > self.torch_on_delta_deg
        return self.command_deg.copy()
