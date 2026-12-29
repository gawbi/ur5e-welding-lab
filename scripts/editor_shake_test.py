"""[Script Editor 전용] OPTi3 관절을 흔들어 토치가 손목에 잘 붙어 따라오는지 눈으로 확인한다.

사용법:
    1. Isaac Sim GUI 에서 ~/posco_torch.usd 를 연다.
    2. Window > Script Editor 에 아래 한 줄을 붙여넣고 Ctrl + Enter.
         exec(open("/home/ga/welding_robot/scripts/editor_shake_test.py").read())
    3. 왼쪽 툴바의 Play(▶) 를 누르면 관절들이 사인파로 움직인다.
    4. 멈추려면 Stop(■). 다시 실행해도 구독이 중복되지 않는다.

이 파일은 SimulationApp 없이 GUI 안에서 exec 로 실행되므로 독립 실행하지 않는다.
"""

import math

import omni.physx
import omni.usd
from pxr import UsdPhysics

JOINT_PATH_TEMPLATE = "/World/indy/joints/joint{}"
NUM_JOINTS = 6

# USD 의 각도 Drive 단위는 '도(deg)' 기준이다 (N·m/deg, N·m·s/deg).
# UR5e 에서 쓴 kp=1e4, kd=1e3 (rad 기준) 을 deg 기준으로 바꾼 값.
STIFFNESS_PER_DEG = 1.0e4 * math.pi / 180.0  # 약 174.5
DAMPING_PER_DEG = 1.0e3 * math.pi / 180.0  # 약 17.5

# 관절별 흔드는 폭(도). 손목(joint3~5)을 크게 돌려야 토치가 따라오는지 잘 보인다.
AMPLITUDES_DEG = (45.0, 25.0, 30.0, 60.0, 60.0, 90.0)
FREQUENCY_HZ = 0.2  # 5초에 한 번 왕복

stage = omni.usd.get_context().get_stage()
drives = []
for index in range(NUM_JOINTS):
    joint_prim = stage.GetPrimAtPath(JOINT_PATH_TEMPLATE.format(index))
    if not joint_prim.IsValid():
        raise RuntimeError(f"{JOINT_PATH_TEMPLATE.format(index)} not found. Open ~/posco_torch.usd first.")
    drive = UsdPhysics.DriveAPI.Get(joint_prim, "angular")
    drive.GetStiffnessAttr().Set(STIFFNESS_PER_DEG)
    drive.GetDampingAttr().Set(DAMPING_PER_DEG)
    drive.GetTargetPositionAttr().Set(0.0)
    drives.append(drive)

# 같은 코드를 다시 실행했을 때 이전 구독을 끊어 중복 실행을 막는다.
_old_subscription = globals().get("_shake_subscription")
if _old_subscription is not None:
    _old_subscription.unsubscribe()

_elapsed_s = [0.0]


def _on_physics_step(dt: float) -> None:
    """물리 스텝마다 각 관절 목표 각도를 사인파로 바꾼다."""
    _elapsed_s[0] += dt
    phase = 2.0 * math.pi * FREQUENCY_HZ * _elapsed_s[0]
    for index, drive in enumerate(drives):
        # 관절마다 위상을 조금씩 달리해 여러 방향으로 비틀리게 한다.
        drive.GetTargetPositionAttr().Set(AMPLITUDES_DEG[index] * math.sin(phase + index * 0.5))


_shake_subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(_on_physics_step)
# Script Editor 글꼴에 한글이 없어 '???' 로 깨지므로 출력 문장은 영어로 쓴다.
print("[READY] Press Play to start shaking the joints. Press Stop to end.")
