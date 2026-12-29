"""[Script Editor 전용] OPTi3 관절 하나만 0° ↔ +30° 로 왕복시켜 위치와 + 방향을 확인한다.

리더 팔과 관절을 짝지을 때, OPTi3 의 각 관절이 어디이고 + 방향이 어느 쪽인지 보는 도구다.

사용법:
    1. Isaac Sim GUI 에서 ~/posco_torch.usd 를 연다.
    2. Window > Script Editor 에 아래 두 줄을 넣고 Ctrl + Enter (PROBE_JOINT 에 0~5).
         PROBE_JOINT = 0
         exec(open("/home/ga/welding_robot/scripts/editor_joint_probe.py").read())
    3. Play(▶). 그 관절만 0° → +30° → 0° 로 천천히 움직인다. '+30 쪽으로 가는 방향' 이 + 방향이다.
    4. 다른 관절을 보려면 Stop(■) → PROBE_JOINT 숫자만 바꿔 다시 Ctrl + Enter → Play.
    끝나면 장면은 저장하지 말고 닫는다 (Drive 값이 바뀌어 있음).
"""

import math

import omni.physx
import omni.usd
from pxr import UsdPhysics

JOINT_PATH_TEMPLATE = "/World/indy/joints/joint{}"
NUM_JOINTS = 6
# editor_shake_test.py 와 같은 값 (USD 각도 Drive 는 deg 기준)
STIFFNESS_PER_DEG = 1.0e4 * math.pi / 180.0
DAMPING_PER_DEG = 1.0e3 * math.pi / 180.0
PROBE_AMPLITUDE_DEG = 30.0
PROBE_PERIOD_S = 4.0  # 4초에 한 번 왕복

probe_joint = globals().get("PROBE_JOINT", 0)
if probe_joint not in range(NUM_JOINTS):
    raise ValueError(f"PROBE_JOINT must be 0~5, got {probe_joint}")

stage = omni.usd.get_context().get_stage()
drives = []
for index in range(NUM_JOINTS):
    joint_prim = stage.GetPrimAtPath(JOINT_PATH_TEMPLATE.format(index))
    if not joint_prim.IsValid():
        raise RuntimeError(f"{JOINT_PATH_TEMPLATE.format(index)} not found. Open ~/posco_torch.usd first.")
    drive = UsdPhysics.DriveAPI.Get(joint_prim, "angular")
    drive.GetStiffnessAttr().Set(STIFFNESS_PER_DEG)
    drive.GetDampingAttr().Set(DAMPING_PER_DEG)
    drive.GetTargetPositionAttr().Set(0.0)  # 나머지 관절은 0° 에 고정
    drives.append(drive)

# 이전에 실행한 구독(이 도구나 흔들기 테스트)이 있으면 끊어서 겹치지 않게 한다.
for name in ("_probe_subscription", "_shake_subscription"):
    old_subscription = globals().get(name)
    if old_subscription is not None:
        old_subscription.unsubscribe()
        globals()[name] = None

_probe_elapsed_s = [0.0]


def _on_probe_step(dt: float) -> None:
    """0 → +30 → 0 을 부드럽게(코사인) 반복한다. 음수로는 가지 않아 + 방향이 분명히 보인다."""
    _probe_elapsed_s[0] += dt
    phase = 2.0 * math.pi * _probe_elapsed_s[0] / PROBE_PERIOD_S
    target = PROBE_AMPLITUDE_DEG * 0.5 * (1.0 - math.cos(phase))
    drives[probe_joint].GetTargetPositionAttr().Set(target)


_probe_subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(_on_probe_step)
print(f"[READY] joint{probe_joint} will swing 0 -> +30 deg. Press Play.")
