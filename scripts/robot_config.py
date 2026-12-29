"""UR5e 시뮬레이션에서 공통으로 쓰는 설정값 모음.

경로, 관절 이름, 자세(pose), 제어 게인처럼 자주 바꾸는 값은 전부 여기에 둔다.
이 파일은 Isaac Sim 모듈을 import 하지 않으므로 어디서든 안전하게 import 할 수 있다.
"""

from pathlib import Path

# ---------------------------------------------------------------------------
# 경로
# ---------------------------------------------------------------------------
# URDF Importer(GUI)로 변환해 둔 UR5e USD 파일.
# 다른 PC에서 쓸 때는 이 경로만 바꾸면 된다.
ROBOT_USD_PATH = Path(
    "/home/ga/urdf_files_dataset/urdf_files/ros-industrial/xacro_generated/"
    "universal_robots/ur_description/urdf/ur5e/ur5e.usd"
)

ROBOT_PRIM_PATH = "/World/ur5e_robot"
GROUND_PRIM_PATH = "/World/GroundPlane"

# ---------------------------------------------------------------------------
# 관절 / 링크
# ---------------------------------------------------------------------------
JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

# Lula IK 에서 사용할 말단 프레임 이름 (URDF 의 link 이름)
END_EFFECTOR_FRAME = "tool0"

# Isaac Sim 에 내장된 Lula 설정 이름 (policy_map.json 의 키)
LULA_ROBOT_NAME = "UR5e"

# ---------------------------------------------------------------------------
# 자세 (단위: 도, JOINT_NAMES 순서)
# ---------------------------------------------------------------------------
HOME_POSE_DEG = (0.0, -90.0, 90.0, -90.0, -90.0, 0.0)

# 관절 하나씩 움직여 보는 실험용 자세 목록: (이름, 6개 관절 각도)
DEMO_POSES_DEG = (
    ("home", HOME_POSE_DEG),
    ("pan_left", (90.0, -90.0, 90.0, -90.0, -90.0, 0.0)),
    ("lift_up", (90.0, -60.0, 90.0, -90.0, -90.0, 0.0)),
    ("elbow_bend", (90.0, -60.0, 120.0, -90.0, -90.0, 0.0)),
    ("wrist_1", (90.0, -60.0, 120.0, -60.0, -90.0, 0.0)),
    ("wrist_2", (90.0, -60.0, 120.0, -60.0, -45.0, 0.0)),
    ("wrist_3", (90.0, -60.0, 120.0, -60.0, -45.0, 90.0)),
    ("home", HOME_POSE_DEG),
)

# 용접 시작 자세 (직선 경로 데모의 출발점). 이 자세의 툴 방향을 경로 내내 유지한다.
# 툴(tool0)이 아래를 향하는 자세로 의도했지만 GUI 에서 눈으로 확인할 것.
WELD_READY_POSE_DEG = (0.0, -100.0, 100.0, -90.0, -90.0, 0.0)

# ---------------------------------------------------------------------------
# 직선 경로 (단위: m, 로봇 베이스 = 월드 원점 기준)
# ---------------------------------------------------------------------------
# None 이면 WELD_READY_POSE 에서의 tool0 위치를 시작점으로 사용한다.
LINE_START_M = None
# 시작점에서 이 벡터만큼 직선으로 이동한다 (y 방향 30 cm).
LINE_OFFSET_M = (0.0, 0.3, 0.0)
LINE_SPEED_M_PER_S = 0.05  # 용접 속도 느낌으로 5 cm/s

# ---------------------------------------------------------------------------
# 시뮬레이션 / 제어
# ---------------------------------------------------------------------------
PHYSICS_DT = 1.0 / 60.0
RENDERING_DT = 1.0 / 60.0

# URDF 임포트 기본 강성이 너무 낮아(약 1~1000) 중력에 처지므로 코드에서 올려준다.
# 단위는 PhysX tensor API 기준 (각도: rad) — 실험값이므로 필요시 조정.
JOINT_STIFFNESS = 1.0e4
JOINT_DAMPING = 1.0e3

# 한 자세에서 다음 자세로 보간하며 이동하는 시간(초)
MOVE_DURATION_S = 2.0
# 도착 판정 허용 오차(도)
POSITION_TOLERANCE_DEG = 0.5
# 각도 출력 주기(물리 스텝 수)
PRINT_EVERY_N_STEPS = 30

# ---------------------------------------------------------------------------
# OPTi3 (Neuromeka) + 용접 토치 장면
# ---------------------------------------------------------------------------
# GUI 에서 만든 장면: OPTi3 로봇(/World/indy) + 토치를 link6/tcp 아래에 끌어다 놓은 상태
OPTI3_SCENE_PATH = Path.home() / "posco.usd"
# 토치를 장착해 저장할 새 장면 (원본 posco.usd 는 건드리지 않는다)
OPTI3_TORCH_SCENE_PATH = Path.home() / "posco_torch.usd"

# 다운로드한 토치 USD. 메시 좌표는 m·Z-up 인데 파일 정보는 cm·Y-up 으로 잘못 적혀 있다.
TORCH_SOURCE_USD_PATH = Path.home() / "Downloads/용접 토치 짧은 버전(OPTi3) 1/OPTi3_weld_torch_short.usd"
# 단위 정보(m, Z-up)를 바로잡아 저장할 토치 USD
TORCH_ASSET_USD_PATH = Path(__file__).resolve().parent.parent / "assets/opti3_weld_torch_short.usd"

TORCH_PRIM_PATH = "/World/indy/link6/tcp/OPTi3_weld_torch_short"

# link6 원점에서 손목 끝면(플랜지)까지 거리. Opti3_6.stl 의 z 최대값 0.0477 m 에서 측정.
TORCH_MOUNT_OFFSET_M = (0.0, 0.0, 0.0477)
# 토치 원점(장착면) 기준 와이어 끝 위치. 토치 메시에서 가장 먼 점을 측정한 값.
TORCH_TIP_OFFSET_M = (0.1876, 0.0, 0.3203)

# ---------------------------------------------------------------------------
# 7축 개조 SO-ARM 리더 → OPTi3 텔레오퍼레이션
# ---------------------------------------------------------------------------
OPTI3_ROBOT_PRIM_PATH = "/World/indy"
OPTI3_JOINT_NAMES = ("joint0", "joint1", "joint2", "joint3", "joint4", "joint5")

# 리더 팔: Feetech STS3215 모터 7개 (ID 1~7), 1 Mbps. 2026-10-04 스캔으로 확인.
LEADER_PORT = "/dev/ttyACM0"
LEADER_BAUDRATE = 1_000_000
LEADER_MOTOR_IDS = (1, 2, 3, 4, 5, 6, 7)
LEADER_READ_HZ = 50.0
# STS3215 는 한 바퀴(360°)를 0~4095 로 표현한다
LEADER_TICKS_PER_REV = 4096

# 두 프로그램(lerobot 환경 ↔ Isaac Sim 환경)이 각도를 주고받는 UDP 주소
TELEOP_UDP_HOST = "127.0.0.1"
TELEOP_UDP_PORT = 5005

# OPTi3 관절별 대응: (리더 모터 ID, 방향 부호). 순서는 OPTI3_JOINT_NAMES 와 같다.
# 가정: 모터 ID 1~6 이 어깨부터 손목 순서. 실제로 움직여 보고 다르면 ID 나 부호를 바꾼다.
TELEOP_JOINT_MAP = (
    (1, 1.0),  # joint0: 몸통 좌우 회전
    (2, 1.0),  # joint1: 어깨
    (3, 1.0),  # joint2: 팔꿈치
    (4, 1.0),  # joint3: 손목 1
    (5, 1.0),  # joint4: 손목 2
    (6, 1.0),  # joint5: 손목 3
)
# 7번째 축: 이 모터(그리퍼 자리)를 시작 위치에서 TORCH_ON_DELTA_DEG 이상 움직이면 토치 ON
TELEOP_TORCH_MOTOR_ID = 7
TELEOP_TORCH_ON_DELTA_DEG = 20.0

# 상대 매핑: 시작할 때 리더 자세를 기준(0)으로 잡고, 그때부터 움직인 만큼만 OPTi3 에 더한다.
# 그래서 두 로봇의 0° 자세가 달라도 캘리브레이션 없이 쓸 수 있고 시작 순간 튀지 않는다.
TELEOP_START_POSE_DEG = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
# 한 물리 스텝(1/60 s)에 목표 각도가 바뀔 수 있는 최대값 → 최대 약 180 deg/s
TELEOP_MAX_STEP_DEG = 3.0
# OPTi3 관절 제한(USD 기준 ±180°) 안쪽으로 여유를 둔 값
TELEOP_JOINT_LIMIT_DEG = 170.0
# 이 시간(초) 동안 데이터가 안 오면 현재 자세를 유지한다
TELEOP_TIMEOUT_S = 0.5
