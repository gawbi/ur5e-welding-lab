# CLAUDE.md

한성대-포스코 용접로봇팀(1팀) 프로젝트. 이 폴더에서 Claude Code를 시작하면 이 파일이 자동으로 읽힌다.

## 진행 방식 (가장 중요)
- 사용자는 우분투·Isaac Sim 초보이고, **직접 해보면서 배우는 것**이 목적이다.
- 명령어는 사용자가 직접 실행하고 터미널 출력을 붙여넣는다. Claude가 혼자 실행하거나 진행하지 않는다.
- 코드는 한 번에 다 만들지 말고 단계별로, 왜 그렇게 하는지 설명하면서 진행한다.
- 설명은 한국어로 한다.
- 커밋과 푸시는 사용자가 요청할 때만 한다.

## 목표
- 최종: Isaac Sim에서 UR5e로 용접 작업 구현 → 데이터 수집 → VLA 학습 → 로봇이 스스로 용접
- 현재 과제: 코드로 로봇을 구동하며 다양한 동작 실험하기 (관절 구동 → tool0 직선 경로)

## 환경
- ASUS ROG Strix G16, RTX 5070 Ti Laptop (VRAM 12GB), **RAM 16GB** + 스왑 32GB → 메모리를 많이 쓰는 방식은 피한다
- Ubuntu 24.04, NVIDIA 드라이버 580.178.04, `prime-select nvidia` (on-demand 모드에서는 Segmentation fault가 났음)
- Isaac Sim 5.1.0 (pip 설치), Python 3.11 가상환경 `~/isaacsim_env`
- ROS 2는 미설치 ("ROS2 Bridge startup failed" 경고는 무시). 팀 공통 Docker 환경 배포 예정

## 실행
```bash
source ~/isaacsim_env/bin/activate
cd ~/welding_robot
python scripts/joint_motion_demo.py              # 실험 1: 관절 순차 구동
python scripts/linear_path_demo.py               # 실험 2: tool0 직선 경로
# 옵션: --headless (창 없이), --keep-open (끝나도 창 유지)
```

## Isaac Sim 5.1 API 주의사항
- 반드시 5.1 API(`isaacsim.*`)를 쓴다. `omni.isaac.*`는 deprecated다. 불확실한 API는 설치본에서 확인한다:
  `~/isaacsim_env/lib/python3.11/site-packages/isaacsim/exts/`
- `SimulationApp`을 다른 `isaacsim.*` import보다 **먼저** 생성해야 한다.
- 스크립트 이름을 `inspect.py`처럼 파이썬 표준 모듈 이름과 같게 지으면 import가 깨진다.
- `simulation_app.close()`는 프로세스를 바로 끝내므로 예외는 그 전에 `traceback.print_exc()`로 출력한다.
- `ArticulationKinematicsSolver.compute_end_effector_pose()`는 (위치, **3x3 회전행렬**)을 반환한다. IK에 넣을 때는 `rot_matrix_to_quat()`로 변환한다.
- `world.scene.add_default_ground_plane()`은 온라인 에셋을 받으므로 `isaacsim.core.api.objects.GroundPlane`을 쓴다.

## 로봇 정보 (확인된 사실)
- 로봇 USD: `/home/ga/urdf_files_dataset/urdf_files/ros-industrial/xacro_generated/universal_robots/ur_description/urdf/ur5e/ur5e.usd`
  (팀 URDF를 GUI URDF Importer로 변환, Static Base)
- Stage 경로: `/World/ur5e_robot`, articulation root는 `/World/ur5e_robot/root_joint`
- 관절: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3 (`_joint` 접미사)
- 임포트된 Drive 강성이 매우 낮아(1~1000) 중력에 처진다 → 코드에서 `set_gains`로 kp=1e4, kd=1e3을 준다
- IK는 Isaac Sim 내장 Lula 설정 `"UR5e"`를 사용하고, 말단 프레임은 `tool0`이다
- 장면 파일 `~/ur5e_scene.usd`에도 로봇과 GroundPlane이 있지만, 스크립트는 로봇 USD를 직접 참조한다
- base_link visuals의 "Unresolved reference" 경고는 임포트 결과물 문제다. 동작에는 영향 없음

## 현재 상태 (2026-10-03)
- `joint_motion_demo.py`: headless 실행 시 모든 자세에서 목표 각도와 0.5° 이내로 일치
- `linear_path_demo.py`: 30cm 직선, 최대 오차 약 3mm (z 방향 처짐), IK 실패 0
- 사용자가 GUI로 직접 실행하고 코드를 이해하는 단계는 아직 시작 전
- 실험 2 시작 자세(`WELD_READY_POSE_DEG`)에서 툴이 아래를 향하는지 GUI로 확인 필요

## 코드 컨벤션
- 팀 컨벤션(roboseasy_code_convention) 내용은 아직 받지 못했다. 받으면 여기에 추가하고 기존 코드를 맞춘다.
- 그 전까지는 PEP 8, 타입 힌트, docstring, 상수는 `UPPER_CASE`, 설정값은 `scripts/robot_config.py`에 모은다.
