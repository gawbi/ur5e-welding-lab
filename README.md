# welding_robot

한성대-포스코 용접로봇팀(1팀) — Isaac Sim 5.1 에서 UR5e 로 용접 작업을 구현하기 위한 프로젝트.

## 환경
- Ubuntu 24.04, Isaac Sim 5.1.0 (pip), Python 3.11 가상환경 `~/isaacsim_env`
- 로봇: 팀 URDF(`ur_description/urdf/ur5e.urdf`)를 URDF Importer 로 변환한 `ur5e/ur5e.usd`
  (경로는 `scripts/robot_config.py` 의 `ROBOT_USD_PATH`)

## 폴더 구조
```
welding_robot/
├── scripts/
│   ├── robot_config.py        # 경로·관절 이름·자세·게인 등 설정값
│   ├── sim_utils.py           # 장면 구성, 관절 이동, 각도 출력 헬퍼
│   ├── joint_motion_demo.py   # [실험 1] 관절 순차 구동 + 각도 출력
│   └── linear_path_demo.py    # [실험 2] tool0 직선 경로 추종 (Lula IK)
├── assets/                    # 팀 공용 USD 등 (큰 파일은 올리지 말 것)
├── docs/                      # 실험 기록
└── logs/                      # 실행 로그 (Git 제외)
```

## 실행
```bash
source ~/isaacsim_env/bin/activate
cd ~/welding_robot

python scripts/joint_motion_demo.py              # GUI
python scripts/joint_motion_demo.py --headless   # 창 없이 (메모리 절약)
python scripts/linear_path_demo.py --keep-open   # 끝나도 창 유지
```
