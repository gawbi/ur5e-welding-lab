# ur5e-welding-lab

Isaac Sim 5.1 에서 용접 로봇을 다뤄 본 실습 코드다. 한성대-포스코 용접로봇팀(1팀) 활동 중에 만들었다. 두 가지가 들어 있다.

- UR5e 로 관절을 차례로 움직여 보고, 툴 끝이 직선을 따라가게 한 실험 두 개
- 뉴로메카 OPTi3 에 용접 토치를 붙이고, 7축으로 개조한 SO-ARM 리더 팔로 원격조종하는 코드

모두 시뮬레이션이다. 실제 로봇과 실제 용접은 없다.

## 이 저장소에 없는 것

- 로봇 USD, 토치 USD, 장면 파일(`posco.usd`, `posco_torch.usd`)은 올리지 않았다. 스크립트만으로는 바로 실행되지 않는다.
- 직선 경로 오차나 원격조종 지연 같은 측정값은 기록해 두지 않았다. 스크립트가 실행할 때 화면에 출력할 뿐이다.
- 스크립트 주석의 경로(`~/welding_robot`, `/home/ga/...`)는 만든 PC 기준이다.

## 환경

- Ubuntu 24.04, Isaac Sim 5.1.0 (pip), Python 3.11 가상환경 `~/isaacsim_env`
- UR5e 는 팀 URDF(`ur_description/urdf/ur5e.urdf`)를 URDF Importer 로 변환한 `ur5e/ur5e.usd` 를 쓴다. 경로는 `scripts/robot_config.py` 의 `ROBOT_USD_PATH` 에 있다.
- 리더 팔을 읽는 쪽은 lerobot 환경(Python 3.12)에서 따로 돈다. Isaac Sim 환경과 섞어 쓸 수 없어서 두 프로그램이 UDP 로 각도를 주고받는다.

## 파일

UR5e 실험
- `scripts/joint_motion_demo.py`: 실험 1. 관절 6개를 차례로 움직이며 각도를 출력한다.
- `scripts/linear_path_demo.py`: 실험 2. tool0 이 직선을 따라가게 하고(Lula IK) 직선에서 벗어난 오차를 출력한다.
- `scripts/robot_config.py`, `scripts/sim_utils.py`: 설정값과 장면 구성, 관절 이동 헬퍼.

OPTi3 토치 장착
- `scripts/attach_torch.py`: 토치 USD 의 단위 정보가 잘못 적혀 토치가 아주 작게 보이던 문제를 바로잡고 손목에 붙인다.
- `scripts/editor_shake_test.py`: 관절을 흔들어 토치가 손목을 따라오는지 눈으로 확인한다.
- `scripts/package_scene.py`: 장면을 다른 사람에게 보낼 수 있게 한 폴더와 zip 으로 묶는다.

원격조종
- `scripts/so101_leader_sender.py`: 7축 개조 SO-ARM 리더의 모터 각도를 읽어 UDP 로 보낸다. LeRobot 의 SO101Leader 는 모터 6개로 고정돼 있어 Feetech SDK 로 직접 읽는다.
- `scripts/teleop_so101.py`: 받은 각도로 Isaac Sim 의 OPTi3 를 움직인다.
- `scripts/teleop_mapping.py`: 리더 각도를 OPTi3 관절 목표로 바꾸는 계산. 시작 순간의 리더 자세를 기준으로 삼는 상대 매핑이라 두 로봇의 0° 자세가 달라도 된다.
- `scripts/leader_monitor.py`, `scripts/joint_probe.py`, `scripts/editor_joint_probe.py`: 리더 팔과 OPTi3 의 관절을 짝지을 때 어느 관절이 어디이고 어느 쪽이 + 인지 확인하는 도구.

## 실행

```bash
source ~/isaacsim_env/bin/activate
cd ~/welding_robot

python scripts/joint_motion_demo.py              # GUI
python scripts/joint_motion_demo.py --headless   # 창 없이 (메모리 절약)
python scripts/linear_path_demo.py --keep-open   # 끝나도 창 유지
```

원격조종은 lerobot 환경에서 `so101_leader_sender.py` 를 먼저 켜고, Isaac Sim 환경에서 `teleop_so101.py` 를 실행한다.
