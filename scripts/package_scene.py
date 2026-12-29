"""토치를 붙인 OPTi3 장면을 다른 사람에게 보낼 수 있게 한 폴더 + zip 으로 묶는다.

장면(posco_torch.usd)은 이 PC 의 폴더 구조(./indy-ros2/..., welding_robot/assets/...)를
상대 경로로 참조하고 있어서 파일만 모아 보내면 로봇·토치를 찾지 못한다.
그래서 필요한 파일을 한 폴더에 복사하고, 장면 안의 참조 경로를 그 폴더 기준으로 바꾼다.

결과 폴더 구조:
    opti3_welding_scene/
    ├── posco_torch.usd                 ← 이 파일을 연다
    ├── robot/opti3/opti3.usd           (+ configuration/*.usd, 메시 포함)
    ├── assets/opti3_weld_torch_short.usd
    └── README.txt

실행:
    source ~/isaacsim_env/bin/activate
    cd ~/welding_robot
    python scripts/package_scene.py
"""

import argparse
import shutil
import traceback
from pathlib import Path

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="토치 장착 장면 묶기")
parser.add_argument("--output-dir", type=Path, default=Path.home() / "opti3_welding_scene")
args, _ = parser.parse_known_args()

# pxr(USD 라이브러리)도 Kit 앱이 떠 있어야 불러올 수 있으므로 SimulationApp 을 먼저 만든다.
simulation_app = SimulationApp({"headless": True})

from pxr import Sdf, UsdUtils  # noqa: E402

import robot_config as cfg  # noqa: E402

ROBOT_USD_DIR = Path.home() / "indy-ros2/indy_description/urdf_local/opti3"
PACKAGE_ROBOT_DIR = "robot/opti3"
PACKAGE_ASSET_DIR = "assets"
# Isaac Sim 에 기본으로 들어 있는 재질이라 보낼 필요가 없는 파일
BUILTIN_ASSETS = {"OmniPBR.mdl"}

README_TEXT = """OPTi3 + 용접 토치(OPTi3_weld_torch_short) 장면

열기: Isaac Sim 5.1 에서 File > Open → 이 폴더의 posco_torch.usd
  - 폴더 구조를 바꾸지 말고 통째로 두고 열어야 한다 (내부 파일을 상대 경로로 참조함).
  - 로봇: /World/indy (Neuromeka OPTi3, 관절 joint0~joint5)
  - 토치: /World/indy/link6/tcp/OPTi3_weld_torch_short (손목 끝면, link6 기준 z=0.0477 m)
  - 토치 끝(와이어 끝) 프레임: /World/indy/link6/tcp/weld_tip

주의: 임포트된 관절 Drive 강성이 매우 낮아 그냥 Play 하면 로봇이 중력에 처진다.
      코드에서 게인을 kp=1e4, kd=1e3 (rad 기준) 정도로 올려서 쓴다.
"""


def copy_files(output_dir: Path) -> tuple:
    """필요한 파일을 패키지 폴더로 복사하고 (장면, 로봇, 토치) 의 새 경로를 반환한다."""
    if output_dir.exists():
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True)

    scene = output_dir / cfg.OPTI3_TORCH_SCENE_PATH.name
    shutil.copy2(cfg.OPTI3_TORCH_SCENE_PATH, scene)
    # opti3.usd 와 configuration/ 폴더를 통째로 복사한다 (서로 상대 경로로 참조하므로 구조 유지).
    shutil.copytree(ROBOT_USD_DIR, output_dir / PACKAGE_ROBOT_DIR)
    torch = output_dir / PACKAGE_ASSET_DIR / cfg.TORCH_ASSET_USD_PATH.name
    torch.parent.mkdir(parents=True)
    shutil.copy2(cfg.TORCH_ASSET_USD_PATH, torch)
    (output_dir / "README.txt").write_text(README_TEXT, encoding="utf-8")
    return scene, output_dir / PACKAGE_ROBOT_DIR / "opti3.usd", torch


def repoint_references(scene: Path, robot_usd: Path, torch_usd: Path) -> None:
    """복사한 장면 안의 참조 경로를 패키지 폴더 기준 상대 경로로 바꾼다."""
    # 원래 장면에서 각 참조가 실제로 가리키던 파일(절대 경로) → 패키지 안의 새 상대 경로
    new_paths = {
        (ROBOT_USD_DIR / "opti3.usd").resolve(): "./" + robot_usd.relative_to(scene.parent).as_posix(),
        cfg.TORCH_ASSET_USD_PATH.resolve(): "./" + torch_usd.relative_to(scene.parent).as_posix(),
    }
    original_dir = cfg.OPTI3_TORCH_SCENE_PATH.parent

    def remap(asset_path: str) -> str:
        if not asset_path or asset_path in BUILTIN_ASSETS:
            return asset_path
        original = (original_dir / asset_path).resolve()
        return new_paths.get(original, asset_path)

    layer = Sdf.Layer.FindOrOpen(str(scene))
    UsdUtils.ModifyAssetPaths(layer, remap)
    layer.Save()


def check_dependencies(scene: Path, package_dir: Path) -> None:
    """패키지 장면이 패키지 폴더 밖의 파일을 참조하지 않는지 확인한다."""
    layers, _, unresolved = UsdUtils.ComputeAllDependencies(str(scene))
    outside = [layer.realPath for layer in layers if not Path(layer.realPath).is_relative_to(package_dir)]
    missing = [path for path in unresolved if Path(path).name not in BUILTIN_ASSETS]
    if outside or missing:
        raise RuntimeError(f"패키지 밖 참조: {outside}, 찾지 못한 파일: {missing}")
    print(f"[확인] 참조 파일 {len(layers)}개가 모두 패키지 안에 있습니다.", flush=True)


def main() -> None:
    output_dir = args.output_dir.expanduser().resolve()
    scene, robot_usd, torch_usd = copy_files(output_dir)
    repoint_references(scene, robot_usd, torch_usd)
    check_dependencies(scene, output_dir)

    zip_path = shutil.make_archive(str(output_dir), "zip", root_dir=output_dir.parent, base_dir=output_dir.name)
    size_mb = Path(zip_path).stat().st_size / 1e6
    print(f"[폴더] {output_dir}", flush=True)
    print(f"[zip] {zip_path} ({size_mb:.1f} MB)", flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        # simulation_app.close() 는 프로세스를 바로 끝내므로 예외를 먼저 출력한다.
        traceback.print_exc()
    finally:
        simulation_app.close()
