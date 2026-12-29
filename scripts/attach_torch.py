"""OPTi3 손목(link6)에 용접 토치를 올바른 크기·위치로 장착한 장면을 만든다.

문제 원인:
    다운로드한 토치 USD 는 메시 좌표가 m 단위·Z-up 인데, 파일 정보(metadata)에는
    cm 단위(metersPerUnit=0.01)·Y-up 으로 적혀 있다. 그래서 Isaac Sim 이 단위를 맞춘다며
    scale 0.01 을 자동으로 끼워 넣어 토치가 아주 작게 보였다.

이 스크립트가 하는 일:
    1. 토치 USD 의 단위 정보를 m·Z-up 으로 바로잡은 사본을 assets/ 에 저장한다.
    2. 장면(posco.usd)을 열어 토치가 그 사본을 참조하도록 바꾸고,
       손목 끝면 위치·회전 0·스케일 1 로 다시 놓는다.
    3. 토치 끝(와이어 끝)에 weld_tip 이라는 빈 Xform 을 만든다 (나중에 IK 목표 프레임으로 사용).
    4. 결과를 새 파일(posco_torch.usd)로 저장한다. 원본 posco.usd 는 그대로 둔다.

실행:
    source ~/isaacsim_env/bin/activate
    cd ~/welding_robot
    python scripts/attach_torch.py
그 다음 Isaac Sim GUI 에서 File > Open 으로 ~/posco_torch.usd 를 연다.
"""

import argparse
import os
import traceback
from pathlib import Path

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="OPTi3 용접 토치 장착")
parser.add_argument("--scene", type=Path, default=None, help="입력 장면 (기본: ~/posco.usd)")
parser.add_argument("--output", type=Path, default=None, help="출력 장면 (기본: ~/posco_torch.usd)")
args, _ = parser.parse_known_args()

# pxr(USD 라이브러리)도 Kit 앱이 떠 있어야 불러올 수 있으므로 SimulationApp 을 먼저 만든다.
simulation_app = SimulationApp({"headless": True})

from pxr import Gf, Sdf, Usd, UsdGeom  # noqa: E402

import robot_config as cfg  # noqa: E402

# 토치 메시가 m 단위가 맞는지 확인하는 기준: 짧은 토치 길이는 0.1 ~ 1 m 사이여야 한다.
TORCH_LENGTH_RANGE_M = (0.1, 1.0)
WELD_TIP_NAME = "weld_tip"


def fix_torch_asset(source: Path, destination: Path) -> None:
    """토치 USD 의 단위 정보를 메시 좌표에 맞게(m, Z-up) 고친 사본을 저장한다."""
    if not source.is_file():
        raise FileNotFoundError(f"토치 USD 가 없습니다: {source}")

    stage = Usd.Stage.Open(str(source))
    print(
        f"[원본 토치] metersPerUnit={UsdGeom.GetStageMetersPerUnit(stage)}, "
        f"upAxis={UsdGeom.GetStageUpAxis(stage)}",
        flush=True,
    )

    # 메시 좌표가 정말 m 단위인지 크기로 확인한다 (cm 였다면 길이가 수십이 나온다).
    bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    size = bbox_cache.ComputeUntransformedBound(stage.GetDefaultPrim()).ComputeAlignedRange().GetSize()
    longest = max(size)
    low, high = TORCH_LENGTH_RANGE_M
    if not low <= longest <= high:
        raise RuntimeError(f"토치 길이가 {longest:.3f} 로 m 단위가 아닌 것 같습니다. 원본을 확인하세요.")
    print(f"[원본 토치] 메시 크기(m) X={size[0]:.3f}, Y={size[1]:.3f}, Z={size[2]:.3f}", flush=True)

    destination.parent.mkdir(parents=True, exist_ok=True)
    stage.Export(str(destination))

    fixed_stage = Usd.Stage.Open(str(destination))
    UsdGeom.SetStageMetersPerUnit(fixed_stage, UsdGeom.LinearUnits.meters)
    UsdGeom.SetStageUpAxis(fixed_stage, UsdGeom.Tokens.z)
    fixed_stage.GetRootLayer().Save()
    print(f"[토치 사본] m·Z-up 으로 고쳐 저장: {destination}", flush=True)


def clear_xform_ops(prim: Usd.Prim) -> None:
    """GUI 에서 넣은 값과 자동으로 생긴 unitsResolve 를 포함해 모든 xformOp 를 지운다."""
    UsdGeom.Xformable(prim).ClearXformOpOrder()
    for attribute in prim.GetAttributes():
        if attribute.GetName().startswith("xformOp:"):
            prim.RemoveProperty(attribute.GetName())


def set_pose(prim: Usd.Prim, translation_m: tuple) -> None:
    """회전 0, 스케일 1 로 위치만 지정한다.

    토치 USD 안에 이미 translate(double), orient·scale(float) 속성이 있어서
    같은 정밀도(precision)로 맞춰야 오류가 나지 않는다.
    """
    xformable = UsdGeom.Xformable(prim)
    xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*translation_m))
    xformable.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(1.0))
    xformable.AddScaleOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(1.0))


def attach_torch(scene: Path, output: Path, torch_asset: Path) -> None:
    """장면의 토치를 고친 사본으로 바꿔 손목 끝면에 장착하고 새 파일로 저장한다."""
    if not scene.is_file():
        raise FileNotFoundError(f"장면 파일이 없습니다: {scene}")

    stage = Usd.Stage.Open(str(scene))
    torch_prim = stage.GetPrimAtPath(cfg.TORCH_PRIM_PATH)
    if not torch_prim.IsValid():
        raise RuntimeError(
            f"{cfg.TORCH_PRIM_PATH} 가 없습니다. GUI 에서 토치를 link6/tcp 아래로 끌어다 놓았는지 확인하세요."
        )

    # 1) 잘못된 원본을 가리키던 payload 를 지우고 고친 사본을 reference 로 연결한다.
    #    출력 파일 기준 상대 경로로 넣어야 폴더를 옮겨도 덜 깨진다.
    torch_prim.GetPayloads().ClearPayloads()
    torch_prim.GetReferences().ClearReferences()
    relative_path = os.path.relpath(torch_asset, output.parent)
    torch_prim.GetReferences().AddReference(relative_path)

    # 2) 손목 끝면 위치, 회전 0, 스케일 1 (토치 원점이 장착면이므로 이것만으로 맞는다)
    clear_xform_ops(torch_prim)
    set_pose(torch_prim, cfg.TORCH_MOUNT_OFFSET_M)

    # 3) 와이어 끝에 weld_tip 프레임을 만든다 (토치의 형제 prim → link6 와 함께 움직임)
    tip_path = torch_prim.GetParent().GetPath().AppendChild(WELD_TIP_NAME)
    tip_prim = UsdGeom.Xform.Define(stage, tip_path).GetPrim()
    clear_xform_ops(tip_prim)
    tip_in_tcp = Gf.Vec3d(*cfg.TORCH_MOUNT_OFFSET_M) + Gf.Vec3d(*cfg.TORCH_TIP_OFFSET_M)
    set_pose(tip_prim, tuple(tip_in_tcp))

    # 원본 장면이 있던 폴더 기준 상대 경로(로봇 USD 등)가 깨지지 않도록 같은 폴더에 저장한다.
    if output.parent.resolve() != scene.parent.resolve():
        raise ValueError("출력 파일은 입력 장면과 같은 폴더에 두어야 상대 경로가 유지됩니다.")
    stage.GetRootLayer().Export(str(output))

    report(Usd.Stage.Open(str(output)), tip_path)
    print(f"[저장] {output}", flush=True)


def report(stage: Usd.Stage, tip_path: Sdf.Path) -> None:
    """장착 결과를 월드 좌표로 출력해 눈으로 검산할 수 있게 한다."""
    torch_prim = stage.GetPrimAtPath(cfg.TORCH_PRIM_PATH)
    bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    torch_box = bbox_cache.ComputeWorldBound(torch_prim).ComputeAlignedRange()
    tip_world = UsdGeom.Xformable(stage.GetPrimAtPath(tip_path)).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default()
    ).ExtractTranslation()

    print("==== 토치 장착 결과 (월드 좌표, m) ====", flush=True)
    print(f"토치 범위 min={tuple(round(v, 4) for v in torch_box.GetMin())}", flush=True)
    print(f"토치 범위 max={tuple(round(v, 4) for v in torch_box.GetMax())}", flush=True)
    print(f"토치 크기     {tuple(round(v, 4) for v in torch_box.GetSize())}", flush=True)
    print(f"weld_tip 위치 {tuple(round(v, 4) for v in tip_world)}", flush=True)


def main() -> None:
    scene = (args.scene or cfg.OPTI3_SCENE_PATH).expanduser().resolve()
    output = (args.output or cfg.OPTI3_TORCH_SCENE_PATH).expanduser().resolve()
    fix_torch_asset(cfg.TORCH_SOURCE_USD_PATH, cfg.TORCH_ASSET_USD_PATH)
    attach_torch(scene, output, cfg.TORCH_ASSET_USD_PATH)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        # simulation_app.close() 는 프로세스를 바로 끝내므로 예외를 먼저 출력한다.
        traceback.print_exc()
    finally:
        simulation_app.close()
