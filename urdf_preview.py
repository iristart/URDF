# -*- coding: utf-8 -*-
"""
URDF Previewer with Diagnostics (PyBullet GUI, Python 3.9)
- package:// の安全置換
- メッシュ存在チェック & .dae 警告
- AABB からカメラ自動センタリング
- plane.urdf を絶対パスで安全に読み込み（見つからなければスキップ）
"""

import os, re, time, traceback
from pathlib import Path
from typing import Optional, List
import tkinter as tk
from tkinter import filedialog

import pybullet as p
import pybullet_data


def log(*a): print(*a, flush=True)


def select_root_dir() -> Path:
    log("Starting script...\nOpening directory selection dialog...")
    root = tk.Tk(); root.withdraw()
    d = filedialog.askdirectory(title="URDFのあるフォルダ、またはプロジェクトのルートを選択")
    if not d: raise RuntimeError("フォルダが選択されませんでした。")
    sel = Path(d)
    log(f"Directory selected: {sel.as_posix()}")
    return sel


def find_urdf_and_meshes(root: Path):
    log("Searching for URDF directory...")
    urdf_dir = root / "urdf" if (root / "urdf").is_dir() else None
    urdf_file = None
    if urdf_dir:
        cands = sorted(urdf_dir.glob("*.urdf"))
        if cands: urdf_file = cands[0]; log(f"URDF file found: {urdf_file}")
    if not urdf_file:
        log("URDF not found in root/urdf. Searching recursively...")
        rec = sorted(root.rglob("*.urdf"))
        if rec: urdf_file = rec[0]; urdf_dir = urdf_file.parent; log(f"URDF file found: {urdf_file}")
        else: raise FileNotFoundError("URDFファイルが見つかりませんでした。")

    log("Searching for meshes directory...")
    meshes_dir = None
    for c in [root/"meshes", urdf_dir.parent/"meshes", urdf_dir/"meshes"]:
        if c.is_dir(): meshes_dir = c; break
    if not meshes_dir:
        hits = list(urdf_dir.parent.rglob("meshes"))
        if hits: meshes_dir = hits[0]
    if meshes_dir: log(f"Meshes directory found: {meshes_dir}")
    else: log("Meshes directory not found. 相対パス解決と追加サーチパスで試みます。")

    return urdf_file, urdf_dir, meshes_dir


def safe_replace_package_paths(urdf_text: str, root_dir: Path, meshes_dir: Optional[Path]) -> str:
    root_posix = root_dir.as_posix()
    txt = urdf_text
    if meshes_dir is not None and meshes_dir.exists():
        meshes_posix = meshes_dir.as_posix()
        txt = re.compile(r'package://[^/]+/meshes', re.I).sub(lambda m: meshes_posix, txt)
    txt = re.compile(r'package://[^/]+/', re.I).sub(lambda m: root_posix + '/', txt)
    return txt


def extract_mesh_paths(urdf_text_fixed: str) -> List[str]:
    return re.findall(r'filename\s*=\s*"([^"]+)"', urdf_text_fixed, flags=re.I)


def write_temp_urdf(fixed_text: str, urdf_dir: Path) -> Path:
    tmp = urdf_dir / "_temp_fixed_preview.urdf"
    tmp.write_text(fixed_text, encoding="utf-8")
    log(f"Temporary URDF written: {tmp}")
    return tmp


def aabb_focus(robot_id: int):
    mins, maxs = [], []
    for i in range(-1, p.getNumJoints(robot_id)):
        try:
            aabb = p.getAABB(robot_id, i)
            if aabb: mins.append(aabb[0]); maxs.append(aabb[1])
        except Exception:
            pass
    if not mins: return
    minx = min(m[0] for m in mins); miny = min(m[1] for m in mins); minz = min(m[2] for m in mins)
    maxx = max(m[0] for m in maxs); maxy = max(m[1] for m in maxs); maxz = max(m[2] for m in maxs)
    cx, cy, cz = (minx+maxx)/2, (miny+maxy)/2, (minz+maxz)/2
    dx, dy, dz = maxx-minx, maxy-miny, maxz-minz
    dist = max(dx, dy, dz) * 2.0 + 0.5
    p.resetDebugVisualizerCamera(cameraDistance=max(dist, 1.0), cameraYaw=45, cameraPitch=-30,
                                 cameraTargetPosition=[cx, cy, cz])


def swap_dae_to_stl_obj(urdf_fixed_text: str, urdf_dir: Path) -> str:
    def repl(m):
        path = m.group(1)
        pth = Path(path)
        abs_p = pth if pth.is_absolute() else (urdf_dir / pth).resolve()
        if abs_p.suffix.lower() == ".dae":
            cand_stl = abs_p.with_suffix(".stl")
            cand_obj = abs_p.with_suffix(".obj")
            if cand_stl.exists():
                new = Path(path).with_suffix(".stl").as_posix()
                print(f"[fix] swap DAE -> STL: {path} -> {new}")
                return f'filename="{new}"'
            if cand_obj.exists():
                new = Path(path).with_suffix(".obj").as_posix()
                print(f"[fix] swap DAE -> OBJ: {path} -> {new}")
                return f'filename="{new}"'
        return m.group(0)

    return re.sub(r'filename\s*=\s*"([^"]+)"', repl, urdf_fixed_text, flags=re.I)


def load_urdf_in_pybullet(temp_urdf: Path, urdf_dir: Path, meshes_dir: Optional[Path]) -> int:
    p.connect(p.GUI)

    # 検索パス（pybullet_data と URDF/meshes）
    data_path = Path(pybullet_data.getDataPath())
    p.setAdditionalSearchPath(data_path.as_posix())
    p.setAdditionalSearchPath(urdf_dir.as_posix())
    if meshes_dir is not None and meshes_dir.exists():
        p.setAdditionalSearchPath(meshes_dir.as_posix())

    p.setGravity(0, 0, -9.81)

    # plane を絶対パスでロード（無ければスキップ）
    plane_path = data_path / "plane.urdf"
    if plane_path.exists():
        try:
            p.loadURDF(plane_path.as_posix(), basePosition=[0, 0, -0.05])
        except Exception as e:
            log(f"[WARN] Failed to load plane: {e}. Continue without plane.")
    else:
        log("[WARN] plane.urdf not found in pybullet_data. Continue without plane.")

    flags = p.URDF_USE_INERTIA_FROM_FILE | p.URDF_MERGE_FIXED_LINKS
    robot = p.loadURDF(temp_urdf.as_posix(), basePosition=[0, 0, 0.2], useFixedBase=False, flags=flags)

    # 可視/衝突シェイプ枚数を出す
    vshapes = p.getVisualShapeData(robot) or []
    ctotal = 0
    for i in range(-1, p.getNumJoints(robot)):
        try:
            cs = p.getCollisionShapeData(robot, i) or []
            ctotal += len(cs)
        except Exception:
            pass
    log(f"[Diagnostics] visual shapes: {len(vshapes)}")
    log(f"[Diagnostics] collision shapes: {ctotal}")

    aabb_focus(robot)
    return robot


def main():
    try:
        root_dir = select_root_dir()
        urdf_file, urdf_dir, meshes_dir = find_urdf_and_meshes(root_dir)

        urdf_text = urdf_file.read_text(encoding="utf-8")
        urdf_fixed = safe_replace_package_paths(urdf_text, root_dir=root_dir, meshes_dir=meshes_dir)

        # 置換後のメッシュ診断
        mesh_paths = extract_mesh_paths(urdf_fixed)
        missing = []
        dae_found = False
        for mp in mesh_paths:
            test = Path(mp)
            if not test.is_absolute(): test = (urdf_dir / mp).resolve()
            if not test.exists(): missing.append(test.as_posix())
            if test.suffix.lower() == ".dae": dae_found = True

        if mesh_paths:
            log("\n[Diagnostics] Found mesh paths in URDF (after replacement):")
            for mp in mesh_paths[:15]: log("  ", mp)
            if len(mesh_paths) > 15: log(f"  ...(+{len(mesh_paths)-15} more)")
        else:
            log("\n[Diagnostics] No <mesh filename=\"...\"> found in URDF visual/collision.")

        if missing:
            log("\n[WARNING] Missing mesh files (first 10 shown):")
            for m in missing[:10]: log("  MISSING:", m)
            log("→ パス置換/追加サーチパス/ファイル配置を見直してください。")

        if dae_found:
            log("\n[NOTE] .dae(COLLADA) が含まれています。PyBulletではSTL/OBJが安定です。")
            log("→ 可能ならメッシュを .stl or .obj に変換し、URDFのfilenameを書き換えてください。")

        # 可能なら .dae → .stl/.obj を自動置換（同名がある場合）
        urdf_fixed = swap_dae_to_stl_obj(urdf_fixed, urdf_dir)

        temp_urdf = write_temp_urdf(urdf_fixed, urdf_dir)
        os.chdir(urdf_dir.as_posix())

        robot = load_urdf_in_pybullet(temp_urdf, urdf_dir, meshes_dir)

        # 原点の座標軸
        p.addUserDebugLine([0,0,0],[0.2,0,0],[1,0,0], 3, 0)
        p.addUserDebugLine([0,0,0],[0,0.2,0],[0,1,0], 3, 0)
        p.addUserDebugLine([0,0,0],[0,0,0.2],[0,0,1], 3, 0)

        while p.isConnected():
            p.stepSimulation()
            time.sleep(1/240)

    except Exception as e:
        print("\n=== ERROR ==="); print(e); traceback.print_exc()
        try: input("\nエラー詳細を確認したら Enter を押して終了します...")
        except Exception: pass
        try:
            if p.isConnected(): p.disconnect()
        except Exception: pass


if __name__ == "__main__":
    main()
