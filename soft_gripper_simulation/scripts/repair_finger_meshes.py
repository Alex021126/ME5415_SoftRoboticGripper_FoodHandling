from pathlib import Path

import trimesh


ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = ROOT / "meshes"
VOXEL_PITCH = 3.0


def repair_mesh(source_name: str, target_name: str) -> None:
    source = MESH_DIR / source_name
    target = MESH_DIR / target_name

    source_mesh = trimesh.load_mesh(source, process=False)
    voxel_grid = source_mesh.voxelized(VOXEL_PITCH).fill()
    mesh = voxel_grid.marching_cubes
    mesh.update_faces(mesh.unique_faces())
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.remove_unreferenced_vertices()
    mesh.process(validate=True)

    if not mesh.is_watertight:
        raise RuntimeError(f"Repaired mesh is still not watertight: {source}")

    mesh.export(target)
    print(f"Repaired {source.name} -> {target.name}")
    print(
        f"  pitch={VOXEL_PITCH} vertices={len(mesh.vertices)} faces={len(mesh.faces)} "
        f"watertight={mesh.is_watertight}"
    )


def main() -> None:
    repair_mesh("left_finger.STL", "left_finger_repaired.stl")
    repair_mesh("right_finger.STL", "right_finger_repaired.stl")


if __name__ == "__main__":
    main()
