#!/usr/bin/env python3
"""Export the team's competition FBX cones as metre-scale OBJ/MTL pairs."""
import argparse
import ctypes
from pathlib import Path
import tempfile
from math import sqrt
import shutil

MODELS = {
    "blue": ("BlueCone.fbx", False, .228, .325),
    "yellow": ("YellowCone.fbx", False, .228, .325),
    "orange": ("OrangeCone.fbx", True, .228, .325),
    "orange_big": ("LargeOrangeCone.fbx", True, .285, .505),
}


def export_one(library, source, path):
    # aiProcess_Triangulate | aiProcess_JoinIdenticalVertices |
    # aiProcess_PreTransformVertices
    mesh = library.aiImportFile(bytes(source), 0x10a)
    if not mesh:
        raise ValueError(library.aiGetErrorString().decode())
    try:
        if library.aiExportScene(mesh, b"obj", bytes(path), 0):
            raise ValueError(library.aiGetErrorString().decode())
    finally:
        library.aiReleaseImport(mesh)


def normalize(source, output, y_up, width, height):
    def coord(raw):
        x, y, z = (float(part) for part in raw.split()[1:4])
        return (x, -z, y) if y_up else (x, y, z)

    lines = source.read_text().splitlines()
    verts = [coord(row) for row in lines if row.startswith("v ")]
    lo, hi = tuple(map(min, zip(*verts))), tuple(map(max, zip(*verts)))
    origin = ((lo[0]+hi[0])/2, (lo[1]+hi[1])/2, lo[2])
    scales = tuple(dim/(upper-lower) for dim, lower, upper in zip((width, width, height), lo, hi))
    result = []
    for row in lines:
        if row.startswith("v "):
            adjusted = [(value-center)*scale for value,center,scale in zip(coord(row),origin,scales)]
            result.append("v " + " ".join(f"{value:.8f}" for value in adjusted))
        elif row.startswith("vn "):
            adjusted = [value/scale for value,scale in zip(coord(row),scales)]
            length = sqrt(sum(value**2 for value in adjusted))
            result.append("vn " + " ".join(f"{value/length:.8f}" for value in adjusted))
        else:
            result.append(row)
    output.write_text("\n".join(result) + "\n", encoding="utf-8")
    shutil.copyfile(source.with_suffix(".mtl"), output.with_suffix(".mtl"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    library = ctypes.CDLL("libassimp.so.5")
    library.aiImportFile.argtypes = [ctypes.c_char_p, ctypes.c_uint]
    library.aiImportFile.restype = ctypes.c_void_p
    library.aiExportScene.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_uint]
    library.aiReleaseImport.argtypes = [ctypes.c_void_p]
    library.aiReleaseImport.restype = None
    library.aiGetErrorString.restype = ctypes.c_char_p
    args.destination.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="asurt-cone-conversion-") as directory:
        for key, (filename, y_up, width, height) in MODELS.items():
            converted = Path(directory) / f"{key}.obj"
            export_one(library, args.source / filename, converted)
            normalize(converted, args.destination / converted.name, y_up, width, height)


if __name__ == "__main__":
    main()
