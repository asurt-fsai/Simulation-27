#!/usr/bin/env python3
"""Convert a local UE Viewer glTF export of the ASURT CARLA FSAI mesh to Gazebo OBJ files."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image


AXES = np.array(((1, 0, 0), (0, 0, 1), (0, -1, 0)), dtype=float)
WHEELS = {
    "_005": ("front_left", "Wheel_Front_Left"),
    "_008": ("front_right", "Wheel_Front_Right"),
    "_004": ("rear_left", "Wheel_Rear_Left"),
    "": ("rear_right", "Wheel_Rear_Right"),
}
MATERIALS = {"body": (.94, .94, .94), "metal": (.59, .60, .61),
             "rim": (.48, .51, .52), "tire": (.036, .039, .041),
             "black": (.024, .027, .028), "camera": (.12, .13, .15)}


# VehicleMesh child decal components in the installed fasi_asu Blueprint.
# Locations and half-extents are in Unreal cm; rotations are pitch/yaw/roll.
DECALS = (
    ("asurt", (-92.81773, -2.05444, 33.02798), (-69.49479, 359.99182, 90.), (.75, .75, .75)),
    ("asurt", (2.80537, .73686, 55.16303), (.02175, 269.98575, 90.12932), (.25, .25, .25)),
    ("asurt", (2.80370, -5.48111, 55.16540), (-.02694, 87.74414, 89.87128), (.25, .25, .25)),
    ("arl", (145.68501, -1.51980, 32.82505), (-89.38834, 250.81194, -161.68332),
     (-1.10873, -1.10873, -1.10873)),
    ("asurt", (168.38412, -1.39174, 26.23692), (-57.15150, 179.99989, 449.99994),
     (.75, .68009, .65982)),
)
UE_TO_ROS = np.array((1., -1., 1.))


def accessor(data, binary, index):
    item = data["accessors"][index]
    view = data["bufferViews"][item["bufferView"]]
    dtype = np.dtype({5123: "<u2", 5125: "<u4", 5126: "<f4"}[item["componentType"]])
    width = {"SCALAR": 1, "VEC3": 3}[item["type"]]
    offset = view.get("byteOffset", 0) + item.get("byteOffset", 0)
    stride = view.get("byteStride", dtype.itemsize * width)
    return np.ndarray((item["count"], width), dtype=dtype, buffer=binary,
                      offset=offset, strides=(stride, dtype.itemsize)).copy()


def clip_face(polygon, axis, sign):
    result = []
    for previous, current in zip(polygon[-1:] + polygon[:-1], polygon):
        previous_distance = 1. - sign * previous[0, axis]
        current_distance = 1. - sign * current[0, axis]
        if (previous_distance >= 0.) != (current_distance >= 0.):
            weight = previous_distance / (previous_distance - current_distance)
            result.append(previous + weight * (current - previous))
        if current_distance >= 0.:
            result.append(current)
    return result


def decal_sections(vertices, normals, faces):
    for material, location, rotation, scale in DECALS:
        pitch, yaw, roll = np.deg2rad(rotation)
        cp, cy, cr = np.cos((pitch, yaw, roll))
        sp, sy, sr = np.sin((pitch, yaw, roll))
        axes = np.array(((cp*cy, cp*sy, sp),
                         (sr*sp*cy-cr*sy, sr*sp*sy+cr*cy, -sr*cp),
                         (-(cr*sp*cy+sr*sy), cy*sr-cr*sp*sy, cr*cp))) * UE_TO_ROS
        origin = np.array(location) * UE_TO_ROS / 100.
        extent = np.array((.08, .12, .12)) * scale
        local = ((vertices - origin) @ axes.T) / extent
        triangles = local[faces]
        overlaps = np.all(np.min(triangles, axis=1) <= 1., axis=1) & np.all(
            np.max(triangles, axis=1) >= -1., axis=1)
        positions, directions, uv, indices = [], [], [], []
        for face in faces[overlaps]:
            polygon = [np.stack((local[i], vertices[i], normals[i])) for i in face]
            for axis in range(3):
                for sign in (-1., 1.):
                    if polygon:
                        polygon = clip_face(polygon, axis, sign)
            if len(polygon) < 3:
                continue
            offset = len(positions)
            for coord, vertex, normal in polygon:
                positions.append(vertex + .0006 * normal)
                directions.append(normal)
                sign = -1. if material == "arl" else 1.
                uv.append(((1. - sign * coord[2]) / 2., (1. + sign * coord[1]) / 2.))
            indices.extend((offset, offset + i, offset + i + 1) for i in range(1, len(polygon) - 1))
        if not indices:
            raise ValueError(f"No body surface in the {material} decal box at {location}.")
        yield f"decal_{material}", np.asarray(positions), np.asarray(directions), np.asarray(indices), np.asarray(uv)


def convert(source, destination, decals=None):
    data = json.loads(source.read_text())
    nodes = {node["name"]: node for node in data["nodes"]}
    base = np.array(nodes["Vehicle_Base"]["translation"])
    binary = (source.parent / data["buffers"][0]["uri"]).read_bytes()
    grouped = {}
    for primitive in data["meshes"][0]["primitives"]:
        name = data["materials"][primitive["material"]]["name"]
        material = name.split("_")[0]
        target, origin = "chassis", np.zeros(3)
        if material in {"tire", "rim"}:
            target, bone = WHEELS[name[len(material):]]
            origin = base + np.array(nodes[bone]["translation"])
        material = material if material in MATERIALS else "metal"
        attributes = primitive["attributes"]
        vertices = (accessor(data, binary, attributes["POSITION"]) - origin) @ AXES
        normals = accessor(data, binary, attributes["NORMAL"]) @ AXES
        faces = accessor(data, binary, primitive["indices"]).reshape(-1, 3)
        sections = grouped.setdefault(target, [])
        sections.append((material, vertices, normals, faces, None))
        if material == "body" and decals:
            sections.extend(decal_sections(vertices, normals, faces))

    if set(grouped) != {"chassis", "front_left", "front_right", "rear_left", "rear_right"}:
        raise ValueError("The export did not contain the expected chassis and four wheel sections.")
    destination.mkdir(parents=True, exist_ok=True)
    for name, sections in grouped.items():
        with (destination / f"{name}.obj").open("w") as stream:
            stream.write(f"# ASURT CARLA FSAI mesh, metres, ROS axes\nmtllib fsai.mtl\no {name}\n")
            offset = uv_offset = 1
            for material, vertices, normals, faces, uv in sections:
                stream.write(f"g {material}\nusemtl {material}\n")
                np.savetxt(stream, vertices, fmt="v %.6f %.6f %.6f")
                np.savetxt(stream, normals, fmt="vn %.6f %.6f %.6f")
                if uv is not None:
                    np.savetxt(stream, uv, fmt="vt %.6f %.6f")
                for face in faces:
                    corners = (f"{i + offset}/{i + uv_offset if uv is not None else ''}/{i + offset}" for i in face)
                    stream.write("f " + " ".join(corners) + "\n")
                if uv is not None:
                    uv_offset += len(uv)
                offset += len(vertices)
    with (destination / "fsai.mtl").open("w") as stream:
        for name, diffuse in MATERIALS.items():
            r, g, b = diffuse
            stream.write(f"newmtl {name}\nKa {r} {g} {b}\n")
            if name == "body" and decals:
                stream.write("Kd 1 1 1\nillum 2\nmap_Kd white_paint.png\n\n")
            else:
                stream.write(f"Kd {r} {g} {b}\nillum 2\n\n")
        if decals:
            white = round(MATERIALS["body"][0] * 255)
            Image.new("RGB", (4, 4), (white, white, white)).save(destination / "white_paint.png")
            for name in sorted({entry[0] for entry in DECALS}):
                with Image.open(decals / f"{name}.png") as logo:
                    logo = logo.convert("RGBA")
                    paint = Image.new("RGBA", logo.size, (white, white, white, 255))
                    Image.alpha_composite(paint, logo).convert("RGB").save(destination / f"{name}_paint.png")
                stream.write(f"newmtl decal_{name}\nKa .94 .94 .94\nKd 1 1 1\nillum 2\n"
                             f"map_Kd {name}_paint.png\n\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--decals", type=Path, help="Directory of asurt.png and arl.png exported from CARLA")
    args = parser.parse_args()
    convert(args.source, args.destination, args.decals)
