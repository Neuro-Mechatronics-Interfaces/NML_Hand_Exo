"""Generate the synthetic MyoHand sample. Browser playback has no Python dependency."""
import argparse
import base64
import gzip
from importlib.metadata import distribution
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np


DIGITS = {
    "Thumb": (("FPL", "OP"), ("EPL", "EPB"), ("cmc_flexion", "mp_flexion", "ip_flexion")),
    "Index": (("FDS2", "FDP2"), ("EDC2", "EIP"), ("mcp2_flexion", "pm2_flexion", "md2_flexion")),
    "Middle": (("FDS3", "FDP3"), ("EDC3",), ("mcp3_flexion", "pm3_flexion", "md3_flexion")),
    "Ring": (("FDS4", "FDP4"), ("EDC4",), ("mcp4_flexion", "pm4_flexion", "md4_flexion")),
    "Pinky": (("FDS5", "FDP5"), ("EDC5", "EDM"), ("mcp5_flexion", "pm5_flexion", "md5_flexion")),
}
COLORS = [(0.95, .63, .35), (.34, .82, .68), (.4, .67, .99), (.77, .55, .96), (.96, .52, .65)]


def pack(values):
    return base64.b64encode(np.asarray(values, dtype="<f4").tobytes()).decode("ascii")


def unit(vector):
    return vector / np.linalg.norm(vector)


def pose(position, rotation):
    quaternion = np.empty(4)
    mujoco.mju_mat2Quat(quaternion, rotation.ravel().copy())
    return np.r_[position, quaternion[[1, 2, 3, 0]]]


def box(size, offset=(0, 0, 0)):
    corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    corners = corners * np.asarray(size) / 2 + offset
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
             (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return np.array([corners[list(tri)] for a, b, c, d in quads for tri in [(a, b, c), (a, c, d)]])


def capsule(size):
    radius, half = size[:2]
    azimuth = np.arange(16) * 2 * np.pi / 16
    rings = [
        np.column_stack([radius * np.sin(t) * np.cos(azimuth),
                         radius * np.sin(t) * np.sin(azimuth),
                         np.full(16, radius * np.cos(t) + side * half)])
        for side, angles in [(1, np.linspace(0, np.pi / 2, 6)), (-1, np.linspace(np.pi / 2, np.pi, 6))]
        for t in angles
    ]
    return np.array([tri for a, b in zip(rings, rings[1:]) for j in range(16)
                     for k in [(j + 1) % 16] for tri in [[a[j], b[j], b[k]], [a[j], b[k], a[k]]]])


def mesh_triangles(model, geometry):
    mesh = model.geom_dataid[geometry]
    vertex, face = model.mesh_vertadr[mesh], model.mesh_faceadr[mesh]
    return model.mesh_vert[vertex:vertex + model.mesh_vertnum[mesh]][
        model.mesh_face[face:face + model.mesh_facenum[mesh]]
    ] * 1000


def line_points(data, tendon, count):
    start, size = data.ten_wrapadr[tendon], data.ten_wrapnum[tendon]
    points = data.wrap_xpos.reshape(-1, 3)[start:start + size] * 1000
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    distance, indices = np.unique(length, return_index=True)
    return np.column_stack([np.interp(np.linspace(0, distance[-1], count), distance, points[indices, i])
                            for i in range(3)])


def export(model_path):
    model_path = model_path.resolve()
    xml = ET.parse(model_path).getroot()
    for include in xml.iter("include"):
        include.set("file", str((model_path.parent / include.get("file")).resolve()))
    compiler = xml.find("compiler")
    for attribute in ("meshdir", "texturedir"):
        if compiler.get(attribute):
            compiler.set(attribute, str((model_path.parent / compiler.get(attribute)).resolve()))
    support = ET.SubElement(xml, "equality")
    for joint in ("pro_sup", "deviation", "flexion"):
        ET.SubElement(support, "joint", joint1=joint, polycoef="0 0 0 0 0", solref=".015 1")
    model = mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    joint = {model.joint(i).name: i for i in range(model.njnt)}
    anchor = lambda name: data.xanchor[joint[name]] * 1000
    up = unit(anchor("mcp3_flexion") - anchor("flexion"))
    across = anchor("mcp2_flexion") - anchor("mcp5_flexion")
    across = unit(across - np.dot(across, up) * up)
    dorsal = np.cross(across, up)
    fingertip = model.geom("3distph").id
    reference = data.geom_xpos[fingertip].copy()
    index = model.jnt_qposadr[joint["mcp3_flexion"]]
    data.qpos[index] = .2
    mujoco.mj_forward(model, data)
    if np.dot(data.geom_xpos[fingertip] - reference, dorsal) > 0:
        across, dorsal = -across, -dorsal
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    meshes, parts, tracks = [], [], {}
    start = 0

    def add(name, group, triangles, color):
        nonlocal start
        normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        length = np.linalg.norm(normal, axis=1)
        keep = length > 1e-8
        normals = np.repeat((normal[keep] / length[keep, None])[:, None], 3, axis=1)
        mesh = np.concatenate([triangles[keep], normals], axis=2).reshape(-1, 6)
        parts.append(dict(id=name, layer=group, start=start, count=len(mesh), color=color, track=name))
        start += len(mesh)
        meshes.append(mesh)
        tracks[name] = []

    geoms = []
    for g in range(model.ngeom):
        name = model.geom(g).name
        if model.geom_bodyid[g] == 0:
            continue
        kind, group = model.geom_type[g], model.geom_group[g]
        if kind == mujoco.mjtGeom.mjGEOM_MESH and name and group == 0:
            layer = "Context" if name in ("body", "humerus") else "Bones"
            triangles = mesh_triangles(model, g)
            color = [.64, .7, .78] if layer == "Context" else [.88, .84, .74]
        elif kind == mujoco.mjtGeom.mjGEOM_CAPSULE and group == 4:
            name = name or "Skin proxy " + str(g)
            layer = "Skin"
            triangles = capsule(model.geom_size[g] * 1000)
            color = [.88, .57, .42]
        else:
            continue
        add(name, layer, triangles, color)
        geoms.append((g, name))

    # Schematic links share the same world-space pin at each end. Their lengths
    # come from the native joint spacings and their offset is shared across a chain.
    links = []
    for (digit, (_, _, joints)), color in zip(DIGITS.items(), COLORS):
        for level, (a, b) in enumerate(zip(joints, joints[1:]), start=1):
            name = f"{digit} link {level}"
            length = np.linalg.norm(anchor(b) - anchor(a))
            add(name, "Linkages", box((4.5, length + 2, 3.2), (0, length / 2, 0)), color)
            links.append((name, a, b))
    add("Dorsal mount", "Linkages", box((57, 24, 4)), [.31, .53, .66])

    paths = [[] for _ in range(model.ntendon)]
    actuators = [([model.actuator(n).id for n in flex], [model.actuator(n).id for n in extend])
                 for flex, extend, _ in DIGITS.values()]
    times = np.arange(0, 6.0001, .01)
    for time in times:
        while data.time + model.opt.timestep / 2 < time:
            for i, (flex, extend) in enumerate(actuators):
                cycle = 2 * np.pi * (data.time / 3 - i * .047)
                data.ctrl[flex] = .34 * max(0, np.sin(cycle)) ** 2
                data.ctrl[extend] = .26 * max(0, -np.sin(cycle)) ** 2
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        for g, name in geoms:
            tracks[name].append(pose(data.geom_xpos[g] * 1000, data.geom_xmat[g].reshape(3, 3)))
        palm_long = unit(anchor("mcp3_flexion") - anchor("flexion"))
        palm_width = anchor("mcp2_flexion") - anchor("mcp5_flexion")
        palm_width = unit(palm_width - np.dot(palm_width, palm_long) * palm_long)
        if np.dot(palm_width, across) < 0:
            palm_width = -palm_width
        palm_normal = np.cross(palm_width, palm_long)
        tracks["Dorsal mount"].append(pose(anchor("mcp3_flexion") - 23 * palm_long + 15 * palm_normal,
            np.column_stack([palm_width, palm_long, palm_normal])))
        for name, a, b in links:
            position = anchor(a) + 13 * palm_normal
            long = unit(anchor(b) - anchor(a))
            transverse = unit(palm_width - np.dot(palm_width, long) * long)
            tracks[name].append(pose(position, np.column_stack([transverse, long, np.cross(transverse, long)])))
        for i in range(model.ntendon):
            paths[i].append(line_points(data, i, 12))

    return dict(version=1, description="MyoHand arm and hand • synthetic muscle drive • schematic five-digit linkages",
                times=times.round(5).tolist(), camera=np.stack([across, up, dorsal]).tolist(),
                vertices=pack(np.concatenate(meshes)), parts=parts,
                tracks={name: pack(values) for name, values in tracks.items()},
                paths=[dict(id=model.tendon(i).name, layer="Muscles", count=12, color=[.87, .39, .89],
                            values=pack(values)) for i, values in enumerate(paths)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--output", type=Path, default=Path(__file__).with_name("myohand.js"))
    args = parser.parse_args()
    model = args.model or Path(distribution("myosuite").locate_file("myosuite/simhive/myo_sim/hand/myohand.xml"))
    raw = json.dumps(export(model), separators=(",", ":"), allow_nan=False).encode("utf-8")
    compressed = base64.b64encode(gzip.compress(raw, mtime=0)).decode("ascii")
    args.output.write_text("// Generated by export_myohand.py\nconst myoHandDemo = " + json.dumps(compressed) + ";\n",
                           encoding="utf-8")
