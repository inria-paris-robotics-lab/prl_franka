"""MuJoCo simulation, included by franka.launch.py with use_mujoco:=true.

Builds the MJCF scene from the robot URDF, then starts mujoco_ros2_control and the controllers.
"""

import hashlib
import json
import math
import os
import re
import subprocess
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Bump to invalidate the mesh cache
DAE_CONVERTER_VERSION = "2"
# mujoco_extras elements that override a compiled element by name
NAMED_OVERRIDES = ("joint", "body", "geom")


def dae_to_obj_parts(dae_path: str) -> list[tuple[str, str]]:
    """Split a COLLADA mesh into one OBJ per material, returns [(obj_path, "r g b a")]."""
    with open(dae_path, "rb") as f:
        data = f.read()
    digest = hashlib.sha1(data + DAE_CONVERTER_VERSION.encode()).hexdigest()[:16]
    up_axis = re.search(rb"<up_axis>\s*(\w+)\s*</up_axis>", data)
    up_axis = up_axis.group(1).decode() if up_axis else "Y_UP"
    if up_axis not in ("Y_UP", "Z_UP"):
        raise RuntimeError(f"{dae_path}: unsupported COLLADA up_axis {up_axis}")
    ros_home = os.environ.get("ROS_HOME", os.path.join(os.path.expanduser("~"), ".ros"))
    out_dir = os.path.join(ros_home, "prl_franka_mujoco", "meshes", digest)
    manifest = os.path.join(out_dir, "parts.json")
    if os.path.exists(manifest):
        with open(manifest) as f:
            return [tuple(p) for p in json.load(f)]

    import pyassimp
    import pyassimp.postprocess as pp

    os.makedirs(out_dir, exist_ok=True)
    parts = []
    # bake node transforms and units into the vertices, as RViz does
    flags = (
        pp.aiProcess_Triangulate
        | pp.aiProcess_PreTransformVertices
        | pp.aiProcess_JoinIdenticalVertices
    )
    with pyassimp.load(dae_path, processing=flags) as scene:
        for i, mesh in enumerate(scene.meshes):
            props = dict(scene.materials[mesh.materialindex].properties.items())
            rgba = list(props.get("diffuse", [0.7, 0.7, 0.7, 1.0]))[:4]
            vertices = mesh.vertices
            if up_axis == "Z_UP":
                # assimp converts Z_UP to Y_UP, RViz does not
                vertices = [(x, -z, y) for x, y, z in vertices]
            obj = os.path.join(out_dir, f"part{i}.obj")
            with open(obj, "w") as f:
                f.writelines(f"v {x:.6f} {y:.6f} {z:.6f}\n" for x, y, z in vertices)
                f.writelines(f"f {a + 1} {b + 1} {c + 1}\n" for a, b, c in mesh.faces)
            parts.append((obj, " ".join(f"{c:.4f}" for c in rgba)))
    with open(manifest, "w") as f:
        json.dump(parts, f)
    return parts


def rpy_to_quat(r: float, p: float, y: float) -> str:
    """URDF rpy to a MuJoCo "w x y z" quaternion."""
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (r, p, y) for f in (math.cos, math.sin))
    return " ".join(
        f"{c:.9f}"
        for c in (
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        )
    )


def urdf_for_mujoco(urdf: str) -> tuple[str, ET.Element, list[dict]]:
    """Return the URDF stripped for MuJoCo, its <mujoco_extras> block and its .dae visuals."""
    robot = ET.fromstring(urdf)
    extras = robot.find("mujoco_extras")
    if extras is None:
        raise RuntimeError(
            "No <mujoco_extras> in robot_description: was it generated with mujoco:=true?"
        )
    for tag in ("mujoco_extras", "ros2_control", "gazebo", "transmission"):
        for el in robot.findall(tag):
            robot.remove(el)
    for mesh in robot.iter("mesh"):
        mesh.set(
            "filename",
            re.sub(
                r"package://([^/]+)/",
                lambda m: get_package_share_directory(m.group(1)) + "/",
                mesh.get("filename", ""),
            ),
        )
    # MuJoCo can't read .dae: these visuals are added to the MJCF after compilation
    # (thin parts need inertia="shell", which the URDF can't express)
    dae_visuals = []
    for link in robot.findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None or not mesh.get("filename", "").lower().endswith(".dae"):
                continue
            origin = visual.find("origin")
            rpy = [
                float(v)
                for v in (
                    origin.get("rpy", "0 0 0") if origin is not None else "0 0 0"
                ).split()
            ]
            dae_visuals.append(
                {
                    "link": link.get("name"),
                    "pos": (
                        origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
                    ),
                    "quat": rpy_to_quat(*rpy),
                    "scale": mesh.get("scale", "1 1 1"),
                    "parts": dae_to_obj_parts(mesh.get("filename")),
                }
            )
            link.remove(visual)
    robot.insert(
        0,
        ET.fromstring(
            '<mujoco><compiler discardvisual="false" fusestatic="false" strippath="false" '
            'balanceinertia="true"/></mujoco>'
        ),
    )
    return ET.tostring(robot, encoding="unicode"), extras, dae_visuals


def add_dae_visuals(mjcf: ET.Element, dae_visuals: list[dict]) -> None:
    asset = mjcf.find("asset")
    if asset is None:
        asset = ET.SubElement(mjcf, "asset")
    for n, visual in enumerate(dae_visuals):
        body = mjcf.find(f".//body[@name='{visual['link']}']")
        if body is None:
            raise RuntimeError(f"No MuJoCo body for link '{visual['link']}'")
        for i, (obj, rgba) in enumerate(visual["parts"]):
            name = f"{visual['link']}_visual{n}_{i}"
            ET.SubElement(
                asset,
                "mesh",
                name=name,
                file=obj,
                scale=visual["scale"],
                inertia="shell",
            )
            ET.SubElement(
                body,
                "geom",
                name=name,
                type="mesh",
                mesh=name,
                pos=visual["pos"],
                quat=visual["quat"],
                rgba=rgba,
                contype="0",
                conaffinity="0",
                group="2",
                mass="0",
            )


def apply_extras(mjcf: ET.Element, extras: ET.Element) -> None:
    for extra in extras:
        if extra.tag in NAMED_OVERRIDES:
            target = mjcf.find(f".//{extra.tag}[@name='{extra.get('name')}']")
            if target is None:
                raise RuntimeError(
                    f"mujoco_extras: no {extra.tag} named '{extra.get('name')}' in the model"
                )
            target.attrib.update(extra.attrib)
            continue
        section = mjcf.find(extra.tag)
        if section is None:
            section = ET.SubElement(mjcf, extra.tag)
        section.attrib.update(extra.attrib)
        section.extend(list(extra))


def write_scene(urdf: str, scene_path: str) -> None:
    os.makedirs(os.path.dirname(scene_path), exist_ok=True)
    clean_urdf, extras, dae_visuals = urdf_for_mujoco(urdf)
    urdf_path = os.path.join(os.path.dirname(scene_path), "robot_mujoco.urdf")
    with open(urdf_path, "w") as f:
        f.write(clean_urdf)
    if os.path.exists(scene_path):
        os.remove(scene_path)  # don't run a stale scene if compilation fails
    compile_bin = os.path.join(
        get_package_prefix("mujoco_vendor"), "lib", "mujoco_vendor", "compile"
    )
    result = subprocess.run(
        [compile_bin, urdf_path, scene_path], capture_output=True, text=True
    )
    if result.returncode != 0 or not os.path.exists(scene_path):
        raise RuntimeError(
            f"MuJoCo could not compile the URDF:\n{result.stdout}{result.stderr}"
        )
    mjcf = ET.parse(scene_path).getroot()
    # hide collision geoms in the viewer
    for geom in mjcf.iter("geom"):
        if geom.get("contype") != "0" and geom.get("type") != "plane":
            geom.set("group", "3")
    add_dae_visuals(mjcf, dae_visuals)
    apply_extras(mjcf, extras)
    ET.ElementTree(mjcf).write(scene_path)


def launch_setup(context: LaunchContext):
    with open(LaunchConfiguration("robot_description_file").perform(context)) as f:
        urdf = f.read()
    write_scene(urdf, LaunchConfiguration("mujoco_scene").perform(context))

    with open(LaunchConfiguration("franka_controllers_setup").perform(context)) as f:
        controllers = (yaml.safe_load(f) or {}).get("controllers") or {}
    controller_file = PathJoinSubstitution(
        [FindPackageShare("prl_franka_control"), "config/arm", "arm_controllers.yaml"]
    ).perform(context)

    mujoco_node = Node(
        package="mujoco_ros2_control",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            {
                "robot_description": urdf,
                "use_sim_time": True,
                "update_rate": 1000,
                "joint_state_broadcaster.type": "joint_state_broadcaster/JointStateBroadcaster",
            },
        ],
    )
    arm_controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("prl_franka_control"),
                    "launch",
                    "franka_controllers.launch.py",
                ]
            )
        ),
        launch_arguments={
            "active_controller": ",".join(controllers.get("active_controllers") or []),
            "loaded_controllers": ",".join(
                controllers.get("inactive_controllers") or []
            ),
            "controller_file": controller_file,
            "controller_override_file": PathJoinSubstitution(
                [
                    FindPackageShare("prl_franka_mujoco"),
                    "config",
                    "arm_controllers_mujoco.yaml",
                ]
            ),
        }.items(),
    )
    gripper_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("prl_franka_control"),
                    "launch",
                    "gripper_controller.launch.py",
                ]
            )
        ),
        launch_arguments={"gripper": LaunchConfiguration("ee_id")}.items(),
        condition=IfCondition(LaunchConfiguration("load_end_effector")),
    )
    return [mujoco_node, arm_controllers, gripper_controller]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_description_file",
                description="URDF generated with mujoco:=true (written by franka.launch.py).",
            ),
            DeclareLaunchArgument(
                "mujoco_scene",
                description="Path where the generated MJCF scene is written (mujoco_model in the URDF).",
            ),
            DeclareLaunchArgument(
                "franka_controllers_setup",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("prl_franka_configuration"),
                        "config",
                        "controller_setup.yaml",
                    ]
                ),
                description="Which controllers to load and activate.",
            ),
            DeclareLaunchArgument("ee_id", default_value="franka_hand"),
            DeclareLaunchArgument(
                "load_end_effector", default_value="false", choices=["true", "false"]
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
