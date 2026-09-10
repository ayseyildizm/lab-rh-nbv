import os
import sys
import tempfile
import yaml

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, ExecuteProcess, TimerAction
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory

# Same TARGET_GEOMETRY dict the planner uses (viewpoint_planning.py) so the
# Gazebo pose/scale we patch into the SDF here can never drift from the mesh
# translation/scale the planner treats as ground truth.
sys.path.insert(0, "/home/ayse/Desktop/rh-nbv-main/src/viewpoint_planning/src/viewpoint_planners")
from fair_comparison_config import TARGET_GEOMETRY  # noqa: E402


def generate_launch_description():
    pkg_dir = get_package_share_directory("ur5e_d455_description")

    occ = os.environ.get("OCC", "none")
    _world_map = {
        "frontal":      "ur5e_world_frontal.sdf",
        "partial":      "ur5e_world_partial.sdf",
        "half_box":     "ur5e_world_half_box.sdf",
        "tunnel":       "ur5e_world_tunnel.sdf",
        "well":         "ur5e_world_well.sdf",
        "covered_well": "ur5e_world_covered_well.sdf",
    }
    if occ.startswith("panels"):
        suffix = occ[len("panels"):]
        world_name = f"ur5e_world_panels{suffix}.sdf" if suffix else "ur5e_world_panels.sdf"
        if not os.path.exists(os.path.join(pkg_dir, "worlds", world_name)):
            print(f"[OCC={occ}] {world_name} not found — falling back to ur5e_world_panels.sdf")
            world_name = "ur5e_world_panels.sdf"
    else:
        world_name = _world_map.get(occ, "ur5e_world.sdf")
    world_file = os.path.join(pkg_dir, "worlds", world_name)

    # bunny and mug both reuse the <model name="bunny"> pose baked into the
    # base world file instead of patching it — fail loudly if that pose ever
    # drifts from what the planner's mesh transform assumes as ground truth.
    # (World files with no bunny model, e.g. the pre-baked "*_tree_*" scenes,
    # are a different workflow and are skipped here.)
    with open(world_file) as _f:
        _base_content = _f.read()
    if '<model name="bunny">' in _base_content:
        import re as _re_pose
        _pose_match = _re_pose.search(
            r'<model name="bunny">.*?<pose>([-\d.eE]+) ([-\d.eE]+) ([-\d.eE]+)',
            _base_content, _re_pose.DOTALL)
        _actual_pose = tuple(float(v) for v in _pose_match.groups()) if _pose_match else None
        _expected_pose = TARGET_GEOMETRY["bunny"]["pose"]
        if _actual_pose is None or any(
                abs(a - e) > 1e-6 for a, e in zip(_actual_pose, _expected_pose)):
            raise RuntimeError(
                f"[TARGET_GEOMETRY] {world_name}'s bunny <pose> ({_actual_pose}) does not match "
                f"TARGET_GEOMETRY['bunny']['pose']={_expected_pose} "
                f"(fair_comparison_config.py). Update one to match the other before running — "
                f"the mesh 'ground truth' coordinates the planner scores against would silently "
                f"be offset from where the object actually sits in Gazebo."
            )

    target = os.environ.get("TARGET", "bunny").lower()
    if target == "mug":
        import re
        meshes_dir = "/home/ayse/Desktop/rh-nbv-main/src/simulation_environment/meshes"
        with open(world_file) as f:
            content = f.read()
        content = content.replace(
            f"{meshes_dir}/bunny.dae",
            f"{meshes_dir}/coffee_mug.dae",
        )
        _bunny_scale = "{:g} {:g} {:g}".format(*TARGET_GEOMETRY["bunny"]["scale"])
        _mug_scale = "{:g} {:g} {:g}".format(*TARGET_GEOMETRY["mug"]["scale"])
        content = content.replace(f"<scale>{_bunny_scale}</scale>", f"<scale>{_mug_scale}</scale>")
        content = content.replace('<model name="bunny">', '<model name="coffee_mug">')
        content = re.sub(
            r'(<model name="coffee_mug">[^<]*(?:<[^/](?:[^<]|<(?!/model))*?)*?)'
            r'<collision name="collision">.*?</collision>',
            r'\1<collision name="collision">'
            r'<geometry><box><size>0.12 0.08 0.10</size></box></geometry>'
            r'</collision>',
            content,
            count=1,
            flags=re.DOTALL,
        )
        tmp = tempfile.NamedTemporaryFile(
            suffix=".sdf", delete=False, mode="w", prefix="gz_world_mug_"
        )
        tmp.write(content)
        tmp.close()
        world_file = tmp.name
        print(f"[TARGET=mug] Patched world written to {world_file}")

    elif target == "tomato":
        import re
        meshes_dir = "/home/ayse/Desktop/rh-nbv-main/src/simulation_environment/meshes"
        tomato_dae = f"{meshes_dir}/tomato6.dae"
        with open(world_file) as f:
            content = f.read()
        def _vis(name, submesh, r, g, b):
            return (
                f'        <visual name="{name}">\n'
                f'          <geometry><mesh>\n'
                f'            <uri>file://{tomato_dae}</uri>\n'
                f'            <submesh><name>{submesh}</name></submesh>\n'
                f'            <scale>0.4 0.4 0.4</scale>\n'
                f'          </mesh></geometry>\n'
                f'          <material>\n'
                f'            <ambient>{r} {g} {b} 1</ambient>\n'
                f'            <diffuse>{r} {g} {b} 1</diffuse>\n'
                f'            <emissive>{r*0.3:.2f} {g*0.3:.2f} {b*0.3:.2f} 1</emissive>\n'
                f'          </material>\n'
                f'        </visual>\n'
            )
        tt = os.environ.get("TOMATO_TARGET", "blossom").lower()
        if tt == "fruit":
            _bc, _lc, _blc, _fc = (
                (0.18, 0.08, 0.02),
                (0.05, 0.28, 0.05),
                (0.70, 0.60, 0.05),
                (0.80, 0.10, 0.10),
            )
        elif tt == "all":
            _bc = _lc = _blc = _fc = (0.80, 0.10, 0.10)
        else:
            _bc, _lc, _blc, _fc = (
                (0.18, 0.08, 0.02),
                (0.05, 0.28, 0.05),
                (0.80, 0.10, 0.10),
                (0.75, 0.35, 0.00),
            )
        visuals = (
            _vis("branch1",   "Branch1",   *_bc) +
            _vis("leaf1",     "Leaf1",     *_lc) +
            _vis("leaf2",     "Leaf2",     *_lc) +
            _vis("blossom1",  "Blossom1",  *_blc) +
            _vis("blossom2",  "Blossom2",  *_blc) +
            _vis("blossom3",  "Blossom3",  *_blc) +
            _vis("fruit1",    "Fruit1",    *_fc) +
            _vis("fruit2",    "Fruit2",    *_fc) +
            _vis("fruit3",    "Fruit3",    *_fc) +
            _vis("fruit4",    "Fruit4",    *_fc)
        )
        tomato_model = (
            '    <model name="tomato">\n'
            '      <static>true</static>\n'
            '      <pose>0.5 -0.50 0.9 0 0 0</pose>\n'
            '      <link name="link">\n'
            '        <collision name="collision">\n'
            '          <geometry>\n'
            '            <box><size>0.30 0.30 0.58</size></box>\n'
            '          </geometry>\n'
            '        </collision>\n'
            + visuals +
            '      </link>\n'
            '    </model>'
        )
        content = re.sub(
            r'<model name="bunny">.*?</model>',
            tomato_model,
            content,
            count=1,
            flags=re.DOTALL,
        )
        tmp = tempfile.NamedTemporaryFile(
            suffix=".sdf", delete=False, mode="w", prefix="gz_world_tomato_"
        )
        tmp.write(content)
        tmp.close()
        world_file = tmp.name
        print(f"[TARGET=tomato] Patched world written to {world_file}")

    mappings = {
        "name": "ur",
        "ur_type": "ur5e",
        "tf_prefix": "",
        "safety_limits": "true",
        "safety_pos_margin": "0.15",
        "safety_k_position": "20",
        "simulation_controllers": os.path.join(
            get_package_share_directory("ur_simulation_gz"), "config", "ur_controllers.yaml"
        ),
    }

    use_sim_time = {"use_sim_time": True}

    moveit_config = (
        MoveItConfigsBuilder("ur5e_d455", package_name="ur5e_d455_description")
        .robot_description(file_path="urdf/ur5e_d455.urdf.xacro", mappings=mappings)
        .robot_description_semantic(file_path="config/ur5e_d455.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .to_moveit_configs()
    )

    robot_description_str = moveit_config.robot_description["robot_description"]

    _gz_cmd = ["gz", "sim", "-r", world_file]
    if os.environ.get("HEADLESS", "0") == "1":
        _gz_cmd.insert(2, "-s")
    gz_sim = ExecuteProcess(
        cmd=_gz_cmd,
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, use_sim_time],
    )

    spawn_robot = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-world", "bunny_world",
                           "-name", "ur", "-topic", "robot_description",
                           "-x", "0.0", "-y", "0.0", "-z", "0.0"],
                output="screen",
            )
        ],
    )

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        remappings=[
            ("/camera/image",       "/camera/color/image_rect_color"),
            ("/camera/depth_image", "/camera/aligned_depth_to_color/image_raw"),
            ("/camera/camera_info", "/camera/aligned_depth_to_color/camera_info"),
        ],
        parameters=[use_sim_time],
        output="screen",
    )

    joint_state_broadcaster_spawner = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
                output="screen",
            )
        ],
    )

    jtc_spawner = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["scaled_joint_trajectory_controller", "--controller-manager", "/controller_manager"],
                output="screen",
            )
        ],
    )

    with open(os.path.join(pkg_dir, "config", "moveit_controllers.yaml")) as f:
        moveit_controllers = yaml.safe_load(f)

    move_group = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[moveit_config.to_dict(), moveit_controllers, use_sim_time],
            )
        ],
    )

    abb_control_dir = get_package_share_directory("abb_control")

    import re as _re
    import json as _json
    obstacles = [2.0, 2.0, 0.02, 0.0, 0.0, -0.01, 0.0, 0.0, 0.0, 1.0]
    try:
        with open(world_file) as _f:
            _w = _f.read()
        _m = _re.search(
            r'<model name=[\'"]bunny[\'"]>.*?<pose>([-\d.eE]+) ([-\d.eE]+) ([-\d.eE]+)',
            _w, _re.S)
        if _m:
            _bx, _by, _bz = (float(v) for v in _m.groups())
            _lo = (_bx - 0.083, _by - 0.084, _bz - 0.030)
            _hi = (_bx + 0.124, _by + 0.081, _bz + 0.175)
            obstacles += [_hi[0] - _lo[0], _hi[1] - _lo[1], _hi[2] - _lo[2],
                          (_lo[0] + _hi[0]) / 2, (_lo[1] + _hi[1]) / 2,
                          (_lo[2] + _hi[2]) / 2, 0.0, 0.0, 0.0, 1.0]
            print(f"[obstacles] bunny box at ({_bx}, {_by}, {_bz}) added")
    except Exception as _e:
        print(f"[obstacles] WARN: could not add object box: {_e}")
    if occ.startswith("panels"):
        _suffix = occ[len("panels"):]
        _mandir = os.path.expanduser(
            "~/Desktop/rh-nbv-main/src/simulation_environment")
        _cands = ([f"{_mandir}/panels_occluders_stage{_suffix}.json"] if _suffix else []) \
            + [f"{_mandir}/panels_occluders.json"]
        for _mp in _cands:
            if os.path.exists(_mp):
                with open(_mp) as _f:
                    _man = _json.load(_f)
                for _p in _man.get("panels", []):
                    _c, _h = _p["center"], _p["half"]
                    obstacles += [2 * _h[0], 2 * _h[1], 2 * _h[2],
                                  _c[0], _c[1], _c[2], 0.0, 0.0, 0.0, 1.0]
                print(f"[obstacles] {len(_man.get('panels', []))} panel box(es) "
                      f"from {os.path.basename(_mp)}")
                break

    arm_control_node = TimerAction(
        period=12.0,
        actions=[
            Node(
                package="abb_control",
                executable="arm_control_node",
                name="arm_control",
                output="screen",
                parameters=[
                    moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    os.path.join(pkg_dir, "config", "arm_control.yaml"),
                    os.path.join(pkg_dir, "config", "obstacles.yaml"),
                    {"obstacles": obstacles},
                    use_sim_time,
                ],
            )
        ],
    )

    set_gz_plugin_path = AppendEnvironmentVariable(
        "GZ_SIM_SYSTEM_PLUGIN_PATH", "/opt/ros/jazzy/lib"
    )

    return LaunchDescription([
        set_gz_plugin_path,
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        ros_gz_bridge,
        joint_state_broadcaster_spawner,
        jtc_spawner,
        move_group,
        arm_control_node,
    ])
