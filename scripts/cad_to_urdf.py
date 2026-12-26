"""Generic, config-driven FreeCAD (.FCStd) / STEP (.step/.stp) -> URDF converter.

Outputs clean, validated packages for:
  - ROS 2 (ament_cmake description package: URDF, Xacro, package.xml, CMakeLists.txt,
           launch/display.launch.py, config/display.rviz, visual & collision STLs)
  - MATLAB Simscape Multibody (smimport-ready URDF with relative STLs + import_to_simscape.m)

Works headless via freecadcmd or inside FreeCAD GUI. Never modifies the source CAD file.
"""
import argparse
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from xml.dom import minidom

import FreeCAD as App
import MeshPart
import Part


def sanitize_id(name):
    return re.sub(r"[^a-zA-Z0-9_]+", "_", name.strip()).strip("_").lower()


def load_cad_doc(input_path):
    ext = os.path.splitext(input_path)[1].lower()
    if ext == ".fcstd":
        doc = App.openDocument(input_path)
        doc.recompute()
        return doc
    if ext in (".step", ".stp"):
        doc = App.newDocument("_cad_to_urdf_tmp")
        Part.insert(input_path, doc.Name)
        doc.recompute()
        return doc
    raise ValueError(f"Unsupported CAD format '{ext}'. Expected .FCStd, .step, or .stp")


def get_world_shape(obj):
    sh = obj.Shape.copy()
    sh.Placement = obj.getGlobalPlacement()
    return sh


def export_stl_m(shape_mm, out_path, scale_to_m, lin_defl, ang_defl):
    mesh = MeshPart.meshFromShape(
        Shape=shape_mm,
        LinearDeflection=lin_defl,
        AngularDeflection=ang_defl,
        Relative=False,
    )
    if abs(scale_to_m - 1.0) > 1e-12:
        mat = App.Matrix()
        mat.scale(scale_to_m, scale_to_m, scale_to_m)
        mesh.transform(mat)
    mesh.write(out_path)
    return mesh.CountFacets


def aggregate_mass_inertia(shapes_and_densities, scale_to_m):
    """Exact compound-safe mass (kg), CoM (m), and inertia tensor (kg*m^2) about CoM.

    FreeCAD/OCCT Shape.MatrixOfInertia is evaluated at each solid's CenterOfMass
    for unit density in CAD length units^5, using the standard tensor definition
    I_ij = delta_ij * int(r^2 dV) - int(x_i * x_j dV) (matches URDF negative
    product-of-inertia convention).
    """
    vol_scale = scale_to_m ** 3
    iner_scale = scale_to_m ** 5
    total_mass = 0.0
    com_weighted = App.Vector(0.0, 0.0, 0.0)
    items = []

    for sh, rho in shapes_and_densities:
        solids = sh.Solids if hasattr(sh, "Solids") and sh.Solids else [sh]
        for s in solids:
            vol_m3 = s.Volume * vol_scale
            m = rho * vol_m3
            if m <= 0.0:
                continue
            com_m = App.Vector(
                s.CenterOfMass.x * scale_to_m,
                s.CenterOfMass.y * scale_to_m,
                s.CenterOfMass.z * scale_to_m,
            )
            im = s.MatrixOfInertia
            sc = rho * iner_scale
            ic = [
                [im.A11 * sc, im.A12 * sc, im.A13 * sc],
                [im.A21 * sc, im.A22 * sc, im.A23 * sc],
                [im.A31 * sc, im.A32 * sc, im.A33 * sc],
            ]
            total_mass += m
            com_weighted += com_m * m
            items.append((m, com_m, ic))

    if total_mass <= 0.0:
        return 1e-6, (0.0, 0.0, 0.0), (1e-9, 0.0, 0.0, 1e-9, 0.0, 1e-9)

    com_tot = com_weighted * (1.0 / total_mass)
    i_tot = [[0.0] * 3 for _ in range(3)]
    for m, ci, ic in items:
        r = ci - com_tot
        rx, ry, rz = r.x, r.y, r.z
        r2 = rx * rx + ry * ry + rz * rz
        shift = [
            [m * (r2 - rx * rx), -m * rx * ry,       -m * rx * rz],
            [-m * ry * rx,       m * (r2 - ry * ry), -m * ry * rz],
            [-m * rz * rx,       -m * rz * ry,       m * (r2 - rz * rz)],
        ]
        for a in range(3):
            for b in range(3):
                i_tot[a][b] += ic[a][b] + shift[a][b]

    # Symmetrize numerically
    ixx = i_tot[0][0]
    iyy = i_tot[1][1]
    izz = i_tot[2][2]
    ixy = 0.5 * (i_tot[0][1] + i_tot[1][0])
    ixz = 0.5 * (i_tot[0][2] + i_tot[2][0])
    iyz = 0.5 * (i_tot[1][2] + i_tot[2][1])
    return total_mass, (com_tot.x, com_tot.y, com_tot.z), (ixx, ixy, ixz, iyy, iyz, izz)


def _fmt_vec(v, prec=6):
    return " ".join(f"{float(x):.{prec}f}" for x in v)


def _normalize_axis(axis):
    x, y, z = float(axis[0]), float(axis[1]), float(axis[2])
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-12:
        raise ValueError(f"Joint axis cannot be zero: {axis}")
    return [x / n, y / n, z / n]


def _resolve_object(doc, name):
    o = doc.getObject(name)
    if o is not None:
        return o
    # Fallback: search by Label
    for cand in doc.Objects:
        if cand.Label == name:
            return cand
    raise KeyError(f"CAD object '{name}' not found in document '{doc.Name}'.")


def _build_urdf_xml(robot_name, link_records, joints, mesh_prefix):
    robot = ET.Element("robot", name=robot_name)

    # Collect unique material names for clean URDF material definitions
    for rec in link_records:
        link_el = ET.SubElement(robot, "link", name=rec["name"])
        iner = ET.SubElement(link_el, "inertial")
        ET.SubElement(iner, "origin", xyz=_fmt_vec(rec["com"]), rpy="0 0 0")
        ET.SubElement(iner, "mass", value=f"{rec['mass']:.6f}")
        ixx, ixy, ixz, iyy, iyz, izz = rec["inertia"]
        ET.SubElement(
            iner, "inertia",
            ixx=f"{ixx:.8e}", ixy=f"{ixy:.8e}", ixz=f"{ixz:.8e}",
            iyy=f"{iyy:.8e}", iyz=f"{iyz:.8e}", izz=f"{izz:.8e}",
        )
        for mrec in rec["meshes"]:
            vis = ET.SubElement(link_el, "visual")
            ET.SubElement(vis, "origin", xyz="0 0 0", rpy="0 0 0")
            vg = ET.SubElement(vis, "geometry")
            ET.SubElement(vg, "mesh", filename=f"{mesh_prefix}visual/{mrec['vis_file']}", scale="1 1 1")
            mat = ET.SubElement(vis, "material", name=f"mat_{sanitize_id(mrec['vis_file'])}")
            ET.SubElement(mat, "color", rgba=_fmt_vec(mrec["rgba"], 3))
            if mrec["col_file"]:
                col = ET.SubElement(link_el, "collision")
                ET.SubElement(col, "origin", xyz="0 0 0", rpy="0 0 0")
                cg = ET.SubElement(col, "geometry")
                ET.SubElement(cg, "mesh", filename=f"{mesh_prefix}collision/{mrec['col_file']}", scale="1 1 1")

    for j in joints:
        j_type = j["type"]
        j_el = ET.SubElement(robot, "joint", name=j["name"], type=j_type)
        ET.SubElement(j_el, "parent", link=j["parent"])
        ET.SubElement(j_el, "child", link=j["child"])
        ET.SubElement(
            j_el, "origin",
            xyz=_fmt_vec(j.get("origin_m", [0.0, 0.0, 0.0])),
            rpy=_fmt_vec(j.get("rpy_rad", [0.0, 0.0, 0.0])),
        )
        if j_type != "fixed":
            ET.SubElement(j_el, "axis", xyz=_fmt_vec(_normalize_axis(j.get("axis", [0, 0, 1]))))
        if j_type in ("revolute", "prismatic"):
            lim = j.get("limit") or {}
            ET.SubElement(
                j_el, "limit",
                lower=str(lim.get("lower", -math.pi if j_type == "revolute" else -0.5)),
                upper=str(lim.get("upper", math.pi if j_type == "revolute" else 0.5)),
                effort=str(lim.get("effort", 10.0)),
                velocity=str(lim.get("velocity", 10.0)),
            )
        if "dynamics" in j and j["dynamics"]:
            dyn = j["dynamics"]
            ET.SubElement(
                j_el, "dynamics",
                damping=str(dyn.get("damping", 0.0)),
                friction=str(dyn.get("friction", 0.0)),
            )
        if "mimic" in j and j["mimic"]:
            mm = j["mimic"]
            ET.SubElement(
                j_el, "mimic",
                joint=mm["joint"],
                multiplier=str(mm.get("multiplier", 1.0)),
                offset=str(mm.get("offset", 0.0)),
            )
        if "safety_controller" in j and j["safety_controller"]:
            sc = j["safety_controller"]
            ET.SubElement(
                j_el, "safety_controller",
                soft_lower_limit=str(sc.get("soft_lower_limit", -1.0)),
                soft_upper_limit=str(sc.get("soft_upper_limit", 1.0)),
                k_position=str(sc.get("k_position", 10.0)),
                k_velocity=str(sc.get("k_velocity", 1.0)),
            )

    raw = ET.tostring(robot, encoding="utf-8")
    return minidom.parseString(raw).toprettyxml(indent="  ", encoding="utf-8").decode("utf-8")


def _write_ros2_scaffolding(pkg_dir, pkg_name, robot_name):
    os.makedirs(os.path.join(pkg_dir, "launch"), exist_ok=True)
    os.makedirs(os.path.join(pkg_dir, "config"), exist_ok=True)

    package_xml = f"""<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{pkg_name}</name>
  <version>0.1.0</version>
  <description>ROS 2 URDF description package for {robot_name}, exported by cad-to-urdf.</description>
  <maintainer email="maintainer@example.com">maintainer</maintainer>
  <license>MIT</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher_gui</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>xacro</exec_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""
    cmake_txt = f"""cmake_minimum_required(VERSION 3.8)
project({pkg_name})

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes launch config
  DESTINATION share/${{PROJECT_NAME}}
)

ament_package()
"""
    launch_py = f"""import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('{pkg_name}')
    default_model = os.path.join(pkg_share, 'urdf', '{robot_name}.urdf.xacro')
    default_rviz = os.path.join(pkg_share, 'config', 'display.rviz')

    model_arg = DeclareLaunchArgument('model', default_value=default_model)
    rviz_arg = DeclareLaunchArgument('rvizconfig', default_value=default_rviz)
    gui_arg = DeclareLaunchArgument('use_gui', default_value='true')

    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model')]),
        value_type=str,
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{{'robot_description': robot_description}}],
    )
    jsp_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(LaunchConfiguration('use_gui')),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
    )
    return LaunchDescription([model_arg, rviz_arg, gui_arg, rsp, jsp_gui, rviz])
"""
    xacro_txt = f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="{robot_name}">
  <xacro:include filename="$(find {pkg_name})/urdf/{robot_name}.urdf"/>
</robot>
"""
    rviz_cfg = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Global Options:
    Fixed Frame: base_link
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
    - Class: rviz_default_plugins/RobotModel
      Name: RobotModel
      Enabled: true
      Description Topic:
        Value: /robot_description
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: true
"""
    with open(os.path.join(pkg_dir, "package.xml"), "w", encoding="utf-8") as f:
        f.write(package_xml)
    with open(os.path.join(pkg_dir, "CMakeLists.txt"), "w", encoding="utf-8") as f:
        f.write(cmake_txt)
    with open(os.path.join(pkg_dir, "launch", "display.launch.py"), "w", encoding="utf-8") as f:
        f.write(launch_py)
    with open(os.path.join(pkg_dir, "config", "display.rviz"), "w", encoding="utf-8") as f:
        f.write(rviz_cfg)
    with open(os.path.join(pkg_dir, "urdf", f"{robot_name}.urdf.xacro"), "w", encoding="utf-8") as f:
        f.write(xacro_txt)


def _write_simscape_helper(sm_dir, robot_name, urdf_filename):
    script = f"""%% Auto-generated MATLAB Simscape Multibody import helper for {robot_name}
% Validates with importrobot, imports via smimport, and converts File Solid mesh
% paths to absolute paths so the .slx runs from any working directory.

thisDir  = fileparts(mfilename('fullpath'));
urdfFile = fullfile(thisDir, '{urdf_filename}');
mdlName  = '{robot_name}_SM';

robotTree = importrobot(urdfFile);
disp('=== URDF validated by importrobot ===');
showdetails(robotTree);

if bdIsLoaded(mdlName)
    close_system(mdlName, 0);
end
H = smimport(urdfFile, 'ModelName', mdlName);

% Convert relative mesh paths -> absolute paths
solids = find_system(mdlName, 'BlockType', 'SimscapeMultibodyBlock', 'MaskType', 'File Solid');
for k = 1:numel(solids)
    try
        fn = get_param(solids{{k}}, 'ExtGeomFileName');
        if ~isempty(fn) && ~isfile(fn)
            cand = fullfile(thisDir, strrep(fn, '/', filesep));
            if isfile(cand)
                set_param(solids{{k}}, 'ExtGeomFileName', cand);
            end
        end
    catch
    end
end
save_system(H, fullfile(thisDir, [mdlName '.slx']));
disp(['Saved ' fullfile(thisDir, [mdlName '.slx'])]);
"""
    with open(os.path.join(sm_dir, "import_to_simscape.m"), "w", encoding="utf-8") as f:
        f.write(script)


def export_from_config(input_path, config_path, out_dir, mode="both"):
    input_path = os.path.abspath(input_path)
    config_path = os.path.abspath(config_path)
    out_dir = os.path.abspath(out_dir)

    with open(config_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)

    robot_name = sanitize_id(cfg["robot_name"])
    pkg_name = sanitize_id(cfg.get("ros2_package", f"{robot_name}_description"))
    scale_to_m = float(cfg.get("unit_scale_to_m", 0.001))
    default_rho = float(cfg.get("default_density_kg_m3", 2700.0))
    materials = cfg.get("materials", {})
    mesh_cfg = cfg.get("mesh", {})
    vis_lin = float(mesh_cfg.get("visual_linear_deflection", 0.15))
    vis_ang = float(mesh_cfg.get("visual_angular_deflection", 0.35))
    col_lin = float(mesh_cfg.get("collision_linear_deflection", 0.8))
    col_ang = float(mesh_cfg.get("collision_angular_deflection", 0.7))

    # Prepare output directories
    targets = []
    if mode in ("both", "ros2"):
        ros_dir = os.path.join(out_dir, "ros2_pkg")
        os.makedirs(os.path.join(ros_dir, "urdf"), exist_ok=True)
        os.makedirs(os.path.join(ros_dir, "meshes", "visual"), exist_ok=True)
        os.makedirs(os.path.join(ros_dir, "meshes", "collision"), exist_ok=True)
        targets.append(("ros2", ros_dir, os.path.join(ros_dir, "meshes")))
    if mode in ("both", "simscape"):
        sm_dir = os.path.join(out_dir, "simscape")
        os.makedirs(os.path.join(sm_dir, "meshes", "visual"), exist_ok=True)
        os.makedirs(os.path.join(sm_dir, "meshes", "collision"), exist_ok=True)
        targets.append(("simscape", sm_dir, os.path.join(sm_dir, "meshes")))

    doc = load_cad_doc(input_path)
    try:
        link_records = []
        total_mass = 0.0
        for link_cfg in cfg["links"]:
            lname = link_cfg["name"]
            orig_m = [float(x) for x in link_cfg.get("origin_m", [0.0, 0.0, 0.0])]
            shift_cad = App.Vector(
                -orig_m[0] / scale_to_m,
                -orig_m[1] / scale_to_m,
                -orig_m[2] / scale_to_m,
            )
            iner_items = []
            mesh_records = []

            for p_entry in link_cfg.get("parts", []):
                obj_name = p_entry["object"]
                obj = _resolve_object(doc, obj_name)
                sh = get_world_shape(obj)
                sh.translate(shift_cad)

                mat_key = p_entry.get("material")
                mat_info = materials.get(mat_key, {}) if mat_key else {}
                rho = float(p_entry.get("density", mat_info.get("density", default_rho)))
                rgba = p_entry.get("rgba") or mat_info.get("rgba")
                if rgba is None:
                    try:
                        sc = obj.ViewObject.ShapeColor
                        rgba = [float(sc[0]), float(sc[1]), float(sc[2]), 1.0]
                    except Exception:
                        rgba = [0.68, 0.71, 0.75, 1.0]
                if len(rgba) == 3:
                    rgba = list(rgba) + [1.0]

                base_file = f"{sanitize_id(obj_name)}.stl"
                want_col = bool(p_entry.get("collision", False))
                col_file = base_file if want_col else None

                # Export meshes to each target folder
                for _, _, meshes_root in targets:
                    export_stl_m(sh, os.path.join(meshes_root, "visual", base_file), scale_to_m, vis_lin, vis_ang)
                    if want_col:
                        export_stl_m(sh, os.path.join(meshes_root, "collision", col_file), scale_to_m, col_lin, col_ang)

                mesh_records.append({
                    "object": obj_name,
                    "vis_file": base_file,
                    "col_file": col_file,
                    "rgba": rgba,
                })
                iner_items.append((sh, rho))

            mass, com, inertia = aggregate_mass_inertia(iner_items, scale_to_m)
            total_mass += mass
            link_records.append({
                "name": lname,
                "mass": mass,
                "com": com,
                "inertia": inertia,
                "meshes": mesh_records,
            })
            print(f"[cad_to_urdf] Link {lname:18s}: mass={mass:.4f} kg, com=({com[0]:.4f},{com[1]:.4f},{com[2]:.4f}), parts={len(mesh_records)}")

        joints = cfg.get("joints", [])
        written = []
        for kind, tdir, _ in targets:
            if kind == "ros2":
                xml_txt = _build_urdf_xml(robot_name, link_records, joints, f"package://{pkg_name}/meshes/")
                urdf_path = os.path.join(tdir, "urdf", f"{robot_name}.urdf")
                with open(urdf_path, "w", encoding="utf-8") as f:
                    f.write(xml_txt)
                _write_ros2_scaffolding(tdir, pkg_name, robot_name)
                written.append(urdf_path)
            else:
                urdf_name = f"{robot_name}_simscape.urdf"
                xml_txt = _build_urdf_xml(robot_name, link_records, joints, "meshes/")
                urdf_path = os.path.join(tdir, urdf_name)
                with open(urdf_path, "w", encoding="utf-8") as f:
                    f.write(xml_txt)
                _write_simscape_helper(tdir, robot_name, urdf_name)
                written.append(urdf_path)

        manifest = {
            "robot_name": robot_name,
            "input_file": input_path,
            "config_file": config_path,
            "mode": mode,
            "total_mass_kg": round(total_mass, 6),
            "link_count": len(link_records),
            "joint_count": len(joints),
            "outputs": written,
        }
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, "export_manifest.json"), "w", encoding="utf-8") as f:
            json.dump(manifest, f, indent=2)
        print(f"[cad_to_urdf] DONE | total_mass={total_mass:.4f} kg | outputs={written}")
        return manifest
    finally:
        try:
            App.closeDocument(doc.Name)
        except Exception:
            pass


def _parse_cli():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = argv[1:]
    parser = argparse.ArgumentParser(description="Export FreeCAD/STEP model to ROS 2 and Simscape Multibody URDF.")
    parser.add_argument("--input", required=True, help="Path to .FCStd, .step, or .stp")
    parser.add_argument("--config", required=True, help="Path to robot.json config")
    parser.add_argument("--out", required=True, help="Output directory")
    parser.add_argument("--mode", choices=["both", "ros2", "simscape"], default="both")
    return parser.parse_args(argv)


if __name__ == "__main__":
    args = _parse_cli()
    export_from_config(args.input, args.config, args.out, mode=args.mode)
