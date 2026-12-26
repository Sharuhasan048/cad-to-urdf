---
name: cad-to-urdf
description: Analyze FreeCAD (.FCStd) or STEP (.step/.stp) CAD assemblies and convert them into validated URDF packages for both ROS 2 (ament_cmake, RViz2, Xacro) and MATLAB Simscape Multibody (smimport). Use whenever the user asks to convert a CAD/FreeCAD/STEP model into URDF, build a robot description package, inspect CAD parts for joints/inertias, or import a FreeCAD/STEP assembly into Simscape Multibody or ROS 2.
---

# CAD to URDF

Convert any FreeCAD (`.FCStd`) or STEP (`.step`/`.stp`) file into validated URDF outputs for **ROS 2** and **MATLAB Simscape Multibody**.

Scripts live in this skill's `scripts/` folder:
- `scripts/inspect_cad.py` — analyzes `.FCStd` or `.step`/`.stp` via FreeCAD OCCT (`freecadcmd` / `execute_code_headless`), prints/saves solid inventory, COM, bounding boxes, cylindrical axis candidates, and drafts a starter `robot.json`.
- `scripts/cad_to_urdf.py` — generic config-driven exporter producing:
  - `ros2_pkg/` (`package.xml`, `CMakeLists.txt`, `urdf/<name>.urdf`, `urdf/<name>.urdf.xacro`, `meshes/visual/`, `meshes/collision/`, `launch/display.launch.py`, `config/display.rviz`)
  - `simscape/` (`<name>_simscape.urdf`, `meshes/visual/`, `meshes/collision/`, `import_to_simscape.m`)
- `scripts/validate_urdf.py` — pure-Python validator (tree topology, unique names, positive mass, inertia positive-definiteness & triangle inequality, unit joint axes, required limits, mesh existence).

Detailed spec rules live in `references/urdf-spec-checklist.md`.

## Workflow

### Step 1: Locate input and run CAD inspection
Identify the `.FCStd` or `.step`/`.stp` path. Run `inspect_cad.py` via `freecad` MCP `execute_code_headless` (preferred — leaves any open GUI untouched) or via `freecadcmd`:

```python
import sys
sys.path.insert(0, r"<SKILL_DIR>\scripts")
import inspect_cad
inspect_cad.inspect_file(
    input_path=r"<INPUT_FILE>",
    out_json=r"<OUT_DIR>\inspect.json",
    draft_config_path=r"<OUT_DIR>\robot.json",
)
```

Read `inspect.json` to inspect:
- Every solid name, parent group/part, volume (`mm³`), global bounding box (`mm`), center of mass (`mm`), and color.
- Detected cylindrical faces / coaxial axes that suggest revolute or continuous joint locations and orientations.
- Whether the input is a single solid or a multi-part assembly.

### Step 2: Design the `robot.json` kinematic tree
Before exporting, define the links, materials, and joints accurately in `<OUT_DIR>\robot.json`:
- **Root link** (`base_link` or fixed frame): grounded parts (`fixed` to world or root of the tree).
- **Links**: group rigid parts that move together into one link. Set each link's `origin_m` (the joint frame origin in world metres — for the root link usually `[0, 0, 0]`).
- **Joints**: strict acyclic tree (one parent per child link; no closed loops in pure URDF).
  - Use `revolute` (with `limit` lower/upper/effort/velocity) or `continuous` for rotating shafts/gears/arms.
  - Use `prismatic` (with `limit`) for linear slides.
  - Use `fixed` for rigidly attached sub-assemblies.
  - Set `mimic` (`joint`, `multiplier`, `offset`) for coupled gear/linkage motion where helpful.
- **Materials / densities**: assign realistic densities (`kg/m³`, e.g., aluminum `2700`, steel `7850`, brass `8500`, PLA `1240`, carbon fiber `1600`) and RGBA colors.
- If the user has not specified which parts move or the joint axes/limits, propose the inferred kinematic tree concisely and confirm if ambiguous.

See `examples/planetary_actuator.json` for a complete dual-target multi-link example.

### Step 3: Export URDF package (`--mode both | ros2 | simscape`)
Run `cad_to_urdf.py` headless:

```python
import sys
sys.path.insert(0, r"<SKILL_DIR>\scripts")
import cad_to_urdf
cad_to_urdf.export_from_config(
    input_path=r"<INPUT_FILE>",
    config_path=r"<OUT_DIR>\robot.json",
    out_dir=r"<OUT_DIR>",
    mode="both",  # "both", "ros2", or "simscape"
)
```

Key correctness guarantees handled automatically by `cad_to_urdf.py`:
- Iterates `sh.Solids` so `Part.Compound` shapes never crash `.CenterOfMass`.
- Computes exact OCCT inertia about the combined link COM via parallel-axis theorem (`rho * 1e-15 * I_mm5` → `kg·m²`), keeping URDF's negative product-of-inertia sign convention.
- Scales all exported binary STL meshes from `mm → m` (`0.001`) so `scale="1 1 1"`.
- Exports separate visual meshes (finer deflection) and collision meshes (coarser deflection) to keep physics/MoveIt fast.

### Step 4: Validate the URDF(s)
Always run `validate_urdf.py` on every generated `.urdf` file:

```bash
python "<SKILL_DIR>\scripts\validate_urdf.py" "<OUT_DIR>\simscape\<robot>_simscape.urdf"
python "<SKILL_DIR>\scripts\validate_urdf.py" "<OUT_DIR>\ros2_pkg\urdf\<robot>.urdf" --pkg-dir "<OUT_DIR>\ros2_pkg"
```

Fix any reported error (non-positive mass, triangle-inequality violation, missing `<limit>` on `revolute`/`prismatic`, non-unit axis, cycle, or missing mesh) before handing off.

### Step 5: Optional MATLAB Simscape Multibody import & verification
When `matlab_mcp` is available and the user wants Simscape Multibody:
1. Run the generated `<OUT_DIR>\simscape\import_to_simscape.m` (validates via `importrobot`, imports via `smimport`, and converts all `File Solid` `ExtGeomFileName` paths to absolute paths so the `.slx` runs from any folder).
2. Check connectivity via `model_check`.
3. Report the output paths, total mass, link/joint summary, and validation status clearly.

## Notes
- Never modify the user's source `.FCStd` or `.step` file when inspecting or exporting.
- Keep all generated files inside the user's requested output directory.
- For closed-loop linkages, export a valid spanning tree in URDF and add the loop-closing joint/constraint inside Simscape Multibody or Gazebo/SDF afterward.
