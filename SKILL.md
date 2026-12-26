---
name: cad-to-urdf
description: Analyze FreeCAD (.FCStd) or STEP (.step/.stp) CAD assemblies and convert them into validated URDF packages for both ROS 2 (ament_cmake, RViz2, Xacro) and MATLAB Simscape Multibody (smimport). Use whenever the user asks to convert a CAD/FreeCAD/STEP model into URDF, build a robot description package, inspect CAD parts for joints/inertias, or import a FreeCAD/STEP assembly into Simscape Multibody or ROS 2.
---

# CAD to URDF

Convert any FreeCAD (`.FCStd`) or STEP (`.step`/`.stp`) file into validated URDF outputs for **ROS 2** and **MATLAB Simscape Multibody**.

## Universal & Minimal Prerequisites
- **Required:** **FreeCAD** (provides the headless `freecadcmd` CLI and OCCT kernel) and **Python 3** (standard library only — zero `pip` packages).
- **No MCPs or extra skills required:** This skill runs completely standalone via `freecadcmd` and `python`, working identically in Antigravity, Claude Code, Gemini CLI, OpenAI Codex CLI, or any shell-capable agent.
- **Optional:**
  - **ROS 2** (`ament_cmake`, `rviz2`, `robot_state_publisher`, `xacro`) — only to build/visualize `ros2_pkg/`.
  - **MATLAB + Simulink + Simscape Multibody** — only to import/simulate `simscape/` via `import_to_simscape.m`.
  - FreeCAD or MATLAB MCP servers — optional convenience if already connected; never required.

Scripts live in this skill's `scripts/` folder:
- `scripts/inspect_cad.py` — analyzes `.FCStd` or `.step`/`.stp` via FreeCAD OCCT (`freecadcmd`), saves solid inventory, CoM, bounding boxes, cylindrical axis candidates, and drafts a starter `robot.json`.
- `scripts/cad_to_urdf.py` — generic config-driven exporter producing:
  - `ros2_pkg/` (`package.xml`, `CMakeLists.txt`, `urdf/<name>.urdf`, `urdf/<name>.urdf.xacro`, `meshes/visual/`, `meshes/collision/`, `launch/display.launch.py`, `config/display.rviz`)
  - `simscape/` (`<name>_simscape.urdf`, `meshes/visual/`, `meshes/collision/`, `import_to_simscape.m`)
- `scripts/validate_urdf.py` — pure-Python validator (tree topology, unique names, positive mass, inertia positive-definiteness & triangle inequality, unit joint axes, required limits, mesh existence).

Detailed spec rules live in `references/urdf-spec-checklist.md`.

## Workflow

### Step 1: Locate input and run CAD inspection
Identify the `.FCStd` or `.step`/`.stp` path. Run `inspect_cad.py` via `freecadcmd`:

```bash
freecadcmd "<SKILL_DIR>/scripts/inspect_cad.py" -- \
  --input "<INPUT_FILE>" \
  --out "<OUT_DIR>/inspect.json" \
  --draft-config "<OUT_DIR>/robot.json"
```

*(If your `freecadcmd` build intercepts flags even after `--`, run `freecadcmd -c "import sys; sys.path.insert(0, r'<SKILL_DIR>/scripts'); import inspect_cad; inspect_cad.inspect_file(r'<INPUT_FILE>', r'<OUT_DIR>/inspect.json', r'<OUT_DIR>/robot.json')"`. If a FreeCAD MCP with `execute_code_headless` is already connected, you may call that same Python snippet there instead.)*

Read `inspect.json` to inspect (summarize in Python for large assemblies to save tokens):
- Every solid name, parent group/part, volume (`mm³`), global bounding box (`mm`), center of mass (`mm`), and color.
- Detected cylindrical faces / coaxial axes that suggest revolute or continuous joint locations and orientations.
- Whether the input is a single solid or a multi-part assembly.

### Step 2: Design the `robot.json` kinematic tree
Before exporting, define the links, materials, and joints accurately in `<OUT_DIR>/robot.json`:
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
Run `cad_to_urdf.py` headless via `freecadcmd`:

```bash
freecadcmd "<SKILL_DIR>/scripts/cad_to_urdf.py" -- \
  --input "<INPUT_FILE>" \
  --config "<OUT_DIR>/robot.json" \
  --out "<OUT_DIR>" \
  --mode both
```

Key correctness guarantees handled automatically by `cad_to_urdf.py`:
- Iterates `sh.Solids` so `Part.Compound` shapes never crash `.CenterOfMass`.
- Computes exact OCCT inertia about the combined link CoM via parallel-axis theorem (`rho * 1e-15 * I_mm5` → `kg·m²`), keeping URDF's negative product-of-inertia sign convention.
- Scales all exported binary STL meshes from `mm → m` (`0.001`) so `scale="1 1 1"`.
- Exports separate visual meshes (finer deflection) and collision meshes (coarser deflection) to keep physics/MoveIt fast.

### Step 4: Validate the URDF(s)
Always run `validate_urdf.py` on every generated `.urdf` file:

```bash
python "<SKILL_DIR>/scripts/validate_urdf.py" "<OUT_DIR>/simscape/<robot>_simscape.urdf"
python "<SKILL_DIR>/scripts/validate_urdf.py" "<OUT_DIR>/ros2_pkg/urdf/<robot>.urdf" --pkg-dir "<OUT_DIR>/ros2_pkg"
```

Fix any reported error (non-positive mass, triangle-inequality violation, missing `<limit>` on `revolute`/`prismatic`, non-unit axis, cycle, or missing mesh) before handing off.

### Step 5: Optional MATLAB Simscape Multibody import & verification
When the user has MATLAB + Simscape Multibody installed (no MCP required):
1. Run the generated `<OUT_DIR>/simscape/import_to_simscape.m` in MATLAB (validates via `importrobot`, imports via `smimport`, and converts all `File Solid` `ExtGeomFileName` paths to absolute paths so the `.slx` runs from any folder).
2. Press **Run** in Simulink to inspect the assembly in **Mechanics Explorer**.
3. Report the output paths, total mass, link/joint summary, and validation status clearly.

*(If a MATLAB MCP is already connected, you may execute `import_to_simscape.m` and run connectivity checks through it optionally.)*

## Notes
- Never modify the user's source `.FCStd` or `.step` file when inspecting or exporting.
- Keep all generated files inside the user's requested output directory.
- For closed-loop linkages, export a valid spanning tree in URDF and add the loop-closing joint/constraint inside Simscape Multibody or Gazebo/SDF afterward.
