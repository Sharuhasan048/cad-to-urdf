# cad-to-urdf

A universal, config-driven **FreeCAD (`.FCStd`) & STEP (`.step`/`.stp`) → URDF** exporter and **AI Agent Skill** producing clean, validated robot descriptions for **both ROS 2** (`robot_state_publisher`, `rviz2`, `colcon`) **and MATLAB Simscape Multibody** (`smimport`) — with **zero `pip` packages, zero MCP servers, and zero extra skills required**.

## Features
- **Works with `.FCStd` and `.step`/`.stp`** using FreeCAD's headless OCCT kernel (`freecadcmd`) — no GUI required.
- **Automatic CAD Inspection (`scripts/inspect_cad.py`):** Lists every solid, hierarchy container, bounding box, volume, center of mass, principal cylindrical axes (candidate revolute joints), and drafts a starter `robot.json`.
- **Exact Physics (`scripts/cad_to_urdf.py`):**
  - Handles `Part.Compound` multi-solid parts safely (`for s in sh.Solids`).
  - Aggregates exact OCCT `MatrixOfInertia` tensors via the parallel-axis theorem (`kg/m³ × 1e-15 × mm⁵ → kg·m²`).
  - Scales exported binary STL meshes from `mm → m` (`0.001`) with separate **visual** (fine) and **collision** (coarser) tessellations.
  - Preserves FreeCAD `ViewObject.ShapeColor` when available, or applies custom material densities & RGBA colors.
  - Supports `fixed`, `revolute`, `continuous`, `prismatic`, `planar`, `floating` joints, `<limit>`, `<dynamics>`, `<mimic>`, and `<safety_controller>`.
- **Dual Output Modes (`--mode both | ros2 | simscape`):**
  - **`ros2_pkg/`**: Full `ament_cmake` description package (`package.xml`, `CMakeLists.txt`, `urdf/<robot>.urdf`, `urdf/<robot>.urdf.xacro`, `meshes/visual/`, `meshes/collision/`, `launch/display.launch.py`, `config/display.rviz`).
  - **`simscape/`**: Clean `smimport`-ready URDF using relative mesh paths + auto-generated `import_to_simscape.m` (validates with `importrobot`, imports with `smimport`, and converts `ExtGeomFileName` to absolute paths so `.slx` runs from any folder).
- **Strict Validation (`scripts/validate_urdf.py`):** Pure-Python checker for XML integrity, single root, acyclic tree, unique names, positive mass, inertia positive-definiteness & triangle inequality, unit joint axes, required `<limit>` tags, and existing non-empty mesh files.

## Prerequisites & Zero-Bloat Design
This skill is built to stay **universal and lightweight** — no extra skills, MCP servers, or third-party Python packages are required:

| Dependency | Status | Purpose |
| :--- | :---: | :--- |
| **FreeCAD** (`freecadcmd`) | **Required** | Headless OCCT CAD kernel + built-in `FreeCAD`, `Part`, `MeshPart` Python modules |
| **Python 3** (stdlib only) | **Required** | Runs `scripts/validate_urdf.py` with zero `pip install` packages |
| **FreeCAD / MATLAB MCP servers** | Not required | Optional convenience if your AI agent already has them connected |
| **FreeCAD / MATLAB agent skills** | Not required | Everything needed to inspect, export, and validate lives in `scripts/` |
| **ROS 2** (`ament_cmake`, `rviz2`, `xacro`) | Optional | Only needed to build and visualize the generated `ros2_pkg/` |
| **MATLAB + Simulink + Simscape Multibody** | Optional | Only needed to run `import_to_simscape.m` and simulate in Mechanics Explorer |

## Quickstart (Standalone CLI via `freecadcmd`)

```bash
# 1. Inspect any .FCStd or .step file and generate a starter robot.json
freecadcmd scripts/inspect_cad.py -- --input path/to/model.FCStd --out ./out/inspect.json --draft-config ./out/robot.json

# 2. Edit robot.json (assign parts to links, define parent/child joints, axes, densities)

# 3. Export both ROS 2 package and Simscape Multibody URDF
freecadcmd scripts/cad_to_urdf.py -- --input path/to/model.FCStd --config ./out/robot.json --out ./out --mode both

# 4. Validate the generated URDF(s)
python scripts/validate_urdf.py ./out/simscape/my_robot_simscape.urdf
python scripts/validate_urdf.py ./out/ros2_pkg/urdf/my_robot.urdf --pkg-dir ./out/ros2_pkg
```

> Note: On Windows, pass `--` before script flags with `freecadcmd` (or invoke via `-c "import sys; sys.path.insert(0, r'scripts'); ..."` if your `freecadcmd` build intercepts flags).

## Results / Example

Tested end-to-end on a 27-part cutaway **planetary actuator** assembly (`examples/planetary_actuator.json`) across both **`.FCStd`** and **`.step`** inputs, validated with `scripts/validate_urdf.py`, MATLAB `importrobot`, and Simscape Multibody `smimport`.

| Source | Target | Links | Joints | Total Mass | Meshes Verified | Validation |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `.FCStd` | Simscape URDF (`relative`) | 6 | 5 | 2.463034 kg | 29 | **PASS** (0 errors, 0 warnings) |
| `.FCStd` | ROS 2 package (`package://`) | 6 | 5 | 2.463034 kg | 29 | **PASS** (0 errors, 0 warnings) |
| `.step` (auto-draft)* | Simscape URDF (`relative`) | 1 | 0 | 1.741504 kg | 152 | **PASS** (0 errors, 0 warnings) |
| `.step` (auto-draft)* | ROS 2 package (`package://`) | 1 | 0 | 1.741504 kg | 152 | **PASS** (0 errors, 0 warnings) |

\* *STEP auto-draft detects 76 solids and assigns default aluminum density (`2700 kg/m³`) until custom materials and joints are configured in `robot.json`.*

- **Automatic coaxial axis detection:** Found `[0, 1, 0]` at `(0.0, 0.0, 72.05) mm` (93 cylindrical faces) as the primary shaft axis and Planet 1's pin axis at `(16.97, 0.0, 89.02) mm` as `#2`.
- **MATLAB verification:** Both `.FCStd` and `.step` URDFs imported cleanly via `importrobot`, and `import_to_simscape.m` built and saved a runnable Simscape Multibody `.slx` model.

### Test Piece — FreeCAD Assembly (`.FCStd`)
![Planetary actuator FreeCAD assembly cutaway](docs/images/planetary_actuator_cad.png)

*Source: **FreeCAD** GUI 3D viewport (OCCT kernel) — original cutaway planetary actuator `.FCStd` test assembly.*

### Exported URDF — Simscape Multibody Mechanics Explorer
![Simscape Multibody Mechanics Explorer view of imported planetary actuator URDF](docs/images/simscape_mechanics_explorer.jpg)

*Source: **MATLAB / Simulink — Simscape Multibody Mechanics Explorer** — live 3D view and model tree (`PlanetaryActuator_SM`) after importing the exported URDF via `smimport`.*

### Simscape Multibody — `smimport` Block Diagram
![Simscape Multibody block diagram imported from URDF](docs/images/simscape_model.png)

*Source: **MATLAB / Simulink** model canvas — `planetary_actuator_SM.slx` block diagram auto-generated by `import_to_simscape.m` via `smimport`.*

## Compatible AI Agents & Tools
`cad-to-urdf` follows the standard `SKILL.md` + shell-script layout, so it works across modern AI coding agents (with **no MCP servers required**) as well as standalone terminals. Copy `SKILL.md`, `scripts/`, `references/`, and `examples/` into your agent's skills folder:

| Agent / Environment | Typical Skill Directory | How It Runs |
| :--- | :--- | :--- |
| **Google Antigravity** | `~/.gemini/config/skills/cad-to-urdf/` | Shell (`freecadcmd` + `python`); optional FreeCAD/MATLAB MCPs |
| **Claude Code** | `~/.claude/skills/cad-to-urdf/` *(or `.claude/skills/cad-to-urdf/`)* | Shell (`freecadcmd` + `python`); optional MCPs |
| **Gemini CLI** | `~/.gemini/skills/cad-to-urdf/` *(or `.gemini/skills/cad-to-urdf/`)* | Shell (`freecadcmd` + `python`); optional MCPs |
| **OpenAI Codex CLI** | `~/.codex/skills/cad-to-urdf/` *(or `.codex/skills/cad-to-urdf/`)* | Shell (`freecadcmd` + `python`); optional MCPs |
| **Other agents / Standalone CLI** | Anywhere on disk | Run `scripts/*.py` directly via `freecadcmd` and `python` |

Then point the agent to any `.FCStd`, `.step`, or `.stp` file and ask it to inspect, convert to URDF, and run validation (`validate_urdf.py`).

**Optional companion tools & plugins:**
- **FreeCAD GUI macro:** Copy `macro/CADToURDF.FCMacro` into your FreeCAD Macro folder to run inspection or export from **Macro → Macros** (no AI required).
- **ROS 2 toolchain:** `colcon`, `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`, `xacro` (or Gazebo / MoveIt) to test and launch `ros2_pkg/`.
- **MATLAB / Simulink toolchain:** Robotics System Toolbox (`importrobot`) and Simscape Multibody (`smimport`, Mechanics Explorer) to import and simulate `simscape/`.

## Repository Layout
```text
cad-to-urdf/
├── SKILL.md                               # Universal AI agent skill instructions
├── README.md
├── LICENSE                                # MIT
├── scripts/
│   ├── inspect_cad.py                     # CAD analyzer + draft config generator
│   ├── cad_to_urdf.py                     # Generic FCStd/STEP -> URDF exporter
│   └── validate_urdf.py                   # Pure-Python URDF validator (stdlib only)
├── references/
│   └── urdf-spec-checklist.md             # ROS 2 + Simscape + inertia reference
├── macro/
│   └── CADToURDF.FCMacro                  # Optional FreeCAD GUI macro wrapper
├── docs/
│   └── images/                            # Result screenshots (with sources above)
│       ├── planetary_actuator_cad.png
│       ├── simscape_mechanics_explorer.jpg
│       └── simscape_model.png
└── examples/
    └── planetary_actuator.json            # Example dual-target config
```

## License
MIT
