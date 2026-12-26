# cad-to-urdf

A generic, config-driven **FreeCAD (`.FCStd`) & STEP (`.step`/`.stp`) → URDF** converter and **Antigravity Skill** producing clean, validated robot descriptions for **both ROS 2** (`robot_state_publisher`, `rviz2`, `colcon`) **and MATLAB Simscape Multibody** (`smimport`).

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

## Quickstart (CLI via `freecadcmd`)

```bash
# 1. Inspect any .FCStd or .step file and generate a starter robot.json
freecadcmd scripts/inspect_cad.py -- --input path/to/model.FCStd --out ./out/inspect.json --draft-config ./out/robot.json

# 2. Edit robot.json (assign parts to links, define parent/child joints, axes, densities)

# 3. Export both ROS 2 package and Simscape Multibody URDF
freecadcmd scripts/cad_to_urdf.py -- --input path/to/model.FCStd --config ./out/robot.json --out ./out --mode both

# 4. Validate the generated URDF(s)
python scripts/validate_urdf.py ./out/simscape/my_robot_simscape.urdf
```

> Note: On Windows, pass `--` before script flags with `freecadcmd` or run via `-c "import sys; sys.path.insert(0, ...); ..."` if your `freecadcmd` parses flags directly.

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

### Exported URDF — MATLAB `importrobot` Verification
![MATLAB importrobot 3D visualization of planetary actuator URDF](docs/images/matlab_importrobot.png)

### Simscape Multibody — `smimport` Model
![Simscape Multibody block diagram imported from URDF](docs/images/simscape_model.png)

## Use as an Antigravity Skill
Install `cad-to-urdf` into `~/.gemini/config/skills/cad-to-urdf/` (copy `SKILL.md`, `scripts/`, `references/`, and `examples/`). Then in any chat, simply point to a `.FCStd` or `.step` file and ask Antigravity to convert it to a URDF.

## Use inside FreeCAD GUI
Copy `macro/CADToURDF.FCMacro` into your FreeCAD Macro folder to run inspection or export straight from **Macro → Macros**.

## Repository Layout
```text
cad-to-urdf/
├── SKILL.md                           # Antigravity skill instructions
├── README.md
├── LICENSE                            # MIT
├── scripts/
│   ├── inspect_cad.py                 # CAD analyzer + draft config generator
│   ├── cad_to_urdf.py                 # Generic FCStd/STEP -> URDF exporter
│   └── validate_urdf.py               # Pure-Python URDF validator
├── references/
│   └── urdf-spec-checklist.md         # ROS 2 + Simscape + inertia reference
├── macro/
│   └── CADToURDF.FCMacro              # FreeCAD macro wrapper
├── docs/
│   └── images/                        # Result screenshots for README
│       ├── planetary_actuator_cad.png
│       ├── matlab_importrobot.png
│       └── simscape_model.png
└── examples/
    └── planetary_actuator.json        # Example dual-target config
```

## License
MIT
