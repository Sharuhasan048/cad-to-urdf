# URDF Specification Checklist (ROS 2 & MATLAB Simscape Multibody)

## Units & Coordinate Conventions
- **Length:** metres (`m`). CAD files in millimetres (`mm`) must be scaled by `0.001`.
- **Mass:** kilograms (`kg`).
- **Inertia:** `kg·m²`.
- **Angles:** radians (`rad`) in `rpy` and `revolute`/`prismatic` limits.
- **Frames:** Right-handed Cartesian, `Z`-up world convention.

## `<inertial>` Requirements
- `<origin xyz="x y z" rpy="r p y"/>` locates the link **Center of Mass (CoM)** in the link frame.
- `<mass value="m"/>` must be strictly `> 0` for dynamic links.
- `<inertia ixx ixy ixz iyy iyz izz/>` must be symmetric, positive-definite:
  - `ixx > 0`, `iyy > 0`, `izz > 0`
  - Triangle inequality: `ixx + iyy >= izz`, `ixx + izz >= iyy`, `iyy + izz >= ixx`
  - All 3 eigenvalues `> 0`.
- **Sign convention:** URDF uses **negative products of inertia** (`ixy = -∫xy dm`). FreeCAD/OCCT `Shape.MatrixOfInertia` already uses this tensor definition (`I_ij = δ_ij ∫r² dm - ∫x_i x_j dm`), evaluated at the solid's Center of Mass in unit-density `mm⁵`. Multiplying by `density_kg_m3 * 1e-15` yields exact `kg·m²`.

## `<visual>` and `<collision>`
- Use high/medium-detail meshes for `<visual>` with `<material><color rgba="r g b a"/></material>`.
- Use coarser meshes or primitives (`<box>`, `<cylinder>`, `<sphere>`) for `<collision>` to avoid slow physics/MoveIt checks.
- **ROS 2 mesh paths:** `package://<pkg_name>/meshes/visual/<file>.stl`
- **Simscape Multibody mesh paths:** relative paths like `meshes/visual/<file>.stl` during `smimport`, then convert `File Solid` `ExtGeomFileName` to absolute paths inside the saved `.slx` so it runs regardless of MATLAB's `pwd`.

## `<joint>` Rules
- Must form a **strict acyclic tree** (single root link, no loops).
- Joint types: `fixed`, `revolute`, `continuous`, `prismatic`, `planar`, `floating`.
- `<axis xyz="ax ay az"/>` must be a non-zero unit vector (normalized).
- **`<limit lower upper effort velocity/>` is strictly required** for `revolute` and `prismatic` joints in both ROS 2 and MATLAB `smimport`.
- `<dynamics damping friction/>` supported by both Gazebo and `smimport`.
- `<mimic joint multiplier offset/>` supported by `joint_state_publisher`, Gazebo plugins, and `smimport`.

## ROS 2 `ament_cmake` Description Package Layout
```text
<pkg_name>/
├── CMakeLists.txt
├── package.xml          # format="3", robot_state_publisher, joint_state_publisher_gui, rviz2, xacro
├── config/
│   └── display.rviz
├── launch/
│   └── display.launch.py
├── meshes/
│   ├── visual/
│   └── collision/
└── urdf/
    ├── <robot>.urdf
    └── <robot>.urdf.xacro
```

## Common Pitfalls
1. **`Part.Compound.CenterOfMass` error in FreeCAD:** Always iterate `sh.Solids` instead of accessing `.CenterOfMass` on a compound.
2. **Relative STL missing error in Simscape:** After `smimport`, update each `File Solid` block's `ExtGeomFileName` to an absolute path (or add the URDF directory to MATLAB's path).
3. **Closed-loop mechanisms:** Pure URDF cannot represent loops; pick a spanning tree and close loops in Simscape Multibody (`Common Gear Constraint`, joints) or SDF/Gazebo.
4. **Coincident/zero-mass dummy links:** Avoid `mass="0"`; for virtual frames in Gazebo/Simscape use a tiny positive mass/inertia (`1e-6` kg, `1e-9` kg·m²) or omit `<inertial>` only when intended as the grounded root.
