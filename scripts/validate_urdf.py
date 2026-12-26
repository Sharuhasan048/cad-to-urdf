"""Pure-Python URDF validator (zero external dependencies).

Checks:
  - Well-formed XML and <robot> root
  - Unique link and joint names
  - Strict acyclic tree with a single root link
  - Positive mass, positive diagonal inertias, triangle inequality, and 3x3 positive definiteness
  - Normalized joint axes for non-fixed joints
  - Required <limit> tag on revolute and prismatic joints
  - Referenced mesh files exist and are non-empty (relative or package://)
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET


def _parse_vec(s, expected_len):
    parts = [float(x) for x in s.strip().split()]
    if len(parts) != expected_len:
        raise ValueError(f"Expected {expected_len} floats, got {len(parts)} in '{s}'")
    return parts


def _jacobi_eigenvalues_3x3(m):
    """Exact eigenvalues of symmetric 3x3 matrix via Jacobi sweeps (pure Python)."""
    a = [[float(m[i][j]) for j in range(3)] for i in range(3)]
    for _ in range(30):
        # Find largest off-diagonal
        p, q, mx = 0, 1, abs(a[0][1])
        for i, j in ((0, 2), (1, 2)):
            if abs(a[i][j]) > mx:
                p, q, mx = i, j, abs(a[i][j])
        if mx < 1e-18:
            break
        diff = a[q][q] - a[p][p]
        if abs(diff) < 1e-18:
            phi = math.pi / 4.0
        else:
            phi = 0.5 * math.atan2(2.0 * a[p][q], diff)
        c, s = math.cos(phi), math.sin(phi)
        app, aqq, apq = a[p][p], a[q][q], a[p][q]
        a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq
        a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq
        a[p][q] = a[q][p] = 0.0
        for r in range(3):
            if r != p and r != q:
                arp, arq = a[r][p], a[r][q]
                a[r][p] = a[p][r] = c * arp - s * arq
                a[r][q] = a[q][r] = s * arp + c * arq
    return [a[0][0], a[1][1], a[2][2]]


def _resolve_mesh_path(uri, urdf_dir, pkg_dir):
    if uri.startswith("package://"):
        rest = uri[len("package://"):]
        parts = rest.split("/", 1)
        if len(parts) == 2 and pkg_dir:
            return os.path.join(pkg_dir, parts[1].replace("/", os.sep))
        return None
    if os.path.isabs(uri):
        return uri
    return os.path.join(urdf_dir, uri.replace("/", os.sep))


def validate_urdf(urdf_path, pkg_dir=None):
    errors = []
    warnings = []
    urdf_path = os.path.abspath(urdf_path)
    urdf_dir = os.path.dirname(urdf_path)
    if not os.path.isfile(urdf_path):
        return {"ok": False, "errors": [f"URDF not found: {urdf_path}"], "warnings": []}

    try:
        tree = ET.parse(urdf_path)
    except ET.ParseError as ex:
        return {"ok": False, "errors": [f"XML parse error: {ex}"], "warnings": []}

    root = tree.getroot()
    if root.tag != "robot":
        errors.append(f"Root element must be <robot>, got <{root.tag}>")
    if not root.attrib.get("name"):
        warnings.append("Missing <robot name='...'> attribute")

    links = {}
    total_mass = 0.0
    mesh_checked = 0

    for link in root.findall("link"):
        lname = link.attrib.get("name", "")
        if not lname:
            errors.append("Found <link> without name attribute")
            continue
        if lname in links:
            errors.append(f"Duplicate link name: '{lname}'")
            continue
        links[lname] = link

        iner = link.find("inertial")
        if iner is None:
            warnings.append(f"Link '{lname}' has no <inertial> element")
        else:
            m_el = iner.find("mass")
            i_el = iner.find("inertia")
            if m_el is None or "value" not in m_el.attrib:
                errors.append(f"Link '{lname}' missing <mass value='...'>")
            else:
                m = float(m_el.attrib["value"])
                total_mass += m
                if m <= 0.0:
                    errors.append(f"Link '{lname}' has non-positive mass: {m}")
            if i_el is None:
                errors.append(f"Link '{lname}' missing <inertia>")
            else:
                try:
                    ixx = float(i_el.attrib["ixx"])
                    ixy = float(i_el.attrib["ixy"])
                    ixz = float(i_el.attrib["ixz"])
                    iyy = float(i_el.attrib["iyy"])
                    iyz = float(i_el.attrib["iyz"])
                    izz = float(i_el.attrib["izz"])
                    if min(ixx, iyy, izz) <= 0.0:
                        errors.append(f"Link '{lname}' has non-positive diagonal inertia")
                    tol = 1e-12 * max(ixx, iyy, izz, 1.0)
                    if (ixx + iyy < izz - tol) or (ixx + izz < iyy - tol) or (iyy + izz < ixx - tol):
                        errors.append(f"Link '{lname}' violates inertia triangle inequality")
                    eigs = _jacobi_eigenvalues_3x3([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
                    if min(eigs) <= 0.0:
                        errors.append(f"Link '{lname}' inertia tensor is not positive-definite (min eig={min(eigs):.3e})")
                except KeyError as ex:
                    errors.append(f"Link '{lname}' missing inertia attr {ex}")

        for tag in ("visual", "collision"):
            for elem in link.findall(tag):
                mesh = elem.find("geometry/mesh")
                if mesh is not None and "filename" in mesh.attrib:
                    uri = mesh.attrib["filename"]
                    resolved = _resolve_mesh_path(uri, urdf_dir, pkg_dir)
                    if resolved is None:
                        warnings.append(f"Link '{lname}' ({tag}): pass --pkg-dir to verify {uri}")
                    elif not os.path.isfile(resolved) or os.path.getsize(resolved) == 0:
                        errors.append(f"Link '{lname}' ({tag}): missing or empty mesh {resolved}")
                    else:
                        mesh_checked += 1

    joints = {}
    children = set()
    parent_map = {}
    valid_types = {"revolute", "continuous", "prismatic", "fixed", "floating", "planar"}
    for j in root.findall("joint"):
        jname = j.attrib.get("name", "")
        jtype = j.attrib.get("type", "")
        if not jname:
            errors.append("Found <joint> without name attribute")
            continue
        if jname in joints:
            errors.append(f"Duplicate joint name: '{jname}'")
            continue
        if jtype not in valid_types:
            errors.append(f"Joint '{jname}' has invalid type '{jtype}'")
        joints[jname] = j

        p_el = j.find("parent")
        c_el = j.find("child")
        if p_el is None or c_el is None:
            errors.append(f"Joint '{jname}' missing <parent> or <child>")
            continue
        pname = p_el.attrib.get("link", "")
        cname = c_el.attrib.get("link", "")
        if pname not in links:
            errors.append(f"Joint '{jname}' references unknown parent link '{pname}'")
        if cname not in links:
            errors.append(f"Joint '{jname}' references unknown child link '{cname}'")
        if cname in children:
            errors.append(f"Link '{cname}' has multiple parent joints (closed loop / not a tree)")
        children.add(cname)
        parent_map[cname] = pname

        if jtype not in ("fixed", "floating"):
            ax_el = j.find("axis")
            if ax_el is None or "xyz" not in ax_el.attrib:
                warnings.append(f"Joint '{jname}' missing <axis>; defaults to [1,0,0]")
            else:
                ax = _parse_vec(ax_el.attrib["xyz"], 3)
                norm = math.sqrt(sum(v * v for v in ax))
                if abs(norm - 1.0) > 1e-3:
                    errors.append(f"Joint '{jname}' axis is not unit-normalized (norm={norm:.4f})")

        if jtype in ("revolute", "prismatic"):
            lim = j.find("limit")
            if lim is None:
                errors.append(f"Joint '{jname}' ({jtype}) requires <limit>")
            else:
                for attr in ("lower", "upper", "effort", "velocity"):
                    if attr not in lim.attrib:
                        errors.append(f"Joint '{jname}' <limit> missing '{attr}'")
                if "lower" in lim.attrib and "upper" in lim.attrib:
                    if float(lim.attrib["lower"]) > float(lim.attrib["upper"]):
                        errors.append(f"Joint '{jname}' limit lower > upper")

    roots = [l for l in links if l not in children]
    if len(roots) != 1:
        errors.append(f"Expected exactly 1 root link, found {len(roots)}: {roots}")

    # Cycle detection
    for node in links:
        seen = set()
        cur = node
        while cur in parent_map:
            if cur in seen:
                errors.append(f"Cycle detected involving link '{cur}'")
                break
            seen.add(cur)
            cur = parent_map[cur]

    return {
        "ok": len(errors) == 0,
        "urdf": urdf_path,
        "robot_name": root.attrib.get("name", ""),
        "links": len(links),
        "joints": len(joints),
        "root": roots[0] if len(roots) == 1 else None,
        "total_mass_kg": round(total_mass, 6),
        "meshes_verified": mesh_checked,
        "errors": errors,
        "warnings": warnings,
    }


def main():
    parser = argparse.ArgumentParser(description="Validate a URDF file for ROS 2 and Simscape Multibody.")
    parser.add_argument("urdf", help="Path to .urdf file")
    parser.add_argument("--pkg-dir", default=None, help="ROS 2 package root for resolving package:// URIs")
    args = parser.parse_args()
    res = validate_urdf(args.urdf, pkg_dir=args.pkg_dir)
    status = "PASS" if res["ok"] else "FAIL"
    print(f"[{status}] {res['urdf']} | robot={res['robot_name']} | links={res['links']} joints={res['joints']} root={res['root']} mass={res['total_mass_kg']} kg meshes_ok={res['meshes_verified']}")
    for w in res["warnings"]:
        print(f"  WARN: {w}")
    for e in res["errors"]:
        print(f"  ERR : {e}")
    sys.exit(0 if res["ok"] else 1)


if __name__ == "__main__":
    main()
