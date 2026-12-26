"""Inspect any FreeCAD (.FCStd) or STEP (.step/.stp) file for URDF authoring.

Works headless via freecadcmd or inside FreeCAD GUI.
Never modifies the input CAD file.
"""
import argparse
import json
import math
import os
import re
import sys

import FreeCAD as App
import Part


def sanitize_name(name):
    s = re.sub(r"[^a-zA-Z0-9_]+", "_", name.strip()).strip("_").lower()
    if not s or s[0].isdigit():
        s = "link_" + s
    return s


def load_cad_objects(input_path):
    """Open .FCStd or import .step/.stp into a temporary document.

    Returns (doc, temp_doc_bool, list_of_part_objects).
    """
    ext = os.path.splitext(input_path)[1].lower()
    if ext == ".fcstd":
        doc = App.openDocument(input_path)
        temp_doc = True
    elif ext in (".step", ".stp"):
        doc = App.newDocument("_cad_inspect_tmp")
        Part.insert(input_path, doc.Name)
        doc.recompute()
        temp_doc = True
    else:
        raise ValueError(f"Unsupported CAD format '{ext}'. Expected .FCStd, .step, or .stp")

    objs = []
    for o in doc.Objects:
        if not o.isDerivedFrom("Part::Feature"):
            continue
        if o.isDerivedFrom("App::Part") or o.isDerivedFrom("App::Origin") or o.isDerivedFrom("PartDesign::Plane"):
            continue
        try:
            sh = o.Shape
            if sh is None or sh.isNull() or len(sh.Solids) == 0:
                continue
            if sh.Volume <= 1e-6:
                continue
            objs.append(o)
        except Exception:
            continue
    return doc, temp_doc, objs


def solid_stats(shape):
    """Compound-safe volume (mm^3) and center of mass (mm)."""
    solids = shape.Solids if hasattr(shape, "Solids") and shape.Solids else [shape]
    total_vol = 0.0
    com_sum = App.Vector(0.0, 0.0, 0.0)
    for s in solids:
        v = s.Volume
        if v <= 0:
            continue
        total_vol += v
        com_sum += s.CenterOfMass * v
    com = com_sum * (1.0 / total_vol) if total_vol > 0 else App.Vector(0, 0, 0)
    return total_vol, len(solids), com


def detect_cylindrical_axes(shape, max_axes=5):
    """Detect dominant cylindrical face axes (candidate revolute/continuous joint axes)."""
    buckets = {}
    for face in shape.Faces:
        surf = face.Surface
        if surf.__class__.__name__ != "Cylinder":
            continue
        axis = surf.Axis
        if axis.Length < 1e-9:
            continue
        ax = App.Vector(axis.x, axis.y, axis.z).normalize()
        # Canonicalize sign so +dir and -dir group together
        for comp in (ax.x, ax.y, ax.z):
            if abs(comp) > 1e-3:
                if comp < 0:
                    ax = ax * -1.0
                break
        ctr = surf.Center
        # Project center perpendicular to axis for coaxial grouping
        p_perp = ctr - ax * ctr.dot(ax)
        key = (
            round(ax.x, 2), round(ax.y, 2), round(ax.z, 2),
            round(p_perp.x, 1), round(p_perp.y, 1), round(p_perp.z, 1),
        )
        entry = buckets.get(key)
        if entry is None:
            buckets[key] = {
                "axis": [round(ax.x, 4), round(ax.y, 4), round(ax.z, 4)],
                "origin_mm": [round(p_perp.x, 2), round(p_perp.y, 2), round(p_perp.z, 2)],
                "count": 0,
                "max_radius_mm": 0.0,
            }
            entry = buckets[key]
        entry["count"] += 1
        entry["max_radius_mm"] = max(entry["max_radius_mm"], round(surf.Radius, 2))
    ranked = sorted(buckets.values(), key=lambda d: (d["count"], d["max_radius_mm"]), reverse=True)
    return ranked[:max_axes]


def get_parent_group_name(obj):
    if hasattr(obj, "InList") and obj.InList:
        for parent in obj.InList:
            if parent.isDerivedFrom("App::DocumentObjectGroup") or parent.isDerivedFrom("App::Part"):
                return parent.Name
    return None


def get_obj_color(obj):
    try:
        if hasattr(obj, "ViewObject") and obj.ViewObject is not None:
            sc = obj.ViewObject.ShapeColor
            return [round(float(sc[0]), 3), round(float(sc[1]), 3), round(float(sc[2]), 3), 1.0]
    except Exception:
        pass
    return None


def inspect_file(input_path, out_json=None, draft_config_path=None):
    input_path = os.path.abspath(input_path)
    doc, temp_doc, objs = load_cad_objects(input_path)
    try:
        parts = []
        global_bb = None
        all_axes = {}
        for o in objs:
            sh = o.Shape.copy()
            sh.Placement = o.getGlobalPlacement()
            vol, n_solids, com = solid_stats(sh)
            bb = sh.BoundBox
            if global_bb is None:
                global_bb = App.BoundBox(bb)
            else:
                global_bb.add(bb)
            cyl_axes = detect_cylindrical_axes(sh, max_axes=4)
            for ax in cyl_axes:
                akey = (tuple(ax["axis"]), tuple(ax["origin_mm"]))
                all_axes[akey] = all_axes.get(akey, 0) + ax["count"]

            parts.append({
                "name": o.Name,
                "label": o.Label,
                "type_id": o.TypeId,
                "parent_group": get_parent_group_name(o),
                "solid_count": n_solids,
                "volume_mm3": round(vol, 2),
                "center_of_mass_mm": [round(com.x, 3), round(com.y, 3), round(com.z, 3)],
                "bbox_mm": {
                    "min": [round(bb.XMin, 3), round(bb.YMin, 3), round(bb.ZMin, 3)],
                    "max": [round(bb.XMax, 3), round(bb.YMax, 3), round(bb.ZMax, 3)],
                    "size": [round(bb.XLength, 3), round(bb.YLength, 3), round(bb.ZLength, 3)],
                },
                "color_rgba": get_obj_color(o),
                "candidate_axes": cyl_axes,
                "is_valid": bool(sh.isValid()),
            })

        ranked_axes = [
            {"axis": list(k[0]), "origin_mm": list(k[1]), "cyl_face_hits": v}
            for k, v in sorted(all_axes.items(), key=lambda kv: kv[1], reverse=True)[:10]
        ]

        report = {
            "input_file": input_path,
            "format": os.path.splitext(input_path)[1].lower(),
            "document_name": doc.Name,
            "part_count": len(parts),
            "overall_bbox_mm": {
                "min": [round(global_bb.XMin, 3), round(global_bb.YMin, 3), round(global_bb.ZMin, 3)],
                "max": [round(global_bb.XMax, 3), round(global_bb.YMax, 3), round(global_bb.ZMax, 3)],
                "size": [round(global_bb.XLength, 3), round(global_bb.YLength, 3), round(global_bb.ZLength, 3)],
            } if global_bb else None,
            "dominant_coaxial_axes": ranked_axes,
            "parts": parts,
        }

        if out_json:
            os.makedirs(os.path.dirname(os.path.abspath(out_json)), exist_ok=True)
            with open(out_json, "w", encoding="utf-8") as f:
                json.dump(report, f, indent=2)
            print(f"[inspect_cad] Wrote inspection report: {out_json} ({len(parts)} parts)")

        if draft_config_path:
            robot_name = sanitize_name(os.path.splitext(os.path.basename(input_path))[0])
            draft = {
                "robot_name": robot_name,
                "ros2_package": f"{robot_name}_description",
                "unit_scale_to_m": 0.001,
                "default_density_kg_m3": 2700.0,
                "mesh": {
                    "visual_linear_deflection": 0.15,
                    "visual_angular_deflection": 0.35,
                    "collision_linear_deflection": 0.8,
                    "collision_angular_deflection": 0.7,
                },
                "materials": {
                    "aluminum_6061": {"density": 2700.0, "rgba": [0.68, 0.71, 0.75, 1.0]},
                    "steel":         {"density": 7850.0, "rgba": [0.45, 0.48, 0.53, 1.0]},
                    "brass":         {"density": 8500.0, "rgba": [0.84, 0.66, 0.24, 1.0]},
                    "pla":           {"density": 1240.0, "rgba": [0.22, 0.52, 0.82, 1.0]},
                },
                "links": [
                    {
                        "name": "base_link",
                        "origin_m": [0.0, 0.0, 0.0],
                        "parts": [
                            {
                                "object": p["name"],
                                "material": "aluminum_6061",
                                "rgba": p["color_rgba"] or [0.68, 0.71, 0.75, 1.0],
                                "collision": True,
                            }
                            for p in parts
                        ],
                    }
                ],
                "joints": [],
                "_notes": "Starter config: all parts are grouped into base_link. Split moving parts into child links and add revolute/continuous/prismatic/fixed joints. See dominant_coaxial_axes in inspect.json.",
            }
            os.makedirs(os.path.dirname(os.path.abspath(draft_config_path)), exist_ok=True)
            with open(draft_config_path, "w", encoding="utf-8") as f:
                json.dump(draft, f, indent=2)
            print(f"[inspect_cad] Wrote draft config: {draft_config_path}")

        return report
    finally:
        if temp_doc:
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
    parser = argparse.ArgumentParser(description="Inspect a FreeCAD (.FCStd) or STEP (.step/.stp) model for URDF export.")
    parser.add_argument("--input", required=True, help="Path to .FCStd, .step, or .stp file")
    parser.add_argument("--out", default=None, help="Output JSON inspection report path")
    parser.add_argument("--draft-config", default=None, help="Optional starter robot.json output path")
    return parser.parse_args(argv)


if __name__ == "__main__":
    args = _parse_cli()
    inspect_file(args.input, args.out, args.draft_config)
