#!/usr/bin/env python3
"""Convert STEP CAD parts into simple LDraw DAT files for LDCad.

This creates mesh-based, unofficial LDraw parts. It does not create native
LDraw primitives, but the output is directly loadable by LDCad.
"""

from __future__ import annotations

import argparse
from datetime import date
from pathlib import Path
import re
import sys

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS


QUALITY_PRESETS = {
    "light": (0.25, 0.35),
    "medium": (0.18, 0.25),
    "fine": (0.12, 0.18),
}


def slugify(value: str) -> str:
    value = value.strip().lower()
    value = re.sub(r"[^a-z0-9]+", "_", value)
    return value.strip("_") or "converted_part"


def ldraw_number(value: float) -> str:
    value = 0.0 if abs(value) < 0.0005 else float(value)
    text = f"{value:.3f}".rstrip("0").rstrip(".")
    if text in {"", "-0"}:
        return "0"
    return text


def unit_vector(vector: np.ndarray) -> np.ndarray:
    length = np.linalg.norm(vector)
    if length == 0:
        raise ValueError("Cannot normalize a zero-length vector.")
    return vector / length


def orientation_for_ldraw_y_axis(direction: np.ndarray) -> np.ndarray:
    """Return an LDraw row-major matrix whose local Y axis follows direction."""
    local_y = unit_vector(direction.astype(float))
    seed = np.array([0.0, 1.0, 0.0])
    if abs(float(np.dot(seed, local_y))) > 0.9:
        seed = np.array([1.0, 0.0, 0.0])

    local_x = unit_vector(np.cross(seed, local_y))
    local_z = unit_vector(np.cross(local_x, local_y))
    return np.column_stack((local_x, local_y, local_z))


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Convert a STEP file into an LDraw DAT mesh for LDCad."
    )
    parser.add_argument("step_file", type=Path, help="Input .step or .stp file")
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="Output .dat path. Defaults to the STEP filename with _ldcad.dat.",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Also write a small .ldr wrapper that references the DAT file.",
    )
    parser.add_argument(
        "--quality",
        choices=sorted(QUALITY_PRESETS),
        default="medium",
        help="Mesh quality preset. Default: medium.",
    )
    parser.add_argument(
        "--tolerance",
        type=float,
        help="Override linear mesh tolerance in source units, usually millimeters.",
    )
    parser.add_argument(
        "--angular-tolerance",
        type=float,
        help="Override angular mesh tolerance in radians.",
    )
    parser.add_argument(
        "--scale",
        type=float,
        default=2.5,
        help="Scale from source units to LDraw units. Default: 2.5 for mm to LDU.",
    )
    parser.add_argument(
        "--title",
        help="LDraw title/comment name. Defaults to the STEP filename.",
    )
    parser.add_argument(
        "--color",
        default="16",
        help="LDraw color code for generated triangles. Default: 16.",
    )
    parser.add_argument(
        "--keep-stl",
        action="store_true",
        help="Keep the intermediate STL next to the output DAT.",
    )
    parser.add_argument(
        "--no-center",
        action="store_true",
        help="Do not center the part on its source bounding box.",
    )
    parser.add_argument(
        "--axis-mode",
        choices=["z-up-to-ldraw", "identity"],
        default="z-up-to-ldraw",
        help=(
            "Coordinate mapping. z-up-to-ldraw outputs X'=X, Y'=-Z, Z'=Y. "
            "identity keeps axes unchanged except scaling."
        ),
    )
    parser.add_argument(
        "--snap-vex-iq-holes",
        action="store_true",
        help=(
            "Auto-add LDCad SNAP_CYL metadata for VEX IQ-style round pin holes "
            "detected in the STEP file."
        ),
    )
    return parser


def output_path_for(step_file: Path) -> Path:
    return step_file.with_name(f"{slugify(step_file.stem)}_ldcad.dat")


def import_step_to_stl(
    step_file: Path,
    stl_file: Path,
    tolerance: float,
    angular_tolerance: float,
) -> None:
    print(f"Importing STEP: {step_file}")
    shape = cq.importers.importStep(str(step_file))

    print(
        "Meshing/exporting STL: "
        f"{stl_file} (tolerance={tolerance}, angular={angular_tolerance})"
    )
    cq.exporters.export(
        shape,
        str(stl_file),
        tolerance=tolerance,
        angularTolerance=angular_tolerance,
    )


def to_ldraw_vertices(
    vertices: np.ndarray,
    bounds: np.ndarray,
    scale: float,
    center: bool,
    axis_mode: str,
) -> np.ndarray:
    working = vertices.astype(float, copy=True)
    if center:
        working -= bounds.mean(axis=0)

    if axis_mode == "identity":
        return working * scale

    # LDraw convention is X right, Y down, Z forward. Most CAD STEP files are
    # Z-up, so CAD Z becomes negative LDraw Y and CAD Y becomes LDraw Z.
    return np.column_stack(
        (
            working[:, 0] * scale,
            -working[:, 2] * scale,
            working[:, 1] * scale,
        )
    )


def source_point_to_ldraw(
    point: np.ndarray,
    bounds: np.ndarray,
    scale: float,
    center: bool,
    axis_mode: str,
) -> np.ndarray:
    return to_ldraw_vertices(
        point.reshape(1, 3),
        bounds=bounds,
        scale=scale,
        center=center,
        axis_mode=axis_mode,
    )[0]


def source_direction_to_ldraw(direction: np.ndarray, axis_mode: str) -> np.ndarray:
    direction = unit_vector(direction.astype(float))
    if axis_mode == "identity":
        return direction
    return unit_vector(np.array([direction[0], -direction[2], direction[1]]))


def detect_vex_iq_hole_snaps(
    step_file: Path,
    bounds: np.ndarray,
    scale: float,
    center: bool,
    axis_mode: str,
) -> list[str]:
    """Detect simple VEX IQ round holes and return LDCad SNAP_CYL metas."""
    reader = STEPControl_Reader()
    reader.ReadFile(str(step_file))
    reader.TransferRoots()
    shape = reader.OneShape()

    groups: dict[tuple[int, tuple[float, float, float]], dict[str, object]] = {}
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        surface = BRepAdaptor_Surface(face, True)
        if surface.GetType() != GeomAbs_Cylinder:
            explorer.Next()
            continue

        cylinder = surface.Cylinder()
        radius = float(cylinder.Radius())
        if not 2.9 <= radius <= 3.3:
            explorer.Next()
            continue

        axis = cylinder.Axis()
        native_dir = np.array(
            [axis.Direction().X(), axis.Direction().Y(), axis.Direction().Z()],
            dtype=float,
        )
        major_axis = int(np.argmax(np.abs(native_dir)))
        if abs(native_dir[major_axis]) < 0.95:
            explorer.Next()
            continue

        canonical_dir = np.zeros(3)
        canonical_dir[major_axis] = 1.0
        location = np.array(
            [axis.Location().X(), axis.Location().Y(), axis.Location().Z()],
            dtype=float,
        )
        perpendicular_center = location - np.dot(location, canonical_dir) * canonical_dir
        key = (
            major_axis,
            tuple(float(round(value, 1)) for value in perpendicular_center),
        )

        first_v = float(surface.FirstVParameter())
        last_v = float(surface.LastVParameter())
        endpoint_a = location + native_dir * first_v
        endpoint_b = location + native_dir * last_v
        axis_values = [
            float(np.dot(endpoint_a, canonical_dir)),
            float(np.dot(endpoint_b, canonical_dir)),
        ]

        group = groups.setdefault(
            key,
            {
                "radii": [],
                "axis_values": [],
                "perpendicular_centers": [],
                "face_count": 0,
            },
        )
        group["radii"].append(radius)  # type: ignore[index, union-attr]
        group["axis_values"].extend(axis_values)  # type: ignore[index, union-attr]
        group["perpendicular_centers"].append(perpendicular_center)  # type: ignore[index, union-attr]
        group["face_count"] = int(group["face_count"]) + 1

        explorer.Next()

    snap_lines = []
    snap_index = 1
    for (major_axis, _), group in sorted(groups.items()):
        face_count = int(group["face_count"])
        if face_count < 4:
            continue

        axis_values = np.array(group["axis_values"], dtype=float)
        source_length = float(axis_values.max() - axis_values.min())
        if source_length < 5.0:
            continue

        canonical_dir = np.zeros(3)
        canonical_dir[major_axis] = 1.0
        axis_center = float((axis_values.min() + axis_values.max()) / 2)
        perpendicular_center = np.mean(
            np.array(group["perpendicular_centers"], dtype=float),
            axis=0,
        )
        source_center = perpendicular_center + axis_center * canonical_dir

        ldraw_center = source_point_to_ldraw(
            source_center,
            bounds=bounds,
            scale=scale,
            center=center,
            axis_mode=axis_mode,
        )
        ldraw_direction = source_direction_to_ldraw(canonical_dir, axis_mode)
        orientation = orientation_for_ldraw_y_axis(ldraw_direction)
        radius = float(np.median(np.array(group["radii"], dtype=float))) * scale
        length = source_length * scale

        pos_text = " ".join(ldraw_number(value) for value in ldraw_center)
        ori_text = " ".join(ldraw_number(value) for value in orientation.reshape(-1))
        snap_lines.append(
            "0 !LDCAD SNAP_CYL "
            f"[id=vexIqHole{snap_index}] "
            "[gender=F] [caps=none] "
            f"[secs=R {ldraw_number(radius)} {ldraw_number(length)}] "
            "[center=true] [slide=true] "
            f"[pos={pos_text}] [ori={ori_text}]"
        )
        snap_index += 1

    return snap_lines


def write_ldraw_dat(
    mesh: trimesh.Trimesh,
    output: Path,
    source: Path,
    title: str,
    quality: str,
    color: str,
    scale: float,
    center: bool,
    axis_mode: str,
    snap_lines: list[str],
) -> tuple[int, int]:
    ldraw_vertices = to_ldraw_vertices(
        mesh.vertices,
        mesh.bounds,
        scale=scale,
        center=center,
        axis_mode=axis_mode,
    )
    extents = mesh.extents
    center_note = "centered on source bounding box" if center else "source origin preserved"

    lines = [
        f"0 {title}",
        f"0 Name: {output.name}",
        f"0 Author: Converted by {Path(sys.argv[0]).name}",
        "0 !LDRAW_ORG Unofficial_Part",
        "0 !KEYWORDS STEP conversion, CAD mesh",
        "0 BFC NOCERTIFY",
        f"0 // Source: {source}",
        f"0 // Generated: {date.today().isoformat()}",
        f"0 // Mesh quality: {quality}; source triangles: {len(mesh.faces)}",
        f"0 // Scale: 1 source unit = {scale:g} LDU",
        f"0 // Axes: {axis_mode}",
        f"0 // Origin: {center_note}",
        "0 // Source dimensions: "
        f"{extents[0]:.3f} x {extents[1]:.3f} x {extents[2]:.3f} source units",
    ]
    if snap_lines:
        lines.append(f"0 // LDCad snap metadata: {len(snap_lines)} auto-detected snap cylinders")
        lines.extend(snap_lines)

    written = 0
    skipped = 0
    for face in mesh.faces:
        points = ldraw_vertices[face]
        area_vector = np.cross(points[1] - points[0], points[2] - points[0])
        if np.linalg.norm(area_vector) < 1e-8:
            skipped += 1
            continue

        coords = " ".join(ldraw_number(value) for point in points for value in point)
        lines.append(f"3 {color} {coords}")
        written += 1

    output.write_text("\n".join(lines) + "\n", encoding="ascii")
    return written, skipped


def write_preview(preview: Path, dat_file: Path, title: str) -> None:
    preview.write_text(
        "\n".join(
            [
                f"0 {title} Preview",
                f"0 Name: {preview.name}",
                "0 !LDRAW_ORG Unofficial_Model",
                f"0 // Keep {dat_file.name} in the same folder as this file.",
                f"1 15 0 0 0 1 0 0 0 1 0 0 0 1 {dat_file.name}",
                "",
            ]
        ),
        encoding="ascii",
    )


def main() -> int:
    args = build_arg_parser().parse_args()
    step_file = args.step_file.expanduser().resolve()
    if not step_file.exists():
        print(f"Input file not found: {step_file}", file=sys.stderr)
        return 2

    output = (args.output or output_path_for(step_file)).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)

    preset_tolerance, preset_angular = QUALITY_PRESETS[args.quality]
    tolerance = args.tolerance if args.tolerance is not None else preset_tolerance
    angular_tolerance = (
        args.angular_tolerance
        if args.angular_tolerance is not None
        else preset_angular
    )
    title = args.title or step_file.stem
    stl_file = output.with_suffix(".stl")

    import_step_to_stl(step_file, stl_file, tolerance, angular_tolerance)

    print(f"Loading mesh: {stl_file}")
    mesh = trimesh.load(stl_file, force="mesh")
    if mesh.is_empty:
        print("Generated mesh is empty.", file=sys.stderr)
        return 1

    snap_lines: list[str] = []
    if args.snap_vex_iq_holes:
        print("Detecting VEX IQ hole snap metadata")
        snap_lines = detect_vex_iq_hole_snaps(
            step_file=step_file,
            bounds=mesh.bounds,
            scale=args.scale,
            center=not args.no_center,
            axis_mode=args.axis_mode,
        )
        print(f"Detected snap cylinders: {len(snap_lines)}")

    written, skipped = write_ldraw_dat(
        mesh=mesh,
        output=output,
        source=step_file,
        title=title,
        quality=args.quality,
        color=args.color,
        scale=args.scale,
        center=not args.no_center,
        axis_mode=args.axis_mode,
        snap_lines=snap_lines,
    )

    preview_file = None
    if args.preview:
        preview_file = output.with_name(f"{output.stem}_preview.ldr")
        write_preview(preview_file, output, title)

    if not args.keep_stl:
        stl_file.unlink(missing_ok=True)

    print(f"Wrote DAT: {output}")
    print(f"Triangles written: {written}; skipped degenerate triangles: {skipped}")
    print(
        "Source mesh dimensions: "
        f"{mesh.extents[0]:.3f} x {mesh.extents[1]:.3f} x {mesh.extents[2]:.3f}"
    )
    print(f"Watertight mesh: {mesh.is_watertight}")
    if preview_file:
        print(f"Wrote preview: {preview_file}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
