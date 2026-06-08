# STEP to LDCad Converter

This converts a STEP CAD file into a mesh-based LDraw `.dat` part that can be
opened in LDCad.

## Setup

```sh
python3 -m venv .step2ldraw-venv
.step2ldraw-venv/bin/python -m pip install -r requirements-step-to-ldcad.txt
```

The current workspace already has this venv set up.

## Basic Usage

```sh
.step2ldraw-venv/bin/python scripts/step_to_ldcad.py \
  "/path/to/part.step" \
  --preview
```

By default, the script writes `part_ldcad.dat` beside the STEP file. The
optional preview file is a small `.ldr` model that references the generated
part.

## Useful Options

```sh
--quality light       # fewer triangles, faster in LDCad
--quality medium      # default
--quality fine        # more triangles, smoother curves
--output out.dat      # choose the output file
--title "Part Name"   # set the LDraw title
--scale 2.5           # source units to LDraw units; default assumes mm
--keep-stl            # keep the intermediate STL file
--axis-mode identity  # keep source axes instead of X'=X, Y'=-Z, Z'=Y
--no-center           # preserve source origin
```

The generated `.dat` uses color `16`, so LDCad can recolor it.
