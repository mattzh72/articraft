# Image-Conditioned Generation

Articraft can use a local reference image alongside a text prompt. The image gives the model visual context, while the prompt should still describe the desired object, articulation, moving parts, and any constraints that matter.

## Generate from an Image

Use `--image` with `articraft generate`:

```bash
uv run articraft generate \
  --image path/to/reference.png \
  "Create an articulated 3D object based on this reference image."
```

You can combine image input with the normal generation controls:

```bash
uv run articraft generate \
  --image path/to/reference.png \
  --max-cost-usd 1.5 \
  "Create an articulated desk fan based on this reference image, with a tilting head and spinning blades."
```

If you override the model and Articraft cannot infer the provider from the model ID, pass `--provider` explicitly.

## Require OBJ visuals

```bash
uv run articraft generate \
  --image path/to/reference.png \
  "Create a desk fan with a tilting head. Use an external OBJ mesh for every visual, including the base. Model the perforations in the grille. Simple box or cylinder collisions are fine."
```

In the model's build function, pass the mesh returned by the managed writer directly to the part's visual. For example, the holes in this grille come from the panel geometry.

```python
from sdk import PerforatedPanelGeometry, mesh_from_geometry

grille = model.part("grille")
panel = PerforatedPanelGeometry(
    (0.08, 0.05), 0.004, hole_diameter=0.006, pitch=(0.018, 0.018), frame=0.008
)
grille.visual(mesh_from_geometry(panel, "grille"))
```

A primitive visual such as a box stores its dimensions directly in the URDF, so it produces no external asset. Exporting the same box as OBJ preserves its flat faces. Surface detail requires additional geometry, and a texture requires separately authored texture data.

After compilation and before importing into Isaac Sim, run this check against the exported URDF. It checks every visual and allows primitive collisions.

```bash
python3 - path/to/exported/model.urdf <<'PYTHON'
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

urdf = Path(sys.argv[1])
robot = ET.parse(urdf).getroot()
if robot.find("link/visual") is None:
    sys.exit(f"{urdf}: no visuals")

for link in robot.findall("link"):
    for visual in link.findall("visual"):
        shapes = visual.findall("geometry/*")
        mesh = visual.find("geometry/mesh")
        filename = mesh.get("filename", "") if mesh is not None else ""
        if len(shapes) != 1 or Path(filename).suffix.lower() != ".obj":
            sys.exit(f"{link.get('name')}: expected an OBJ visual, got {filename or '<no filename>'}")
        if not (urdf.parent / filename).is_file():
            sys.exit(f"{link.get('name')}: missing OBJ file {filename}")
PYTHON
```

## Generate into a Category

Use `--image` with `articraft generate` and pass a category slug:

```bash
uv run articraft generate \
  --category desk_lamps \
  --image path/to/reference.png \
  "Create an articulated desk lamp based on this reference image."
```

## Edit with a Reference Image

Image input is also supported for copy edits with `articraft fork`:

```bash
uv run articraft fork <record_id> \
  --image path/to/reference.png \
  "Update the object to match the latch shape in the reference image."
```

The forked record keeps the parent unchanged and stores the edit as a new child record.

## Create an Image-Backed Draft

Use `articraft draft --image` when you want to store a prompt and reference image without running generation yet:

```bash
uv run articraft draft \
  --image path/to/reference.png \
  "Create an articulated folding chair based on this reference image."
```

## Supported Image Formats

Supported formats depend on the provider:

| Provider | Supported formats |
| --- | --- |
| `openai` | PNG, JPEG, WebP, GIF |
| `anthropic` | PNG, JPEG, WebP, GIF |
| `openrouter` | PNG, JPEG, WebP, GIF |
| `gemini` | PNG, JPEG, WebP, HEIC, HEIF |
| `deepseek` | Not supported (no vision capability) |

Images must be local files. Gemini image inputs must stay under the inline request limit; other providers reject images larger than 50 MB.
