from __future__ import annotations

import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import sdk
from sdk._core.v0.assets import AssetSession, activate_asset_session


def test_documented_obj_check(tmp_path: Path) -> None:
    doc = Path(__file__).resolve().parents[2] / "docs/image_conditioned_generation.md"
    script = doc.read_text().split("<<'PYTHON'\n", 1)[1].split("\nPYTHON\n", 1)[0]
    model = sdk.ArticulatedObject(name="panel")
    part = model.part("grille")
    with activate_asset_session(AssetSession(tmp_path)):
        panel = sdk.PerforatedPanelGeometry(
            (0.08, 0.05), 0.004, hole_diameter=0.006, pitch=(0.018, 0.018), frame=0.008
        )
        mesh = sdk.mesh_from_geometry(panel, "grille")
        part.visual(mesh)
        root = ET.fromstring(model.to_urdf(asset_root=tmp_path))

    link = root.find("link")
    assert link is not None
    for collision in link.findall("collision"):
        link.remove(collision)
    collision = ET.SubElement(link, "collision")
    ET.SubElement(ET.SubElement(collision, "geometry"), "box", size="0.08 0.05 0.004")
    urdf = tmp_path / "model.urdf"

    def check() -> subprocess.CompletedProcess[str]:
        ET.ElementTree(root).write(urdf)
        return subprocess.run(
            [sys.executable, "-", str(urdf)], input=script, capture_output=True, text=True
        )

    assert root.find("link/collision/geometry/box") is not None
    result = check()
    assert result.returncode == 0, result.stderr
    Path(mesh.materialized_path).unlink()
    result = check()
    assert result.returncode and "grille" in result.stderr and ".obj" in result.stderr
    geometry = root.find("link/visual/geometry")
    assert geometry is not None
    geometry.clear()
    ET.SubElement(geometry, "box", size="1 1 1")
    result = check()
    assert result.returncode and "grille" in result.stderr and "<no filename>" in result.stderr
    visual = link.find("visual")
    assert visual is not None
    link.remove(visual)
    result = check()
    assert result.returncode and "no visuals" in result.stderr
