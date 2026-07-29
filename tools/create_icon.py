from __future__ import annotations

import sys
import tempfile
from pathlib import Path

from PIL import Image
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QGuiApplication, QImage, QPainter
from PyQt5.QtSvg import QSvgRenderer


ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    app = QGuiApplication(sys.argv)
    renderer = QSvgRenderer(str(ROOT / "resources" / "app.svg"))
    if not renderer.isValid():
        raise RuntimeError("app.svg is invalid")
    canvas = QImage(256, 256, QImage.Format_ARGB32)
    canvas.fill(Qt.transparent)
    painter = QPainter(canvas)
    renderer.render(painter)
    painter.end()
    with tempfile.TemporaryDirectory(prefix="swing-leg-icon-") as temp_dir:
        png = Path(temp_dir) / "app.png"
        if not canvas.save(str(png), "PNG"):
            raise RuntimeError("Could not render app.svg")
        image = Image.open(png)
        image.save(
            ROOT / "resources" / "app.ico",
            format="ICO",
            sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)],
        )
    app.quit()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
