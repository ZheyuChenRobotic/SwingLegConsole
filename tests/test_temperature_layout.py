from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QSettings
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import QApplication

from ui.main_window import MainWindow


ROOT = Path(__file__).resolve().parents[1]


class TemperatureLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setFont(QFont("Microsoft YaHei UI", 9))

    def test_all_16_joint_cells_fit_without_scroll_overlap_or_log_collapse(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            data_dir = Path(temp_dir)
            window = MainWindow(
                ROOT / "resources" / "swing-leg-20260804.zip",
                data_dir,
                runtime_package_dir=ROOT.parent / "7",
                settings=QSettings(
                    str(data_dir / "settings.ini"), QSettings.IniFormat
                ),
                application_directory=data_dir,
            )
            window.resize(1366, 768)
            window.show()
            self.app.processEvents()

            self.assertEqual(len(window.temperature_labels), 16)
            card_rect = window.temperature_card.rect()
            labels = list(window.temperature_labels.values())
            for label in labels:
                self.assertTrue(card_rect.contains(label.geometry().topLeft()))
                self.assertTrue(card_rect.contains(label.geometry().bottomRight()))
                self.assertGreaterEqual(
                    label.height(),
                    2 * label.fontMetrics().lineSpacing(),
                )
            for index, first in enumerate(labels):
                for second in labels[index + 1 :]:
                    overlap = first.geometry().intersected(second.geometry())
                    self.assertTrue(
                        overlap.isEmpty()
                        or overlap.width() == 0
                        or overlap.height() == 0
                    )

            self.assertFalse(window.start_gate_label.isVisible())
            self.assertFalse(window.limit_status_label.isVisible())
            self.assertFalse(window.temperature_log_directory_label.isVisible())
            self.assertGreaterEqual(window.log_view.height(), 80)
            window.close()


if __name__ == "__main__":
    unittest.main()
