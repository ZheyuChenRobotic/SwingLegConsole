from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtGui import QImage
from PyQt5.QtWidgets import QApplication, QTextEdit

from controller.joint_feedback import (
    JointSessionTracker,
    parse_joint_feedback_cdr_payload,
)
from controller.temperature_session_log import TemperatureSessionLog
from tests.test_joint_feedback import cdr_payload
from ui.temperature_log_viewer import (
    TemperatureLogViewerDialog,
    TemperatureManualDialog,
)


class TemperatureLogViewerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self) -> None:
        self.temp_dir = tempfile.TemporaryDirectory()
        self.log_dir = Path(self.temp_dir.name) / "temperature_angle"
        snapshot = JointSessionTracker().update(
            parse_joint_feedback_cdr_payload(cdr_payload(), "10.21.33.103", 1)
        )
        session = TemperatureSessionLog(self.log_dir)
        self.path = session.start("10.21.33.103")
        session.record_if_due(snapshot, now_monotonic=1.0)
        session.record_if_due(snapshot, now_monotonic=6.0)
        session.close("test_complete")

    def tearDown(self) -> None:
        self.temp_dir.cleanup()

    def test_selected_session_loads_32_series_chart_and_named_log_details(self) -> None:
        selected = Path(self.temp_dir.name) / "second-log-directory"
        selected.mkdir()
        dialog = TemperatureLogViewerDialog(
            self.log_dir,
            choose_directory=lambda _parent: selected,
        )
        self.app.processEvents()
        self.assertEqual(dialog.table.rowCount(), 1)
        self.assertEqual(dialog.tabs.tabText(0), "二维温度曲线（32条）")
        self.assertEqual(dialog.tabs.tabText(1), "日志明细")
        self.assertEqual(dialog.manual_button.text(), "温度阅读手册")
        self.assertEqual(dialog.choose_directory_button.text(), "选择日志目录")
        self.assertIn("#000000", dialog.chart_hint.styleSheet())
        self.assertIsNotNone(dialog.chart._data)
        assert dialog.chart._data is not None
        self.assertEqual(len(dialog.chart._data.series), 32)
        self.assertEqual(dialog.chart._data.point_count, 64)
        self.assertIn("# snapshots=2", dialog.preview.toPlainText())
        self.assertIn("腿部\t关节名称", dialog.preview.toPlainText())
        self.assertIn("左前腿\t侧摆关节", dialog.preview.toPlainText())
        self.assertNotIn("\t1\t1\t", dialog.preview.toPlainText())

        dialog.chart.resize(900, 500)
        image = QImage(900, 500, QImage.Format_ARGB32)
        image.fill(0)
        dialog.chart.render(image)
        self.assertFalse(image.isNull())
        self.assertGreater(dialog.chart._plot_rect.width(), 0)
        self.assertGreater(dialog.chart._plot_rect.height(), 0)

        dialog.choose_directory_button.click()
        self.app.processEvents()
        self.assertEqual(dialog.log_directory, selected)
        self.assertIn(str(selected), dialog.path_label.text())
        dialog.close()

    def test_manual_explains_frequency_curves_threshold_and_missing_data(self) -> None:
        manual = TemperatureManualDialog(65.0)
        body = manual.findChild(QTextEdit)
        assert body is not None
        text = body.toPlainText()
        self.assertIn("32条曲线", text)
        self.assertIn("每秒5次", text)
        self.assertIn("每5秒", text)
        self.assertIn("65.0°C", text)
        self.assertIn("不会用0°C补齐", text)
        self.assertIn("腿部名称、关节名称", text)
        manual.close()


if __name__ == "__main__":
    unittest.main()
