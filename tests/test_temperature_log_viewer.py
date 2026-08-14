from __future__ import annotations

import json
import os
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtGui import QImage
from PyQt5.QtWidgets import QApplication, QDialog, QTextEdit

from controller.joint_feedback import (
    JointSessionTracker,
    parse_joint_feedback_cdr_payload,
)
from controller.temperature_session_log import TemperatureSessionLog
from tests.test_joint_feedback import cdr_payload
from ui.temperature_log_viewer import (
    TemperatureLogViewerDialog,
    TemperatureManualDialog,
    default_report_dialog_factory,
)
from ui.one_click_inspection_report_dialog import OneClickInspectionReportDialog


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
        self.assertEqual(dialog.history_tabs.currentIndex(), 0)
        self.assertEqual(dialog.history_tabs.tabText(0), "运行日志")
        self.assertEqual(dialog.history_tabs.tabText(1), "温度日志")
        self.assertEqual(dialog.run_table.rowCount(), 0)
        dialog.history_tabs.setCurrentIndex(1)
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
        self.assertIn(str(selected / "run_reports"), dialog.run_path_label.text())
        dialog.close()

    def test_default_run_tab_reopens_saved_json_report_and_previews_txt(self) -> None:
        report_directory = self.log_dir / "run_reports"
        report_directory.mkdir()
        run_id = "20260810-095219-223299"
        stem = f"timed-run-{run_id}"
        summary_path = report_directory / f"{stem}.txt"
        json_path = report_directory / f"{stem}.json"
        jsonl_path = report_directory / f"{stem}.jsonl"
        summary_path.write_text(
            "120秒定时运行总结\n结果：成功\n关节统计和事件均已保存。\n",
            encoding="utf-8",
        )
        jsonl_path.write_text('{"kind":"session_start"}\n', encoding="utf-8")
        report = {
            "run_id": run_id,
            "result": "success",
            "reasons": [],
            "start": "2026-08-10T01:52:19+00:00",
            "end": "2026-08-10T01:54:19+00:00",
            "planned_seconds": 120,
            "actual_seconds": 120.004,
            "selected_axes": [[1, 1], [2, 1]],
            "effective_selected_axes": [[1, 1]],
            "hard_fused_axes": [],
            "stop_reason": "timer_expired",
            "stop_confirmed": True,
            "joint_stats": [],
            "events": [],
            "temperature_log_path": str(self.path),
            "motion_log_path": "",
            "summary_text_path": str(summary_path),
            "json_path": str(json_path),
        }
        json_path.write_text(
            json.dumps(report, ensure_ascii=False),
            encoding="utf-8",
        )

        opened_reports: list[dict[str, object]] = []

        class StubReportDialog(QDialog):
            def __init__(self, raw_report, parent=None) -> None:
                super().__init__(parent)
                opened_reports.append(dict(raw_report))

            def exec_(self) -> int:
                return 0

        dialog = TemperatureLogViewerDialog(
            self.log_dir,
            report_dialog_factory=StubReportDialog,
        )
        self.app.processEvents()
        self.assertEqual(dialog.history_tabs.currentIndex(), 0)
        self.assertEqual(dialog.run_table.rowCount(), 1)
        self.assertEqual(dialog.run_table.item(0, 1).text(), "成功")
        self.assertEqual(dialog.run_table.item(0, 3).text(), "1")
        self.assertIn("120秒定时运行总结", dialog.run_preview.toPlainText())
        self.assertTrue(dialog.run_open_button.isEnabled())

        dialog.run_open_button.click()
        self.assertEqual(len(opened_reports), 1)
        self.assertEqual(opened_reports[0]["run_id"], run_id)
        QApplication.clipboard().clear()
        dialog._copy_selected_run_path()
        self.assertEqual(QApplication.clipboard().text(), str(json_path))
        dialog.close()

    def test_broken_or_incremental_only_run_remains_readable_without_opening(
        self,
    ) -> None:
        report_directory = self.log_dir / "run_reports"
        report_directory.mkdir()
        broken_stem = "timed-run-20260810-100000-000001"
        (report_directory / f"{broken_stem}.json").write_text(
            "{broken-json",
            encoding="utf-8",
        )
        (report_directory / f"{broken_stem}.txt").write_text(
            "旧版本仍可阅读的运行总结",
            encoding="utf-8",
        )
        incremental_stem = "timed-run-20260810-100100-000002"
        (report_directory / f"{incremental_stem}.jsonl").write_text(
            '{"kind":"session_start"}\n',
            encoding="utf-8",
        )

        dialog = TemperatureLogViewerDialog(self.log_dir)
        self.app.processEvents()
        self.assertEqual(dialog.run_table.rowCount(), 2)

        dialog.run_search_edit.setText("100000-000001")
        self.app.processEvents()
        self.assertEqual(dialog.run_table.rowCount(), 1)
        self.assertEqual(dialog.run_table.item(0, 1).text(), "报告损坏")
        self.assertIn("报告文件读取异常", dialog.run_preview.toPlainText())
        self.assertIn("旧版本仍可阅读的运行总结", dialog.run_preview.toPlainText())
        self.assertFalse(dialog.run_open_button.isEnabled())

        dialog.run_search_edit.setText("100100-000002")
        self.app.processEvents()
        self.assertEqual(dialog.run_table.rowCount(), 1)
        self.assertEqual(dialog.run_table.item(0, 1).text(), "未完成")
        self.assertIn("完整 JSON/TXT 报告尚未生成", dialog.run_preview.toPlainText())
        self.assertFalse(dialog.run_open_button.isEnabled())
        dialog.close()

    def test_quick_and_complete_reports_reopen_with_excel_as_preferred_artifact(self) -> None:
        report_directory = self.log_dir / "run_reports"
        report_directory.mkdir()
        stem = "quick-20260810-123000-123456"
        excel_path = report_directory / f"{stem}.xlsx"
        json_path = report_directory / f"{stem}.json"
        excel_path.write_bytes(b"offline-xlsx-placeholder")
        report = {
            "format": "CD1_ONE_CLICK_INSPECTION_REPORT_V1",
            "run_id": stem,
            "test_name": "快速检测（约5分钟）",
            "result": "warning",
            "started_at": "2026-08-10T12:30:00+08:00",
            "planned_seconds": 300,
            "actual_seconds": 300.1,
            "stop_reason": "inspection_complete",
            "joint_stats": [{"axis": f"L{leg}J{joint}"} for leg in range(1, 5) for joint in range(1, 5)],
            "stages": [],
            "events": [],
            "excel_path": str(excel_path),
        }
        json_path.write_text(json.dumps(report, ensure_ascii=False), encoding="utf-8")

        opened: list[dict[str, object]] = []

        class StubDialog(QDialog):
            def __init__(self, raw_report, parent=None) -> None:
                super().__init__(parent)
                opened.append(dict(raw_report))

            def exec_(self) -> int:
                return 0

        dialog = TemperatureLogViewerDialog(
            self.log_dir,
            report_dialog_factory=StubDialog,
        )
        self.app.processEvents()
        self.assertEqual(dialog.run_table.rowCount(), 1)
        self.assertEqual(dialog.run_table.item(0, 1).text(), "预警")
        self.assertEqual(dialog.run_table.item(0, 3).text(), "16")
        self.assertEqual(dialog.run_table.item(0, 4).text(), "一键流程完成")
        QApplication.clipboard().clear()
        dialog._copy_selected_run_path()
        self.assertEqual(QApplication.clipboard().text(), str(excel_path))
        dialog.run_open_button.click()
        self.assertEqual(opened[0]["run_id"], stem)
        dialog.close()

        default_dialog = default_report_dialog_factory(report)
        self.assertIsInstance(default_dialog, OneClickInspectionReportDialog)
        default_dialog.close()

    def test_manual_explains_frequency_curves_threshold_and_missing_data(self) -> None:
        manual = TemperatureManualDialog(65.0)
        body = manual.findChild(QTextEdit)
        assert body is not None
        text = body.toPlainText()
        self.assertIn("32条曲线", text)
        self.assertIn("每秒5次", text)
        self.assertIn("每2秒", text)
        self.assertIn("65.0°C", text)
        self.assertIn("不会用0°C补齐", text)
        self.assertIn("腿部名称、关节名称", text)
        manual.close()


if __name__ == "__main__":
    unittest.main()
