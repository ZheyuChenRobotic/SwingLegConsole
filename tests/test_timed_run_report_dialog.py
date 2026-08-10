from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QRect
from PyQt5.QtGui import QImage
from PyQt5.QtWidgets import QApplication, QMessageBox, QPushButton

from ui.timed_run_report_dialog import (
    TimedRunDetailedReportDialog,
    TimedRunReportDialog,
    normalized_report,
    save_summary_copy,
)


class TimedRunReportDialogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def test_empty_report_renders_stable_placeholders_and_two_summary_actions(
        self,
    ) -> None:
        dialog = TimedRunReportDialog({})
        detail = TimedRunDetailedReportDialog({})
        self.app.processEvents()

        self.assertEqual(dialog.result_title.text(), "运行失败")
        self.assertIn("没有记录额外原因", dialog.reasons_label.text())
        self.assertEqual(dialog.close_button.text(), "退出/关闭")
        self.assertEqual(dialog.detail_button.text(), "查看详细日志")
        self.assertEqual(
            [button.text() for button in dialog.findChildren(QPushButton)],
            ["退出/关闭", "查看详细日志"],
        )
        self.assertIn("未验证机械关节停稳", dialog.stop_scope_label.text())
        self.assertIn("未验证机械关节停稳", detail.detail_stop_scope_label.text())
        self.assertEqual(detail.joint_table.rowCount(), 1)
        self.assertIn("没有关节统计", detail.joint_table.item(0, 0).text())
        self.assertIn("未提供温度日志路径", detail.temperature_chart_status.text())
        self.assertFalse(detail.save_summary_button.isEnabled())

        detail.angle_chart.resize(800, 450)
        image = QImage(800, 450, QImage.Format_ARGB32)
        image.fill(0)
        detail.angle_chart.render(image)
        self.assertFalse(image.isNull())
        dialog.close()
        detail.close()

    def test_failure_reasons_are_all_expanded_in_summary(self) -> None:
        report = {
            "result": "failed",
            "reasons": ["左前腿膝关节读取超时", "温度超过安全阈值"],
            "planned_seconds": 3600,
            "actual_seconds": 125.5,
            "stop_confirmed": False,
        }
        dialog = TimedRunReportDialog(report)
        self.assertEqual(dialog.result_title.text(), "运行失败")
        self.assertIn("1. 左前腿膝关节读取超时", dialog.reasons_label.text())
        self.assertIn("2. 温度超过安全阈值", dialog.reasons_label.text())
        self.assertFalse(dialog.reasons_label.hasScaledContents())
        self.assertEqual(dialog.fact_labels["计划时间"].text(), "1小时00分00秒")
        self.assertEqual(
            dialog.fact_labels["控制进程停止状态"].text(),
            "控制进程停止未确认",
        )
        dialog.close()

    def test_many_reasons_scroll_and_fixed_footer_fit_600_and_768_heights(
        self,
    ) -> None:
        report = {
            "result": "failure",
            "reasons": [
                f"第{index}项：关节反馈完整率与温度异常，需要现场核查"
                for index in range(1, 65)
            ],
            "stop_confirmed": False,
        }
        for width, height in ((800, 600), (1366, 768)):
            with self.subTest(height=height):
                dialog = TimedRunReportDialog(report)
                dialog._apply_available_screen_limit(QRect(0, 0, width, height))
                dialog.show()
                self.app.processEvents()

                self.assertLessEqual(dialog.height(), height)
                self.assertGreater(dialog.content_scroll.verticalScrollBar().maximum(), 0)
                self.assertIn("第64项", dialog.reasons_label.text())
                for button in (dialog.close_button, dialog.detail_button):
                    bottom = button.mapTo(dialog, button.rect().topLeft()).y() + button.height()
                    self.assertLessEqual(bottom, dialog.height())
                    self.assertTrue(button.isVisible())
                self.assertEqual(
                    [button.text() for button in dialog.findChildren(QPushButton)],
                    ["退出/关闭", "查看详细日志"],
                )
                dialog.close()

    def test_stop_wording_is_scoped_to_control_process_not_mechanical_stop(
        self,
    ) -> None:
        report = {
            "result": "failure",
            "reasons": ["停止未确认"],
            "stop_confirmed": True,
            "stop_confirmation_latency_seconds": 1.25,
        }
        summary = TimedRunReportDialog(report)
        detail = TimedRunDetailedReportDialog(report)
        basic = {
            detail.basic_table.item(row, 0).text(): detail.basic_table.item(row, 1).text()
            for row in range(detail.basic_table.rowCount())
        }

        self.assertEqual(
            summary.fact_labels["控制进程停止状态"].text(),
            "控制进程停止已确认",
        )
        self.assertIn("控制进程停止未确认", summary.reasons_label.text())
        self.assertEqual(basic["控制进程停止状态"], "控制进程停止已确认")
        self.assertEqual(
            basic["Ctrl+C 至控制进程响应耗时（PC/SSH）"], "1.2秒"
        )
        self.assertIn("未验证机械关节停稳", summary.stop_scope_label.text())
        self.assertIn("未验证机械关节停稳", detail.detail_stop_scope_label.text())
        summary.close()
        detail.close()

    def test_joint_table_uses_chinese_names_and_complete_statistics(self) -> None:
        stat = {
            "leg": 1,
            "joint": 3,
            "samples": 120,
            "completeness": 0.985,
            "angle_min_deg": -12.5,
            "angle_max_deg": 18.5,
            "angle_range_deg": 31.0,
            "motor_avg_c": 45.2,
            "motor_max_c": 67.1,
            "driver_avg_c": 42.0,
            "driver_max_c": 59.4,
            "longest_gap_seconds": 0.42,
            "stationary": False,
            "data_timeout": True,
            "status": "失败",
            "reasons": ["读取超时"],
        }
        report = {
            "result": "failed",
            "joint_stats": [stat],
            "events": [{"time": "10:00:02", "event": "停止", "detail": "自动停止"}],
            "selected_axes": [(1, 3)],
            "hard_fused_axes": [{"leg": 1, "joint": 3}],
        }
        summary = TimedRunReportDialog(report)
        detail = TimedRunDetailedReportDialog(report)

        self.assertIn(
            "左前腿 膝关节 电机 67.1°C", summary.fact_labels["最高温关节"].text()
        )
        self.assertEqual(detail.joint_table.rowCount(), 1)
        row = [detail.joint_table.item(0, column).text() for column in range(15)]
        self.assertEqual(row[0], "左前腿 膝关节")
        self.assertEqual(row[2], "98.5%")
        self.assertEqual(row[7], "67.1")
        self.assertEqual(row[12], "是")
        self.assertEqual(row[14], "读取超时")
        self.assertIn("平均完整率：98.5%", detail.quality_label.text())
        self.assertIn("左前腿 膝关节", detail.quality_label.text())
        self.assertEqual(detail.events_table.item(0, 1).text(), "停止")
        summary.close()
        detail.close()

    def test_joint_table_visualizes_success_warning_failure_and_neutral_rows(
        self,
    ) -> None:
        statuses = (
            ("normal", "正常", "#dcfce7", "#166534"),
            ("warning", "预警", "#fef3c7", "#92400e"),
            ("failed", "失败", "#fee2e2", "#991b1b"),
            ("unselected", "未选择", "#e5e7eb", "#374151"),
        )
        report = {
            "joint_stats": [
                {
                    "leg": 1,
                    "joint": row + 1,
                    "samples": 20,
                    "completeness": 0.9,
                    "status": status,
                }
                for row, (status, _text, _background, _foreground) in enumerate(
                    statuses
                )
            ]
        }
        detail = TimedRunDetailedReportDialog(report)

        self.assertIn("正常/成功", detail.joint_status_legend.text())
        self.assertIn("失败", detail.joint_status_legend.text())
        for row, (_status, expected_text, background, foreground) in enumerate(
            statuses
        ):
            self.assertEqual(detail.joint_table.item(row, 13).text(), expected_text)
            for column in range(detail.joint_table.columnCount()):
                item = detail.joint_table.item(row, column)
                self.assertEqual(item.background().color().name(), background)
                self.assertEqual(item.foreground().color().name(), foreground)
            self.assertTrue(detail.joint_table.item(row, 13).font().bold())

        detail.close()

    def test_empty_status_falls_back_to_assessment_for_failure_color(self) -> None:
        detail = TimedRunDetailedReportDialog(
            {
                "joint_stats": [
                    {
                        "leg": 2,
                        "joint": 3,
                        "status": None,
                        "assessment": "failed",
                    }
                ]
            }
        )

        self.assertEqual(detail.joint_table.item(0, 13).text(), "失败")
        self.assertEqual(
            detail.joint_table.item(0, 0).background().color().name(),
            "#fee2e2",
        )
        detail.close()

    def test_archived_keyed_joint_stats_restore_table_angles_and_status(self) -> None:
        archived_report = {
            "result": "failure",
            "start": "2026-08-10T14:19:24+08:00",
            "end": "2026-08-10T14:20:10+08:00",
            "selected_axes": ["L1J1", "L2J4"],
            "joint_stats": {
                "L1J1": {
                    "sample_count": 28,
                    "angle_min_deg": -48.17,
                    "angle_max_deg": 24.01,
                    "angle_range_deg": 72.18,
                    "motor_temperature_average_c": 34.26,
                    "motor_temperature_max_c": 34.86,
                    "driver_temperature_average_c": 46.24,
                    "driver_temperature_max_c": 46.58,
                    "completeness": 0.6512,
                    "longest_read_interval_seconds": 15.42,
                    "long_time_stationary": False,
                    "long_time_read_failure": False,
                    "assessment": "failed",
                    "reasons": ["记录完整率低于70%（65.12%）"],
                },
                "L2J4": {
                    "sample_count": 40,
                    "angle_min_deg": 58.2,
                    "angle_max_deg": 134.5,
                    "angle_range_deg": 76.3,
                    "motor_temperature_average_c": 33.5,
                    "motor_temperature_max_c": 33.5,
                    "driver_temperature_average_c": 44.8,
                    "driver_temperature_max_c": 45.0,
                    "completeness": 0.81,
                    "longest_read_interval_seconds": 5.06,
                    "assessment": "warning",
                },
            },
            "events": [
                {
                    "elapsed_seconds": 46.2,
                    "event_type": "run_finished",
                    "message": "报告写入完成",
                }
            ],
        }

        normalized = normalized_report(archived_report)
        self.assertEqual(normalized["started_at"], archived_report["start"])
        self.assertEqual(normalized["selected_axes"], [(1, 1), (2, 4)])
        self.assertEqual(len(normalized["joint_stats"]), 2)
        self.assertEqual(normalized["joint_stats"][0]["leg"], 1)
        self.assertEqual(normalized["joint_stats"][0]["joint"], 1)
        self.assertEqual(normalized["joint_stats"][0]["samples"], 28)
        self.assertEqual(normalized["joint_stats"][0]["motor_avg_c"], 34.26)
        self.assertEqual(normalized["joint_stats"][0]["status"], "failed")
        self.assertEqual(normalized["events"][0]["time"], "+46.200s")
        self.assertEqual(normalized["events"][0]["event"], "run_finished")

        detail = TimedRunDetailedReportDialog(archived_report)
        self.assertEqual(detail.joint_table.rowCount(), 2)
        first_row = [detail.joint_table.item(0, column).text() for column in range(15)]
        self.assertEqual(first_row[0], "左前腿 侧摆关节")
        self.assertEqual(first_row[1], "28")
        self.assertEqual(first_row[2], "65.1%")
        self.assertEqual(first_row[3], "-48.2")
        self.assertEqual(first_row[7], "34.9")
        self.assertEqual(first_row[13], "失败")
        self.assertEqual(
            detail.joint_table.item(0, 0).background().color().name(),
            "#fee2e2",
        )
        self.assertEqual(detail.joint_table.item(1, 0).text(), "右前腿 轮关节")
        self.assertEqual(detail.joint_table.item(1, 13).text(), "预警")
        self.assertEqual(
            detail.joint_table.item(1, 0).background().color().name(),
            "#fef3c7",
        )
        self.assertEqual(detail.angle_chart.joint_stats[0]["angle_range_deg"], 72.18)
        self.assertEqual(detail.events_table.item(0, 0).text(), "+46.200s")
        detail.close()

    def test_summary_copy_is_exclusive_and_source_is_unchanged(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            source = root / "summary.txt"
            destination = root / "exports" / "summary-copy.txt"
            source.write_text("本次测试通过\n", encoding="utf-8")

            copied = save_summary_copy(source, destination)
            self.assertEqual(copied, destination)
            self.assertEqual(destination.read_text(encoding="utf-8"), "本次测试通过\n")
            self.assertEqual(source.read_text(encoding="utf-8"), "本次测试通过\n")

            with self.assertRaises(FileExistsError):
                save_summary_copy(source, destination)
            with self.assertRaises(ValueError):
                save_summary_copy(source, source)
            self.assertEqual(source.read_text(encoding="utf-8"), "本次测试通过\n")

    def test_save_summary_as_handles_cancel_and_copies_selected_txt(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            source = root / "generated-summary.txt"
            source.write_text("结论：成功", encoding="utf-8")
            selections = iter([None, root / "chosen-copy"])
            dialog = TimedRunDetailedReportDialog(
                {"summary_text_path": str(source)},
                choose_summary_path=lambda _parent, _source: next(selections),
            )
            self.assertIsNone(dialog.save_summary_as())
            with patch.object(QMessageBox, "information", return_value=QMessageBox.Ok):
                copied = dialog.save_summary_as()
            self.assertEqual(copied, root / "chosen-copy.txt")
            self.assertEqual(copied.read_text(encoding="utf-8"), "结论：成功")
            self.assertEqual(source.read_text(encoding="utf-8"), "结论：成功")
            dialog.close()

    def test_local_historical_temperature_log_is_replayed_without_network(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            log_path = Path(temp_dir) / "temperature-angle-offline.txt"
            log_path.write_text(
                "# format=CD1_TEMPERATURE_ANGLE_LOG_V1\n"
                "# started_at=2026-08-08T10:00:00+08:00\n"
                "# control_host=offline-history\n"
                "检测时间\t主机\t腿\t关节\t绝对角度(°)\t相对首帧角度(°)\t"
                "电机温度(°C)\t驱动器温度(°C)\t状态字\n"
                "2026-08-08T10:00:00+08:00\toffline-history\t1\t1\t0.0\t0.0\t"
                "40.0\t41.0\t1\n"
                "2026-08-08T10:00:05+08:00\toffline-history\t1\t1\t2.0\t2.0\t"
                "42.0\t43.0\t1\n",
                encoding="utf-8",
            )
            dialog = TimedRunDetailedReportDialog(
                {"temperature_log_path": str(log_path)}
            )
            self.assertIsNotNone(dialog.temperature_chart._data)
            assert dialog.temperature_chart._data is not None
            self.assertEqual(dialog.temperature_chart._data.point_count, 4)
            self.assertEqual(dialog.temperature_chart.active_axes(), ((1, 1),))
            self.assertIn("4 个温度点", dialog.temperature_chart_status.text())

            dialog.temperature_chart.resize(900, 520)
            image = QImage(900, 520, QImage.Format_ARGB32)
            image.fill(0)
            dialog.temperature_chart.render(image)
            self.assertGreater(dialog.temperature_chart._plot_rect.width(), 0)
            dialog.close()


if __name__ == "__main__":
    unittest.main()
