from __future__ import annotations

"""Dependency-free Qt chart for the saved CD1 temperature series."""

import bisect
import math
from datetime import datetime

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFontMetrics, QMouseEvent, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import QToolTip, QWidget

from controller.temperature_session_log import (
    TemperatureLogSeries,
    TemperatureSeriesKey,
    TemperatureSeriesPoint,
)
from controller.joint_display_names import (
    compact_axis_display_name,
    joint_display_name,
    leg_display_name,
)


class TemperatureHistoryChart(QWidget):
    """Plot only the motor/driver curves that contain saved run data."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(430)
        self.setMouseTracking(True)
        self._data: TemperatureLogSeries | None = None
        self._plot_rect = QRectF()
        self._x_domain = (0.0, 1.0)
        self._hover_timestamp: float | None = None

    def set_log_data(self, data: TemperatureLogSeries | None) -> None:
        self._data = data
        self._hover_timestamp = None
        self.update()

    def paintEvent(self, _event) -> None:  # noqa: N802 - Qt API
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        foreground = QColor("#000000")
        muted = QColor("#64748B")
        background = QColor("#FFFFFF")
        painter.fillRect(self.rect(), background)

        data = self._data
        all_points = (
            [point for points in data.series.values() for point in points]
            if data is not None
            else []
        )
        if not all_points:
            painter.setPen(foreground)
            painter.drawText(
                self.rect(),
                Qt.AlignCenter,
                "该日志还没有可绘制的温度数据。",
            )
            self._plot_rect = QRectF()
            return

        timestamps = sorted(
            {point.captured_at.timestamp() for point in all_points}
        )
        y_values = [point.celsius for point in all_points]
        # Use the ordinal position of each valid batch on the horizontal
        # axis. Real timestamps remain on the tick labels and tooltip, while
        # a long period without feedback no longer wastes most of the chart.
        x_min, x_max = 0.0, float(max(1, len(timestamps) - 1))
        y_min, y_max = min(y_values), max(y_values)
        y_padding = max(2.0, (y_max - y_min) * 0.1)
        y_min = math.floor(y_min - y_padding)
        y_max = math.ceil(y_max + y_padding)
        if y_max - y_min < 10.0:
            center = (y_min + y_max) / 2.0
            y_min, y_max = center - 5.0, center + 5.0

        active_axes = self.active_axes()
        legend_columns = min(
            max(1, len(active_axes)),
            8 if self.width() >= 780 else 4,
        )
        legend_rows = math.ceil(len(active_axes) / legend_columns)
        legend_height = 48.0 + legend_rows * 20.0
        self._plot_rect = QRectF(
            72.0,
            24.0,
            max(20.0, self.width() - 96.0),
            max(40.0, self.height() - 24.0 - 58.0 - legend_height),
        )
        self._x_domain = (x_min, x_max)

        frame_pen = QPen(muted, 1.0)
        painter.setPen(frame_pen)
        painter.setBrush(Qt.NoBrush)
        painter.drawRect(self._plot_rect)

        self._draw_axes(
            painter,
            foreground,
            muted,
            x_min,
            x_max,
            y_min,
            y_max,
            timestamps,
        )
        for key in sorted(data.series):
            self._draw_series(
                painter,
                key,
                data.series[key],
                x_min,
                x_max,
                y_min,
                y_max,
                timestamps,
            )
        self._draw_legend(painter, foreground, legend_columns, active_axes)
        self._draw_hover(
            painter, foreground, muted, x_min, x_max, timestamps
        )

    def _draw_axes(
        self,
        painter: QPainter,
        foreground: QColor,
        muted: QColor,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
        timestamps: list[float],
    ) -> None:
        grid_color = QColor(muted)
        grid_color.setAlpha(90)
        metrics = QFontMetrics(painter.font())
        for index in range(6):
            ratio = index / 5.0
            y = self._plot_rect.bottom() - ratio * self._plot_rect.height()
            value = y_min + ratio * (y_max - y_min)
            painter.setPen(QPen(grid_color, 1.0))
            painter.drawLine(
                QPointF(self._plot_rect.left(), y),
                QPointF(self._plot_rect.right(), y),
            )
            painter.setPen(foreground)
            label = f"{value:.1f}"
            painter.drawText(
                QRectF(4.0, y - metrics.height() / 2, 62.0, metrics.height()),
                Qt.AlignRight | Qt.AlignVCenter,
                label,
            )

        real_span = timestamps[-1] - timestamps[0]
        x_ticks = 4 if self.width() < 700 else 6
        tick_indices = sorted(
            {
                round(index * (len(timestamps) - 1) / max(1, x_ticks - 1))
                for index in range(x_ticks)
            }
        )
        for point_index in tick_indices:
            x = self._map_x(float(point_index), x_min, x_max)
            timestamp = timestamps[point_index]
            painter.setPen(QPen(grid_color, 1.0))
            painter.drawLine(
                QPointF(x, self._plot_rect.top()),
                QPointF(x, self._plot_rect.bottom()),
            )
            painter.setPen(foreground)
            when = datetime.fromtimestamp(timestamp).astimezone()
            label = (
                when.strftime("%m-%d %H:%M")
                if real_span >= 24 * 3600
                else when.strftime("%H:%M:%S")
            )
            width = metrics.horizontalAdvance(label) + 8
            left = min(
                max(x - width / 2, self._plot_rect.left()),
                self._plot_rect.right() - width,
            )
            painter.drawText(
                QRectF(left, self._plot_rect.bottom() + 6, width, metrics.height()),
                Qt.AlignCenter,
                label,
            )

        painter.setPen(foreground)
        painter.drawText(
            QRectF(
                self._plot_rect.left(),
                self._plot_rect.bottom() + 28,
                self._plot_rect.width(),
                22,
            ),
            Qt.AlignCenter,
            "检测时间",
        )
        painter.save()
        painter.translate(17.0, self._plot_rect.center().y())
        painter.rotate(-90)
        painter.drawText(QRectF(-90, -12, 180, 24), Qt.AlignCenter, "温度 (°C)")
        painter.restore()

    def _draw_series(
        self,
        painter: QPainter,
        key: TemperatureSeriesKey,
        points: tuple[TemperatureSeriesPoint, ...],
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
        timestamps: list[float],
    ) -> None:
        if not points:
            return
        leg, joint, sensor = key
        color = _joint_color(leg, joint)
        pen = QPen(color, 1.35)
        if sensor == "driver":
            pen.setStyle(Qt.DashLine)
        painter.setPen(pen)
        painter.setBrush(Qt.NoBrush)
        path = QPainterPath()
        previous_timestamp: float | None = None
        gap_threshold_seconds = (
            max(0.1, self._data.log_interval_seconds * 1.5)
            if self._data is not None
            else 3.0
        )
        for point in points:
            timestamp = point.captured_at.timestamp()
            point_index = bisect.bisect_left(timestamps, timestamp)
            x = self._map_x(float(point_index), x_min, x_max)
            y = self._map_y(point.celsius, y_min, y_max)
            if (
                previous_timestamp is None
                or timestamp - previous_timestamp > gap_threshold_seconds
            ):
                path.moveTo(x, y)
            else:
                path.lineTo(x, y)
            previous_timestamp = timestamp
        painter.drawPath(path)
        if len(points) <= 60:
            for point in points:
                painter.drawEllipse(
                    QPointF(
                        self._point_x(
                            point.captured_at.timestamp(),
                            timestamps,
                            x_min,
                            x_max,
                        ),
                        self._map_y(point.celsius, y_min, y_max),
                    ),
                    1.8,
                    1.8,
                )

    def _point_x(
        self,
        timestamp: float,
        timestamps: list[float],
        x_min: float,
        x_max: float,
    ) -> float:
        point_index = bisect.bisect_left(timestamps, timestamp)
        return self._map_x(float(point_index), x_min, x_max)

    def _draw_legend(
        self,
        painter: QPainter,
        foreground: QColor,
        columns: int,
        active_axes: tuple[tuple[int, int], ...],
    ) -> None:
        top = self._plot_rect.bottom() + 58.0
        painter.setPen(foreground)
        painter.drawText(
            QRectF(72.0, top, self.width() - 90.0, 18.0),
            Qt.AlignLeft | Qt.AlignVCenter,
            "实线＝电机温度　虚线＝驱动器温度　同色＝同一关节"
            f"（共{len(active_axes) * 2}条）",
        )
        item_width = max(78.0, (self.width() - 88.0) / columns)
        for index, (leg, joint) in enumerate(active_axes):
            row, column = divmod(index, columns)
            x = 72.0 + column * item_width
            y = top + 26.0 + row * 20.0
            painter.setPen(QPen(_joint_color(leg, joint), 3.0))
            painter.drawLine(QPointF(x, y + 7), QPointF(x + 16, y + 7))
            painter.setPen(foreground)
            painter.drawText(
                QRectF(x + 21, y, item_width - 22, 17),
                Qt.AlignLeft | Qt.AlignVCenter,
                compact_axis_display_name(leg, joint),
            )

    def active_axes(self) -> tuple[tuple[int, int], ...]:
        data = self._data
        if data is None:
            return ()
        return tuple(
            sorted(
                {
                    (leg, joint)
                    for (leg, joint, _sensor), points in data.series.items()
                    if points
                }
            )
        )

    def _draw_hover(
        self,
        painter: QPainter,
        foreground: QColor,
        muted: QColor,
        x_min: float,
        x_max: float,
        timestamps: list[float],
    ) -> None:
        if self._hover_timestamp is None:
            return
        x = self._point_x(
            self._hover_timestamp, timestamps, x_min, x_max
        )
        painter.setPen(QPen(muted, 1.0, Qt.DotLine))
        painter.drawLine(
            QPointF(x, self._plot_rect.top()),
            QPointF(x, self._plot_rect.bottom()),
        )
        painter.setPen(foreground)

    def mouseMoveEvent(self, event: QMouseEvent) -> None:  # noqa: N802 - Qt API
        if self._data is None or not self._plot_rect.contains(event.pos()):
            self._hover_timestamp = None
            QToolTip.hideText()
            self.update()
            return
        timestamps = sorted(
            {
                point.captured_at.timestamp()
                for points in self._data.series.values()
                for point in points
            }
        )
        if not timestamps:
            return
        ratio = (event.x() - self._plot_rect.left()) / self._plot_rect.width()
        point_index = round(
            min(1.0, max(0.0, ratio)) * (len(timestamps) - 1)
        )
        selected = timestamps[point_index]
        self._hover_timestamp = selected
        QToolTip.showText(event.globalPos(), self._tooltip_text(selected), self)
        self.update()

    def leaveEvent(self, _event) -> None:  # noqa: N802 - Qt API
        self._hover_timestamp = None
        QToolTip.hideText()
        self.update()

    def _tooltip_text(self, timestamp: float) -> str:
        assert self._data is not None
        when = datetime.fromtimestamp(timestamp).astimezone()
        lines = [when.isoformat(timespec="seconds")]
        for leg in range(1, 5):
            parts: list[str] = []
            for joint in range(1, 5):
                motor = _value_at(self._data.series[(leg, joint, "motor")], timestamp)
                driver = _value_at(self._data.series[(leg, joint, "driver")], timestamp)
                if motor is None and driver is None:
                    continue
                motor_text = "--" if motor is None else f"{motor:.1f}"
                driver_text = "--" if driver is None else f"{driver:.1f}"
                parts.append(
                    f"{joint_display_name(joint)} 电{motor_text}/驱{driver_text}°C"
                )
            if parts:
                lines.append(f"{leg_display_name(leg)}：" + "　".join(parts))
        return "\n".join(lines)

    def _map_x(self, value: float, minimum: float, maximum: float) -> float:
        return self._plot_rect.left() + (
            (value - minimum) / (maximum - minimum) * self._plot_rect.width()
        )

    def _map_y(self, value: float, minimum: float, maximum: float) -> float:
        return self._plot_rect.bottom() - (
            (value - minimum) / (maximum - minimum) * self._plot_rect.height()
        )


def _joint_color(leg: int, joint: int) -> QColor:
    index = (leg - 1) * 4 + (joint - 1)
    return QColor.fromHsv((index * 360 // 16) % 360, 185, 235)


def _value_at(
    points: tuple[TemperatureSeriesPoint, ...], timestamp: float
) -> float | None:
    for point in points:
        if math.isclose(point.captured_at.timestamp(), timestamp, abs_tol=0.001):
            return point.celsius
    return None
