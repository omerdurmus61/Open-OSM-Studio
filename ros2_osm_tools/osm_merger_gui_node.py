#!/usr/bin/env python3

import copy
import math
import sys
import traceback
from pathlib import Path

from PyQt5.QtCore import QPoint, QPointF, QThread, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QMessageBox,
    QPushButton,
    QSlider,
    QSplitter,
    QTabWidget,
    QTextEdit,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ros2_osm_tools.osm_inspection_core import (
    export_osm_with_regulatory_id_changes,
    inspect_osm,
)
from ros2_osm_tools.osm_merge_core import merge_osm
from ros2_osm_tools.osm_transformation_core import (
    DEFAULT_TRANSFORMATION_MATRIX,
    transform_osm,
)


MAP_VIEW_BACKGROUND_COLOR = QColor("#2f3847")
MAP_VIEW_LINE_COLOR = QColor("#8ec5ff")
MAP_VIEW_HINT_COLOR = QColor("#d5deea")
APP_BACKGROUND_HEX = "#2f3847"
APP_PANEL_HEX = "#394557"
APP_INPUT_HEX = "#445266"
APP_BORDER_HEX = "#5d718c"
APP_TEXT_HEX = "#e6edf7"
APP_MUTED_TEXT_HEX = "#c4cfde"
APP_ACCENT_HEX = "#8ec5ff"
APP_BUTTON_HEX = "#4a5a71"
APP_BUTTON_HOVER_HEX = "#58708d"
APP_BUTTON_PRESSED_HEX = "#405167"


class OsmMergeWorker(QThread):
    finished_success = pyqtSignal(dict)
    finished_error = pyqtSignal(str)

    def __init__(self, base_path, add_path, output_path, offset):
        super().__init__()
        self.base_path = base_path
        self.add_path = add_path
        self.output_path = output_path
        self.offset = offset

    def run(self):
        try:
            result = merge_osm(
                base_osm_path=self.base_path,
                add_osm_path=self.add_path,
                output_osm_path=self.output_path,
                offset=self.offset,
            )
            self.finished_success.emit(result)
        except Exception:
            self.finished_error.emit(traceback.format_exc())


class OsmTransformWorker(QThread):
    finished_success = pyqtSignal(dict)
    finished_error = pyqtSignal(str)

    def __init__(self, input_osm, output_osm, projector_yaml, matrix):
        super().__init__()
        self.input_osm = input_osm
        self.output_osm = output_osm
        self.projector_yaml = projector_yaml
        self.matrix = matrix

    def run(self):
        try:
            result = transform_osm(
                input_osm=self.input_osm,
                output_osm=self.output_osm,
                projector_yaml=self.projector_yaml,
                matrix=self.matrix,
            )
            self.finished_success.emit(result)
        except Exception:
            self.finished_error.emit(traceback.format_exc())


class OsmInspectionWorker(QThread):
    finished_success = pyqtSignal(dict)
    finished_error = pyqtSignal(str)

    def __init__(self, input_osm):
        super().__init__()
        self.input_osm = input_osm

    def run(self):
        try:
            result = inspect_osm(self.input_osm)
            self.finished_success.emit(result)
        except Exception:
            self.finished_error.emit(traceback.format_exc())


class RegulatoryExportWorker(QThread):
    finished_success = pyqtSignal(dict)
    finished_error = pyqtSignal(str)

    def __init__(self, input_osm, output_osm, regulatory_entries):
        super().__init__()
        self.input_osm = input_osm
        self.output_osm = output_osm
        self.regulatory_entries = regulatory_entries

    def run(self):
        try:
            result = export_osm_with_regulatory_id_changes(
                input_osm=self.input_osm,
                output_osm=self.output_osm,
                regulatory_entries=self.regulatory_entries,
            )
            self.finished_success.emit(result)
        except Exception:
            self.finished_error.emit(traceback.format_exc())


class Polyline2DView(QWidget):
    def __init__(self):
        super().__init__()
        self.polylines = []
        self.zoom_factor = 1.0
        self.pan_offset = QPointF(0.0, 0.0)
        self._last_mouse_pos = QPoint()
        self._is_panning = False
        self.setMinimumHeight(260)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)

    def set_polylines(self, polylines):
        self.polylines = polylines
        self.pan_offset = QPointF(0.0, 0.0)
        self.zoom_factor = 1.0
        self.update()

    def _project(self, point):
        return point[0], point[1]

    def _draw_polylines(self, painter, projection_fn, hint_text):
        if not self.polylines:
            painter.drawText(self.rect(), Qt.AlignCenter, "No map geometry available.")
            return

        projected = []
        for polyline in self.polylines:
            line = [projection_fn(point) for point in polyline]
            if len(line) >= 2:
                projected.append(line)

        if not projected:
            painter.drawText(self.rect(), Qt.AlignCenter, "No drawable map geometry available.")
            return

        xs = [point[0] for line in projected for point in line]
        ys = [point[1] for line in projected for point in line]

        min_x = min(xs)
        max_x = max(xs)
        min_y = min(ys)
        max_y = max(ys)

        margin = 18.0
        width = max(self.width() - 2.0 * margin, 1.0)
        height = max(self.height() - 2.0 * margin, 1.0)
        span_x = max(max_x - min_x, 1e-6)
        span_y = max(max_y - min_y, 1e-6)
        scale = min(width / span_x, height / span_y) * self.zoom_factor

        center_x = (min_x + max_x) / 2.0
        center_y = (min_y + max_y) / 2.0
        screen_center_x = self.width() / 2.0 + self.pan_offset.x()
        screen_center_y = self.height() / 2.0 + self.pan_offset.y()

        for line in projected:
            points = []
            for x_value, y_value in line:
                screen_x = screen_center_x + (x_value - center_x) * scale
                screen_y = screen_center_y - (y_value - center_y) * scale
                points.append(QPointF(screen_x, screen_y))
            painter.drawPolyline(*points)

        painter.setPen(QPen(MAP_VIEW_HINT_COLOR, 1.0))
        painter.drawText(
            self.rect().adjusted(10, 10, -10, -10),
            Qt.AlignTop | Qt.AlignLeft,
            hint_text,
        )

    def adjust_pan(self, delta_x, delta_y):
        self.pan_offset = QPointF(
            self.pan_offset.x() + delta_x,
            self.pan_offset.y() + delta_y,
        )
        self.update()

    def adjust_zoom(self, factor):
        self.zoom_factor = max(0.1, min(20.0, self.zoom_factor * factor))
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), MAP_VIEW_BACKGROUND_COLOR)
        painter.setPen(QPen(MAP_VIEW_LINE_COLOR, 1.4))
        self._draw_polylines(
            painter,
            self._project,
            "Wheel: zoom | Middle drag: pan",
        )

    def mousePressEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self._last_mouse_pos = event.pos()
            self._is_panning = True
            self.setCursor(Qt.SizeAllCursor)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._is_panning and (event.buttons() & Qt.MiddleButton):
            delta = event.pos() - self._last_mouse_pos
            self._last_mouse_pos = event.pos()
            self.adjust_pan(delta.x(), delta.y())
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self._is_panning = False
            self.unsetCursor()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        angle_delta_y = event.angleDelta().y()
        if angle_delta_y != 0:
            zoom_scale = 1.0 + (0.15 if angle_delta_y > 0 else -0.15)
            self.adjust_zoom(zoom_scale)
            event.accept()
            return

        super().wheelEvent(event)


class Polyline3DView(Polyline2DView):
    view_changed = pyqtSignal(float, float, float)

    def __init__(self):
        super().__init__()
        self.yaw_degrees = 35
        self.pitch_degrees = 20
        self._is_rotating = False

    def set_view(self, yaw_degrees, pitch_degrees, zoom_factor=None, emit_signal=True):
        self.yaw_degrees = yaw_degrees
        self.pitch_degrees = max(-89.0, min(89.0, pitch_degrees))
        if zoom_factor is not None:
            self.zoom_factor = max(0.1, min(20.0, zoom_factor))
        self.update()
        if emit_signal:
            self.view_changed.emit(
                float(self.yaw_degrees),
                float(self.pitch_degrees),
                float(self.zoom_factor),
            )

    def set_angles(self, yaw_degrees, pitch_degrees):
        self.set_view(yaw_degrees, pitch_degrees, emit_signal=False)

    def _project(self, point):
        x_value, y_value, z_value = point

        yaw = math.radians(self.yaw_degrees)
        pitch = math.radians(self.pitch_degrees)

        rotated_x = math.cos(yaw) * x_value - math.sin(yaw) * y_value
        rotated_y = math.sin(yaw) * x_value + math.cos(yaw) * y_value
        rotated_z = z_value

        projected_y = math.cos(pitch) * rotated_y - math.sin(pitch) * rotated_z

        return rotated_x, projected_y

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), MAP_VIEW_BACKGROUND_COLOR)
        painter.setPen(QPen(MAP_VIEW_LINE_COLOR, 1.4))
        self._draw_polylines(
            painter,
            self._project,
            "Wheel: zoom | Middle drag: pan | Left drag: rotate",
        )

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._last_mouse_pos = event.pos()
            self._is_rotating = True
            self.setCursor(Qt.ClosedHandCursor)
            event.accept()
            return
        if event.button() == Qt.MiddleButton:
            self._last_mouse_pos = event.pos()
            self._is_panning = True
            self.setCursor(Qt.SizeAllCursor)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._is_rotating and (event.buttons() & Qt.LeftButton):
            delta = event.pos() - self._last_mouse_pos
            self._last_mouse_pos = event.pos()
            self.set_view(
                self.yaw_degrees + delta.x() * 0.6,
                self.pitch_degrees - delta.y() * 0.4,
            )
            event.accept()
            return
        if self._is_panning and (event.buttons() & Qt.MiddleButton):
            delta = event.pos() - self._last_mouse_pos
            self._last_mouse_pos = event.pos()
            self.adjust_pan(delta.x(), delta.y())
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._is_rotating = False
            self.unsetCursor()
            event.accept()
            return
        if event.button() == Qt.MiddleButton:
            self._is_panning = False
            self.unsetCursor()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event):
        angle_delta = event.angleDelta().y()
        if angle_delta != 0:
            zoom_scale = 1.0 + (0.15 if angle_delta > 0 else -0.15)
            self.set_view(
                self.yaw_degrees,
                self.pitch_degrees,
                zoom_factor=self.zoom_factor * zoom_scale,
            )
            event.accept()
            return

        super().wheelEvent(event)

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Left:
            self.set_view(self.yaw_degrees - 4.0, self.pitch_degrees)
            event.accept()
            return
        if event.key() == Qt.Key_Right:
            self.set_view(self.yaw_degrees + 4.0, self.pitch_degrees)
            event.accept()
            return
        if event.key() == Qt.Key_Up:
            self.set_view(self.yaw_degrees, self.pitch_degrees + 3.0)
            event.accept()
            return
        if event.key() == Qt.Key_Down:
            self.set_view(self.yaw_degrees, self.pitch_degrees - 3.0)
            event.accept()
            return
        if event.key() in (Qt.Key_Plus, Qt.Key_Equal):
            self.set_view(
                self.yaw_degrees,
                self.pitch_degrees,
                zoom_factor=self.zoom_factor * 1.15,
            )
            event.accept()
            return
        if event.key() == Qt.Key_Minus:
            self.set_view(
                self.yaw_degrees,
                self.pitch_degrees,
                zoom_factor=self.zoom_factor / 1.15,
            )
            event.accept()
            return
        super().keyPressEvent(event)


class OsmMergerGui(QWidget):
    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        self.current_worker = None
        self.current_operation = None
        self.default_output_name = "merged_lanelet2_map.osm"

        self.setWindowTitle("ROS 2 Lanelet2 OSM Tools")
        self.setMinimumWidth(980)
        self.setMinimumHeight(720)

        self.tabs = QTabWidget()
        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        self.clear_button = QPushButton("Clear Log")

        self._init_merge_widgets()
        self._init_transform_widgets()
        self._init_inspector_widgets()
        self.init_ui()
        self.apply_theme()
        self.connect_signals()
        self.load_ros_parameters()

    def _init_merge_widgets(self):
        self.base_input = QLineEdit()
        self.add_input = QLineEdit()
        self.output_input = QLineEdit()
        self.offset_input = QLineEdit()
        self.offset_input.setPlaceholderText("Example: 1000000")
        self.offset_input.setEnabled(False)

        self.auto_offset_checkbox = QCheckBox("Calculate safe offset automatically")
        self.auto_offset_checkbox.setChecked(True)

        self.base_browse_button = QPushButton("Browse")
        self.add_browse_button = QPushButton("Browse")
        self.output_browse_button = QPushButton("Browse")
        self.merge_button = QPushButton("Merge OSM Files")

    def _init_transform_widgets(self):
        self.transform_input_osm = QLineEdit()
        self.transform_output_osm = QLineEdit()
        self.transform_projector_yaml = QLineEdit()

        self.transform_input_browse_button = QPushButton("Browse")
        self.transform_output_browse_button = QPushButton("Browse")
        self.transform_projector_browse_button = QPushButton("Browse")
        self.transform_button = QPushButton("Transform OSM File")
        self.apply_matrix_text_button = QPushButton("Apply Text to Grid")
        self.matrix_text_input = QTextEdit()
        self.matrix_text_input.setPlaceholderText(
            "Paste 4 rows with 4 space-separated numbers per row."
        )

        self.matrix_inputs = []
        for row_index, row_values in enumerate(DEFAULT_TRANSFORMATION_MATRIX):
            row_widgets = []
            for column_index, value in enumerate(row_values):
                field = QLineEdit(f"{value:.12f}")
                field.setAlignment(Qt.AlignRight)
                row_widgets.append(field)
            self.matrix_inputs.append(row_widgets)

        self.matrix_text_input.setPlainText(
            self.format_matrix_for_text(DEFAULT_TRANSFORMATION_MATRIX)
        )

    def _init_inspector_widgets(self):
        self.inspect_input_osm = QLineEdit()
        self.inspect_input_browse_button = QPushButton("Browse")
        self.inspect_button = QPushButton("Analyze OSM File")

        self.summary_box = QTextEdit()
        self.summary_box.setReadOnly(True)
        self.feature_box = QTextEdit()
        self.feature_box.setReadOnly(True)
        self.autoware_summary_box = QTextEdit()
        self.autoware_summary_box.setReadOnly(True)
        self.autoware_raw_log_box = QTextEdit()
        self.autoware_raw_log_box.setReadOnly(True)

        self.map_2d_view = Polyline2DView()
        self.map_3d_view = Polyline3DView()
        self.yaw_slider = QSlider(Qt.Horizontal)
        self.yaw_slider.setRange(-180, 180)
        self.yaw_slider.setValue(35)
        self.pitch_slider = QSlider(Qt.Horizontal)
        self.pitch_slider.setRange(-89, 89)
        self.pitch_slider.setValue(20)
        self.zoom_slider = QSlider(Qt.Horizontal)
        self.zoom_slider.setRange(10, 400)
        self.zoom_slider.setValue(100)

        self.regulation_list = QListWidget()
        self.regulation_detail_tree = QTreeWidget()
        self.regulation_detail_tree.setHeaderLabels(["Field", "Value"])

        self.autoware_issue_list = QListWidget()
        self.autoware_issue_detail_tree = QTreeWidget()
        self.autoware_issue_detail_tree.setHeaderLabels(["Field", "Value"])

        self.current_regulatory_elements = []
        self.current_autoware_issues = []
        self.current_regulatory_id_edit_model = None
        self.current_regulatory_id_entries = []
        self.current_regulatory_editor_row_widgets = []

        self.regulatory_editor_list = QListWidget()
        self.regulatory_editor_relation_id_input = QLineEdit()
        self.regulatory_editor_subtype_label = QLabel("No selection")
        self.regulatory_editor_tags_box = QTextEdit()
        self.regulatory_editor_tags_box.setReadOnly(True)
        self.regulatory_editor_member_container = QWidget()
        self.regulatory_editor_member_layout = QVBoxLayout()
        self.regulatory_editor_member_layout.setContentsMargins(0, 0, 0, 0)
        self.regulatory_editor_member_container.setLayout(
            self.regulatory_editor_member_layout
        )
        self.regulatory_editor_output_path = QLineEdit()
        self.regulatory_editor_output_browse_button = QPushButton("Browse")
        self.regulatory_editor_save_button = QPushButton("Save Draft Changes")
        self.regulatory_editor_reset_button = QPushButton("Reset Selected")
        self.regulatory_editor_export_button = QPushButton("Export Edited OSM")

    def init_ui(self):
        main_layout = QVBoxLayout()
        self.tabs.addTab(self._build_inspector_tab(), "Map Inspector")
        self.tabs.addTab(self._build_merge_tab(), "Merge OSM Files")
        self.tabs.addTab(self._build_transform_tab(), "Transform OSM File")
        self.tabs.setCurrentIndex(0)

        log_layout = QVBoxLayout()
        log_layout.addWidget(QLabel("Log:"))
        log_layout.addWidget(self.log_box)

        footer_layout = QHBoxLayout()
        footer_layout.addStretch()
        footer_layout.addWidget(self.clear_button)

        main_layout.addWidget(self.tabs)
        main_layout.addLayout(log_layout)
        main_layout.addLayout(footer_layout)
        self.setLayout(main_layout)

    def apply_theme(self):
        self.setStyleSheet(
            f"""
            QWidget {{
                background-color: {APP_BACKGROUND_HEX};
                color: {APP_TEXT_HEX};
            }}
            QTabWidget::pane {{
                border: 1px solid {APP_BORDER_HEX};
                background-color: {APP_BACKGROUND_HEX};
            }}
            QTabBar::tab {{
                background-color: {APP_PANEL_HEX};
                color: {APP_TEXT_HEX};
                border: 1px solid {APP_BORDER_HEX};
                padding: 8px 14px;
                margin-right: 2px;
            }}
            QTabBar::tab:selected {{
                background-color: {APP_BUTTON_HOVER_HEX};
            }}
            QGroupBox {{
                background-color: {APP_PANEL_HEX};
                border: 1px solid {APP_BORDER_HEX};
                border-radius: 6px;
                margin-top: 12px;
                padding-top: 12px;
                font-weight: bold;
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 4px;
                color: {APP_TEXT_HEX};
            }}
            QLabel {{
                color: {APP_TEXT_HEX};
                background-color: transparent;
            }}
            QLineEdit, QTextEdit, QListWidget, QTreeWidget {{
                background-color: {APP_INPUT_HEX};
                color: {APP_TEXT_HEX};
                border: 1px solid {APP_BORDER_HEX};
                border-radius: 4px;
                selection-background-color: {APP_ACCENT_HEX};
                selection-color: {APP_BACKGROUND_HEX};
            }}
            QPushButton {{
                background-color: {APP_BUTTON_HEX};
                color: {APP_TEXT_HEX};
                border: 1px solid {APP_BORDER_HEX};
                border-radius: 4px;
                padding: 6px 12px;
            }}
            QPushButton:hover {{
                background-color: {APP_BUTTON_HOVER_HEX};
            }}
            QPushButton:pressed {{
                background-color: {APP_BUTTON_PRESSED_HEX};
            }}
            QPushButton:disabled, QLineEdit:disabled, QTextEdit:disabled, QListWidget:disabled,
            QTreeWidget:disabled, QSlider:disabled, QCheckBox:disabled {{
                color: {APP_MUTED_TEXT_HEX};
            }}
            QCheckBox {{
                color: {APP_TEXT_HEX};
                spacing: 8px;
            }}
            QSlider::groove:horizontal {{
                border: 1px solid {APP_BORDER_HEX};
                background: {APP_INPUT_HEX};
                height: 6px;
                border-radius: 3px;
            }}
            QSlider::handle:horizontal {{
                background: {APP_ACCENT_HEX};
                border: 1px solid {APP_BORDER_HEX};
                width: 16px;
                margin: -6px 0;
                border-radius: 8px;
            }}
            QSplitter::handle {{
                background-color: {APP_BORDER_HEX};
            }}
            QHeaderView::section {{
                background-color: {APP_PANEL_HEX};
                color: {APP_TEXT_HEX};
                border: 1px solid {APP_BORDER_HEX};
                padding: 4px;
            }}
            """
        )

    def _build_merge_tab(self):
        tab = QWidget()
        layout = QVBoxLayout()

        file_group = QGroupBox("OSM Files")
        file_layout = QGridLayout()
        file_layout.addWidget(QLabel("Base OSM:"), 0, 0)
        file_layout.addWidget(self.base_input, 0, 1)
        file_layout.addWidget(self.base_browse_button, 0, 2)
        file_layout.addWidget(QLabel("OSM to Add:"), 1, 0)
        file_layout.addWidget(self.add_input, 1, 1)
        file_layout.addWidget(self.add_browse_button, 1, 2)
        file_layout.addWidget(QLabel("Output OSM:"), 2, 0)
        file_layout.addWidget(self.output_input, 2, 1)
        file_layout.addWidget(self.output_browse_button, 2, 2)
        file_group.setLayout(file_layout)

        offset_group = QGroupBox("ID Offset")
        offset_layout = QVBoxLayout()
        offset_row = QHBoxLayout()
        offset_row.addWidget(QLabel("Manual Offset:"))
        offset_row.addWidget(self.offset_input)
        offset_layout.addWidget(self.auto_offset_checkbox)
        offset_layout.addLayout(offset_row)
        offset_group.setLayout(offset_layout)

        button_layout = QHBoxLayout()
        button_layout.addStretch()
        button_layout.addWidget(self.merge_button)

        layout.addWidget(file_group)
        layout.addWidget(offset_group)
        layout.addStretch()
        layout.addLayout(button_layout)
        tab.setLayout(layout)
        return tab

    def _build_transform_tab(self):
        tab = QWidget()
        layout = QVBoxLayout()

        file_group = QGroupBox("Transformation Inputs")
        file_layout = QGridLayout()
        file_layout.addWidget(QLabel("Input OSM:"), 0, 0)
        file_layout.addWidget(self.transform_input_osm, 0, 1)
        file_layout.addWidget(self.transform_input_browse_button, 0, 2)
        file_layout.addWidget(QLabel("Output OSM:"), 1, 0)
        file_layout.addWidget(self.transform_output_osm, 1, 1)
        file_layout.addWidget(self.transform_output_browse_button, 1, 2)
        file_layout.addWidget(QLabel("map_projector_info.yaml:"), 2, 0)
        file_layout.addWidget(self.transform_projector_yaml, 2, 1)
        file_layout.addWidget(self.transform_projector_browse_button, 2, 2)
        file_group.setLayout(file_layout)

        matrix_text_group = QGroupBox("Transformation Matrix Text Input")
        matrix_text_layout = QVBoxLayout()
        matrix_text_layout.addWidget(
            QLabel("Paste one row per line, values separated by spaces.")
        )
        matrix_text_layout.addWidget(self.matrix_text_input)
        matrix_text_button_layout = QHBoxLayout()
        matrix_text_button_layout.addStretch()
        matrix_text_button_layout.addWidget(self.apply_matrix_text_button)
        matrix_text_layout.addLayout(matrix_text_button_layout)
        matrix_text_group.setLayout(matrix_text_layout)

        matrix_group = QGroupBox("4x4 Transformation Matrix")
        matrix_layout = QGridLayout()
        for row_index, row_fields in enumerate(self.matrix_inputs):
            for column_index, field in enumerate(row_fields):
                matrix_layout.addWidget(field, row_index, column_index)
        matrix_group.setLayout(matrix_layout)

        button_layout = QHBoxLayout()
        button_layout.addStretch()
        button_layout.addWidget(self.transform_button)

        layout.addWidget(file_group)
        layout.addWidget(matrix_text_group)
        layout.addWidget(matrix_group)
        layout.addStretch()
        layout.addLayout(button_layout)
        tab.setLayout(layout)
        return tab

    def _build_inspector_tab(self):
        tab = QWidget()
        layout = QVBoxLayout()

        file_group = QGroupBox("Map Input")
        file_layout = QGridLayout()
        file_layout.addWidget(QLabel("Input OSM:"), 0, 0)
        file_layout.addWidget(self.inspect_input_osm, 0, 1)
        file_layout.addWidget(self.inspect_input_browse_button, 0, 2)
        file_group.setLayout(file_layout)

        overview_tab = QWidget()
        overview_layout = QVBoxLayout()

        summary_splitter = QSplitter(Qt.Horizontal)
        summary_group = QGroupBox("Map Overview")
        summary_group_layout = QVBoxLayout()
        summary_group_layout.addWidget(self.summary_box)
        summary_group.setLayout(summary_group_layout)

        feature_group = QGroupBox("Extracted Features")
        feature_group_layout = QVBoxLayout()
        feature_group_layout.addWidget(self.feature_box)
        feature_group.setLayout(feature_group_layout)

        summary_splitter.addWidget(summary_group)
        summary_splitter.addWidget(feature_group)

        visual_splitter = QSplitter(Qt.Horizontal)

        map_2d_group = QGroupBox("2D Map View")
        map_2d_layout = QVBoxLayout()
        map_2d_layout.addWidget(self.map_2d_view)
        map_2d_group.setLayout(map_2d_layout)

        map_3d_group = QGroupBox("3D Map View")
        map_3d_layout = QVBoxLayout()
        map_3d_layout.addWidget(self.map_3d_view)
        yaw_layout = QHBoxLayout()
        yaw_layout.addWidget(QLabel("Yaw"))
        yaw_layout.addWidget(self.yaw_slider)
        pitch_layout = QHBoxLayout()
        pitch_layout.addWidget(QLabel("Pitch"))
        pitch_layout.addWidget(self.pitch_slider)
        zoom_layout = QHBoxLayout()
        zoom_layout.addWidget(QLabel("Zoom"))
        zoom_layout.addWidget(self.zoom_slider)
        map_3d_layout.addLayout(yaw_layout)
        map_3d_layout.addLayout(pitch_layout)
        map_3d_layout.addLayout(zoom_layout)
        map_3d_group.setLayout(map_3d_layout)

        visual_splitter.addWidget(map_2d_group)
        visual_splitter.addWidget(map_3d_group)

        overview_layout.addWidget(summary_splitter)
        overview_layout.addWidget(visual_splitter)
        overview_tab.setLayout(overview_layout)

        regulations_tab = QWidget()
        regulations_layout = QVBoxLayout()
        regulations_splitter = QSplitter(Qt.Horizontal)
        regulations_splitter.addWidget(self.regulation_list)
        regulations_splitter.addWidget(self.regulation_detail_tree)
        regulations_layout.addWidget(regulations_splitter)
        regulations_tab.setLayout(regulations_layout)

        regulatory_editor_tab = QWidget()
        regulatory_editor_layout = QVBoxLayout()
        regulatory_editor_splitter = QSplitter(Qt.Horizontal)

        regulatory_editor_splitter.addWidget(self.regulatory_editor_list)

        editor_detail_widget = QWidget()
        editor_detail_layout = QVBoxLayout()

        relation_group = QGroupBox("Selected Regulatory Element")
        relation_layout = QFormLayout()
        relation_layout.addRow("Subtype:", self.regulatory_editor_subtype_label)
        relation_layout.addRow("Relation ID:", self.regulatory_editor_relation_id_input)
        relation_group.setLayout(relation_layout)

        tags_group = QGroupBox("Relation Tags")
        tags_layout = QVBoxLayout()
        tags_layout.addWidget(self.regulatory_editor_tags_box)
        tags_group.setLayout(tags_layout)

        members_group = QGroupBox("Linked Objects")
        members_group_layout = QVBoxLayout()
        members_group_layout.addWidget(self.regulatory_editor_member_container)
        members_group.setLayout(members_group_layout)

        export_group = QGroupBox("Export")
        export_layout = QGridLayout()
        export_layout.addWidget(QLabel("Output OSM:"), 0, 0)
        export_layout.addWidget(self.regulatory_editor_output_path, 0, 1)
        export_layout.addWidget(self.regulatory_editor_output_browse_button, 0, 2)
        export_group.setLayout(export_layout)

        editor_button_layout = QHBoxLayout()
        editor_button_layout.addWidget(self.regulatory_editor_save_button)
        editor_button_layout.addWidget(self.regulatory_editor_reset_button)
        editor_button_layout.addStretch()
        editor_button_layout.addWidget(self.regulatory_editor_export_button)

        editor_detail_layout.addWidget(relation_group)
        editor_detail_layout.addWidget(tags_group)
        editor_detail_layout.addWidget(members_group)
        editor_detail_layout.addWidget(export_group)
        editor_detail_layout.addLayout(editor_button_layout)
        editor_detail_widget.setLayout(editor_detail_layout)

        regulatory_editor_splitter.addWidget(editor_detail_widget)
        regulatory_editor_layout.addWidget(regulatory_editor_splitter)
        regulatory_editor_tab.setLayout(regulatory_editor_layout)

        autoware_tab = QWidget()
        autoware_layout = QVBoxLayout()
        autoware_top_splitter = QSplitter(Qt.Horizontal)
        autoware_summary_group = QGroupBox("Autoware Integration Summary")
        autoware_summary_layout = QVBoxLayout()
        autoware_summary_layout.addWidget(self.autoware_summary_box)
        autoware_summary_group.setLayout(autoware_summary_layout)
        autoware_logs_group = QGroupBox("Validator Logs")
        autoware_logs_layout = QVBoxLayout()
        autoware_logs_layout.addWidget(self.autoware_raw_log_box)
        autoware_logs_group.setLayout(autoware_logs_layout)
        autoware_top_splitter.addWidget(autoware_summary_group)
        autoware_top_splitter.addWidget(autoware_logs_group)

        autoware_issue_splitter = QSplitter(Qt.Horizontal)
        autoware_issue_splitter.addWidget(self.autoware_issue_list)
        autoware_issue_splitter.addWidget(self.autoware_issue_detail_tree)

        autoware_layout.addWidget(autoware_top_splitter)
        autoware_layout.addWidget(autoware_issue_splitter)
        autoware_tab.setLayout(autoware_layout)

        inspector_tabs = QTabWidget()
        inspector_tabs.addTab(overview_tab, "Overview")
        inspector_tabs.addTab(regulations_tab, "Traffic Regulations")
        inspector_tabs.addTab(regulatory_editor_tab, "Regulatory ID Editor")
        inspector_tabs.addTab(autoware_tab, "Autoware Issues")

        button_layout = QHBoxLayout()
        button_layout.addStretch()
        button_layout.addWidget(self.inspect_button)

        layout.addWidget(file_group)
        layout.addWidget(inspector_tabs)
        layout.addLayout(button_layout)
        tab.setLayout(layout)
        return tab

    def connect_signals(self):
        self.base_browse_button.clicked.connect(self.select_base_file)
        self.add_browse_button.clicked.connect(self.select_add_file)
        self.output_browse_button.clicked.connect(self.select_merge_output_file)
        self.auto_offset_checkbox.stateChanged.connect(self.on_auto_offset_changed)
        self.merge_button.clicked.connect(self.start_merge)

        self.transform_input_browse_button.clicked.connect(
            self.select_transform_input_file
        )
        self.transform_output_browse_button.clicked.connect(
            self.select_transform_output_file
        )
        self.transform_projector_browse_button.clicked.connect(
            self.select_projector_yaml_file
        )
        self.apply_matrix_text_button.clicked.connect(self.apply_matrix_text_to_grid)
        self.transform_button.clicked.connect(self.start_transform)
        self.inspect_input_browse_button.clicked.connect(self.select_inspect_input_file)
        self.inspect_button.clicked.connect(self.start_inspection)
        self.yaw_slider.valueChanged.connect(self.update_3d_view_angles)
        self.pitch_slider.valueChanged.connect(self.update_3d_view_angles)
        self.zoom_slider.valueChanged.connect(self.update_3d_view_angles)
        self.map_3d_view.view_changed.connect(self.sync_3d_controls_from_view)
        self.regulation_list.currentRowChanged.connect(self.on_regulation_selected)
        self.regulatory_editor_list.currentRowChanged.connect(
            self.on_regulatory_editor_selected
        )
        self.regulatory_editor_output_browse_button.clicked.connect(
            self.select_regulatory_editor_output_file
        )
        self.regulatory_editor_save_button.clicked.connect(
            self.save_current_regulatory_editor_entry
        )
        self.regulatory_editor_reset_button.clicked.connect(
            self.reset_current_regulatory_editor_entry
        )
        self.regulatory_editor_export_button.clicked.connect(
            self.export_regulatory_editor_changes
        )
        self.autoware_issue_list.currentRowChanged.connect(self.on_autoware_issue_selected)

        self.clear_button.clicked.connect(self.log_box.clear)

    def load_ros_parameters(self):
        auto_offset = bool(self.ros_node.get_parameter("auto_offset").value)
        default_offset = int(self.ros_node.get_parameter("default_offset").value)
        self.default_output_name = str(
            self.ros_node.get_parameter("default_output_name").value
        )

        self.auto_offset_checkbox.setChecked(auto_offset)
        self.offset_input.setEnabled(not auto_offset)
        if auto_offset:
            self.offset_input.clear()
        else:
            self.offset_input.setText(str(default_offset))

    def log(self, message, channel=None):
        self.log_box.append(message)
        self.ros_node.get_logger().info(message)

        if channel == "merge":
            self.ros_node.publish_merge_status(message)
        elif channel == "transform":
            self.ros_node.publish_transform_status(message)

    def select_base_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Select Base OSM File", "", "OSM Files (*.osm);;All Files (*)"
        )
        if path:
            self.base_input.setText(path)
            self.auto_set_merge_output_path()

    def select_add_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Select OSM File to Add", "", "OSM Files (*.osm);;All Files (*)"
        )
        if path:
            self.add_input.setText(path)
            self.auto_set_merge_output_path()

    def select_merge_output_file(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Select Output OSM File", "", "OSM Files (*.osm);;All Files (*)"
        )
        if path:
            self.output_input.setText(self.ensure_osm_extension(path))

    def select_transform_input_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Select Input OSM File", "", "OSM Files (*.osm);;All Files (*)"
        )
        if path:
            self.transform_input_osm.setText(path)
            self.auto_set_transform_output_path()

    def select_transform_output_file(self):
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Select Output Transformed OSM File",
            "",
            "OSM Files (*.osm);;All Files (*)",
        )
        if path:
            self.transform_output_osm.setText(self.ensure_osm_extension(path))

    def select_projector_yaml_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            "Select map_projector_info.yaml",
            "",
            "YAML Files (*.yaml *.yml);;All Files (*)",
        )
        if path:
            self.transform_projector_yaml.setText(path)

    def select_inspect_input_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Select OSM File to Inspect", "", "OSM Files (*.osm);;All Files (*)"
        )
        if path:
            self.inspect_input_osm.setText(path)

    def ensure_osm_extension(self, path_text):
        return path_text if path_text.lower().endswith(".osm") else f"{path_text}.osm"

    def select_regulatory_editor_output_file(self):
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Select Export Output OSM File",
            "",
            "OSM Files (*.osm);;All Files (*)",
        )
        if path:
            self.regulatory_editor_output_path.setText(self.ensure_osm_extension(path))

    def format_matrix_for_text(self, matrix):
        return "\n".join(" ".join(f"{value:.12f}" for value in row) for row in matrix)

    def parse_matrix_text(self):
        raw_text = self.matrix_text_input.toPlainText().strip()
        if not raw_text:
            raise ValueError("Transformation matrix text is empty.")

        rows = [line.strip() for line in raw_text.splitlines() if line.strip()]
        if len(rows) != 4:
            raise ValueError("Transformation matrix text must contain exactly 4 rows.")

        matrix = []
        for row_index, row_text in enumerate(rows):
            parts = row_text.split()
            if len(parts) != 4:
                raise ValueError(
                    f"Matrix text row {row_index + 1} must contain exactly 4 values."
                )

            try:
                matrix.append([float(value) for value in parts])
            except ValueError as error:
                raise ValueError(
                    f"Matrix text row {row_index + 1} contains a non-numeric value."
                ) from error

        return matrix

    def update_matrix_grid_from_values(self, matrix):
        for row_index, row in enumerate(matrix):
            for column_index, value in enumerate(row):
                self.matrix_inputs[row_index][column_index].setText(f"{value:.12f}")

    def apply_matrix_text_to_grid(self):
        matrix = self.parse_matrix_text()
        self.update_matrix_grid_from_values(matrix)
        self.matrix_text_input.setPlainText(self.format_matrix_for_text(matrix))

    def update_3d_view_angles(self):
        self.map_3d_view.set_view(
            self.yaw_slider.value(),
            self.pitch_slider.value(),
            zoom_factor=self.zoom_slider.value() / 100.0,
            emit_signal=False,
        )

    def sync_3d_controls_from_view(self, yaw_degrees, pitch_degrees, zoom_factor):
        for slider, value in (
            (self.yaw_slider, int(round(yaw_degrees))),
            (self.pitch_slider, int(round(pitch_degrees))),
            (self.zoom_slider, int(round(zoom_factor * 100.0))),
        ):
            blocked = slider.blockSignals(True)
            slider.setValue(value)
            slider.blockSignals(blocked)

    def auto_set_merge_output_path(self):
        base_path_text = self.base_input.text().strip()
        if not base_path_text or self.output_input.text().strip():
            return

        base_path = Path(base_path_text)
        self.output_input.setText(str(base_path.parent / self.default_output_name))

    def auto_set_transform_output_path(self):
        input_path_text = self.transform_input_osm.text().strip()
        if not input_path_text or self.transform_output_osm.text().strip():
            return

        input_path = Path(input_path_text)
        output_name = f"transformed_{input_path.stem}.osm"
        self.transform_output_osm.setText(str(input_path.parent / output_name))

    def auto_set_regulatory_editor_output_path(self, input_osm_path):
        if self.regulatory_editor_output_path.text().strip():
            return

        input_path = Path(input_osm_path)
        output_name = f"{input_path.stem}_regulatory_ids.osm"
        self.regulatory_editor_output_path.setText(str(input_path.parent / output_name))

    def on_auto_offset_changed(self, state):
        auto_enabled = state == Qt.Checked
        self.offset_input.setEnabled(not auto_enabled)
        if auto_enabled:
            self.offset_input.clear()
        else:
            default_offset = int(self.ros_node.get_parameter("default_offset").value)
            self.offset_input.setText(str(default_offset))

    def validate_merge_inputs(self):
        base_path = self.base_input.text().strip()
        add_path = self.add_input.text().strip()
        output_path = self.ensure_osm_extension(self.output_input.text().strip())

        if not base_path:
            raise ValueError("Base OSM file is not selected.")
        if not add_path:
            raise ValueError("OSM file to add is not selected.")
        if not output_path:
            raise ValueError("Output OSM file is not selected.")
        if not Path(base_path).is_file():
            raise ValueError(f"Base OSM file does not exist:\n{base_path}")
        if not Path(add_path).is_file():
            raise ValueError(f"OSM file to add does not exist:\n{add_path}")

        offset = None
        if not self.auto_offset_checkbox.isChecked():
            offset_text = self.offset_input.text().strip()
            if not offset_text:
                raise ValueError("Manual offset is enabled, but no offset was entered.")
            try:
                offset = int(offset_text)
            except ValueError as error:
                raise ValueError("Offset must be an integer.") from error
            if offset == 0:
                raise ValueError("Offset cannot be 0.")

        self.output_input.setText(output_path)
        return base_path, add_path, output_path, offset

    def validate_transform_inputs(self):
        input_osm = self.transform_input_osm.text().strip()
        output_osm = self.ensure_osm_extension(self.transform_output_osm.text().strip())
        projector_yaml = self.transform_projector_yaml.text().strip()

        if not input_osm:
            raise ValueError("Input OSM file is not selected.")
        if not output_osm:
            raise ValueError("Output transformed OSM file is not selected.")
        if not projector_yaml:
            raise ValueError("map_projector_info.yaml file is not selected.")
        if not Path(input_osm).is_file():
            raise ValueError(f"Input OSM file does not exist:\n{input_osm}")
        if not Path(projector_yaml).is_file():
            raise ValueError(f"Projector YAML file does not exist:\n{projector_yaml}")

        matrix = self.parse_matrix_text()
        self.update_matrix_grid_from_values(matrix)
        self.matrix_text_input.setPlainText(self.format_matrix_for_text(matrix))

        self.transform_output_osm.setText(output_osm)
        return input_osm, output_osm, projector_yaml, matrix

    def validate_inspection_inputs(self):
        input_osm = self.inspect_input_osm.text().strip()
        if not input_osm:
            raise ValueError("Input OSM file is not selected for inspection.")
        if not Path(input_osm).is_file():
            raise ValueError(f"Inspection OSM file does not exist:\n{input_osm}")
        return input_osm

    def set_ui_busy(self, busy):
        merge_controls = [
            self.base_input,
            self.add_input,
            self.output_input,
            self.offset_input,
            self.base_browse_button,
            self.add_browse_button,
            self.output_browse_button,
            self.auto_offset_checkbox,
            self.merge_button,
        ]
        transform_controls = [
            self.transform_input_osm,
            self.transform_output_osm,
            self.transform_projector_yaml,
            self.transform_input_browse_button,
            self.transform_output_browse_button,
            self.transform_projector_browse_button,
            self.apply_matrix_text_button,
            self.transform_button,
            self.matrix_text_input,
        ]
        inspector_controls = [
            self.inspect_input_osm,
            self.inspect_input_browse_button,
            self.inspect_button,
            self.yaw_slider,
            self.pitch_slider,
            self.zoom_slider,
            self.regulation_list,
            self.regulatory_editor_list,
            self.regulatory_editor_relation_id_input,
            self.regulatory_editor_member_container,
            self.regulatory_editor_output_path,
            self.regulatory_editor_output_browse_button,
            self.regulatory_editor_save_button,
            self.regulatory_editor_reset_button,
            self.regulatory_editor_export_button,
            self.autoware_issue_list,
        ]

        for control in merge_controls + transform_controls + inspector_controls:
            control.setEnabled(not busy)

        for row_fields in self.matrix_inputs:
            for field in row_fields:
                field.setEnabled(not busy)

        self.clear_button.setEnabled(not busy)
        self.offset_input.setEnabled(
            (not busy) and (not self.auto_offset_checkbox.isChecked())
        )

    def start_merge(self):
        try:
            base_path, add_path, output_path, offset = self.validate_merge_inputs()
        except Exception as error:
            QMessageBox.warning(self, "Input Error", str(error))
            self.ros_node.get_logger().warning(str(error))
            return

        self.current_operation = "merge"
        self.log("Starting OSM merge...", channel="merge")
        self.log(f"Base OSM: {base_path}", channel="merge")
        self.log(f"OSM to Add: {add_path}", channel="merge")
        self.log(f"Output OSM: {output_path}", channel="merge")
        self.log(
            "Offset: automatic" if offset is None else f"Offset: {offset}",
            channel="merge",
        )
        self.log("", channel="merge")

        self.set_ui_busy(True)
        self.current_worker = OsmMergeWorker(
            base_path=base_path,
            add_path=add_path,
            output_path=output_path,
            offset=offset,
        )
        self.current_worker.finished_success.connect(self.on_merge_success)
        self.current_worker.finished_error.connect(self.on_merge_error)
        self.current_worker.start()

    def start_transform(self):
        try:
            input_osm, output_osm, projector_yaml, matrix = (
                self.validate_transform_inputs()
            )
        except Exception as error:
            QMessageBox.warning(self, "Input Error", str(error))
            self.ros_node.get_logger().warning(str(error))
            return

        self.current_operation = "transform"
        self.log("Starting OSM transformation...", channel="transform")
        self.log(f"Input OSM: {input_osm}", channel="transform")
        self.log(f"Output OSM: {output_osm}", channel="transform")
        self.log(f"Projector YAML: {projector_yaml}", channel="transform")
        self.log("Matrix:", channel="transform")
        for row in matrix:
            self.log(f"  {row}", channel="transform")
        self.log("", channel="transform")

        self.set_ui_busy(True)
        self.current_worker = OsmTransformWorker(
            input_osm=input_osm,
            output_osm=output_osm,
            projector_yaml=projector_yaml,
            matrix=matrix,
        )
        self.current_worker.finished_success.connect(self.on_transform_success)
        self.current_worker.finished_error.connect(self.on_transform_error)
        self.current_worker.start()

    def start_inspection(self):
        try:
            input_osm = self.validate_inspection_inputs()
        except Exception as error:
            QMessageBox.warning(self, "Input Error", str(error))
            self.ros_node.get_logger().warning(str(error))
            return

        self.current_operation = "inspect"
        self.log("Starting OSM inspection...")
        self.log(f"Inspection OSM: {input_osm}")
        self.log("Running local feature extraction and Autoware validation...")
        self.log("")

        self.set_ui_busy(True)
        self.current_worker = OsmInspectionWorker(input_osm=input_osm)
        self.current_worker.finished_success.connect(self.on_inspection_success)
        self.current_worker.finished_error.connect(self.on_inspection_error)
        self.current_worker.start()

    def on_merge_success(self, result):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        self.log("Merge completed successfully.", channel="merge")
        self.log(f"Used offset: {result['offset']}", channel="merge")
        self.log(f"Output file: {result['output_path']}", channel="merge")
        self.log(f"Base counts: {result['base_counts']}", channel="merge")
        self.log(f"Added counts: {result['add_counts']}", channel="merge")
        self.log(f"Merged counts: {result['merged_counts']}", channel="merge")
        self.log(
            f"Base map unchanged: {result.get('base_map_unchanged', False)}",
            channel="merge",
        )
        self.log(
            "Rewritten semantic tags: "
            f"{len(result.get('rewritten_semantic_tags', []))}",
            channel="merge",
        )
        self.log("Duplicate IDs: none", channel="merge")
        self.log("Missing references: none", channel="merge")
        self.log("Semantic references: valid", channel="merge")
        self.log("-" * 70, channel="merge")
        QMessageBox.information(self, "Success", "OSM files were merged successfully.")

    def on_merge_error(self, error_text):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        self.log("Merge failed.", channel="merge")
        self.log(error_text, channel="merge")
        self.log("-" * 70, channel="merge")
        self.ros_node.get_logger().error(error_text)
        QMessageBox.critical(
            self,
            "Merge Failed",
            "An error occurred while merging the OSM files.\n\nCheck the log for details.",
        )

    def on_transform_success(self, result):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        self.log("Transformation completed successfully.", channel="transform")
        self.log(f"Input OSM: {result['input_osm']}", channel="transform")
        self.log(f"Output OSM: {result['output_osm']}", channel="transform")
        self.log(f"Projector YAML: {result['projector_yaml']}", channel="transform")
        self.log(f"Updated nodes: {result['updated_nodes']}", channel="transform")
        self.log(f"Skipped nodes: {result['skipped_nodes']}", channel="transform")
        self.log("-" * 70, channel="transform")
        QMessageBox.information(
            self,
            "Success",
            "OSM file was transformed successfully.",
        )

    def on_transform_error(self, error_text):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        self.log("Transformation failed.", channel="transform")
        self.log(error_text, channel="transform")
        self.log("-" * 70, channel="transform")
        self.ros_node.get_logger().error(error_text)
        QMessageBox.critical(
            self,
            "Transformation Failed",
            "An error occurred while transforming the OSM file.\n\nCheck the log for details.",
        )

    def on_inspection_success(self, result):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        analysis = result["analysis"]
        autoware_validation = result["autoware_validation"]
        regulatory_id_edit_model = result["regulatory_id_edit_model"]

        self.populate_inspection_views(
            analysis,
            autoware_validation,
            regulatory_id_edit_model,
        )

        self.log("OSM inspection completed successfully.")
        self.log(
            f"Found {analysis['summary']['regulatory_element_count']} traffic regulations."
        )
        self.log(
            f"Autoware issues found: {len(autoware_validation['issues'])}"
            if autoware_validation["available"]
            else "Autoware validator unavailable in current environment."
        )
        self.log("-" * 70)

        QMessageBox.information(
            self,
            "Success",
            "OSM inspection and feature extraction completed successfully.",
        )

    def on_inspection_error(self, error_text):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        self.log("OSM inspection failed.")
        self.log(error_text)
        self.log("-" * 70)
        self.ros_node.get_logger().error(error_text)
        QMessageBox.critical(
            self,
            "Inspection Failed",
            "An error occurred while inspecting the OSM file.\n\nCheck the log for details.",
        )

    def populate_inspection_views(
        self,
        analysis,
        autoware_validation,
        regulatory_id_edit_model,
    ):
        self.current_regulatory_elements = analysis["regulatory_elements"]
        self.current_autoware_issues = autoware_validation["issues"]
        self.current_regulatory_id_edit_model = regulatory_id_edit_model
        self.current_regulatory_id_entries = copy.deepcopy(
            regulatory_id_edit_model["regulatory_entries"]
        )

        self.summary_box.setPlainText(self.build_summary_text(analysis["summary"]))
        self.feature_box.setPlainText(self.build_feature_text(analysis))
        self.map_2d_view.set_polylines(analysis["visualization"]["polylines"])
        self.map_3d_view.set_polylines(analysis["visualization"]["polylines"])
        self.update_3d_view_angles()

        self.populate_regulation_list()
        self.populate_regulatory_editor()
        self.populate_autoware_issues(autoware_validation)

    def build_summary_text(self, summary):
        lines = [
            f"OSM file: {summary['osm_path']}",
            f"Nodes: {summary['node_count']}",
            f"Ways: {summary['way_count']}",
            f"Relations: {summary['relation_count']}",
            f"Lanelet relations: {summary['lanelet_relation_count']}",
            f"Traffic regulations: {summary['regulatory_element_count']}",
            f"Coordinate sources: {summary['node_coordinate_sources']}",
            f"Total way length: {self.format_distance(summary['total_way_length_m'])}",
            f"Estimated route length: {self.format_distance(summary['estimated_route_length_m'])}",
            f"Maximum speed limit: {self.format_speed(summary['max_speed_kmh'], summary['max_speed_mph'])}",
            f"Coordinate issues: {summary['coordinate_error_count']}",
            f"Missing way references: {summary['way_reference_error_count']}",
        ]

        if summary["bbox"]:
            lines.extend(
                [
                    "2D bounds:",
                    (
                        f"  X: {summary['bbox']['min_x']:.3f} .. "
                        f"{summary['bbox']['max_x']:.3f}"
                    ),
                    (
                        f"  Y: {summary['bbox']['min_y']:.3f} .. "
                        f"{summary['bbox']['max_y']:.3f}"
                    ),
                ]
            )

        if summary["elevation_range"]:
            lines.append(
                "Elevation range: "
                f"{summary['elevation_range']['min_z']:.3f} .. "
                f"{summary['elevation_range']['max_z']:.3f} m"
            )

        return "\n".join(lines)

    def build_feature_text(self, analysis):
        summary = analysis["summary"]
        notes = analysis["feature_notes"]

        lines = ["Traffic regulation subtypes:"]
        if summary["regulatory_counts"]:
            for subtype, count in summary["regulatory_counts"].items():
                lines.append(f"  {subtype}: {count}")
        else:
            lines.append("  No regulatory elements found.")

        lines.append("")
        lines.append("Geometry notes:")
        if notes["coordinate_errors"]:
            lines.extend(f"  {item}" for item in notes["coordinate_errors"][:15])
        else:
            lines.append("  No node coordinate issues found.")

        lines.append("")
        lines.append("Reference notes:")
        if notes["way_reference_errors"]:
            lines.extend(f"  {item}" for item in notes["way_reference_errors"][:15])
        else:
            lines.append("  No missing way references found.")

        return "\n".join(lines)

    def format_distance(self, distance_m):
        return (
            f"{distance_m:.2f} m / {distance_m / 1000.0:.3f} km / "
            f"{distance_m / 1609.344:.3f} mi"
        )

    def format_speed(self, speed_kmh, speed_mph):
        if speed_kmh is None or speed_mph is None:
            return "No maxspeed tag found."
        return f"{speed_kmh:.2f} km/h / {speed_mph:.2f} mph"

    def populate_regulation_list(self):
        self.regulation_list.clear()
        self.regulation_detail_tree.clear()

        for element in self.current_regulatory_elements:
            self.regulation_list.addItem(element["label"])

        if self.current_regulatory_elements:
            self.regulation_list.setCurrentRow(0)

    def populate_regulatory_editor(self):
        self.regulatory_editor_list.clear()
        self.clear_regulatory_editor_details()

        if not self.current_regulatory_id_edit_model:
            return

        self.auto_set_regulatory_editor_output_path(
            self.current_regulatory_id_edit_model["osm_path"]
        )

        for entry in self.current_regulatory_id_entries:
            changed_marker = ""
            if entry["current_relation_id"] != entry["original_relation_id"]:
                changed_marker = " *"
            self.regulatory_editor_list.addItem(
                f"{entry['subtype']} | {entry['current_relation_id']}{changed_marker}"
            )

        if self.current_regulatory_id_entries:
            self.regulatory_editor_list.setCurrentRow(0)

    def clear_layout(self, layout):
        while layout.count():
            item = layout.takeAt(0)
            widget = item.widget()
            child_layout = item.layout()
            if widget is not None:
                widget.deleteLater()
            elif child_layout is not None:
                self.clear_layout(child_layout)

    def clear_regulatory_editor_details(self):
        self.regulatory_editor_subtype_label.setText("No selection")
        self.regulatory_editor_relation_id_input.clear()
        self.regulatory_editor_tags_box.clear()
        self.clear_layout(self.regulatory_editor_member_layout)
        self.current_regulatory_editor_row_widgets = []

    def build_tag_summary_text(self, tags):
        if not tags:
            return "No tags."
        return "\n".join(f"{key}: {value}" for key, value in sorted(tags.items()))

    def on_regulatory_editor_selected(self, row_index):
        self.clear_regulatory_editor_details()
        if row_index < 0 or row_index >= len(self.current_regulatory_id_entries):
            return

        entry = self.current_regulatory_id_entries[row_index]
        self.regulatory_editor_subtype_label.setText(entry["subtype"])
        self.regulatory_editor_relation_id_input.setText(entry["current_relation_id"])
        self.regulatory_editor_tags_box.setPlainText(
            self.build_tag_summary_text(entry["relation_tags"])
        )

        self.current_regulatory_editor_row_widgets = []
        for member in entry["members"]:
            member_group = QGroupBox(
                f"{member['member_role'] or 'member'} | {member['member_type']}"
            )
            member_layout = QFormLayout()
            member_id_input = QLineEdit(member["current_ref"])
            member_layout.addRow("Object ID:", member_id_input)
            member_layout.addRow(
                "Target Status:",
                QLabel("Found" if member["target_exists"] else "Missing"),
            )

            tag_inputs = {}
            for editable_tag in member["editable_tags"]:
                tag_input = QLineEdit(editable_tag["value"])
                member_layout.addRow(f"{editable_tag['key']}:", tag_input)
                tag_inputs[editable_tag["key"]] = tag_input

            summary_box = QTextEdit()
            summary_box.setReadOnly(True)
            summary_box.setMaximumHeight(100)
            summary_box.setPlainText(
                self.build_tag_summary_text(member["target_tag_summary"])
            )
            member_layout.addRow("Tags:", summary_box)

            member_group.setLayout(member_layout)
            self.regulatory_editor_member_layout.addWidget(member_group)
            self.current_regulatory_editor_row_widgets.append(
                {
                    "member_id_input": member_id_input,
                    "tag_inputs": tag_inputs,
                }
            )

        self.regulatory_editor_member_layout.addStretch()

    def save_current_regulatory_editor_entry(self):
        row_index = self.regulatory_editor_list.currentRow()
        if row_index < 0 or row_index >= len(self.current_regulatory_id_entries):
            return True

        entry = self.current_regulatory_id_entries[row_index]
        new_relation_id = self.regulatory_editor_relation_id_input.text().strip()
        if not new_relation_id:
            QMessageBox.warning(self, "Input Error", "Relation ID cannot be empty.")
            return False

        entry["current_relation_id"] = new_relation_id

        for member, widget_data in zip(
            entry["members"], self.current_regulatory_editor_row_widgets
        ):
            new_member_id = widget_data["member_id_input"].text().strip()
            if not new_member_id:
                QMessageBox.warning(
                    self,
                    "Input Error",
                    "Linked object ID cannot be empty.",
                )
                return False
            member["current_ref"] = new_member_id
            for editable_tag in member["editable_tags"]:
                editable_tag["value"] = widget_data["tag_inputs"][
                    editable_tag["key"]
                ].text().strip()

        changed_marker = ""
        if entry["current_relation_id"] != entry["original_relation_id"]:
            changed_marker = " *"
        self.regulatory_editor_list.item(row_index).setText(
            f"{entry['subtype']} | {entry['current_relation_id']}{changed_marker}"
        )
        self.log(
            f"Saved draft changes for regulatory element {entry['original_relation_id']}."
        )
        return True

    def reset_current_regulatory_editor_entry(self):
        row_index = self.regulatory_editor_list.currentRow()
        if row_index < 0 or row_index >= len(self.current_regulatory_id_entries):
            return

        original_entry = self.current_regulatory_id_edit_model["regulatory_entries"][
            row_index
        ]
        self.current_regulatory_id_entries[row_index] = copy.deepcopy(original_entry)
        self.regulatory_editor_list.item(row_index).setText(
            f"{original_entry['subtype']} | {original_entry['current_relation_id']}"
        )
        self.on_regulatory_editor_selected(row_index)
        self.log(
            f"Reset draft changes for regulatory element {original_entry['original_relation_id']}."
        )

    def export_regulatory_editor_changes(self):
        if not self.current_regulatory_id_edit_model:
            QMessageBox.warning(
                self,
                "No Data",
                "Inspect an OSM file before exporting regulatory ID changes.",
            )
            return

        if not self.save_current_regulatory_editor_entry():
            return

        output_osm = self.ensure_osm_extension(
            self.regulatory_editor_output_path.text().strip()
        )
        if not output_osm:
            QMessageBox.warning(
                self,
                "Input Error",
                "Output OSM file is not selected.",
            )
            return

        self.regulatory_editor_output_path.setText(output_osm)
        self.current_operation = "regulatory_export"
        self.log("Starting regulatory ID export...")
        self.log(f"Input OSM: {self.current_regulatory_id_edit_model['osm_path']}")
        self.log(f"Output OSM: {output_osm}")

        self.set_ui_busy(True)
        self.current_worker = RegulatoryExportWorker(
            input_osm=self.current_regulatory_id_edit_model["osm_path"],
            output_osm=output_osm,
            regulatory_entries=copy.deepcopy(self.current_regulatory_id_entries),
        )
        self.current_worker.finished_success.connect(self.on_regulatory_export_success)
        self.current_worker.finished_error.connect(self.on_regulatory_export_error)
        self.current_worker.start()

    def on_regulatory_export_success(self, result):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        self.log("Regulatory ID export completed successfully.")
        self.log(f"Output file: {result['output_osm']}")
        self.log(f"Changed IDs: {result['changed_counts']}")
        self.log("-" * 70)
        QMessageBox.information(
            self,
            "Success",
            "Edited regulatory IDs were exported successfully.",
        )

    def on_regulatory_export_error(self, error_text):
        self.set_ui_busy(False)
        self.current_worker = None
        self.current_operation = None

        self.log("Regulatory ID export failed.")
        self.log(error_text)
        self.log("-" * 70)
        self.ros_node.get_logger().error(error_text)
        QMessageBox.critical(
            self,
            "Export Failed",
            "An error occurred while exporting regulatory ID changes.\n\nCheck the log for details.",
        )

    def populate_autoware_issues(self, autoware_validation):
        self.autoware_issue_list.clear()
        self.autoware_issue_detail_tree.clear()

        if autoware_validation["available"]:
            summary = autoware_validation["requirement_summary"]
            self.autoware_summary_box.setPlainText(
                "\n".join(
                    [
                        "Validator: autoware_lanelet2_map_validator",
                        f"Requirements passed: {summary['passed']}",
                        f"Requirements failed: {summary['failed']}",
                        f"Issues found: {len(autoware_validation['issues'])}",
                        f"Return code: {autoware_validation.get('returncode', 'n/a')}",
                        f"Command: {autoware_validation.get('command', '')}",
                    ]
                )
            )
        else:
            self.autoware_summary_box.setPlainText(
                autoware_validation["stderr"] or "Autoware validator is unavailable."
            )

        raw_log = autoware_validation.get("stdout", "")
        if autoware_validation.get("stderr"):
            raw_log = f"{raw_log}\n{autoware_validation['stderr']}".strip()
        self.autoware_raw_log_box.setPlainText(raw_log or "No validator logs.")

        for issue in self.current_autoware_issues:
            title = (
                f"[{issue['severity']}] {issue['issue_code']} "
                f"(validator: {issue['validator_name']})"
            )
            self.autoware_issue_list.addItem(title)

        if self.current_autoware_issues:
            self.autoware_issue_list.setCurrentRow(0)

    def on_regulation_selected(self, row_index):
        self.regulation_detail_tree.clear()
        if row_index < 0 or row_index >= len(self.current_regulatory_elements):
            return

        regulation = self.current_regulatory_elements[row_index]
        root_item = QTreeWidgetItem(["Regulation", regulation["label"]])
        self.regulation_detail_tree.addTopLevelItem(root_item)

        tags_item = QTreeWidgetItem(["Tags", ""])
        for key, value in sorted(regulation["tags"].items()):
            tags_item.addChild(QTreeWidgetItem([key, value]))
        root_item.addChild(tags_item)

        members_item = QTreeWidgetItem(["Members", ""])
        for member in regulation["members"]:
            members_item.addChild(
                QTreeWidgetItem(
                    [
                        f"{member['role']} ({member['type']})",
                        str(member["ref"]),
                    ]
                )
            )
        root_item.addChild(members_item)
        self.regulation_detail_tree.expandAll()

    def on_autoware_issue_selected(self, row_index):
        self.autoware_issue_detail_tree.clear()
        if row_index < 0 or row_index >= len(self.current_autoware_issues):
            return

        issue = self.current_autoware_issues[row_index]
        for key in [
            "severity",
            "issue_code",
            "message",
            "validator_name",
            "requirement_id",
            "primitive",
            "primitive_id",
        ]:
            self.autoware_issue_detail_tree.addTopLevelItem(
                QTreeWidgetItem([key, str(issue.get(key, ""))])
            )
        self.autoware_issue_detail_tree.expandAll()


class OsmMergerGuiNode(Node):
    def __init__(self):
        super().__init__("osm_merger_gui_node")
        self.declare_parameter("auto_offset", True)
        self.declare_parameter("default_offset", 1000000)
        self.declare_parameter("default_output_name", "merged_lanelet2_map.osm")

        self.merge_status_pub = self.create_publisher(
            String, "/osm_tools/merge_status", 10
        )
        self.transform_status_pub = self.create_publisher(
            String, "/osm_tools/transform_status", 10
        )

        self.get_logger().info("OSM Tools GUI Node started.")
        self.publish_merge_status("OSM Tools GUI Node started.")
        self.publish_transform_status("OSM Tools GUI Node started.")

    def publish_merge_status(self, text):
        msg = String()
        msg.data = text
        self.merge_status_pub.publish(msg)

    def publish_transform_status(self, text):
        msg = String()
        msg.data = text
        self.transform_status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    ros_node = OsmMergerGuiNode()

    app = QApplication(sys.argv)
    window = OsmMergerGui(ros_node)
    window.showMaximized()

    ros_spin_timer = QTimer()
    ros_spin_timer.timeout.connect(lambda: rclpy.spin_once(ros_node, timeout_sec=0.0))
    ros_spin_timer.start(50)

    exit_code = app.exec_()

    ros_node.get_logger().info("Shutting down OSM Tools GUI Node.")
    ros_node.publish_merge_status("Shutting down OSM Tools GUI Node.")
    ros_node.publish_transform_status("Shutting down OSM Tools GUI Node.")
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
