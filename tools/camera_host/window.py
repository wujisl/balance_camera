from __future__ import annotations

import csv
import json
from datetime import datetime
from pathlib import Path
from typing import Dict, List, TextIO, Tuple

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFileDialog, QFormLayout, QGroupBox,
    QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton,
    QScrollArea, QSpinBox, QSplitter, QStatusBar, QVBoxLayout, QWidget,
)

from .api_client import CameraApiThread
from .udp_receiver import UdpImageReceiver


Field = Tuple[str, str, str, int, int]
GROUPS: List[Tuple[str, List[Field]]] = [
    ("图像传输", [("jpeg_quality", "JPEG 质量", "int", 10, 63),
              ("stream_fps", "最大图传 FPS", "int", 1, 25),
              ("view_mode", "画面模式", "view", 0, 2)]),
    ("黑色掩膜", [("fixed_threshold", "固定阈值", "int", 0, 255),
               ("use_otsu", "启用稳定 Otsu", "bool", 0, 1),
               ("otsu_min", "Otsu 下限", "int", 0, 254),
               ("otsu_max", "Otsu 上限", "int", 1, 255),
               ("black_max_channel", "最大颜色通道", "int", 40, 255),
               ("chroma_max", "最大色差", "int", 0, 120),
               ("local_contrast_min", "局部对比阈值", "int", 0, 100)]),
    ("路径筛选", [("roi_top", "ROI 上沿", "int", 0, 239),
               ("roi_bottom", "ROI 下沿", "int", 1, 240),
               ("min_line_width", "最小线宽", "int", 1, 100),
               ("max_line_width", "最大线宽", "int", 2, 255),
               ("max_row_gap", "最大断行", "int", 0, 20),
               ("min_vertical_span", "最小纵向跨度", "int", 16, 240),
               ("minimum_quality", "最低路径质量", "int", 0, 100)]),
    ("直道控制", [("straight_deadband_px", "横向死区 (px)", "int", 0, 40),
               ("heading_deadband_cdeg", "航向死区 (0.01°)", "int", 0, 2000),
               ("straight_max_delta_mmps", "直道最大转差 (mm/s)", "int", 0, 300),
               ("straight_filter_ms", "直道滤波 (ms)", "int", 0, 3000)]),
    ("弯道控制", [("curve_reference_delta_mmps", "大弯基准转差 (mm/s)", "int", 0, 300),
               ("s_reference_delta_mmps", "S 弯基准转差 (mm/s)", "int", 0, 300),
               ("reference_speed_mmps", "参考速度 (mm/s)", "int", 20, 500),
               ("visual_trim_limit_mmps", "视觉附加修正 (mm/s)", "int", 0, 300),
               ("maximum_delta_mmps", "总转差上限 (mm/s)", "int", 0, 300)]),
    ("路径状态判断", [("curve_enter_ms", "普通弯道确认 (ms)", "int", 20, 2000),
                ("curve_exit_ms", "连续直线退出弯道 (ms)", "int", 20, 3000),
                ("curve_memory_ms", "上一弯向记忆 (ms)", "int", 100, 3000),
                ("s_reverse_confirm_ms", "S 弯反向确认 (ms)", "int", 20, 1000)]),
    ("转差输出滤波", [("attack_filter_ms", "弯道增长时间常数 (ms，越小越快)", "int", 0, 3000),
                ("release_filter_ms", "缓慢释放/反向时间常数 (ms)", "int", 0, 3000)]),
]


class CameraHostWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ESP32-S3 摄像头专用调试上位机")
        self.resize(1280, 820)
        self.api: CameraApiThread | None = None
        self.udp: UdpImageReceiver | None = None
        self.revision = 0
        self.device_config: Dict[str, object] = {}
        self.controls: Dict[str, QWidget] = {}
        self.last_udp_stats: Dict[str, object] = {}
        self.last_assembly_ms = 0.0
        self.last_frame_host_time: datetime | None = None
        self.log_file: TextIO | None = None
        self.log_writer: csv.writer | None = None
        self.log_path: Path | None = None
        self.config_ready = False
        self.config_retry_scheduled = False
        self.action_buttons: Dict[str, QPushButton] = {}
        self._build_ui()

    def _build_ui(self) -> None:
        root = QWidget()
        layout = QVBoxLayout(root)
        connection = QHBoxLayout()
        connection.addWidget(QLabel("相机 IP"))
        self.ip = QLineEdit("192.168.4.1")
        self.ip.setMaximumWidth(170)
        connection.addWidget(self.ip)
        self.connect_button = QPushButton("连接相机")
        self.connect_button.clicked.connect(self.toggle_connection)
        connection.addWidget(self.connect_button)
        self.connection_label = QLabel("未连接")
        connection.addWidget(self.connection_label)
        connection.addStretch()
        layout.addLayout(connection)

        splitter = QSplitter(Qt.Horizontal)
        left = QWidget()
        left_layout = QVBoxLayout(left)
        self.image = QLabel("等待 UDP 图像")
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(560, 420)
        self.image.setStyleSheet("background:#111827;color:#94a3b8;border-radius:8px")
        left_layout.addWidget(self.image, 1)
        self.stats = QLabel("FPS - | 丢帧 - | CRC -")
        self.stats.setWordWrap(True)
        left_layout.addWidget(self.stats)
        self.frame_state = QLabel("同帧数据：valid=-  dv=-  设备时间=-")
        self.frame_state.setStyleSheet("font-size:16px;font-weight:bold;color:#0f766e")
        self.frame_state.setWordWrap(True)
        left_layout.addWidget(self.frame_state)
        self.vision = QLabel(
            "详细状态：state=- quality=- near/mid/far=- heading=- bend=- raw/ff/final=-")
        self.vision.setWordWrap(True)
        left_layout.addWidget(self.vision)
        self.calibration = QLabel("标定数据等待设备回读")
        self.calibration.setWordWrap(True)
        left_layout.addWidget(self.calibration)
        self.log_label = QLabel("循迹 CSV：连接后自动创建")
        self.log_label.setWordWrap(True)
        left_layout.addWidget(self.log_label)
        splitter.addWidget(left)

        self.config_panel = QWidget()
        panel_layout = QVBoxLayout(self.config_panel)
        for title, fields in GROUPS:
            box = QGroupBox(title)
            form = QFormLayout(box)
            for key, label, kind, minimum, maximum in fields:
                if kind == "bool":
                    widget = QCheckBox()
                elif kind == "view":
                    widget = QComboBox()
                    widget.addItems(["原图", "黑色掩膜", "路径叠加"])
                else:
                    widget = QSpinBox()
                    widget.setRange(minimum, maximum)
                self.controls[key] = widget
                form.addRow(label, widget)
            panel_layout.addWidget(box)
        panel_layout.addStretch()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.config_panel)
        splitter.addWidget(scroll)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        layout.addWidget(splitter, 1)

        actions = QHBoxLayout()
        buttons = [
            ("临时应用", self.apply_config),
            ("从设备读取", self.read_config),
            ("保存到设备", lambda: self.api_action("save")),
            ("从设备重载", lambda: self.api_action("reload")),
            ("恢复算法默认", lambda: self.api_action("reset")),
            ("导出预设", self.export_preset),
            ("导入预设", self.import_preset),
        ]
        for text, slot in buttons:
            button = QPushButton(text)
            button.setMinimumHeight(40)
            button.clicked.connect(slot)
            button.setEnabled(False)
            self.action_buttons[text] = button
            actions.addWidget(button)
        layout.addLayout(actions)
        self.setCentralWidget(root)
        self.setStatusBar(QStatusBar())
        self.setStyleSheet(
            "QPushButton{min-height:34px;padding:4px 12px} QGroupBox{font-weight:bold}")
        self.config_panel.setEnabled(False)

    def _set_config_ready(self, ready: bool) -> None:
        self.config_ready = ready
        self.config_panel.setEnabled(ready)
        for text, button in self.action_buttons.items():
            button.setEnabled(ready or (text == "从设备读取" and self.api is not None))

    def _open_csv(self) -> None:
        log_dir = Path(__file__).resolve().parents[1] / "log"
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.log_path = log_dir / f"camera_tracking_{stamp}.csv"
        self.log_file = self.log_path.open("w", newline="", encoding="utf-8-sig")
        self.log_writer = csv.writer(self.log_file)
        self.log_writer.writerow([
            "host_time", "frame_id", "device_time_ms", "valid",
            "camera_delta_mmps", "camera_delta_mps", "path_state",
            "receive_interval_ms",
        ])
        self.log_file.flush()
        self.log_label.setText(f"循迹 CSV：{self.log_path}")

    def _close_csv(self) -> None:
        if self.log_file:
            self.log_file.flush()
            self.log_file.close()
        self.log_file = None
        self.log_writer = None

    def toggle_connection(self) -> None:
        if self.api:
            self.disconnect_camera()
            return
        camera_ip = self.ip.text().strip()
        self._open_csv()
        self._set_config_ready(False)
        self.config_retry_scheduled = False
        self.api = CameraApiThread(camera_ip)
        self._set_config_ready(False)
        self.api.config_received.connect(self.on_config)
        self.api.action_finished.connect(
            lambda text, _: self.statusBar().showMessage(text, 4000))
        self.api.request_error.connect(self.on_error)
        self.api.start()
        self.api.get_config()
        self.udp = UdpImageReceiver(camera_ip)
        self.udp.frame_ready.connect(self.on_frame)
        self.udp.statistics.connect(self.on_udp_stats)
        self.udp.connection_error.connect(self.on_error)
        self.udp.start()
        self.connect_button.setText("断开")
        self.connection_label.setText("UDP 已启动，正在读取设备参数…")

    def disconnect_camera(self) -> None:
        if self.api:
            self.api.stop()
        if self.udp:
            self.udp.stop()
        self.api = None
        self.udp = None
        self._set_config_ready(False)
        self._close_csv()
        self.connect_button.setText("连接相机")
        self.connection_label.setText("未连接")

    def read_config(self) -> None:
        if self.api:
            self.api.get_config()

    def collect_config(self) -> Dict[str, object]:
        values: Dict[str, object] = {}
        for key, widget in self.controls.items():
            if isinstance(widget, QCheckBox):
                values[key] = widget.isChecked()
            elif isinstance(widget, QComboBox):
                values[key] = widget.currentIndex()
            else:
                values[key] = widget.value()  # type: ignore[attr-defined]
        return values

    def apply_config(self) -> None:
        if self.api and self.config_ready:
            self.api.put_config(self.collect_config(), self.revision)

    def api_action(self, action: str) -> None:
        if not self.api:
            return
        if action == "reset" and QMessageBox.question(
                self, "恢复默认", "恢复算法默认参数？标定数据不会改变。") != QMessageBox.Yes:
            return
        self.api.action(action)

    def on_config(self, payload: dict) -> None:
        self.revision = int(payload["revision"])
        self.device_config = payload["config"]
        for key, value in self.device_config.items():
            widget = self.controls.get(key)
            if isinstance(widget, QCheckBox):
                widget.setChecked(bool(value))
            elif isinstance(widget, QComboBox):
                widget.setCurrentIndex(int(value))
            elif isinstance(widget, QSpinBox):
                widget.setValue(int(value))
        calibration = payload.get("calibration", {})
        self.calibration.setText(
            f"标定只读：{calibration.get('image_width')}×{calibration.get('image_height')}  "
            f"重投影误差 {calibration.get('reprojection_error_px')} px  "
            f"x_zero={calibration.get('x_zero')}  "
            f"theta_zero={calibration.get('theta_zero_deg')}°")
        saved = "已保存" if payload.get("saved") else "仅 RAM"
        self.connection_label.setText(f"在线 | revision={self.revision} | {saved}")
        self.config_retry_scheduled = False
        self._set_config_ready(True)

    def on_status(self, status: dict) -> None:
        names = ["直道", "弯道", "S 过渡", "丢线"]
        state = int(status.get("path_state", 3))
        state_name = names[state] if 0 <= state < len(names) else "?"
        self.vision.setText(
            f"详细状态：valid={int(bool(status.get('valid')))} state={state_name} "
            f"quality={status.get('quality')} threshold={status.get('threshold_used')}  "
            f"near/mid/far={status.get('near_x')}/{status.get('middle_x')}/"
            f"{status.get('far_x')}  error={status.get('near_error_px')}/"
            f"{status.get('middle_error_px')}/{status.get('far_error_px')} px  "
            f"heading={float(status.get('heading_error_cdeg', 0)) / 100.0:.2f}° "
            f"bend={status.get('curvature_proxy')} px  raw/ff/final="
            f"{status.get('raw_delta_mmps')}/{status.get('feedforward_delta_mmps')}/"
            f"{status.get('final_delta_mmps')} mm/s")
        self.connection_label.setText(
            f"在线 | revision={self.revision} | API {status.get('_latency_ms', 0):.0f} ms")

    def on_frame(self, jpeg: bytes, meta: dict) -> None:
        host_now = datetime.now()
        interval_ms = ""
        if self.last_frame_host_time:
            interval_ms = f"{(host_now - self.last_frame_host_time).total_seconds() * 1000.0:.3f}"
        self.last_frame_host_time = host_now
        valid = int(bool(meta.get("valid")))
        delta_mmps = int(meta.get("final_delta_mmps", 0))
        device_time_ms = int(meta.get("timestamp_ms", 0))
        path_state = int(meta.get("path_state", 3))
        self.frame_state.setText(
            f"同帧数据：valid={valid}  camera dv={delta_mmps} mm/s "
            f"({delta_mmps / 1000.0:.3f} m/s)  设备时间={device_time_ms} ms  "
            f"主机时间={host_now.strftime('%H:%M:%S.%f')[:-3]}")
        state_names = ["直道", "弯道", "S 过渡", "丢线"]
        state_name = state_names[path_state] if 0 <= path_state < len(state_names) else "?"
        self.vision.setText(
            f"UDP 同帧状态：state={state_name}  valid={valid}  "
            f"final dv={delta_mmps} mm/s。详细 HTTP 状态轮询已暂停。")
        if self.log_writer and self.log_file:
            self.log_writer.writerow([
                host_now.isoformat(timespec="milliseconds"), meta.get("frame_id"),
                device_time_ms, valid, delta_mmps, f"{delta_mmps / 1000.0:.6f}",
                path_state, interval_ms,
            ])
            self.log_file.flush()
        self.last_assembly_ms = float(meta.get("assembly_ms", 0.0))
        image = QImage.fromData(jpeg, "JPG")
        if image.isNull():
            return
        pixmap = QPixmap.fromImage(image).scaled(
            self.image.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.image.setPixmap(pixmap)

    def on_udp_stats(self, stats: dict) -> None:
        self.last_udp_stats = stats
        self.stats.setText(
            f"UDP FPS {stats['fps']:.1f} | 完整帧 {stats['completed']} | "
            f"组帧 {self.last_assembly_ms:.1f} ms | 丢弃 {stats['dropped']} | "
            f"CRC 错误 {stats['crc_errors']} | 包错误 {stats['packet_errors']}")

    def on_error(self, text: str) -> None:
        self.statusBar().showMessage(f"通信提示：{text}", 5000)
        if not self.config_ready:
            self.connection_label.setText("UDP 可独立接收；设备参数 HTTP 未连接")
            if self.api and not self.config_retry_scheduled:
                self.config_retry_scheduled = True
                QTimer.singleShot(3000, self._retry_config)
        if "revision conflict" in text and self.api:
            self.api.get_config()

    def _retry_config(self) -> None:
        self.config_retry_scheduled = False
        if self.api and not self.config_ready:
            self.api.get_config()

    def export_preset(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self, "导出参数预设", "camera_preset.json", "JSON (*.json)")
        if path:
            Path(path).write_text(
                json.dumps(self.collect_config(), ensure_ascii=False, indent=2),
                encoding="utf-8")

    def import_preset(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "导入参数预设", "", "JSON (*.json)")
        if not path:
            return
        try:
            values = json.loads(Path(path).read_text(encoding="utf-8"))
            for key, value in values.items():
                widget = self.controls.get(key)
                if isinstance(widget, QCheckBox):
                    widget.setChecked(bool(value))
                elif isinstance(widget, QComboBox):
                    widget.setCurrentIndex(int(value))
                elif isinstance(widget, QSpinBox):
                    widget.setValue(int(value))
            self.statusBar().showMessage(
                "预设已载入界面，点击临时应用后才发送到设备", 5000)
        except Exception as exc:
            QMessageBox.critical(self, "导入失败", str(exc))

    def closeEvent(self, event) -> None:  # noqa: N802
        self.disconnect_camera()
        event.accept()


def run() -> int:
    app = QApplication.instance() or QApplication([])
    window = CameraHostWindow()
    window.show()
    return app.exec_()
