"""
ESP32 数据采集上位机 - v0.6
功能：
  1. 选串口 / 打开 / 关闭
  2. 开始采集 / 暂停采集 / 继续采集 / 结束采集（状态机：IDLE / RUNNING / PAUSED）
  3. 实时曲线：温度（℃）一条、按键（0/1）一条，显示最近 60 秒（仅"采集中"刷新）
  4. 超温阈值：黄虚线 + 超了标红提示
  5. CSV 落盘：开始采集时选文件，暂停后继续会续写同一个文件，结束关闭文件
  6. 采样周期下发：上位机发 "SET_INTERVAL 500\\n" 给 ESP32，设备回 {"ack":"set_interval",...}
  7. 自动测试：一键跑 N 秒（自动建 CSV + 采集 + 结束），并生成 Markdown 测试报告到 host/reports/

依赖：pyserial、PySide6、pyqtgraph
运行：python mini_monitor.py
注意：运行前先关掉 Arduino IDE 的串口监视器（串口是独占的）
"""
import csv
import datetime as dt
import json
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

# 先让界面库就位，再导 pyqtgraph，避免它自己挑错 Qt 绑定
from PySide6.QtCore import Qt, QThread, QTimer, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

os.environ.setdefault("PYQTGRAPH_QT_LIB", "PySide6")  # pyqtgraph 用 PySide6
import pyqtgraph as pg

import serial
import serial.tools.list_ports

WINDOW_S = 60.0          # 曲线横轴保留最近多少秒
LIMIT_DEFAULT = 30.0     # 超温阈值默认值（℃）


class SerialReader(QThread):
    """后台读串口线程：每读到一行就发信号，不卡界面。"""

    opened = Signal()
    line_received = Signal(str)
    error = Signal(str)

    def __init__(self, port: str, baud: int = 115200, parent=None):
        super().__init__(parent)
        self.port = port
        self.baud = baud
        self._running = True
        self._ser = None
        self._write_lock = threading.Lock()

    def run(self):
        try:
            with serial.Serial(self.port, self.baud, timeout=0.2) as ser:
                self._ser = ser
                self.opened.emit()
                while self._running:
                    raw = ser.readline()
                    if raw:
                        text = raw.decode("utf-8", errors="replace").strip()
                        if text:
                            self.line_received.emit(text)
        except Exception as e:
            self.error.emit(f"{type(e).__name__}: {e}")
        finally:
            self._ser = None

    def send_line(self, text: str) -> bool:
        """上位机 -> 设备：发一行命令（带 \\n 结尾）。线程安全。"""
        ser = self._ser
        if ser is None:
            return False
        try:
            with self._write_lock:
                ser.write((text + "\n").encode("utf-8"))
            return True
        except Exception as e:
            self.error.emit(f"发送失败: {e}")
            return False

    def stop(self):
        self._running = False


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ESP32 采集上位机 v0.8 —— 温湿度/人体多通道 + 双端同步")
        self.resize(1120, 860)
        self.resize(960, 740)
        self.reader = None

        # 采集状态机
        self.state = "IDLE"          # IDLE / RUNNING / PAUSED

        # 曲线缓存
        self.t0_ms = None
        self.t_buf = deque()
        self.temp_buf = deque()
        self.btn_buf = deque()
        self.hum_buf = deque()      # 湿度缓存（未稳定时用 NaN 断点）
        self.pir_buf = deque()      # 人体感应缓存
        self.last_temp = None        # 最近一次温度，用于阈值变化时立即刷新提示

        # CSV 状态
        self.csv_fh = None
        self.csv_writer = None
        self.csv_path = None
        self.csv_rows = 0

        # 本轮采集的所有样本 (ts, temp, btn, raw)，用于生成测试报告
        self.session_rows = []

        # 自动测试状态
        self.auto_active = False
        self.auto_duration_s = 0
        self.auto_interval_ms = 200
        self.auto_end_mono = 0.0
        self.auto_timer = QTimer(self)
        self.auto_timer.setInterval(200)
        self.auto_timer.timeout.connect(self.on_auto_tick)

        # 双向阈值同步：_limit_guard 防止板子回写时再次触发下发造成死循环
        self._limit_guard = False
        self._initial_sync_done = False
        self.limit_debounce = QTimer(self)
        self.limit_debounce.setSingleShot(True)
        self.limit_debounce.setInterval(250)   # 输入/拖动停止 250ms 后再下发，避免打字中间值刷给板子
        self.limit_debounce.timeout.connect(self._send_limit_now)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        # ---------- 第一行：串口 ----------
        bar = QHBoxLayout()
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(240)
        self.refresh_btn = QPushButton("刷新端口")
        self.open_btn = QPushButton("打开串口")
        bar.addWidget(QLabel("串口:"))
        bar.addWidget(self.port_combo)
        bar.addWidget(self.refresh_btn)
        bar.addWidget(self.open_btn)
        bar.addStretch(1)
        root.addLayout(bar)

        # ---------- 第二行：采集控制 + 阈值 ----------
        bar2 = QHBoxLayout()
        self.record_btn = QPushButton("开始采集")
        self.record_btn.setEnabled(False)   # 串口没打开不能开始
        self.finish_btn = QPushButton("结束采集")
        self.finish_btn.setEnabled(False)

        self.limit_spin = QDoubleSpinBox()
        self.limit_spin.setRange(-10.0, 85.0)
        self.limit_spin.setDecimals(1)
        self.limit_spin.setSingleStep(0.5)
        self.limit_spin.setValue(LIMIT_DEFAULT)
        self.limit_spin.setSuffix(" ℃")

        self.alarm_label = QLabel("正常")

        # 采样周期（下发给 ESP32，改它的 loop 采样间隔）
        self.interval_spin = QSpinBox()
        self.interval_spin.setRange(20, 5000)   # 和固件里的限幅一致
        self.interval_spin.setSingleStep(50)
        self.interval_spin.setValue(200)
        self.interval_spin.setSuffix(" ms")
        self.apply_interval_btn = QPushButton("下发")
        self.apply_interval_btn.setEnabled(False)  # 串口没打开不能发

        bar2.addWidget(self.record_btn)
        bar2.addWidget(self.finish_btn)
        bar2.addSpacing(20)
        bar2.addWidget(QLabel("超温阈值:"))
        bar2.addWidget(self.limit_spin)
        bar2.addWidget(self.alarm_label)
        bar2.addStretch(1)
        bar2.addWidget(QLabel("采样周期:"))
        bar2.addWidget(self.interval_spin)
        bar2.addWidget(self.apply_interval_btn)
        root.addLayout(bar2)

        # ---------- 第三行：自动测试 ----------
        bar3 = QHBoxLayout()
        self.auto_spin = QSpinBox()
        self.auto_spin.setRange(5, 3600)
        self.auto_spin.setValue(10)
        self.auto_spin.setSuffix(" s")
        self.auto_btn = QPushButton("自动测试")
        self.auto_btn.setEnabled(False)   # 串口没打开不能跑
        self.auto_label = QLabel("")
        bar3.addWidget(QLabel("自动测试时长:"))
        bar3.addWidget(self.auto_spin)
        bar3.addWidget(self.auto_btn)
        bar3.addWidget(self.auto_label)
        bar3.addStretch(1)
        root.addLayout(bar3)

        # ---------- 第三行：连接状态 + CSV 路径 ----------
        status_row = QHBoxLayout()
        self.status = QLabel("未连接")
        self.path_label = QLabel("未采集")
        status_row.addWidget(self.status)
        status_row.addSpacing(20)
        status_row.addWidget(self.path_label, 1)
        root.addLayout(status_row)

        # ---------- 实时曲线 ----------
        pg.setConfigOptions(antialias=True)
        self.plots = pg.GraphicsLayoutWidget()
        self.plots.setMinimumHeight(300)

        self.temp_plot = self.plots.addPlot(title="温度曲线 (℃)  黄色虚线 = 超温阈值", row=0, col=0)
        self.temp_plot.showGrid(x=True, y=True, alpha=0.3)
        self.temp_plot.setLabel("left", "℃")
        self.temp_plot.setLabel("bottom", "时间 (s)")
        self.temp_plot.setMouseEnabled(x=False, y=True)
        self.temp_curve = self.temp_plot.plot(pen=pg.mkPen("#ff6b6b", width=2))

        # 阈值水平线（黄虚线，可拖）
        self.threshold_line = pg.InfiniteLine(
            pos=LIMIT_DEFAULT,
            angle=0,
            pen=pg.mkPen("#ffd43b", width=1.5, style=Qt.PenStyle.DashLine),
        )
        self.threshold_line.setMovable(True)  # 鼠标拖这条线也行
        self.threshold_line.sigDragged.connect(self.on_line_dragged)
        self.temp_plot.addItem(self.threshold_line)

        self.hum_plot = self.plots.addPlot(title="湿度曲线 (DHT11 %RH)", row=1, col=0)
        self.hum_plot.showGrid(x=True, y=True, alpha=0.3)
        self.hum_plot.setLabel("left", "%RH")
        self.hum_plot.setLabel("bottom", "时间 (s)")
        self.hum_plot.setMouseEnabled(x=False, y=True)
        self.hum_curve = self.hum_plot.plot(pen=pg.mkPen("#4dabf7", width=2))

        self.btn_plot = self.plots.addPlot(title="开关量：按键 btn (蓝) / 人体感应 pir (黄)  0/1", row=2, col=0)
        self.btn_plot.showGrid(x=True, y=True, alpha=0.3)
        self.btn_plot.setLabel("left", "状态")
        self.btn_plot.setLabel("bottom", "时间 (s)")
        self.btn_plot.setYRange(-0.2, 1.2, padding=0)
        self.btn_plot.getAxis("left").setTicks([[(0, "0"), (1, "1")]])
        self.btn_plot.setMouseEnabled(x=False, y=False)
        self.btn_curve = self.btn_plot.plot(pen=pg.mkPen("#4dabf7", width=2), stepMode="right")
        self.pir_curve = self.btn_plot.plot(pen=pg.mkPen("#ffd43b", width=2), stepMode="right")

        root.addWidget(self.plots, 3)

        # ---------- 日志区 ----------
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setFont(QFont("Consolas", 10))
        self.log.setMaximumHeight(170)
        root.addWidget(self.log, 1)

        # ---------- 信号 ----------
        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.open_btn.clicked.connect(self.toggle_serial)
        self.record_btn.clicked.connect(self.on_record_clicked)
        self.finish_btn.clicked.connect(self.on_finish_clicked)
        self.limit_spin.valueChanged.connect(self.on_limit_changed)
        self.apply_interval_btn.clicked.connect(self.on_apply_interval)
        self.auto_btn.clicked.connect(self.on_auto_clicked)

        self.refresh_ports()

    # ================= 串口 =================
    def refresh_ports(self):
        current = self.port_combo.currentData()
        self.port_combo.clear()
        for p in serial.tools.list_ports.comports():
            self.port_combo.addItem(f"{p.device}  -  {p.description}", p.device)
        if self.port_combo.count() == 0:
            self.port_combo.addItem("（没找到串口，插好 USB 后点刷新）", None)
        elif current:
            idx = self.port_combo.findData(current)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)

    def toggle_serial(self):
        if self.reader is not None:
            self.close_serial()
            return

        port = self.port_combo.currentData()
        if not port:
            self.status.setText("没有可用串口")
            return

        self.reader = SerialReader(port)
        self.reader.opened.connect(self.on_opened)
        self.reader.error.connect(self.on_error)
        self.reader.line_received.connect(self.on_line)
        self.reader.start()
        self.open_btn.setEnabled(False)
        self.status.setText(f"正在打开 {port} ...")

    def on_opened(self):
        self.open_btn.setEnabled(True)
        self.open_btn.setText("关闭串口")
        self.port_combo.setEnabled(False)
        self.refresh_btn.setEnabled(False)
        self.status.setText(f"已连接 {self.reader.port} @ {self.reader.baud}")
        self.state = "IDLE"
        self.record_btn.setEnabled(True)
        self.record_btn.setText("开始采集")
        self.finish_btn.setEnabled(False)
        self.apply_interval_btn.setEnabled(True)
        self.auto_btn.setEnabled(True)
        self.reset_plots()
        # 兜底同步：若板子未因打开串口而复位（无 hello），1 秒后主动把当前阈值/周期推给板子
        self._initial_sync_done = False
        QTimer.singleShot(1000, self.sync_initial_to_device)

    def on_error(self, msg: str):
        self.append(f"[串口错误] {msg}")
        self.close_serial()

    def close_serial(self):
        if self.auto_active:  # 自动测试中途关串口：取消本次测试
            self.auto_timer.stop()
            self.auto_active = False
            self.auto_label.setText("")
            self.append("[自动测试] 中途关闭串口，测试取消")
        if self.state != "IDLE":
            self.end_collection("串口关闭，自动结束采集")
        if self.reader is not None:
            self.reader.stop()
            self.reader.wait(1500)
            self.reader = None
        self.open_btn.setEnabled(True)
        self.open_btn.setText("打开串口")
        self.port_combo.setEnabled(True)
        self.refresh_btn.setEnabled(True)
        self.record_btn.setEnabled(False)
        self.record_btn.setText("开始采集")
        self.finish_btn.setEnabled(False)
        self.apply_interval_btn.setEnabled(False)
        self.auto_btn.setEnabled(False)
        self.status.setText("未连接")

    # ================= 采集状态机 =================
    def on_record_clicked(self):
        if self.state == "IDLE":
            self.start_collection()
        elif self.state == "RUNNING":
            self.pause_collection()
        elif self.state == "PAUSED":
            self.resume_collection()

    def start_collection(self, path: str | None = None) -> bool:
        """开始一轮采集。path 为 None 时弹保存框（手动开始）；传了 path 就直接用（自动测试用）。"""
        if path is None:
            data_dir = Path(__file__).resolve().parent / "data"
            data_dir.mkdir(exist_ok=True)
            default_name = data_dir / f"capture_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"

            path, _ = QFileDialog.getSaveFileName(
                self, "CSV 保存到", str(default_name), "CSV 文件 (*.csv)"
            )
            if not path:
                return False

        try:
            f = open(path, "w", newline="", encoding="utf-8")
        except OSError as e:
            self.append(f"[CSV] 打不开文件: {e}")
            return False

        self.csv_fh = f
        self.csv_writer = csv.writer(f)
        self.csv_writer.writerow(["pc_time", "ts_ms", "temp_c", "hum_rh", "pir", "btn", "ntc_raw"])
        self.csv_path = path
        self.csv_rows = 0
        self.session_rows = []   # 清空本轮样本（报告统计用）
        self.reset_plots()

        self.state = "RUNNING"
        self.record_btn.setText("暂停采集")
        self.finish_btn.setEnabled(True)
        self.apply_interval_btn.setEnabled(True)
        self.path_label.setText(f"● 采集中 (0 行): {path}")
        self.append(f"[采集] 开始: {path}")
        return True

    def pause_collection(self):
        self._close_csv()
        self.state = "PAUSED"
        self.record_btn.setText("继续采集")
        self.path_label.setText(f"Ⅱ 已暂停（{self.csv_rows} 行）: {self.csv_path}")
        self.append(f"[采集] 暂停，已写 {self.csv_rows} 行")

    def resume_collection(self):
        if not self.csv_path:
            return
        try:
            f = open(self.csv_path, "a", newline="", encoding="utf-8")
        except OSError as e:
            self.append(f"[CSV] 续写失败: {e}")
            return
        self.csv_fh = f
        self.csv_writer = csv.writer(f)
        self.state = "RUNNING"
        self.record_btn.setText("暂停采集")
        self.path_label.setText(f"● 采集中 ({self.csv_rows} 行): {self.csv_path}")
        self.append("[采集] 继续")

    def on_finish_clicked(self):
        if self.state != "IDLE":
            self.end_collection("结束采集")

    def end_collection(self, reason: str):
        self._close_csv()
        if self.state != "IDLE":
            self.append(f"[采集] {reason}，共 {self.csv_rows} 行: {self.csv_path}")
        self.state = "IDLE"
        self.record_btn.setText("开始采集")
        self.finish_btn.setEnabled(False)
        if self.csv_path:
            self.path_label.setText(f"已结束（{self.csv_rows} 行）: {self.csv_path}")

    def _close_csv(self):
        if self.csv_fh is not None:
            try:
                self.csv_fh.close()
            except OSError:
                pass
            self.csv_fh = None
            self.csv_writer = None

    # ================= 自动测试 =================
    def on_auto_clicked(self):
        if self.reader is None:
            self.append("[自动测试] 串口没打开")
            return
        if self.state != "IDLE":
            self.append("[自动测试] 当前正在采集，先结束再跑自动测试")
            return

        duration = self.auto_spin.value()
        data_dir = Path(__file__).resolve().parent / "data"
        data_dir.mkdir(exist_ok=True)
        csv_path = data_dir / f"auto_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"

        if not self.start_collection(path=str(csv_path)):
            return

        self.auto_active = True
        self.auto_duration_s = duration
        self.auto_interval_ms = self.interval_spin.value()
        self.auto_end_mono = time.monotonic() + duration

        # 自动测试期间锁住会打断流程的按钮
        self.record_btn.setEnabled(False)
        self.finish_btn.setEnabled(False)
        self.apply_interval_btn.setEnabled(False)
        self.auto_btn.setEnabled(False)
        self.open_btn.setEnabled(False)

        self.auto_label.setText(f"● 自动测试中，剩余 {duration} s")
        self.auto_timer.start()
        self.append(f"[自动测试] 开始：时长 {duration} s，采样周期 {self.auto_interval_ms} ms")

    def on_auto_tick(self):
        remaining = self.auto_end_mono - time.monotonic()
        if remaining > 0:
            self.auto_label.setText(f"● 自动测试中，剩余 {remaining:.1f} s")
            return

        # 到点：停定时器 -> 结束采集（关 CSV）-> 生成报告 -> 弹窗
        self.auto_timer.stop()
        self.auto_active = False
        self.auto_label.setText("")
        self.end_collection(f"自动测试结束（{self.auto_duration_s} s）")

        self.record_btn.setEnabled(True)
        self.apply_interval_btn.setEnabled(True)
        self.auto_btn.setEnabled(True)
        self.open_btn.setEnabled(True)

        report_path = self.write_report()
        self.append(f"[自动测试] 报告已生成: {report_path}")
        self.status.setText(f"已连接 {self.reader.port} @ {self.reader.baud}")

        QMessageBox.information(
            self,
            "自动测试完成",
            f"时长 {self.auto_duration_s} s，共 {len(self.session_rows)} 条样本\n"
            f"CSV: {self.csv_path}\n\n报告: {report_path}",
        )

    def write_report(self) -> str:
        """根据本轮 session_rows 生成 Markdown 测试报告，返回报告文件路径。"""
        now = dt.datetime.now()
        reports_dir = Path(__file__).resolve().parent / "reports"
        reports_dir.mkdir(exist_ok=True)
        report_path = reports_dir / f"report_{now:%Y%m%d_%H%M%S}.md"

        rows = self.session_rows
        n = len(rows)
        temps = [r["temp"] for r in rows if isinstance(r.get("temp"), (int, float)) and r["temp"] > -90]
        hums = [r["hum"] for r in rows if isinstance(r.get("hum"), (int, float)) and r["hum"] >= 0]
        ts_list = [r["ts"] for r in rows if isinstance(r.get("ts"), (int, float))]
        diffs = [b - a for a, b in zip(ts_list, ts_list[1:]) if b >= a]
        btn_seq = [r.get("btn") for r in rows]
        presses = sum(1 for a, b in zip(btn_seq, btn_seq[1:]) if a == 0 and b == 1)
        pir_vals = [r["pir"] for r in rows if r.get("pir") is not None]
        pir_trigs = sum(1 for a, b in zip(pir_vals, pir_vals[1:]) if a == 0 and b == 1)
        pir_ratio = (sum(pir_vals) / len(pir_vals) * 100.0) if pir_vals else 0.0
        limit = self.limit_spin.value()
        exceed = sum(1 for t in temps if t > limit)

        target_s = self.auto_duration_s
        interval_ms = self.auto_interval_ms
        expected = max(1, round(target_s * 1000 / interval_ms))
        complete = min(100.0, n / expected * 100.0)
        gap_mean = sum(diffs) / len(diffs) if diffs else 0.0
        gap_max = max(diffs) if diffs else 0
        t_avg = sum(temps) / len(temps) if temps else float("nan")
        t_max = max(temps) if temps else float("nan")
        t_min = min(temps) if temps else float("nan")
        ok = (complete >= 98.0) and (gap_max <= interval_ms * 3)
        verdict = "PASS" if ok else "FAIL"

        lines = [
            "# ESP32 数据采集自动测试报告",
            "",
            f"- 生成时间：{now:%Y-%m-%d %H:%M:%S}",
            f"- 测试时长（目标）：{target_s} s",
            f"- 设定采样周期：{interval_ms} ms",
            f"- 实收样本：{n} 条（应到约 {expected} 条，完整度 {complete:.1f}%）",
            f"- 数据文件：`{self.csv_path}`",
            "",
            "## 温度（NTC）",
            f"- 平均：{t_avg:.1f} ℃",
            f"- 最高：{t_max:.1f} ℃",
            f"- 最低：{t_min:.1f} ℃",
            f"- 超温阈值：{limit:.1f} ℃，超温样本：{exceed} 次",
        ]
        if hums:
            h_avg = sum(hums) / len(hums)
            lines += [
                "",
                "## 湿度（DHT11）",
                f"- 有效湿度样本：{len(hums)}/{n}",
                f"- 平均：{h_avg:.1f} %RH，最高：{max(hums):.0f} %RH，最低：{min(hums):.0f} %RH",
            ]
        if pir_vals:
            lines += [
                "",
                "## 人体感应（SR602）",
                f"- 触发次数：{pir_trigs} 次（0→1 上升沿计数）",
                f"- 检测到人样本占比：{pir_ratio:.1f}%",
            ]
        lines += [
            "",
            "## 按键",
            f"- 按下次数：{presses} 次（0→1 上升沿计数）",
            "",
            "## 采样间隔（按板子 ts 差值）",
            f"- 平均：{gap_mean:.1f} ms，最大：{gap_max} ms",
            "",
            "## 结论",
            f"- 样本完整度：{complete:.1f}%",
            f"- 断流判断：最大间隔 {gap_max} ms {'≤' if gap_max <= interval_ms * 3 else '>'} 3×周期（{interval_ms * 3} ms）",
            f"- 结果：**{verdict}**",
            "",
        ]
        report_path.write_text("\n".join(lines), encoding="utf-8")
        return str(report_path)

    # ================= 阈值 =================
    def on_limit_changed(self, value: float):
        self.threshold_line.setValue(value)
        if self.last_temp is not None:
            self.update_alarm(self.last_temp)
        # 非板子回写（用户改输入框或拖黄线）且串口已打开时，防抖下发给板子
        if not self._limit_guard and self.reader is not None:
            self.limit_debounce.start()

    def _apply_device_limit(self, value):
        """板子上报的新阈值写回上位机（只改显示，不再回发给板子）。"""
        v = float(value)
        self._limit_guard = True
        try:
            self.limit_spin.setValue(v)
            self.threshold_line.setValue(v)
            if self.last_temp is not None:
                self.update_alarm(self.last_temp)
        finally:
            self._limit_guard = False

    def _send_limit_now(self):
        if self.reader is None:
            return
        v = self.limit_spin.value()
        if self.reader.send_line(f"SET_LIMIT {v:.1f}"):
            self.append(f"[阈值同步] 上位机 -> 板子: {v:.1f} ℃")

    def sync_initial_to_device(self):
        """打开串口后与板子对齐一次初始状态：阈值 + 采样周期。"""
        if self.reader is None or self._initial_sync_done:
            return
        self._initial_sync_done = True
        ms = self.interval_spin.value()
        lim = self.limit_spin.value()
        ok1 = self.reader.send_line(f"SET_INTERVAL {ms}")
        ok2 = self.reader.send_line(f"SET_LIMIT {lim:.1f}")
        # 防止上次在板子触屏按过 PAUSE 后，重开 PC 上位机拿不到任何采样数据
        ok3 = self.reader.send_line("STREAM 1")
        if ok1 and ok2 and ok3:
            self.append(f"[初始同步] 已对齐 采样周期 {ms} ms、阈值 {lim:.1f} ℃，并确保串口数据流开启")

    def on_line_dragged(self, *args):
        """鼠标拖动黄虚线时，把新值同步回输入框。"""
        v = round(float(self.threshold_line.value()), 1)
        if abs(v - self.limit_spin.value()) > 1e-6:
            self.limit_spin.setValue(v)  # 触发 on_limit_changed

    def update_alarm(self, temp: float):
        limit = self.limit_spin.value()
        if temp > limit:
            self.alarm_label.setText(f"⚠ 超温: {temp:.1f}℃ > {limit:.1f}℃")
            self.alarm_label.setStyleSheet("color:#ff4d4f; font-weight:bold;")
        else:
            self.alarm_label.setText(f"正常 (≤{limit:.1f}℃)")
            self.alarm_label.setStyleSheet("color:#52c41a;")

    # ================= 采样周期下发 =================
    def on_apply_interval(self):
        if self.reader is None:
            self.append("[命令] 串口没打开，先打开串口")
            return
        ms = self.interval_spin.value()
        if self.reader.send_line(f"SET_INTERVAL {ms}"):
            self.append(f"[命令] 已发送: SET_INTERVAL {ms}")
        else:
            self.append("[命令] 发送失败（串口还没就绪）")

    # ================= 曲线 =================
    def reset_plots(self):
        self.t0_ms = None
        self.t_buf.clear()
        self.temp_buf.clear()
        self.btn_buf.clear()
        self.hum_buf.clear()
        self.pir_buf.clear()
        self.temp_curve.setData([], [])
        self.btn_curve.setData([], [])
        self.hum_curve.setData([], [])
        self.pir_curve.setData([], [])

    def update_plots(self, x: float, temp: float, btn: float, hum=None, pir=None):
        self.t_buf.append(x)
        self.temp_buf.append(temp)
        self.btn_buf.append(btn)
        self.hum_buf.append(float(hum) if hum is not None else float("nan"))
        self.pir_buf.append(float(pir) if pir is not None else float("nan"))

        while self.t_buf and self.t_buf[0] < x - WINDOW_S:
            self.t_buf.popleft()
            self.temp_buf.popleft()
            self.btn_buf.popleft()
            self.hum_buf.popleft()
            self.pir_buf.popleft()

        xs = list(self.t_buf)
        self.temp_curve.setData(xs, list(self.temp_buf))
        self.btn_curve.setData(xs, list(self.btn_buf))
        self.hum_curve.setData(xs, list(self.hum_buf), connect="finite")
        self.pir_curve.setData(xs, list(self.pir_buf), connect="finite")

        x_max = max(10.0, x)
        self.temp_plot.setXRange(max(0.0, x_max - WINDOW_S), x_max, padding=0)
        self.hum_plot.setXRange(max(0.0, x_max - WINDOW_S), x_max, padding=0)
        self.btn_plot.setXRange(max(0.0, x_max - WINDOW_S), x_max, padding=0)

    # ================= 收数据 =================
    def on_line(self, line: str):
        try:
            data = json.loads(line)
        except json.JSONDecodeError:
            self.append(f"[非JSON] {line}")  # 上电日志等，正常现象
            return
        if "hello" in data:
            self.append(f"[设备启动] {line}")
            self.sync_initial_to_device()   # 板子一就绪就把上位机的阈值/周期推下去
            return

        # 设备对命令的应答 / 触摸屏主动上报（不是采样数据，不进曲线/CSV）
        if "ack" in data:
            ack = data.get("ack")
            if ack == "set_interval":
                self.append(f"[设备应答] 采样周期已改为 {data.get('interval_ms')} ms")
            elif ack == "pong":
                self.append("[设备应答] pong")
            elif ack == "set_limit" and "limit_c" in data:
                self._apply_device_limit(data["limit_c"])
                self.append(f"[阈值同步] 板子确认阈值 = {data['limit_c']} ℃")
            elif ack == "touch_limit" and "limit_c" in data:
                self._apply_device_limit(data["limit_c"])
                self.append(f"[双向同步] 板子触屏改阈值 -> 上位机已跟随为 {data['limit_c']} ℃")
            elif ack == "stream":
                on = data.get("on")
                self.append(f"[双向同步] 板子 USB 采样流 {'开启' if on == 1 else '已暂停（点板子 START 恢复）'}")
            else:
                self.append(f"[设备应答] {line}")
            return

        ts = data.get("ts")
        temp = data.get("temp")
        btn = data.get("btn")
        raw = data.get("ntc_raw", "?")

        # 湿度/人体字段兼容：hum=-1 为开机未稳定占位，旧固件无这两个字段时为 None
        hum_val = None
        hv = data.get("hum", None)
        if isinstance(hv, (int, float)) and hv >= 0:
            hum_val = float(hv)
        pir_val = None
        pv = data.get("pir", None)
        if isinstance(pv, (int, float)):
            pir_val = 1 if pv else 0

        # 阈值提示：只要收到温度就判断（暂停/未开始时也提示）
        if temp is not None:
            try:
                self.last_temp = float(temp)
                self.update_alarm(self.last_temp)
            except (TypeError, ValueError):
                pass

        # 只有"采集中"才刷新曲线、写 CSV；暂停/未开始时只打日志
        if self.state == "RUNNING":
            if ts is not None and temp is not None and btn is not None:
                if self.t0_ms is None:
                    self.t0_ms = ts
                x = (ts - self.t0_ms) / 1000.0
                self.update_plots(x, float(temp), float(btn), hum_val, pir_val)
                self.session_rows.append({
                    "ts": ts, "temp": float(temp), "btn": float(btn), "raw": raw,
                    "hum": hum_val, "pir": pir_val,
                })

            if self.csv_fh is not None:
                try:
                    self.csv_writer.writerow([
                        dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
                        ts, temp, ("" if hum_val is None else hum_val), pir_val, btn, raw,
                    ])
                    self.csv_fh.flush()
                    self.csv_rows += 1
                    self.path_label.setText(f"● 采集中 ({self.csv_rows} 行): {self.csv_path}")
                except OSError as e:
                    self.append(f"[CSV] 写入失败: {e}")
                    self.end_collection("写入出错，自动结束")

        hum_txt = f"{hum_val:.0f}%" if hum_val is not None else "--"
        pir_txt = str(pir_val) if pir_val is not None else "-"
        self.append(f"ts={ts}  temp={temp}℃  hum={hum_txt}  pir={pir_txt}  btn={btn}")

    def append(self, text: str):
        hhmmss = time.strftime("%H:%M:%S")
        self.log.appendPlainText(f"[{hhmmss}] {text}")

    def closeEvent(self, event):
        self.close_serial()
        super().closeEvent(event)


def main():
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
