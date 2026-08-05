import sys
import time
import collections
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QCheckBox, QSpinBox, QPushButton, QComboBox,
    QTableWidget, QTableWidgetItem, QHeaderView, QDoubleSpinBox
)
from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtGui import QColor, QKeySequence, QShortcut
import pyqtgraph as pg

from serial_comm import SerialComm
from config import Config

class MainWindow(QMainWindow):
    def __init__(self, config: Config):
        super().__init__()
        self.config = config
        self.setWindowTitle("BDShot Motor Control & RPM Visualizer")
        self.setGeometry(100, 100, 1600, 800)  # Made wider

        self.time_window = self.config.time_window
        self.motor_min = self.config.motor_min
        self.motor_max = self.config.motor_max
        self.default_value = self.config.default_value
        self.arm_value = self.config.arm_value
        self.disarm_value = self.config.disarm_value
        self.poles = self.config.poles

        # New ramp settings
        self.enable_ramp_config = self.config.enable_ramp
        self.ramp_time_full = self.config.ramp_time_full  # seconds for 0->2047

        self.enable_timer = self.config.enable_timer
        self.timer_seconds = self.config.timer_seconds
        self.starting_arm = self.config.starting_arm
        self.quitting_disarm = self.config.quitting_disarm

        # Serial setup
        self.ser = SerialComm(self.config.serial_port, self.config.baud_rate)

        # Data storage for plots (only append when eRPM received)
        self.data = {
            'M1': collections.deque(maxlen=1000),
            'M2': collections.deque(maxlen=1000),
            'M3': collections.deque(maxlen=1000),
            'M4': collections.deque(maxlen=1000)
        }

        # Motor telemetry data
        self.motor_data = [
            {
                "RPM": 0,
                "eRPM": 0,
                "Temperature": 0,
                "Voltage": 0.0,
                "Current": 0,
                "Stress": 0,
                "Status": 0
            } for _ in range(4)
        ]

        self.kiss_data = {
            "Temperature": 0.0,
            "Voltage": 0.0,
            "Current": 0.0,
            "Consumption": 0.0
        }

        self.last_recv_time = time.time()
        self.freq = 0.0

        self.current_throttle = 0
        self.target_throttle = 0

        self.timer_start = None
        self.timer_duration = 0

        # GUI layout
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout()
        central_widget.setLayout(main_layout)

        # Left: Plot and controls
        left_layout = QVBoxLayout()
        main_layout.addLayout(left_layout, 2)

        # Plot widget
        self.plot_widget = pg.PlotWidget()
        self.plot_widget.setBackground('k')
        self.plot_widget.showGrid(x=True, y=True, alpha=0.3)
        self.plot_widget.setLabel('left', 'Value')
        self.plot_widget.setLabel('bottom', 'Time (s)')
        left_layout.addWidget(self.plot_widget)

        # Plot lines
        self.lines = {
            'M1': self.plot_widget.plot(pen=pg.mkPen('b', width=2)),
            'M2': self.plot_widget.plot(pen=pg.mkPen('g', width=2)),
            'M3': self.plot_widget.plot(pen=pg.mkPen('#FFA500', width=2)),
            'M4': self.plot_widget.plot(pen=pg.mkPen('r', width=2))
        }

        # Controls
        controls_layout = QHBoxLayout()
        left_layout.addLayout(controls_layout)

        # Motor checkboxes
        self.checkboxes = {}
        for motor, color in [('M1', 'blue'), ('M2', 'green'), ('M3', 'orange'), ('M4', 'red')]:
            cb = QCheckBox(motor)
            cb.setChecked(True)
            cb.setStyleSheet(f"color: {color};")
            cb.toggled.connect(self.update_plot)
            self.checkboxes[motor] = cb
            controls_layout.addWidget(cb)

        # Plot mode
        self.plot_mode = QComboBox()
        self.plot_mode.addItems(['RPM', 'eRPM'])
        self.plot_mode.currentTextChanged.connect(self.update_plot)
        controls_layout.addWidget(QLabel("Plot Mode:"))
        controls_layout.addWidget(self.plot_mode)

        # Time window
        self.time_spin = QSpinBox()
        self.time_spin.setRange(1, 60)
        self.time_spin.setValue(self.time_window)
        self.time_spin.valueChanged.connect(self.update_time_window)
        controls_layout.addWidget(QLabel("Time Window (s):"))
        controls_layout.addWidget(self.time_spin)

        # Reset button
        reset_btn = QPushButton("Reset View")
        reset_btn.clicked.connect(self.reset_plot)
        controls_layout.addWidget(reset_btn)

        # Right panel
        right_layout = QVBoxLayout()
        main_layout.addLayout(right_layout, 1)

        # Live values table
        self.table = QTableWidget(4, 8)
        self.table.setHorizontalHeaderLabels(['Motor', 'RPM', 'eRPM', 'Temperature', 'Voltage', 'Current', 'Stress', 'Status'])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.verticalHeader().setVisible(False)
        for i, motor in enumerate(['M1', 'M2', 'M3', 'M4']):
            self.table.setItem(i, 0, QTableWidgetItem(motor))
        right_layout.addWidget(QLabel("Live Values:"))
        right_layout.addWidget(self.table)

        # KISS telemetry table
        right_layout.addWidget(QLabel("KISS Telemetry:"))
        self.kiss_table = QTableWidget(1, 4)
        self.kiss_table.setHorizontalHeaderLabels(['Temperature C', 'Voltage V', 'Current A', 'Consumption mAh'])
        self.kiss_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.kiss_table.verticalHeader().setVisible(False)
        right_layout.addWidget(self.kiss_table)

        self.freq_label = QLabel("Frequency: 0.0 Hz")
        right_layout.addWidget(self.freq_label)

        self.current_label = QLabel("Current Command: 0")
        right_layout.addWidget(self.current_label)

        # Ramp control
        right_layout.addWidget(QLabel("Ramp Control:"))
        ramp_hbox = QHBoxLayout()
        self.ramp_checkbox = QCheckBox("Enable Ramp")
        self.ramp_checkbox.setChecked(self.enable_ramp_config)
        ramp_hbox.addWidget(self.ramp_checkbox)
        ramp_hbox.addWidget(QLabel("Full Range Time (s):"))
        self.ramp_time_spin = QDoubleSpinBox()
        self.ramp_time_spin.setRange(0.1, 10.0)
        self.ramp_time_spin.setSingleStep(0.1)
        self.ramp_time_spin.setValue(self.ramp_time_full)
        ramp_hbox.addWidget(self.ramp_time_spin)
        right_layout.addLayout(ramp_hbox)

        # Timer controls
        right_layout.addWidget(QLabel("Timer:"))
        timer_hbox = QHBoxLayout()
        self.timer_checkbox = QCheckBox("Enable")
        self.timer_checkbox.setChecked(self.enable_timer)
        timer_hbox.addWidget(self.timer_checkbox)
        timer_hbox.addWidget(QLabel("Duration (s):"))
        self.timer_spin = QSpinBox()
        self.timer_spin.setRange(1, 60)
        self.timer_spin.setValue(self.timer_seconds)
        timer_hbox.addWidget(self.timer_spin)
        right_layout.addLayout(timer_hbox)
        self.timer_label = QLabel("Time Left: N/A")
        right_layout.addWidget(self.timer_label)

        # ARM/DISARM
        buttons_hbox = QHBoxLayout()
        self.arm_btn = QPushButton("ARM")
        self.arm_btn.setFixedHeight(50)
        self.arm_btn.setStyleSheet("font-size: 20px; background-color: #006400; color: white;")
        self.arm_btn.clicked.connect(self.arm_motors)
        buttons_hbox.addWidget(self.arm_btn)
        self.disarm_btn = QPushButton("DISARM")
        self.disarm_btn.setFixedHeight(50)
        self.disarm_btn.setStyleSheet("font-size: 20px; background-color: #8B0000; color: white;")
        self.disarm_btn.clicked.connect(self.disarm_motors)
        buttons_hbox.addWidget(self.disarm_btn)
        right_layout.addLayout(buttons_hbox)

        # Send value
        right_layout.addWidget(QLabel(f"Send Value ({self.motor_min}-{self.motor_max}):"))
        self.value_spin = QSpinBox()
        self.value_spin.setRange(self.motor_min, self.motor_max)
        self.value_spin.setValue(self.default_value)
        right_layout.addWidget(self.value_spin)

        send_btn = QPushButton("Send")
        send_btn.clicked.connect(self.send_value)
        right_layout.addWidget(send_btn)

        # Connect Enter key to send_value
        self.value_spin.returnPressed.connect(self.send_value)

        # Big spin buttons
        spin_hbox = QHBoxLayout()
        down_btn = QPushButton("-")
        down_btn.setFixedWidth(50)
        down_btn.clicked.connect(self.decrement_value)
        spin_hbox.addWidget(down_btn)
        spin_btn = QPushButton("Spin")
        spin_btn.setFixedHeight(80)
        spin_btn.setStyleSheet("font-size: 24px; background-color: #006400; color: white;")
        spin_btn.clicked.connect(self.spin_value)
        spin_hbox.addWidget(spin_btn, stretch=1)
        up_btn = QPushButton("+")
        up_btn.setFixedWidth(50)
        up_btn.clicked.connect(self.increment_value)
        spin_hbox.addWidget(up_btn)
        right_layout.addLayout(spin_hbox)

        # Keyboard shortcuts
        QShortcut(QKeySequence("-"), self, self.decrement_value)
        QShortcut(QKeySequence("="), self, self.increment_value)
        QShortcut(QKeySequence("+"), self, self.increment_value)
        QShortcut(QKeySequence(Qt.Key.Key_Space), self, self.arm_motors)

        # Update timer - 1ms interval for ~1000Hz
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_loop)
        self.timer.start(1)

        # Dark theme
        self.setStyleSheet("""
            QMainWindow, QWidget { background-color: #2b2b2b; color: #ffffff; }
            QCheckBox { color: #ffffff; }
            QComboBox, QSpinBox, QDoubleSpinBox { background-color: #3c3c3c; border: 1px solid #555555; color: #ffffff; }
            QTableWidget { background-color: #3c3c3c; gridline-color: #555555; color: #ffffff; }
            QHeaderView::section { background-color: #3c3c3c; border: 1px solid #555555; color: #ffffff; }
            QPushButton { background-color: #4a4a4a; border: 1px solid #555555; color: #ffffff; }
            QPushButton:hover { background-color: #5a5a5a; }
            QLabel { color: #ffffff; }
        """)

        # Initial arm/disarm
        initial_value = self.arm_value if self.starting_arm else self.disarm_value
        print(f"Initial {'arming' if self.starting_arm else 'disarming'}: Sending {initial_value} for 5 seconds...")
        start_time = time.time()
        while time.time() - start_time < 5:
            self.ser.send_motors(initial_value, initial_value, initial_value, initial_value)
            self.ser.recv_feedback()
            time.sleep(0.1)
        self.current_throttle = initial_value
        self.target_throttle = initial_value
        self.update_current_label()

    def update_time_window(self, value):
        self.time_window = value
        self.update_plot()

    def update_plot(self):
        mode = self.plot_mode.currentText()
        self.plot_widget.setLabel('left', mode)

        now = time.time()
        min_time = now - self.time_window

        all_values = []
        for motor in ['M1', 'M2', 'M3', 'M4']:
            data_list = list(self.data[motor])
            times = [t for t, v in data_list if t >= min_time]
            values = [v[mode] for t, v in data_list if t >= min_time]
            if self.checkboxes[motor].isChecked():
                self.lines[motor].setData(times, values)
                all_values.extend(values)
            else:
                self.lines[motor].setData([], [])

        if all_values:
            v_min, v_max = min(all_values), max(all_values)
            margin = (v_max - v_min) * 0.05
            self.plot_widget.setYRange(v_min - margin, v_max + margin)
            self.plot_widget.setXRange(min_time, now)

    def reset_plot(self):
        self.plot_widget.enableAutoRange()

    def arm_motors(self):
        self.target_throttle = self.arm_value
        self.timer_start = None
        self.update_current_label()

    def disarm_motors(self):
        self.target_throttle = self.disarm_value
        self.timer_start = None
        self.update_current_label()

    def send_value(self):
        value = self.value_spin.value()
        self.target_throttle = value
        if self.timer_checkbox.isChecked() and value >= 48:
            self.timer_start = time.time()
            self.timer_duration = self.timer_spin.value()
        else:
            self.timer_start = None
        self.update_current_label()

    def spin_value(self):
        value = self.value_spin.value()
        send_val = 0 if value < 48 else value
        self.target_throttle = send_val
        if self.timer_checkbox.isChecked() and send_val >= 48:
            self.timer_start = time.time()
            self.timer_duration = self.timer_spin.value()
        else:
            self.timer_start = None
        self.update_current_label()

    def increment_value(self):
        self.value_spin.stepUp()
        self.spin_value()

    def decrement_value(self):
        self.value_spin.stepDown()
        self.spin_value()

    def update_current_label(self):
        self.current_label.setText(f"Current Command: {self.current_throttle}")

    def update_loop(self):
        # Timer logic
        if self.timer_start is not None:
            elapsed = time.time() - self.timer_start
            time_left = self.timer_duration - elapsed
            if time_left > 0:
                self.timer_label.setText(f"Time Left: {time_left:.1f} s")
            else:
                self.timer_label.setText("Time Left: 0.0 s")
                self.target_throttle = 0
                self.timer_start = None
        else:
            self.timer_label.setText("Time Left: N/A")

        # Ramp logic
        enable_ramp = self.ramp_checkbox.isChecked()
        ramp_time = self.ramp_time_spin.value()  # Use live spinbox value
        if enable_ramp and ramp_time > 0:
            max_step = (self.motor_max - self.motor_min) / (ramp_time * 10)  # 10 updates per second
            if self.current_throttle < self.target_throttle:
                self.current_throttle = min(self.current_throttle + max_step, self.target_throttle)
            elif self.current_throttle > self.target_throttle:
                self.current_throttle = max(self.current_throttle - max_step, self.target_throttle)
        else:
            self.current_throttle = self.target_throttle

        self.update_current_label()

        send_val = int(self.current_throttle)
        self.ser.send_motors(send_val, send_val, send_val, send_val)

        feedback = self.ser.recv_feedback()
        if feedback[0]:
            now = time.time()
            dt = now - self.last_recv_time
            if dt > 0:
                self.freq = 1 / dt
            self.last_recv_time = now
            self.freq_label.setText(f"Frequency: {self.freq:.2f} Hz")

            # NEW: Log if frequency drops significantly (for debugging)
            if self.freq < 800:  # Arbitrary threshold; adjust based on testing
                print(f"Warning: Low freq {self.freq:.2f} Hz - possible serial overload")

            motors, kiss, edt = feedback
            if kiss:
                ktemp, kvolt, kcurr, kcons = kiss
                self.kiss_data["Temperature"] = ktemp
                self.kiss_data["Voltage"] = kvolt
                self.kiss_data["Current"] = kcurr
                self.kiss_data["Consumption"] = kcons

            # Per-motor EDT fields now arrive latched in every packet. They used
            # to be decoded only when parse_telemetry() happened to be handed an
            # extended frame, which is well under 1% of packets - so these
            # columns sat at 0 no matter how long you watched.
            if edt:
                for i, fields in enumerate(edt):
                    self.motor_data[i].update(fields)

            for i, fm in enumerate(motors):
                result = SerialComm.parse_telemetry(fm, self.poles)
                md = self.motor_data[i]
                if result[0] == "eRPM":
                    erpm = result[1]
                    rpm = result[2]
                    md["eRPM"] = erpm
                    md["RPM"] = rpm
                    self.data[f'M{i+1}'].append((now, {'eRPM': erpm, 'RPM': rpm}))
                else:
                    md[result[0]] = result[1]

            # Update table
            for i in range(4):
                md = self.motor_data[i]
                self.table.setItem(i, 1, QTableWidgetItem(str(md['RPM'])))
                self.table.setItem(i, 2, QTableWidgetItem(str(md['eRPM'])))
                self.table.setItem(i, 3, QTableWidgetItem(str(md['Temperature'])))
                self.table.setItem(i, 4, QTableWidgetItem(str(md['Voltage'])))
                self.table.setItem(i, 5, QTableWidgetItem(str(md['Current'])))
                self.table.setItem(i, 6, QTableWidgetItem(str(md['Stress'])))
                self.table.setItem(i, 7, QTableWidgetItem(str(md['Status'])))

            # Update KISS table
            kd = self.kiss_data
            self.kiss_table.setItem(0, 0, QTableWidgetItem(f"{kd['Temperature']:.0f}"))
            self.kiss_table.setItem(0, 1, QTableWidgetItem(f"{kd['Voltage']:.1f}"))
            self.kiss_table.setItem(0, 2, QTableWidgetItem(f"{kd['Current']:.1f}"))
            self.kiss_table.setItem(0, 3, QTableWidgetItem(f"{kd['Consumption']:.0f}"))

            self.update_plot()

    def closeEvent(self, event):
        print("Failsafe: Sending five times before exit...")
        failsafe_val = self.disarm_value if self.quitting_disarm else self.arm_value
        for _ in range(5):
            self.ser.send_motors(failsafe_val, failsafe_val, failsafe_val, failsafe_val)
            time.sleep(0.1)
        self.ser.close()
        event.accept()

def run_gui(config: Config):
    app = QApplication(sys.argv)
    window = MainWindow(config)
    window.show()
    sys.exit(app.exec())