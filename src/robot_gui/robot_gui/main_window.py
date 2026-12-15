"""Main window for the vertical match GUI."""

from __future__ import annotations

from dataclasses import dataclass

from PySide6.QtCore import QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from robot_gui.ros_interface import RobotGuiRosInterface


@dataclass
class LocalState:
    """Local-only controls not yet wired to robot backend endpoints."""

    team_color: str = 'Blue'
    strategy: str = 'Balanced'
    match_ready: bool = False
    latch_armed: bool = False
    latch_status: str = 'Idle'


class MainWindow(QMainWindow):
    """Portrait-oriented match control GUI."""

    def __init__(self, ros: RobotGuiRosInterface, target_width: int = 480, target_height: int = 800):
        super().__init__()
        self.ros = ros
        self.local = LocalState()
        self.target_width = max(320, target_width)
        self.target_height = max(480, target_height)
        self.compact_mode = self.target_width <= 480 or self.target_height <= 800

        self._build_ui()
        self._apply_styles()

        self.poll_timer = QTimer(self)
        self.poll_timer.timeout.connect(self.refresh_from_ros)
        self.poll_timer.start(max(50, self.ros.poll_interval_ms))

    def _build_ui(self):
        self.setWindowTitle('Holonomic Match Control')

        root = QWidget(self)
        self.setCentralWidget(root)
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(0, 0, 0, 0)

        self.pages = QTabWidget(self)
        self.pages.setTabPosition(QTabWidget.North)
        root_layout.addWidget(self.pages)

        controls_page = QWidget(self)
        diagnostics_page = QWidget(self)
        self.pages.addTab(controls_page, 'Controls')
        self.pages.addTab(diagnostics_page, 'Diagnostics')

        margin = 10 if self.compact_mode else 18
        spacing = 8 if self.compact_mode else 12
        controls_page_layout = QVBoxLayout(controls_page)
        controls_page_layout.setContentsMargins(margin, margin, margin, margin)
        controls_page_layout.setSpacing(spacing)

        diagnostics_layout = QVBoxLayout(diagnostics_page)
        diagnostics_layout.setContentsMargins(margin, margin, margin, margin)
        diagnostics_layout.setSpacing(spacing)

        self.header_time = QLabel('00:00')
        self.header_time.setObjectName('TimeValue')
        self.header_phase = QLabel('PHASE: SETUP')
        self.header_score = QLabel('SCORE: 0')

        header_box = QGroupBox('Match')
        header_layout = QHBoxLayout(header_box)
        header_layout.setContentsMargins(10, 14, 10, 10)
        header_layout.setSpacing(8 if self.compact_mode else 12)
        header_layout.addWidget(self.header_time, 2)
        header_layout.addWidget(self.header_phase, 1)
        header_layout.addWidget(self.header_score, 1)
        controls_page_layout.addWidget(header_box)

        self.safety_value = QLabel('UNKNOWN')
        self.safety_value.setObjectName('SafetyValue')
        safety_box = QGroupBox('Safety State (hardware authoritative)')
        safety_layout = QVBoxLayout(safety_box)
        safety_layout.setContentsMargins(10, 14, 10, 10)
        safety_layout.addWidget(self.safety_value)
        controls_page_layout.addWidget(safety_box)

        setup_box = QGroupBox('Pre-Match Setup (local app state)')
        setup_layout = QGridLayout(setup_box)
        setup_layout.setHorizontalSpacing(8 if self.compact_mode else 12)
        setup_layout.setVerticalSpacing(6 if self.compact_mode else 10)

        self.team_blue_button = QPushButton('Blue')
        self.team_blue_button.setCheckable(True)
        self.team_blue_button.clicked.connect(lambda: self._set_team('Blue'))

        self.team_yellow_button = QPushButton('Yellow')
        self.team_yellow_button.setCheckable(True)
        self.team_yellow_button.clicked.connect(lambda: self._set_team('Yellow'))

        self.strategy_combo = QComboBox()
        self.strategy_combo.addItems(['Aggressive', 'Balanced', 'Defensive'])
        self.strategy_combo.currentTextChanged.connect(self._set_strategy)

        self.ready_button = QPushButton('Match Ready: OFF')
        self.ready_button.clicked.connect(self._toggle_ready)

        self.reset_ui_button = QPushButton('Reset UI State')
        self.reset_ui_button.clicked.connect(self._reset_local_state)

        self.reset_pose_button = QPushButton('Reset Position')
        self.reset_pose_button.clicked.connect(lambda: self.ros.call_named_service('reset_pose'))

        self.reset_odom_button = QPushButton('Reset Odometry')
        self.reset_odom_button.clicked.connect(self.ros.reset_odom)

        self.latch_state_label = QLabel('Latch: Idle')

        self.check_button = QPushButton('Check Actuators')
        self.check_button.clicked.connect(self._run_actuator_check)
        self.check_status_label = QLabel('Actuators: not checked')
        self.check_status_label.setWordWrap(True)

        setup_layout.addWidget(QLabel('Team'), 0, 0)
        team_button_row = QWidget(self)
        team_button_layout = QHBoxLayout(team_button_row)
        team_button_layout.setContentsMargins(0, 0, 0, 0)
        team_button_layout.setSpacing(8 if self.compact_mode else 10)
        team_button_layout.addWidget(self.team_blue_button)
        team_button_layout.addWidget(self.team_yellow_button)
        setup_layout.addWidget(team_button_row, 0, 1)
        setup_layout.addWidget(QLabel('Strategy'), 1, 0)
        setup_layout.addWidget(self.strategy_combo, 1, 1)
        setup_layout.addWidget(self.ready_button, 2, 0, 1, 2)
        setup_layout.addWidget(self.reset_ui_button, 3, 0, 1, 2)
        setup_layout.addWidget(self.reset_pose_button, 4, 0, 1, 2)
        setup_layout.addWidget(self.reset_odom_button, 5, 0, 1, 2)
        setup_layout.addWidget(self.latch_state_label, 6, 0, 1, 2)
        setup_layout.addWidget(self.check_button, 7, 0, 1, 2)
        setup_layout.addWidget(self.check_status_label, 8, 0, 1, 2)
        controls_page_layout.addWidget(setup_box)

        self._apply_team_selection_state()

        controls_box = QGroupBox('Match Controls')
        match_controls_layout = QGridLayout(controls_box)
        match_controls_layout.setHorizontalSpacing(8 if self.compact_mode else 12)
        match_controls_layout.setVerticalSpacing(6 if self.compact_mode else 10)

        self.start_btn = QPushButton('Start Match')
        self.stop_btn = QPushButton('Stop Match')

        self.start_btn.clicked.connect(self._force_start_match)
        self.stop_btn.clicked.connect(self._confirm_stop_match)

        match_controls_layout.addWidget(self.start_btn, 0, 0)
        match_controls_layout.addWidget(self.stop_btn, 0, 1)
        controls_page_layout.addWidget(controls_box)

        diag_box = QGroupBox('Diagnostics')
        diag_layout = QGridLayout(diag_box)
        diag_layout.setHorizontalSpacing(8 if self.compact_mode else 12)
        diag_layout.setVerticalSpacing(6 if self.compact_mode else 10)

        self.match_active_value = QLabel('False')
        self.strategy_value = QLabel('-')
        self.recorder_value = QLabel('-')
        self.last_action_value = QLabel('-')
        self.servo_value = QLabel('No data')
        self.pump_value = QLabel('No data')

        diag_layout.addWidget(QLabel('Match Active'), 0, 0)
        diag_layout.addWidget(self.match_active_value, 0, 1)
        diag_layout.addWidget(QLabel('Strategy'), 1, 0)
        diag_layout.addWidget(self.strategy_value, 1, 1)
        diag_layout.addWidget(QLabel('Recording'), 2, 0)
        diag_layout.addWidget(self.recorder_value, 2, 1)
        diag_layout.addWidget(QLabel('Last Action'), 3, 0)
        diag_layout.addWidget(self.last_action_value, 3, 1)
        diag_layout.addWidget(QLabel('Servo State'), 4, 0)
        diag_layout.addWidget(self.servo_value, 4, 1)
        diag_layout.addWidget(QLabel('Pump State'), 5, 0)
        diag_layout.addWidget(self.pump_value, 5, 1)
        diagnostics_layout.addWidget(diag_box)

        check_box = QGroupBox('Actuators')
        check_layout = QVBoxLayout(check_box)
        check_layout.setContentsMargins(10, 14, 10, 10)
        self.diag_check_button = QPushButton('Check Actuators')
        self.diag_check_button.clicked.connect(self._run_actuator_check)
        self.check_summary_label = QLabel('Not run')
        self.check_summary_label.setWordWrap(True)
        self.check_lines_label = QLabel('')
        self.check_lines_label.setObjectName('CheckLines')
        self.check_lines_label.setWordWrap(True)
        check_layout.addWidget(self.diag_check_button)
        check_layout.addWidget(self.check_summary_label)
        check_layout.addWidget(self.check_lines_label)
        diagnostics_layout.addWidget(check_box)

        footer_frame = QFrame()
        footer_layout = QHBoxLayout(footer_frame)
        footer_layout.setContentsMargins(8, 8, 8, 8)
        footer_layout.setSpacing(8)
        self.feedback_label = QLabel('Ready')
        self.feedback_label.setWordWrap(True)
        footer_layout.addWidget(self.feedback_label, 1)
        controls_page_layout.addWidget(footer_frame)

        diagnostics_footer = QFrame()
        diagnostics_footer_layout = QVBoxLayout(diagnostics_footer)
        diagnostics_footer_layout.setContentsMargins(8, 8, 8, 8)
        diagnostics_footer_layout.setSpacing(6)
        self.diagnostics_feedback_label = QLabel('Ready')
        self.diagnostics_feedback_label.setWordWrap(True)
        diagnostics_footer_layout.addWidget(self.diagnostics_feedback_label)
        diagnostics_layout.addWidget(diagnostics_footer)

    def _apply_styles(self):
        base_font_size = 16 if self.compact_mode else 20
        label_font_size = 17 if self.compact_mode else 21
        time_font_size = 32 if self.compact_mode else 42
        safety_font_size = 20 if self.compact_mode else 28
        button_min_height = 46 if self.compact_mode else 58
        combo_min_height = 40 if self.compact_mode else 48
        border_radius = 8 if self.compact_mode else 10

        self.setStyleSheet(
            f"""
            QWidget {{
                background-color: #f5f4ef;
                color: #132335;
                font-size: {base_font_size}px;
            }}
            QGroupBox {{
                border: 2px solid #d3c9b7;
                border-radius: {border_radius}px;
                margin-top: 10px;
                padding-top: 14px;
                font-weight: 600;
                background-color: #fffdf8;
            }}
            QLabel {{
                font-size: {label_font_size}px;
            }}
            QLabel#TimeValue {{
                font-size: {time_font_size}px;
                font-weight: 700;
            }}
            QLabel#CheckLines {{
                font-family: "DejaVu Sans Mono";
                font-size: {max(12, label_font_size - 4)}px;
            }}
            QLabel#SafetyValue {{
                font-size: {safety_font_size}px;
                font-weight: 700;
            }}
            QPushButton {{
                min-height: {button_min_height}px;
                border-radius: {border_radius}px;
                border: 2px solid #af9b7a;
                background-color: #f0e3cd;
                font-size: {label_font_size}px;
                font-weight: 600;
            }}
            QPushButton:pressed {{
                background-color: #e4cfac;
            }}
            QPushButton:checked {{
                background-color: #d6e9ff;
                border-color: #6b8fb6;
            }}
            QComboBox {{
                min-height: {combo_min_height}px;
                border: 2px solid #af9b7a;
                border-radius: {border_radius}px;
                padding-left: 8px;
                background-color: #fffaf0;
            }}
            QTabWidget::pane {{
                border: 0;
                top: -1px;
            }}
            QTabBar::tab {{
                background: #efe4d0;
                border: 2px solid #d3c9b7;
                border-bottom: 0;
                padding: 8px 14px;
                margin-right: 4px;
                min-width: 120px;
                font-weight: 600;
            }}
            QTabBar::tab:selected {{
                background: #fffdf8;
                color: #132335;
            }}
            """
        )
        self.setFont(QFont('DejaVu Sans', 11 if self.compact_mode else 14))

    def _set_team(self, value: str):
        self.local.team_color = value
        self._apply_team_selection_state()
        self.ros.set_game_team_color(value)
        self.feedback_label.setText(f'Team set to {value}.')

    def _apply_team_selection_state(self):
        is_blue = self.local.team_color == 'Blue'
        self.team_blue_button.setChecked(is_blue)
        self.team_yellow_button.setChecked(not is_blue)

    def _set_strategy(self, value: str):
        self.local.strategy = value
        self.feedback_label.setText(f'Strategy set to {value}.')

    def _toggle_ready(self):
        # Block enabling Match Ready when the system is not safe
        if not self.local.match_ready:
            snap = self.ros.snapshot()
            if snap.safety_state != 'SAFE_ON':
                self.feedback_label.setText(
                    f'Cannot arm Match Ready: system is not safe ({snap.safety_state}).'
                )
                return
            if snap.actuator_check_running:
                self.feedback_label.setText('Cannot arm Match Ready: actuator check running.')
                return
            if snap.actuator_check_ok is False:
                self.feedback_label.setText(
                    'Cannot arm Match Ready: last actuator check failed '
                    f'({snap.actuator_check_summary}). Fix it and check again.'
                )
                return
        self.local.match_ready = not self.local.match_ready
        if self.local.match_ready:
            self.local.latch_armed = True
            self.local.latch_status = 'Armed (waiting latch removal)'
            self.ready_button.setText('Match Ready: ON')
            future = self.ros.set_game_team_color(self.local.team_color)

            def _after_team_color_set(fut):
                try:
                    result = fut.result()
                except Exception as error:
                    self.feedback_label.setText(f'Failed to set team color: {error}')
                    self.local.match_ready = False
                    self.ready_button.setText('Match Ready: OFF')
                    return

                if not result:
                    self.feedback_label.setText('Failed to set team color: no response')
                    self.local.match_ready = False
                    self.ready_button.setText('Match Ready: OFF')
                    return

                results = result.results if hasattr(result, 'results') else result
                first = results[0]
                if not first.successful:
                    reason = str(first.reason) if getattr(first, 'reason', '') else 'unknown reason'
                    self.feedback_label.setText(f'Failed to set team color: {reason}')
                    self.local.match_ready = False
                    self.ready_button.setText('Match Ready: OFF')
                    return

                self.ros.publish_match_ready(True)
                self.ros.call_named_service('reset_pose')
                self.feedback_label.setText('Ready armed: pose reset from game_state config; latch/manual start can begin match.')

            if future is None:
                self.feedback_label.setText('Failed to set team color: service unavailable')
                self.local.match_ready = False
                self.ready_button.setText('Match Ready: OFF')
            else:
                future.add_done_callback(_after_team_color_set)
        else:
            self.local.latch_armed = False
            self.local.latch_status = 'Idle'
            self.ready_button.setText('Match Ready: OFF')
            self.ros.publish_match_ready(False)
            self.feedback_label.setText('Ready disarmed: latch removal ignored.')
        self._refresh_local_labels()

    def on_latch_removed_event(self):
        """Future GPIO hook: only start match when ready latch is armed."""
        if not self.local.match_ready:
            self.local.latch_status = 'Latch removed while not ready (ignored)'
            self.ros._set_feedback('Latch removal ignored because Match Ready is OFF.')
            self._refresh_local_labels()
            return

        self._dispatch_match_start('Latch removed -> starting match', 'Latch removed while armed: sending match start.')

    def _force_start_match(self):
        if not self.local.match_ready:
            self.local.latch_status = 'Manual start blocked (ready required)'
            self.ros._set_feedback('Turn Match Ready ON before forcing match start.')
            self._refresh_local_labels()
            return

        self._dispatch_match_start('Manual override -> starting match', 'Manual start override: sending match start without latch.')

    def _dispatch_match_start(self, latch_status: str, feedback: str):
        self.local.match_ready = False
        self.ros.publish_match_ready(False)
        self.local.latch_armed = False
        self.local.latch_status = latch_status
        self.ready_button.setText('Match Ready: OFF')
        self.ros._set_feedback(feedback)
        self._refresh_local_labels()
        self.ros.call_named_service('start_match')

    def _reset_local_state(self):
        self.local = LocalState()
        self.ros.publish_match_ready(False)
        self._apply_team_selection_state()
        self.strategy_combo.setCurrentText(self.local.strategy)
        self.ready_button.setText('Match Ready: OFF')
        self.feedback_label.setText('Local UI state reset.')
        self._refresh_local_labels()

    def _confirm_stop_match(self):
        answer = QMessageBox.question(
            self,
            'Confirm Stop',
            'Stop the current match?',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer == QMessageBox.Yes:
            self.ros.call_named_service('stop_match')

    def _run_actuator_check(self):
        snap = self.ros.snapshot()
        if snap.match_active or snap.phase not in ('SETUP', 'FINISHED'):
            self.feedback_label.setText(f'Check actuators refused: match running ({snap.phase}).')
            return
        if self.local.match_ready:
            self.feedback_label.setText('Check actuators refused: disarm Match Ready first.')
            return
        self.ros.run_actuator_check()

    def _refresh_local_labels(self):
        self.latch_state_label.setText(f'Latch: {self.local.latch_status}')

    def refresh_from_ros(self):
        snap = self.ros.snapshot()

        remaining = max(0.0, snap.time_remaining)
        mins = int(remaining) // 60
        secs = int(remaining) % 60
        self.header_time.setText(f'{mins:02d}:{secs:02d}')

        self.header_phase.setText(f'PHASE: {snap.phase}')
        self.header_score.setText(f'SCORE: {snap.score}')

        self.safety_value.setText(snap.safety_state)
        if 'SAFE_ON' in snap.safety_state:
            self.safety_value.setStyleSheet('color: #1f7a2a; font-weight: 700;')
        elif 'SAFE_OFF' in snap.safety_state:
            self.safety_value.setStyleSheet('color: #a10f0f; font-weight: 700;')
        else:
            self.safety_value.setStyleSheet('color: #8a6a00; font-weight: 700;')

        self.match_active_value.setText(str(snap.match_active))
        if snap.match_ready != self.local.match_ready:
            self.local.match_ready = snap.match_ready
            self.ready_button.setText('Match Ready: ON' if snap.match_ready else 'Match Ready: OFF')
        self.strategy_value.setText(snap.strategy_state)
        self.recorder_value.setText(snap.recorder_status)
        self.last_action_value.setText(snap.last_action)
        self.servo_value.setText(snap.servo_summary)
        self.pump_value.setText(snap.pump_summary)
        self.feedback_label.setText(snap.service_feedback)
        self.diagnostics_feedback_label.setText(snap.service_feedback)

        if snap.actuator_check_running:
            text, color = 'Actuators: checking...', '#8a6a00'
        elif snap.actuator_check_ok is None:
            text, color = f'Actuators: {snap.actuator_check_summary}', '#8a6a00'
        elif snap.actuator_check_ok:
            text, color = f'Actuators OK: {snap.actuator_check_summary}', '#1f7a2a'
        else:
            text, color = f'Actuators FAILED: {snap.actuator_check_summary}', '#a10f0f'
        for label in (self.check_status_label, self.check_summary_label):
            label.setText(text)
            label.setStyleSheet(f'color: {color}; font-weight: 700;')
        self.check_lines_label.setText('\n'.join(snap.actuator_check_lines))
        idle = not snap.actuator_check_running
        self.check_button.setEnabled(idle)
        self.diag_check_button.setEnabled(idle)
