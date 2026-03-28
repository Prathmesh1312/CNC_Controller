"""
Nikam Engineering — CNC Machine Controller
===========================================
Run:  python main.py

Requires: pip install pyserial PyQt5
Arduino:  Flash Arduino.ino at 115200 baud
"""

# ============================================================
#  SECTION 1 — SERIAL ENGINE (backend thread)
# ============================================================
import serial
import serial.tools.list_ports
import threading
import queue
import time
import re
import logging
import sys
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

from PyQt5.QtCore    import Qt, QTimer
from PyQt5.QtGui     import QFont, QTextCursor
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton,
    QComboBox, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QTextEdit, QButtonGroup, QRadioButton, QSizePolicy, QSlider,
)

logging.basicConfig(
    level=logging.INFO,
    format="[%(asctime)s] %(levelname)s: %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("NikamEng")

# ── Machine state ───────────────────────────────────────────────────────────
class MachineState(Enum):
    DISCONNECTED = auto()
    CONNECTING   = auto()
    IDLE         = auto()
    RUN          = auto()
    HOLD         = auto()
    ALARM        = auto()

@dataclass
class MachineStatus:
    state   : MachineState = MachineState.DISCONNECTED
    x       : float = 0.0
    y       : float = 0.0
    z       : float = 0.0
    message : str   = ""

@dataclass
class Command:
    text     : str
    priority : int = 10

# ── Helpers ─────────────────────────────────────────────────────────────────
_RE_POS    = re.compile(r"(?:Saved:|POS:)\s*([-\d]+)[,\s]+([-\d]+)[,\s]+([-\d]+)", re.I)
_ACK_TOKENS = {"ok","ack","saved:","cleared","running ok","done","running path",
               "need 4 points","need 2 points","pos:","speed_set","seg","end","start",
               "nikam engineering ready"}

def list_serial_ports() -> list[str]:
    return [p.device for p in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)]

# ── CNCController ────────────────────────────────────────────────────────────
class CNCController(threading.Thread):
    POLL_INTERVAL   = 0.10
    BAUD_RATE       = 115200
    READ_TIMEOUT    = 0.05
    ACK_TIMEOUT     = 5.0
    CONNECT_TIMEOUT = 3.0

    def __init__(self, commands_queue: queue.Queue, responses_queue: queue.Queue):
        super().__init__(name="CNCSerialWorker", daemon=True)
        self.commands_queue  = commands_queue
        self.responses_queue = responses_queue
        self._serial: Optional[serial.Serial] = None
        self._state  = MachineState.DISCONNECTED
        self._pos_x = self._pos_y = self._pos_z = 0.0
        self._stop_event      = threading.Event()
        self._connect_event   = threading.Event()
        self._disconnect_event= threading.Event()
        self._connect_port    = ""
        self._connect_baud    = self.BAUD_RATE
        self._waiting_for_ack = False
        self._ack_received    = threading.Event()
        self._paused          = threading.Event()

    # Public API ─────────────────────────────────────────────────────────────
    def connect(self, port: str, baud: int = None):
        self._connect_port = port
        self._connect_baud = baud or self.BAUD_RATE
        self._connect_event.set()

    def disconnect(self):
        self._disconnect_event.set()

    def stop(self):
        self._stop_event.set()

    def send_command(self, text: str):
        self.commands_queue.put(Command(text=text))

    def pause(self):
        self._paused.set()
        if self._serial and self._serial.is_open:
            self._raw_write("HOLD\n")

    def resume(self):
        self._paused.clear()
        if self._serial and self._serial.is_open:
            self._raw_write("RESUME\n")

    def is_connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    # Thread loop ────────────────────────────────────────────────────────────
    def run(self):
        last_poll = 0.0
        while not self._stop_event.is_set():
            if self._connect_event.is_set():
                self._connect_event.clear()
                self._do_connect(self._connect_port, self._connect_baud)
            if self._disconnect_event.is_set():
                self._disconnect_event.clear()
                self._do_disconnect()
            if not self.is_connected():
                time.sleep(0.05)
                continue
            self._read_available()
            if not self._waiting_for_ack and not self._paused.is_set():
                self._send_next_command()
            now = time.monotonic()
            if now - last_poll >= self.POLL_INTERVAL:
                last_poll = now
                self._do_poll()

    def _do_connect(self, port, baud):
        try:
            self._push_status(MachineState.CONNECTING, msg=f"Connecting to {port}…")
            ser = serial.Serial(port=port, baudrate=baud, timeout=self.READ_TIMEOUT)
            time.sleep(2.0)
            ser.reset_input_buffer()
            self._serial = ser
            deadline = time.monotonic() + self.CONNECT_TIMEOUT
            banner = False
            while time.monotonic() < deadline:
                line = self._readline()
                if line and ("running ok" in line.lower() or "nikam engineering" in line.lower()):
                    banner = True; break
            msg = "Connected – Nikam Engineering Ready." if banner else "Connected (no banner)."
            self._state = MachineState.IDLE
            self._push_status(MachineState.IDLE, msg=msg)
        except serial.SerialException as e:
            self._push_status(MachineState.DISCONNECTED, msg=f"Connect failed: {e}")
            self._serial = None

    def _do_disconnect(self):
        if self._serial and self._serial.is_open:
            try: self._serial.close()
            except: pass
        self._serial = None
        self._state  = MachineState.DISCONNECTED
        self._push_status(MachineState.DISCONNECTED, msg="Disconnected.")

    def _read_available(self):
        while True:
            line = self._readline()
            if not line: break
            self._process_line(line)

    def _readline(self) -> str:
        try:
            if self._serial and self._serial.in_waiting:
                return self._serial.readline().decode("utf-8", errors="replace").strip()
        except serial.SerialException:
            self._do_disconnect()
        return ""

    def _process_line(self, line: str):
        logger.debug(f"← {line!r}")
        lower = line.lower()
        m = _RE_POS.match(line)
        if m:
            self._pos_x, self._pos_y, self._pos_z = float(m[1]), float(m[2]), float(m[3])
            self._push_status(msg=line); self._signal_ack(); return
        if "running path" in lower: self._state = MachineState.RUN
        if lower in ("done","cleared"): self._state = MachineState.IDLE
        if lower in ("ok","ack"): self._signal_ack(); return
        self._signal_ack() if any(t in lower for t in _ACK_TOKENS) else None
        self._push_status(msg=line)

    def _signal_ack(self):
        if self._waiting_for_ack: self._ack_received.set()

    def _send_next_command(self):
        try: cmd: Command = self.commands_queue.get_nowait()
        except queue.Empty: return
        text = cmd.text.strip()
        if not text: return
        self._waiting_for_ack = True
        self._ack_received.clear()
        self._raw_write(text + "\n")
        deadline = time.monotonic() + self.ACK_TIMEOUT
        while time.monotonic() < deadline:
            self._read_available()
            if self._ack_received.is_set(): break
            time.sleep(0.005)
        if not self._ack_received.is_set():
            self._push_status(msg=f"[WARN] ACK timeout: {text}")
        self._waiting_for_ack = False

    def _do_poll(self):
        if self._serial and self._serial.is_open and not self._waiting_for_ack:
            self._raw_write("STATUS\n")

    def _raw_write(self, text: str):
        try:
            if self._serial and self._serial.is_open:
                self._serial.write(text.encode("utf-8"))
        except serial.SerialException:
            self._do_disconnect()

    def _push_status(self, state: MachineState = None, msg: str = ""):
        s = MachineStatus(
            state   = state if state is not None else self._state,
            x=self._pos_x, y=self._pos_y, z=self._pos_z,
            message = msg,
        )
        try: self.responses_queue.put_nowait(s)
        except queue.Full: pass


# ============================================================
#  SECTION 2 — PyQt5 UI
# ============================================================

# ── Colour palette (Light Mode) ──────────────────────────────────────────────
C_BG     = "#f5f6fa"
C_PANEL  = "#ffffff"
C_BORDER = "#d1d5db"
C_ACCENT = "#3b82f6"
C_ACCENT2= "#8b5cf6"
C_RED    = "#ef4444"
C_GREEN  = "#10b981"
C_YELLOW = "#f59e0b"
C_TEXT   = "#1f2937"
C_MUTED  = "#9ca3af"

APP_STYLE = f"""
QMainWindow, QWidget {{
    background-color: {C_BG};
    color: {C_TEXT};
    font-family: "Helvetica Neue", Arial, sans-serif;
    font-size: 13px;
}}
QGroupBox {{
    background-color: {C_PANEL};
    border: 1px solid {C_BORDER};
    border-radius: 10px;
    margin-top: 14px;
    padding: 10px;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 12px; top: -1px;
    color: {C_ACCENT};
    font-weight: bold;
    font-size: 13px;
}}
QPushButton {{
    background-color: {C_PANEL};
    color: {C_TEXT};
    border: 1px solid {C_BORDER};
    border-radius: 7px;
    padding: 7px 14px;
    font-size: 12px;
}}
QPushButton:hover   {{ background-color: {C_ACCENT}; color: white; border-color: {C_ACCENT}; }}
QPushButton:pressed {{ background-color: {C_ACCENT2}; }}
QPushButton:disabled {{ color: {C_MUTED}; background-color: #e5e7eb; }}
QComboBox {{
    background-color: {C_PANEL};
    color: {C_TEXT};
    border: 1px solid {C_BORDER};
    border-radius: 6px;
    padding: 5px 8px;
}}
QComboBox QAbstractItemView {{
    background-color: {C_PANEL};
    color: {C_TEXT};
    selection-background-color: {C_ACCENT};
}}
QTextEdit {{
    background-color: {C_PANEL};
    color: {C_TEXT};
    border: 1px solid {C_BORDER};
    border-radius: 6px;
    font-family: "Courier New", monospace;
    font-size: 12px;
}}
QRadioButton {{ color: {C_MUTED}; spacing: 4px; }}
QRadioButton:checked {{ color: {C_TEXT}; }}
QScrollBar:vertical {{ background:{C_BG}; width:8px; margin:0; }}
QScrollBar::handle:vertical {{ background:{C_MUTED}; border-radius:4px; min-height:20px; }}
QSlider::groove:horizontal {{
    background: {C_BORDER};
    height: 6px;
    border-radius: 3px;
}}
QSlider::handle:horizontal {{
    background: {C_ACCENT};
    width: 16px;
    margin: -5px 0;
    border-radius: 8px;
}}
QSlider::sub-page:horizontal {{
    background: {C_ACCENT};
    border-radius: 3px;
}}
"""

# ── Widget helpers ────────────────────────────────────────────────────────── #
def _btn(label, color=C_PANEL, text_color=C_TEXT, min_w=80, font_size=12) -> QPushButton:
    b = QPushButton(label)
    b.setMinimumWidth(min_w)
    b.setStyleSheet(
        f"QPushButton{{background:{color};color:{text_color};"
        f"border:1px solid {C_BORDER};border-radius:7px;"
        f"padding:7px 14px;font-size:{font_size}px;font-weight:bold;}}"
        f"QPushButton:hover{{background:{C_ACCENT};color:white;border-color:{C_ACCENT};}}"
        f"QPushButton:pressed{{background:{C_ACCENT2};}}"
        f"QPushButton:disabled{{color:{C_MUTED};background:{C_BORDER};}}"
    )
    return b

def _jog_btn(label, color=C_ACCENT) -> QPushButton:
    b = QPushButton(label)
    b.setFixedSize(56, 46)
    b.setStyleSheet(
        f"QPushButton{{background:{color};color:white;"
        f"border:1px solid {C_BORDER};border-radius:8px;"
        f"font-size:15px;font-weight:bold;}}"
        f"QPushButton:hover{{background:{C_ACCENT2};border-color:{C_ACCENT2};}}"
        f"QPushButton:pressed{{background:{C_ACCENT};}}"
        f"QPushButton:disabled{{color:{C_MUTED};}}"
    )
    return b

def _muted(text) -> QLabel:
    l = QLabel(text)
    l.setStyleSheet(f"color:{C_MUTED};font-size:11px;")
    return l


# ── DRO ──────────────────────────────────────────────────────────────────── #
class DROWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setSpacing(4); lay.setContentsMargins(0, 0, 0, 0)
        font = QFont("Courier New", 26, QFont.Bold)
        self._lbl = {}
        for axis in ("X","Y","Z"):
            l = QLabel(f"{axis}:   0.000")
            l.setFont(font)
            l.setStyleSheet(f"color:#059669;letter-spacing:1px;")
            lay.addWidget(l)
            self._lbl[axis] = l

    def update(self, x, y, z):
        self._lbl["X"].setText(f"X:  {x:+.3f}")
        self._lbl["Y"].setText(f"Y:  {y:+.3f}")
        self._lbl["Z"].setText(f"Z:  {z:+.3f}")


# ── Status badge ─────────────────────────────────────────────────────────── #
class StatusBadge(QLabel):
    _MAP = {
        MachineState.DISCONNECTED:(C_MUTED, "  DISCONNECTED  "),
        MachineState.CONNECTING  :(C_YELLOW,"  CONNECTING…  "),
        MachineState.IDLE        :(C_GREEN, "     IDLE     "),
        MachineState.RUN         :(C_ACCENT,"   RUNNING    "),
        MachineState.HOLD        :(C_YELLOW,"    HOLD      "),
        MachineState.ALARM       :(C_RED,   "    ALARM     "),
    }
    def __init__(self, parent=None):
        super().__init__("  DISCONNECTED  ", parent)
        self.setAlignment(Qt.AlignCenter)
        self.setFixedHeight(28)
        self._set(MachineState.DISCONNECTED)

    def _set(self, state):
        color, text = self._MAP.get(state, (C_MUTED, "UNKNOWN"))
        self.setText(text)
        self.setStyleSheet(
            f"background:{color};color:white;border-radius:8px;"
            f"font-size:12px;font-weight:bold;padding:2px 10px;"
        )

    def set_state(self, state): self._set(state)


# ── Mouse Execute Overlay ────────────────────────────────────────────────── #
class MouseExecuteOverlay(QWidget):
    """
    Transparent overlay that captures mouse drag and scroll for
    step-by-step path execution.
    - Drag up   → STEP_FWD
    - Drag down → STEP_REV
    - Scroll    → adjust speed
    """
    DRAG_THRESHOLD = 30  # pixels to trigger one step

    def __init__(self, app_ref, parent=None):
        super().__init__(parent)
        self._app = app_ref
        self._current_speed = 50
        self.setMouseTracking(True)
        self.setCursor(Qt.CrossCursor)

        self.setStyleSheet(
            f"background-color: rgba(255,255,255,230);"
            f"border: 2px solid {C_ACCENT};"
            f"border-radius: 12px;"
        )

        lay = QVBoxLayout(self)
        lay.setAlignment(Qt.AlignCenter)
        lay.setSpacing(12)

        title = QLabel("🖱  Mouse Execute Mode")
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet(f"color:{C_ACCENT};font-size:18px;font-weight:bold;background:transparent;")
        lay.addWidget(title)

        # Instructions
        instr = QLabel(
            "🖱  Left Click Hold = Forward  ·  Right Click Hold = Reverse\n"
            "☸  Scroll Wheel = Adjust Speed"
        )
        instr.setAlignment(Qt.AlignCenter)
        instr.setStyleSheet(f"color:{C_MUTED};font-size:12px;background:transparent;")
        lay.addWidget(instr)

        # Speed display
        self._speed_lbl = QLabel(f"Speed: {self._current_speed}%")
        self._speed_lbl.setAlignment(Qt.AlignCenter)
        self._speed_lbl.setStyleSheet(f"color:{C_GREEN};font-size:16px;font-weight:bold;background:transparent;")
        lay.addWidget(self._speed_lbl)

        # Segment display
        self._seg_lbl = QLabel("Segment: 0")
        self._seg_lbl.setAlignment(Qt.AlignCenter)
        self._seg_lbl.setStyleSheet(f"color:{C_YELLOW};font-size:14px;background:transparent;")
        lay.addWidget(self._seg_lbl)

        # Exit button
        btn_exit = _btn("✕  Exit Mouse Mode", C_RED, "white", 200, 13)
        btn_exit.clicked.connect(self._exit)
        lay.addWidget(btn_exit, alignment=Qt.AlignCenter)

    def _exit(self):
        self._app._exit_mouse_mode()

    def update_segment(self, seg):
        self._seg_lbl.setText(f"Segment: {seg}")

    # ── Mouse events ─────────────────────────────────────────────────────
    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._app._mouse_run("FWD")
        elif event.button() == Qt.RightButton:
            self._app._mouse_run("REV")
        event.accept()

    def mouseMoveEvent(self, event):
        # We no longer use drag for stepping
        event.accept()

    def mouseReleaseEvent(self, event):
        self._app._mouse_stop()
        event.accept()

    def wheelEvent(self, event):
        delta = event.angleDelta().y()
        if delta > 0:
            self._current_speed = min(100, self._current_speed + 5)
        elif delta < 0:
            self._current_speed = max(1, self._current_speed - 5)
        self._speed_lbl.setText(f"Speed: {self._current_speed}%")
        # Send speed to Arduino
        if self._app._controller and self._app._controller.is_connected():
            self._app._controller.send_command(f"SPEED {self._current_speed}")
        # Also update the main speed slider
        self._app._speed_slider.setValue(self._current_speed)
        event.accept()


# ════════════════════════════════════════════════════════════════════════════ #
#  MAIN WINDOW
# ════════════════════════════════════════════════════════════════════════════ #
class CNCApp(QMainWindow):
    POLL_MS = 50
    MAX_LOG = 400

    def __init__(self):
        super().__init__()
        self.commands_queue  = queue.Queue()
        self.responses_queue = queue.Queue(maxsize=500)
        self._controller: CNCController | None = None

        # State
        self._recording = False
        self._waypoints : list[tuple[float,float,float]] = []
        self._paused    = False
        self._executing = False
        self._cur_x = self._cur_y = self._cur_z = 0.0
        self._mouse_mode = False
        self._mouse_segment = 0
        self._current_direction: Optional[str] = None # "FWD" or "REV"

        self.setWindowTitle("⚙  Nikam Engineering")
        self.resize(1080, 760)
        self.setStyleSheet(APP_STYLE)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setSpacing(0); root.setContentsMargins(0,0,0,0)

        root.addWidget(self._topbar())

        body = QWidget()
        bl = QHBoxLayout(body)
        bl.setContentsMargins(12,8,12,12); bl.setSpacing(10)

        # Build right column FIRST so _log_box exists before _refresh_ports
        right = self._right_col()
        left  = self._left_col()

        bl.addWidget(left,  stretch=4)
        bl.addWidget(right, stretch=6)
        root.addWidget(body)

        # Mouse overlay (hidden by default)
        self._mouse_overlay = None

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll_responses)
        self._timer.start(self.POLL_MS)

        self._refresh_ports()

    # ── Top bar ──────────────────────────────────────────────────────────── #
    def _topbar(self) -> QWidget:
        bar = QWidget(); bar.setFixedHeight(54)
        bar.setStyleSheet(f"background:{C_PANEL};")
        lay = QHBoxLayout(bar); lay.setContentsMargins(20,0,20,0)
        title = QLabel("⚙  Nikam Engineering")
        title.setStyleSheet(f"color:{C_TEXT};font-size:20px;font-weight:bold;background:transparent;")
        lay.addWidget(title); lay.addStretch()
        self._badge = StatusBadge()
        lay.addWidget(self._badge)
        return bar

    # ── Left column ──────────────────────────────────────────────────────── #
    def _left_col(self) -> QWidget:
        w = QWidget(); lay = QVBoxLayout(w)
        lay.setContentsMargins(0,0,0,0); lay.setSpacing(8)
        lay.addWidget(self._connection_panel())
        lay.addWidget(self._dro_panel())
        lay.addWidget(self._speed_panel())
        lay.addWidget(self._jog_panel())
        lay.addStretch()
        return w

    # ── Right column ─────────────────────────────────────────────────────── #
    def _right_col(self) -> QWidget:
        w = QWidget(); lay = QVBoxLayout(w)
        lay.setContentsMargins(0,0,0,0); lay.setSpacing(8)
        lay.addWidget(self._log_panel(),  stretch=1)
        lay.addWidget(self._path_panel(), stretch=0)
        return w

    # ── Connection panel ─────────────────────────────────────────────────── #
    def _connection_panel(self) -> QGroupBox:
        grp = QGroupBox("🔌  Connection")
        lay = QVBoxLayout(grp); lay.setSpacing(8)

        self._port_combo = QComboBox()
        self._port_combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        lay.addWidget(self._port_combo)

        row = QHBoxLayout()
        b_ref = _btn("⟳  Refresh", C_BORDER)
        b_ref.clicked.connect(self._refresh_ports)
        row.addWidget(b_ref)
        self._btn_connect = _btn("Connect", C_GREEN, "white")
        self._btn_connect.clicked.connect(self._toggle_connect)
        row.addWidget(self._btn_connect, stretch=1)
        lay.addLayout(row)
        lay.addWidget(_muted("Baud rate: 115 200"))
        return grp

    # ── DRO panel ────────────────────────────────────────────────────────── #
    def _dro_panel(self) -> QGroupBox:
        grp = QGroupBox("📐  Position (DRO)")
        lay = QVBoxLayout(grp); lay.setSpacing(6)
        self._dro = DROWidget()
        lay.addWidget(self._dro)
        zero_row = QHBoxLayout()
        for axis, lbl in [("X","Zero X"),("Y","Zero Y"),("Z","Zero Z"),("ALL","Zero All")]:
            b = _btn(lbl, C_BORDER, C_TEXT, 70, 11)
            b.clicked.connect(lambda _, a=axis: self._send_zero(a))
            zero_row.addWidget(b)
        lay.addLayout(zero_row)
        return grp

    # ── Speed panel ──────────────────────────────────────────────────────── #
    def _speed_panel(self) -> QGroupBox:
        grp = QGroupBox("⚡  Speed Control")
        lay = QVBoxLayout(grp); lay.setSpacing(6)

        row = QHBoxLayout()
        row.addWidget(_muted("Slow"))

        self._speed_slider = QSlider(Qt.Horizontal)
        self._speed_slider.setRange(1, 100)
        self._speed_slider.setValue(50)
        self._speed_slider.setTickPosition(QSlider.NoTicks)
        self._speed_slider.valueChanged.connect(self._on_speed_changed)
        row.addWidget(self._speed_slider, stretch=1)

        row.addWidget(_muted("Fast"))
        lay.addLayout(row)

        self._speed_label = QLabel("Speed: 50%")
        self._speed_label.setAlignment(Qt.AlignCenter)
        self._speed_label.setStyleSheet(f"color:{C_ACCENT};font-size:13px;font-weight:bold;")
        lay.addWidget(self._speed_label)

        return grp

    # ── Jog panel ────────────────────────────────────────────────────────── #
    def _jog_panel(self) -> QGroupBox:
        grp = QGroupBox("🎮  Jogging")
        lay = QVBoxLayout(grp); lay.setSpacing(8)

        # Step selector
        sr = QHBoxLayout(); sr.addWidget(_muted("Step:"))
        self._step_grp   = QButtonGroup(self)
        self._step_radios= {}
        for s in (1,5,10,50,100):
            rb = QRadioButton(str(s))
            self._step_grp.addButton(rb)
            self._step_radios[s] = rb
            sr.addWidget(rb)
        self._step_radios[10].setChecked(True)
        sr.addStretch(); lay.addLayout(sr)

        # XY grid
        g = QGridLayout(); g.setSpacing(4)
        yp = _jog_btn("Y+"); xm = _jog_btn("X-")
        xy = QLabel("⊕"); xy.setAlignment(Qt.AlignCenter)
        xy.setStyleSheet(f"color:{C_MUTED};font-size:18px;")
        xp = _jog_btn("X+"); ym = _jog_btn("Y-")
        g.addWidget(yp,0,1); g.addWidget(xm,1,0)
        g.addWidget(xy,1,1); g.addWidget(xp,1,2); g.addWidget(ym,2,1)
        yp.clicked.connect(lambda: self._jog("JOG Y+"))
        xm.clicked.connect(lambda: self._jog("JOG X-"))
        xp.clicked.connect(lambda: self._jog("JOG X+"))
        ym.clicked.connect(lambda: self._jog("JOG Y-"))

        zl = QVBoxLayout(); zl.setSpacing(4)
        zu = _jog_btn("Z+", C_ACCENT2); zd = _jog_btn("Z-", C_ACCENT2)
        zu.clicked.connect(lambda: self._jog("JOG Z+"))
        zd.clicked.connect(lambda: self._jog("JOG Z-"))
        zl.addWidget(_muted("Z")); zl.addWidget(zu); zl.addWidget(zd); zl.addStretch()

        zw = QWidget(); zw.setLayout(zl)
        gw = QWidget(); gw.setLayout(g)
        jr = QHBoxLayout()
        jr.addWidget(gw); jr.addSpacing(14); jr.addWidget(zw); jr.addStretch()
        lay.addLayout(jr)
        return grp

    # ── Path panel ───────────────────────────────────────────────────────── #
    def _path_panel(self) -> QGroupBox:
        grp = QGroupBox("🛤  Path Execution")
        lay = QVBoxLayout(grp); lay.setSpacing(6)

        # Interpolation mode selector
        interp_row = QHBoxLayout()
        interp_row.addWidget(_muted("Interpolation:"))
        self._interp_grp = QButtonGroup(self)
        self._rb_p2p = QRadioButton("Point-to-Point")
        self._rb_spline = QRadioButton("Spline")
        self._interp_grp.addButton(self._rb_p2p)
        self._interp_grp.addButton(self._rb_spline)
        self._rb_p2p.setChecked(True)
        interp_row.addWidget(self._rb_p2p)
        interp_row.addWidget(self._rb_spline)
        interp_row.addStretch()
        lay.addLayout(interp_row)

        r1 = QHBoxLayout()
        self._btn_record = _btn("⏺  Start Recording", C_RED, "white")
        self._btn_record.clicked.connect(self._toggle_recording)
        r1.addWidget(self._btn_record, stretch=1)
        self._btn_save_wp = _btn("📍 Save Waypoint", C_PANEL)
        self._btn_save_wp.clicked.connect(self._save_waypoint)
        r1.addWidget(self._btn_save_wp, stretch=1)
        lay.addLayout(r1)

        r2 = QHBoxLayout()
        self._btn_execute = _btn("▶  Execute Path", C_ACCENT, "white")
        self._btn_execute.clicked.connect(self._execute_path)
        r2.addWidget(self._btn_execute, stretch=1)
        self._btn_mouse_exec = _btn("🖱  Mouse Execute", C_ACCENT2, "white")
        self._btn_mouse_exec.clicked.connect(self._enter_mouse_mode)
        r2.addWidget(self._btn_mouse_exec, stretch=1)
        lay.addLayout(r2)

        r3 = QHBoxLayout()
        self._btn_pause = _btn("⏸  Pause / Hold", C_YELLOW, "#111")
        self._btn_pause.clicked.connect(self._toggle_pause)
        r3.addWidget(self._btn_pause, stretch=1)
        b_clr = _btn("🗑  Clear", C_PANEL)
        b_clr.clicked.connect(self._clear_path)
        r3.addWidget(b_clr)
        lay.addLayout(r3)

        lay.addWidget(_muted("Waypoints:"))
        self._wp_box = QTextEdit()
        self._wp_box.setReadOnly(True); self._wp_box.setFixedHeight(110)
        lay.addWidget(self._wp_box)
        return grp

    # ── Log panel ────────────────────────────────────────────────────────── #
    def _log_panel(self) -> QGroupBox:
        grp = QGroupBox("📋  Serial Log")
        lay = QVBoxLayout(grp); lay.setSpacing(4)
        self._log_box = QTextEdit(); self._log_box.setReadOnly(True)
        lay.addWidget(self._log_box)
        cb = _btn("Clear Log", C_BORDER, C_TEXT, 80, 11)
        cb.setFixedWidth(90); cb.clicked.connect(self._clear_log)
        lay.addWidget(cb, alignment=Qt.AlignRight)
        return grp

    # ── Logic: Connection ──────────────────────────────────────────────── #
    def _refresh_ports(self):
        ports = list_serial_ports()
        self._port_combo.clear()
        if ports:
            self._port_combo.addItems(ports)
            self._log(f"Ports found: {', '.join(ports)}")
        else:
            self._port_combo.addItem("No ports found")
            self._log("No serial ports detected.")

    def _toggle_connect(self):
        if self._controller and self._controller.is_connected():
            self._controller.disconnect()
            self._btn_connect.setText("Connect")
            self._btn_connect.setStyleSheet(
                f"QPushButton{{background:{C_GREEN};color:white;"
                f"border:1px solid {C_BORDER};border-radius:7px;padding:7px 14px;font-weight:bold;}}"
                f"QPushButton:hover{{background:{C_ACCENT};}}"
            )
        else:
            port = self._port_combo.currentText()
            if not port or "No ports" in port:
                self._log("[ERR] Select a valid port first."); return
            if self._controller is None:
                self._controller = CNCController(self.commands_queue, self.responses_queue)
                self._controller.start()
            self._controller.connect(port)
            self._btn_connect.setText("Disconnect")
            self._btn_connect.setStyleSheet(
                f"QPushButton{{background:{C_RED};color:white;"
                f"border:1px solid {C_BORDER};border-radius:7px;padding:7px 14px;font-weight:bold;}}"
                f"QPushButton:hover{{background:{C_ACCENT};}}"
            )

    # ── Logic: Speed ─────────────────────────────────────────────────────── #
    def _on_speed_changed(self, value):
        self._speed_label.setText(f"Speed: {value}%")
        if self._controller and self._controller.is_connected():
            self._controller.send_command(f"SPEED {value}")

    # ── Logic: Zeros ─────────────────────────────────────────────────────── #
    def _send_zero(self, axis):
        cmd = {"X":"ZERO_X","Y":"ZERO_Y","Z":"ZERO_Z","ALL":"ZERO_ALL"}.get(axis,"ZERO_ALL")
        if self._controller and self._controller.is_connected():
            self._controller.send_command(cmd)
        self._log(f"Sent: {cmd}")

    # ── Logic: Jog ───────────────────────────────────────────────────────── #
    def _get_step(self):
        for s,rb in self._step_radios.items():
            if rb.isChecked(): return s
        return 10

    def _jog(self, axis_cmd):
        if self._controller and self._controller.is_connected():
            self._controller.send_command(f"{axis_cmd} {self._get_step()}")
        else:
            self._log("[WARN] Not connected — cannot jog.")

    # ── Logic: Path Recording ────────────────────────────────────────────── #
    def _toggle_recording(self):
        self._recording = not self._recording
        if self._recording:
            self._btn_record.setText("⏹  Stop Recording")
            self._btn_record.setStyleSheet(
                f"QPushButton{{background:{C_YELLOW};color:white;"
                "border-radius:7px;padding:7px 14px;font-weight:bold;}}"
                f"QPushButton:hover{{background:{C_ACCENT};color:white;}}"
            )
            self._log("▶  Recording started. Jog to each point then click Save Waypoint.")
        else:
            self._btn_record.setText("⏺  Start Recording")
            self._btn_record.setStyleSheet(
                f"QPushButton{{background:{C_RED};color:white;"
                "border-radius:7px;padding:7px 14px;font-weight:bold;}}"
                f"QPushButton:hover{{background:{C_ACCENT};}}"
            )
            self._log(f"⏹  Stopped — {len(self._waypoints)} waypoint(s) saved.")

    def _save_waypoint(self):
        x,y,z = self._cur_x, self._cur_y, self._cur_z
        self._waypoints.append((x,y,z))
        self._wp_box.setPlainText("\n".join(
            f"  {i+1:>2}: X={x:+.3f}  Y={y:+.3f}  Z={z:+.3f}"
            for i,(x,y,z) in enumerate(self._waypoints)
        ))
        self._log(f"📍 Waypoint {len(self._waypoints)}: X={x:+.3f} Y={y:+.3f} Z={z:+.3f}")
        if self._controller and self._controller.is_connected():
            self._controller.send_command("SAVE")

    def _clear_path(self):
        self._waypoints.clear(); self._wp_box.clear()
        if self._controller and self._controller.is_connected():
            self._controller.send_command("CLEAR")
        self._log("🗑  Path cleared.")

    # ── Logic: Interpolation mode helper ─────────────────────────────────── #
    def _is_spline_mode(self) -> bool:
        return self._rb_spline.isChecked()

    # ── Logic: Path Execution ────────────────────────────────────────────── #
    def _execute_path(self):
        is_spline = self._is_spline_mode()
        min_pts = 4 if is_spline else 2
        mode_name = "Spline" if is_spline else "Point-to-Point"

        if len(self._waypoints) < min_pts:
            self._log(f"[ERR] Need at least {min_pts} waypoints for {mode_name} mode.")
            return
        if not (self._controller and self._controller.is_connected()):
            self._log("[ERR] Not connected."); return
        if self._executing:
            self._log("[WARN] Already running."); return

        cmd = "RUN" if is_spline else "RUN_LINEAR"
        self._controller.send_command(cmd)
        self._log(f"▶  Executing ({mode_name}) — {len(self._waypoints)} waypoints.")
        self._executing = True
        self._btn_execute.setEnabled(False)

    def _toggle_pause(self):
        if not (self._controller and self._controller.is_connected()): return
        self._paused = not self._paused
        if self._paused:
            self._controller.pause()
            self._btn_pause.setText("▶  Resume")
            self._btn_pause.setStyleSheet(
                f"QPushButton{{background:{C_GREEN};color:white;"
                "border-radius:7px;padding:7px 14px;font-weight:bold;}}"
                f"QPushButton:hover{{background:{C_ACCENT};}}"
            )
            self._log("⏸  Feed hold sent.")
        else:
            self._controller.resume()
            self._btn_pause.setText("⏸  Pause / Hold")
            self._btn_pause.setStyleSheet(
                f"QPushButton{{background:{C_YELLOW};color:white;"
                "border-radius:7px;padding:7px 14px;font-weight:bold;}}"
                f"QPushButton:hover{{background:{C_ACCENT};color:white;}}"
            )
            self._log("▶  Resumed.")

    # ── Logic: Mouse Execute Mode ────────────────────────────────────────── #
    def _enter_mouse_mode(self):
        is_spline = self._is_spline_mode()
        min_pts = 4 if is_spline else 2
        mode_name = "Spline" if is_spline else "Point-to-Point"

        if len(self._waypoints) < min_pts:
            self._log(f"[ERR] Need at least {min_pts} waypoints for {mode_name} mouse mode.")
            return
        if not (self._controller and self._controller.is_connected()):
            self._log("[ERR] Not connected."); return

        # Tell Arduino which interp mode and reset segment
        if is_spline:
            self._controller.send_command("STEP_MODE_SPLINE")
        else:
            self._controller.send_command("STEP_MODE_LINEAR")

        self._mouse_mode = True
        self._mouse_segment = 0

        # Create overlay
        self._mouse_overlay = MouseExecuteOverlay(self, self.centralWidget())
        self._mouse_overlay.setGeometry(self.centralWidget().rect())
        self._mouse_overlay.show()
        self._mouse_overlay.setFocus()
        self._log(f"🖱  Mouse Execute mode ({mode_name}). Drag to step, scroll for speed.")

    def _exit_mouse_mode(self):
        self._mouse_mode = False
        if self._mouse_overlay:
            self._mouse_overlay.hide()
            self._mouse_overlay.deleteLater()
            self._mouse_overlay = None
        if self._controller and self._controller.is_connected():
            self._controller.send_command("STEP_RESET")
        self._log("🖱  Exited Mouse Execute mode.")

    def _mouse_step_fwd(self):
        # Legacy - replaced by _mouse_run
        pass

    def _mouse_step_rev(self):
        # Legacy - replaced by _mouse_run
        pass

    def _mouse_run(self, direction):
        if not (self._controller and self._controller.is_connected()): return
        
        is_spline = self._is_spline_mode()
        cmd_fwd = "RUN" if is_spline else "RUN_LINEAR"
        cmd_rev = "RUN_REV" if is_spline else "RUN_LINEAR_REV"
        target_cmd = cmd_fwd if direction == "FWD" else cmd_rev

        if not self._executing:
            self._log(f"🖱  Running {direction}...")
            self._controller.send_command(target_cmd)
            self._executing = True
            self._current_direction = direction
            self._paused = False
        else:
            if self._current_direction == direction:
                self._log(f"🖱  Resuming {direction}...")
                self._controller.resume()
                self._paused = False
            else:
                self._log(f"🖱  Changing direction to {direction}...")
                self._controller.send_command("CANCEL")
                # Wait for ACK or small sleep
                time.sleep(0.1)
                self._controller.send_command(target_cmd)
                self._current_direction = direction
                self._paused = False

    def _mouse_stop(self):
        if self._controller and self._controller.is_connected():
            self._controller.pause()
            self._paused = True
            self._log("🖱  Paused.")

    # ── Queue drain (QTimer) ─────────────────────────────────────────────── #
    def _poll_responses(self):
        try:
            while True:
                s: MachineStatus = self.responses_queue.get_nowait()
                self._cur_x, self._cur_y, self._cur_z = s.x, s.y, s.z
                self._dro.update(s.x, s.y, s.z)
                self._badge.set_state(s.state)
                if s.message.strip().lower() == "done":
                    self._executing = False
                    self._btn_execute.setEnabled(True)
                if s.message:
                    self._log(f"← {s.message}")
        except queue.Empty:
            pass

    # ── Log ──────────────────────────────────────────────────────────────── #
    def _log(self, text):
        self._log_box.append(f"[{time.strftime('%H:%M:%S')}] {text}")
        doc = self._log_box.document()
        while doc.blockCount() > self.MAX_LOG:
            cur = QTextCursor(doc)
            cur.movePosition(QTextCursor.Start)
            cur.select(QTextCursor.LineUnderCursor)
            cur.removeSelectedText(); cur.deleteChar()
        self._log_box.moveCursor(QTextCursor.End)

    def _clear_log(self):
        self._log_box.clear()

    # ── Resize: keep mouse overlay in sync ───────────────────────────────── #
    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self._mouse_overlay and self._mouse_overlay.isVisible():
            self._mouse_overlay.setGeometry(self.centralWidget().rect())

    # ── Close ────────────────────────────────────────────────────────────── #
    def closeEvent(self, event):
        self._timer.stop()
        if self._controller:
            self._controller.disconnect()
            self._controller.stop()
        event.accept()


# ============================================================
if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    win = CNCApp()
    win.show()
    sys.exit(app.exec_())
