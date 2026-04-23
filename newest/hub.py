"""
EV Information System — TMR Fault Protection Dashboard
Fixed: robust frame sync, SOF/EOF collision immunity, correct status bit mapping,
       edge-detection, hysteresis, thread-safety, and UI debounce.
"""

import tkinter as tk
from tkinter import ttk
import threading
import time
from collections import deque

try:
    import serial
    import serial.tools.list_ports
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

# ─── Colour palette ────────────────────────────────────────────────────────────
BG      = "#0d1117"
PANEL   = "#161b22"
BORDER  = "#30363d"
ACCENT  = "#00e5ff"
ACCENT2 = "#ff6b35"
GREEN   = "#39d353"
RED     = "#f85149"
YELLOW  = "#e3b341"
TEXT    = "#e6edf3"
SUBTEXT = "#8b949e"
DIMMED  = "#3d4450"

UPDATE_MS        = 200   # GUI refresh interval (ms)
BAUD             = 115_200
RESEND_INTERVAL  = 5    # Re-send fault mask every N poll ticks (~1 s)
                        # Guarantees re-lock even if the FPGA RX byte
                        # counter is misaligned: worst case is 3 bytes off,
                        # so 4+ consecutive sends always realign it.

# ── Packet constants (must match uart_controller.v TX_LOAD exactly) ───────────
# tx_pkt[0] = 0xAA  SOF
# tx_pkt[1] = temp_data
# tx_pkt[2] = throttle  (enc_pos, 0-200)
# tx_pkt[3] = {5'b0, reed_voted, fail_flag, faults_any}
# tx_pkt[4] = temp_data ^ throttle ^ pkt[3]   (XOR checksum)
# tx_pkt[5] = 0x55  EOF
PKT_LEN = 6
SOF     = 0xAA
EOF_B   = 0x55

# Status byte bit positions (from FPGA TX_LOAD):
#   bit 2 = reed_voted
#   bit 1 = fail_flag
#   bit 0 = faults_any
BIT_REED = 0x04
BIT_FAIL = 0x02
BIT_INJ  = 0x01

ENC_MAX = 200   # FPGA clamps abs_position to 200 before sending

# Hysteresis: require this many consecutive agreeing packets before flipping
# a displayed boolean state.  Filters single-packet noise/collisions.
HYSTERESIS_FRAMES = 3


# ══════════════════════════════════════════════════════════════════════════════
#  Hysteresis filter
# ══════════════════════════════════════════════════════════════════════════════
class HysteresisFilter:
    def __init__(self, initial=False, frames=HYSTERESIS_FRAMES):
        self._state     = initial
        self._candidate = initial
        self._streak    = 0
        self._frames    = frames

    def update(self, raw: bool) -> bool:
        if raw == self._candidate:
            self._streak += 1
        else:
            self._candidate = raw
            self._streak    = 1
        if self._streak >= self._frames:
            self._state = self._candidate
        return self._state

    def reset(self, value=False):
        self._state     = value
        self._candidate = value
        self._streak    = 0

    @property
    def state(self):
        return self._state


# ══════════════════════════════════════════════════════════════════════════════
#  Real UART interface
# ══════════════════════════════════════════════════════════════════════════════
class SerialFPGA:
    """
    Reads 6-byte fixed-stride packets from the FPGA UART.

    Frame format (from uart_controller.v TX_LOAD):
        [0] 0xAA  SOF
        [1] temp_data
        [2] throttle / enc_pos  (0-200)
        [3] {5'b0, reed_voted, fail_flag, faults_any}
        [4] pkt[1] ^ pkt[2] ^ pkt[3]   XOR checksum
        [5] 0x55  EOF

    IMPORTANT FRAMING NOTE
    ----------------------
    The FPGA does NOT escape data bytes, so 0xAA or 0x55 CAN appear in
    bytes [1]-[4] as legitimate data values.  A simple "search for 0xAA"
    strategy will therefore mis-sync if, e.g., temperature == 170 (0xAA)
    or encoder position == 85 (0x55).

    The strategy used here is:
      1. Search for a CANDIDATE SOF (0xAA at any position).
      2. Wait until we have PKT_LEN bytes from that position.
      3. Validate: byte[5] == 0x55 AND checksum byte[4] == byte[1]^byte[2]^byte[3].
      4. If valid  → accept and advance by PKT_LEN.
         If invalid → discard just the SOF byte and search again.

    This double-check (EOF + checksum) makes accidental 0xAA-in-data sync
    failures extremely unlikely, because a false sync would have to
    simultaneously satisfy both the EOF position and the 3-byte XOR.
    """

    def __init__(self):
        self._ser       = None
        self._buf       = bytearray()
        self._lock      = threading.Lock()
        self._latest    = None
        self._connected = False
        self._thread    = None
        self._stop_evt  = threading.Event()
        self._rx_count  = 0
        self._err_count = 0
        self._raw_bytes = 0
        self._last_rx_t = 0.0

    # ── Connection management ───────────────────────────────────────────────
    def connect(self, port: str) -> bool:
        self.disconnect()
        if not SERIAL_AVAILABLE:
            return False
        try:
            self._ser = serial.Serial(port, BAUD, timeout=0)
            with self._lock:
                self._connected = True
                self._raw_bytes = 0
                self._rx_count  = 0
                self._err_count = 0
                self._last_rx_t = 0.0
                self._latest    = None
            self._stop_evt.clear()
            self._buf.clear()
            self._thread = threading.Thread(
                target=self._reader_loop, daemon=True, name="uart-rx"
            )
            self._thread.start()
            return True
        except Exception:
            return False

    def disconnect(self):
        self._stop_evt.set()
        if self._ser:
            try:
                if self._ser.is_open:
                    self._ser.close()
            except Exception:
                pass
        with self._lock:
            self._connected = False
            self._latest    = None

    # ── Background RX thread ────────────────────────────────────────────────
    def _reader_loop(self):
        while not self._stop_evt.is_set():
            try:
                waiting = self._ser.in_waiting
                if waiting > 0:
                    raw = self._ser.read(min(waiting, 256))  # bounded read
                    if raw:
                        with self._lock:
                            self._raw_bytes += len(raw)
                            self._last_rx_t  = time.monotonic()
                        self._buf.extend(raw)
                        self._parse_buf()
                else:
                    time.sleep(0.005)
            except Exception:
                with self._lock:
                    self._connected = False
                break

    def _parse_buf(self):
        """
        Robust fixed-length frame parser.

        Does NOT assume data bytes are free of 0xAA / 0x55.
        Uses EOF byte + XOR checksum together as a validity gate,
        which gives a ~1-in-65536 false-accept rate for random noise.
        """
        while True:
            # Find the next SOF candidate
            try:
                idx = self._buf.index(SOF)
            except ValueError:
                # No SOF anywhere — bin everything
                self._buf.clear()
                return

            # Discard garbage before the SOF
            if idx > 0:
                with self._lock:
                    self._err_count += idx
                del self._buf[:idx]

            # Need a full packet's worth of bytes before we can decide
            if len(self._buf) < PKT_LEN:
                return

            pkt = bytes(self._buf[:PKT_LEN])

            # Validate EOF position AND XOR checksum together
            eof_ok  = (pkt[5] == EOF_B)
            xor_ok  = (pkt[4] == (pkt[1] ^ pkt[2] ^ pkt[3]))

            if eof_ok and xor_ok:
                del self._buf[:PKT_LEN]
                self._decode(pkt)
            else:
                # This SOF was a false sync — skip it and try the next candidate
                with self._lock:
                    self._err_count += 1
                del self._buf[0]

    def _decode(self, pkt: bytes):
        """Unpack a validated 6-byte packet into a telemetry dict."""
        temp    = pkt[1]
        enc_pos = min(pkt[2], ENC_MAX)
        status  = pkt[3]

        # Status bits per FPGA TX_LOAD:
        #   {5'b0, reed_voted, fail_flag, faults_any}
        reed = bool(status & BIT_REED)   # bit 2
        fail = bool(status & BIT_FAIL)   # bit 1
        inj  = bool(status & BIT_INJ)    # bit 0

        fault_level = (2 if (fail and inj) else 1 if fail else 0)

        with self._lock:
            self._rx_count += 1
            self._latest = {
                "temperature": temp,
                "enc_pos":     enc_pos,
                "trunk_open":  reed,
                "fail_flag":   fail,
                "faults_any":  inj,
                "fault":       fault_level,
                "status_raw":  status,
            }

    # ── Fault injection TX ──────────────────────────────────────────────────
    def send_fault_cmd(self, mask18: int) -> bool:
        """
        Send a 4-byte fault injection command to the FPGA RX.
        Format: [0xFF][b7:0][b15:8][b17:16]
        Matches the FPGA RX_PROCESS handler in uart_controller.v.
        """
        if not self._connected or not self._ser or not self._ser.is_open:
            return False
        b1 =  mask18        & 0xFF
        b2 = (mask18 >>  8) & 0xFF
        b3 = (mask18 >> 16) & 0x03
        try:
            self._ser.write(bytes([0xFF, b1, b2, b3]))
            return True
        except Exception:
            return False

    # ── Thread-safe accessors ────────────────────────────────────────────────
    def read(self):
        with self._lock:
            return dict(self._latest) if self._latest is not None else None

    @property
    def connected(self):
        with self._lock:
            return self._connected

    @property
    def stats(self):
        with self._lock:
            return self._rx_count, self._err_count, self._raw_bytes, self._last_rx_t

    @staticmethod
    def list_ports():
        if not SERIAL_AVAILABLE:
            return ["(pyserial not installed)"]
        ports = [p.device for p in serial.tools.list_ports.comports()]
        return ports if ports else ["(no ports found)"]


# ══════════════════════════════════════════════════════════════════════════════
#  TMR Fault timeline graph
# ══════════════════════════════════════════════════════════════════════════════
class FaultGraph(tk.Canvas):
    W, H   = 520, 200
    MAXPTS = 150

    VOTER_OK    = "#1a4d2e"
    VOTER_OK_LN = GREEN
    VOTER_FAIL  = "#4d1a1a"
    VOTER_FL_LN = RED
    INJ_OFF     = "#1a1f26"
    INJ_OFF_LN  = DIMMED
    INJ_ON      = "#4d2a10"
    INJ_ON_LN   = ACCENT2

    PAD_L = 54
    PAD_R = 14
    PAD_T = 22
    PAD_B = 22
    GAP   = 6

    def __init__(self, parent):
        super().__init__(parent, width=self.W, height=self.H,
                         bg=PANEL, highlightthickness=1,
                         highlightbackground=BORDER)
        self._history = deque(maxlen=self.MAXPTS)
        self._draw_static()

    def _draw_static(self):
        pl = self.PAD_L
        pr = self.W - self.PAD_R
        pt = self.PAD_T
        pb = self.H - self.PAD_B
        mid          = (pt + pb) // 2
        self._t1_top = pt
        self._t1_bot = mid - self.GAP // 2
        self._t2_top = mid + self.GAP // 2
        self._t2_bot = pb
        self._pl     = pl
        self._pr     = pr
        for top, bot in ((self._t1_top, self._t1_bot), (self._t2_top, self._t2_bot)):
            self.create_rectangle(pl, top, pr, bot, outline=BORDER, fill=BG, width=1)
        cy1 = (self._t1_top + self._t1_bot) // 2
        cy2 = (self._t2_top + self._t2_bot) // 2
        self.create_text(pl - 4, cy1, text="VOTER",  anchor="e", fill=GREEN,   font=("Courier", 8, "bold"))
        self.create_text(pl - 4, cy2, text="INJECT", anchor="e", fill=ACCENT2, font=("Courier", 8, "bold"))
        self.create_text(pl, 8, text="TMR FAULT TIMELINE", anchor="w", fill=ACCENT, font=("Courier", 9, "bold"))
        self.create_text(pr, 8, text="GREEN=agree  RED=disagree  ORANGE=inject",
                         anchor="e", fill=SUBTEXT, font=("Courier", 7))
        self.create_line(pr, pt - 4, pr, pb + 4, fill=DIMMED, width=1, dash=(3, 3))
        self.create_text(pr, pb + 10, text="NOW", anchor="n", fill=DIMMED, font=("Courier", 7))

    def push(self, fail_flag: bool, faults_any: bool):
        self._history.append((fail_flag, faults_any))
        self._redraw()

    def _redraw(self):
        self.delete("graph")
        pts = list(self._history)
        n   = len(pts)
        if n == 0:
            return
        pl, pr = self._pl, self._pr
        bar_w  = max(1, (pr - pl) // self.MAXPTS)
        for i, (fail, inj) in enumerate(pts):
            x1 = pr - (n - i) * bar_w
            x2 = x1 + bar_w
            if x2 < pl:
                continue
            fill1 = self.VOTER_FAIL if fail else self.VOTER_OK
            line1 = self.VOTER_FL_LN if fail else self.VOTER_OK_LN
            self.create_rectangle(x1, self._t1_top + 1, x2, self._t1_bot,   fill=fill1, outline="", tags="graph")
            self.create_line(     x1, self._t1_top + 1, x2, self._t1_top + 1, fill=line1, width=2,   tags="graph")
            fill2 = self.INJ_ON    if inj else self.INJ_OFF
            line2 = self.INJ_ON_LN if inj else self.INJ_OFF_LN
            self.create_rectangle(x1, self._t2_top, x2, self._t2_bot - 1,   fill=fill2, outline="", tags="graph")
            self.create_line(     x1, self._t2_top, x2, self._t2_top,         fill=line2, width=2,   tags="graph")
        self.create_line(pr, self._t1_top, pr, self._t2_bot, fill=TEXT, width=1, tags="graph")


# ══════════════════════════════════════════════════════════════════════════════
#  Arc gauge widget
# ══════════════════════════════════════════════════════════════════════════════
class ArcGauge(tk.Canvas):
    SIZE = 130

    def __init__(self, parent, label, unit, min_val=0, max_val=100, color=ACCENT):
        super().__init__(parent, width=self.SIZE, height=self.SIZE + 20,
                         bg=PANEL, highlightthickness=0)
        self._label    = label
        self._unit     = unit
        self._min      = min_val
        self._max      = max_val
        self._color    = color
        self._value    = min_val
        self._prev_val = min_val
        self._draw()

    def set(self, value):
        v = max(self._min, min(self._max, value))
        if v != self._prev_val:
            self._value    = v
            self._prev_val = v
            self._draw()

    def _draw(self):
        self.delete("all")
        S, pad = self.SIZE, 14
        cx, cy = S // 2, S // 2 + 4
        r       = S // 2 - pad
        self.create_arc(cx - r, cy - r, cx + r, cy + r, start=220, extent=-260,
                        style="arc", outline=BORDER, width=8)
        frac   = (self._value - self._min) / max(1, self._max - self._min)
        extent = -int(frac * 260)
        if extent:
            self.create_arc(cx - r, cy - r, cx + r, cy + r, start=220, extent=extent,
                            style="arc", outline=self._color, width=8)
        self.create_text(cx, cy - 2,  text=f"{self._value:.0f}", fill=TEXT,    font=("Courier", 16, "bold"))
        self.create_text(cx, cy + 16, text=self._unit,            fill=SUBTEXT, font=("Courier", 9))
        self.create_text(cx, S + 12,  text=self._label,           fill=ACCENT,  font=("Courier", 9, "bold"))


# ══════════════════════════════════════════════════════════════════════════════
#  Status tile
# ══════════════════════════════════════════════════════════════════════════════
class StatusTile(tk.Frame):
    def __init__(self, parent, label):
        super().__init__(parent, bg=PANEL, highlightbackground=BORDER, highlightthickness=1)
        tk.Label(self, text=label, bg=PANEL, fg=SUBTEXT,
                 font=("Courier", 8, "bold")).pack(anchor="w", padx=10, pady=(6, 0))
        self._val = tk.Label(self, text="--", bg=PANEL, fg=TEXT,
                             font=("Courier", 18, "bold"))
        self._val.pack(anchor="w", padx=12, pady=(0, 6))
        self._cur_text  = "--"
        self._cur_color = TEXT

    def set(self, text, color=TEXT):
        if text != self._cur_text or color != self._cur_color:
            self._val.config(text=text, fg=color)
            self._cur_text  = text
            self._cur_color = color


# ══════════════════════════════════════════════════════════════════════════════
#  18-bit Fault Injection panel
# ══════════════════════════════════════════════════════════════════════════════
class FaultInjectPanel(tk.Frame):
    INSTANCES = [
        ("INSTANCE  A",  0),
        ("INSTANCE  B",  6),
        ("INSTANCE  C", 12),
    ]

    def __init__(self, parent, fpga: SerialFPGA):
        super().__init__(parent, bg=PANEL, highlightbackground=BORDER, highlightthickness=1)
        self._fpga     = fpga
        self._vars     = []
        self._status   = tk.StringVar(value="")
        self._after_id = None
        self._build()

    def _build(self):
        tk.Label(self, text="FAULT INJECTION REGISTER  (18-bit  |  PC -> FPGA)",
                 bg=PANEL, fg=ACCENT, font=("Courier", 9, "bold")
                 ).grid(row=0, column=0, columnspan=4, sticky="w", padx=10, pady=(8, 4))

        col_frame = tk.Frame(self, bg=PANEL)
        col_frame.grid(row=1, column=0, columnspan=4, padx=10, pady=(0, 6))

        for _, (title, bit_offset) in enumerate(self.INSTANCES):
            grp = tk.Frame(col_frame, bg=PANEL, highlightbackground=BORDER, highlightthickness=1)
            grp.pack(side="left", padx=(0, 10), pady=4, fill="y")
            tk.Label(grp, text=title, bg=PANEL, fg=ACCENT2, font=("Courier", 8, "bold")
                     ).grid(row=0, column=0, columnspan=2, padx=6, pady=(6, 2))
            for b in range(6):
                v = tk.BooleanVar(value=False)
                self._vars.append(v)
                tk.Checkbutton(grp, text=f"b{b + bit_offset}", variable=v,
                               bg=PANEL, fg=TEXT, selectcolor=PANEL,
                               activebackground=PANEL, activeforeground=ACCENT2,
                               font=("Courier", 8), command=self._on_change
                               ).grid(row=1 + b // 2, column=b % 2, sticky="w", padx=6, pady=1)

        btn_row = tk.Frame(self, bg=PANEL)
        btn_row.grid(row=2, column=0, columnspan=4, sticky="w", padx=10, pady=(0, 8))

        tk.Button(btn_row, text="  SEND FAULTS", command=self._send,
                  bg="#1c2128", fg=ACCENT2, activebackground="#2d1f1a", activeforeground=ACCENT2,
                  relief="flat", cursor="hand2", font=("Courier", 9, "bold"), padx=12, pady=5,
                  highlightbackground=ACCENT2, highlightthickness=1
                  ).pack(side="left", padx=(0, 8))

        tk.Button(btn_row, text="X  CLEAR ALL", command=self._clear,
                  bg="#1c2128", fg=SUBTEXT, activebackground="#1c2128", activeforeground=TEXT,
                  relief="flat", cursor="hand2", font=("Courier", 9), padx=10, pady=5,
                  highlightbackground=BORDER, highlightthickness=1
                  ).pack(side="left", padx=(0, 14))

        tk.Label(btn_row, textvariable=self._status,
                 bg=PANEL, fg=YELLOW, font=("Courier", 9)).pack(side="left")

        self._hex_var = tk.StringVar(value="mask: 0x00000  (A=0x00  B=0x00  C=0x00)")
        tk.Label(self, textvariable=self._hex_var,
                 bg=PANEL, fg=SUBTEXT, font=("Courier", 8)
                 ).grid(row=3, column=0, columnspan=4, sticky="w", padx=10, pady=(0, 8))

    def _mask(self) -> int:
        m = 0
        for i, v in enumerate(self._vars):
            if v.get():
                m |= (1 << i)
        return m

    def _on_change(self):
        m = self._mask()
        self._hex_var.set(
            f"mask: 0x{m:05X}  "
            f"(A=0x{m & 0x3F:02X}  "
            f"B=0x{(m >> 6) & 0x3F:02X}  "
            f"C=0x{(m >> 12) & 0x3F:02X})"
        )

    def _set_status(self, text):
        if self._after_id is not None:
            try:
                self.after_cancel(self._after_id)
            except Exception:
                pass
            self._after_id = None
        self._status.set(text)
        if text:
            self._after_id = self.after(2500, lambda: self._status.set(""))

    def _send(self):
        ok = self._fpga.send_fault_cmd(self._mask())
        self._set_status(f"Sent  0x{self._mask():05X}" if ok else "Not connected")

    def _clear(self):
        for v in self._vars:
            v.set(False)
        self._on_change()
        self._fpga.send_fault_cmd(0)
        self._set_status("Cleared")

    def get_mask(self) -> int:
        return self._mask()


# ══════════════════════════════════════════════════════════════════════════════
#  Connection bar
# ══════════════════════════════════════════════════════════════════════════════
class ConnectBar(tk.Frame):
    def __init__(self, parent, fpga: SerialFPGA, on_connect, on_disconnect):
        super().__init__(parent, bg=PANEL, highlightbackground=BORDER, highlightthickness=1)
        self._fpga          = fpga
        self._on_connect    = on_connect
        self._on_disconnect = on_disconnect

        tk.Label(self, text="PORT:", bg=PANEL, fg=SUBTEXT,
                 font=("Courier", 9, "bold")).pack(side="left", padx=(10, 4), pady=6)

        self._port_var = tk.StringVar()
        self._combo    = ttk.Combobox(self, textvariable=self._port_var,
                                      width=12, font=("Courier", 9))
        self._combo.pack(side="left", padx=(0, 6), pady=6)
        self._refresh_ports()

        tk.Button(self, text="↺", command=self._refresh_ports,
                  bg=PANEL, fg=SUBTEXT, relief="flat", cursor="hand2",
                  font=("Courier", 10), padx=4).pack(side="left", padx=(0, 8))

        self._conn_btn = tk.Button(self, text="CONNECT", command=self._toggle,
                                   bg="#1c2128", fg=GREEN, activebackground="#1c2128",
                                   activeforeground=GREEN, relief="flat", cursor="hand2",
                                   font=("Courier", 9, "bold"), padx=10, pady=3,
                                   highlightbackground=GREEN, highlightthickness=1)
        self._conn_btn.pack(side="left", padx=(0, 12))

        self._dot  = tk.Label(self, text="●", bg=PANEL, fg=DIMMED, font=("Courier", 11))
        self._dot.pack(side="left")
        self._stat = tk.Label(self, text="Disconnected", bg=PANEL, fg=SUBTEXT, font=("Courier", 9))
        self._stat.pack(side="left", padx=(4, 16))

        tk.Label(self, text="115 200 baud  8N1  6-byte telemetry frame",
                 bg=PANEL, fg=DIMMED, font=("Courier", 8)).pack(side="right", padx=10)

    def _refresh_ports(self):
        ports = SerialFPGA.list_ports()
        self._combo["values"] = ports
        if ports and not self._port_var.get():
            self._port_var.set(ports[0])

    def _toggle(self):
        if self._fpga.connected:
            self._fpga.disconnect()
            self._on_disconnect()
            self._conn_btn.config(text="CONNECT", fg=GREEN, highlightbackground=GREEN)
            self._dot.config(fg=DIMMED)
            self._stat.config(text="Disconnected", fg=SUBTEXT)
        else:
            port = self._port_var.get()
            ok   = self._fpga.connect(port)
            if ok:
                self._on_connect()
                self._conn_btn.config(text="DISCONNECT", fg=RED, highlightbackground=RED)
                self._dot.config(fg=GREEN)
                self._stat.config(text=f"Connected  {port}", fg=GREEN)
            else:
                self._stat.config(text=f"Failed: {port}", fg=RED)
                self._dot.config(fg=RED)
                self.after(3000, lambda: self._stat.config(text="Disconnected", fg=SUBTEXT))


# ══════════════════════════════════════════════════════════════════════════════
#  Main application
# ══════════════════════════════════════════════════════════════════════════════
class EVHub(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("EV Information System  --  TMR Fault Protection")
        self.configure(bg=BG)
        self.resizable(False, False)

        self._fpga        = SerialFPGA()
        self._fault_count = 0
        self._resend_tick = 0   # counts poll ticks; triggers periodic fault resend

        # Per-signal hysteresis (debounce noisy/false transitions)
        self._hyst_fail = HysteresisFilter(False)
        self._hyst_inj  = HysteresisFilter(False)
        self._hyst_reed = HysteresisFilter(False)

        # Rising-edge detection (post-hysteresis)
        self._prev_fail = False

        self._build_ui()
        self._poll()

    # ── Layout ──────────────────────────────────────────────────────────────
    def _build_ui(self):
        hdr = tk.Frame(self, bg=BG)
        hdr.pack(fill="x", padx=20, pady=(14, 4))
        tk.Label(hdr, text="EV  INFORMATION  HUB",
                 bg=BG, fg=ACCENT, font=("Courier", 15, "bold")).pack(side="left")
        self._clock_lbl = tk.Label(hdr, text="", bg=BG, fg=SUBTEXT, font=("Courier", 9))
        self._clock_lbl.pack(side="right")

        self._conn_bar = ConnectBar(self, self._fpga,
                                    on_connect=self._on_connect,
                                    on_disconnect=self._on_disconnect)
        self._conn_bar.pack(fill="x", padx=20, pady=4)

        tk.Frame(self, bg=BORDER, height=1).pack(fill="x", padx=20, pady=4)

        body = tk.Frame(self, bg=BG)
        body.pack(padx=20, pady=8)

        # ── Left: graph + stats ──────────────────────────────────────────────
        left = tk.Frame(body, bg=BG)
        left.grid(row=0, column=0, rowspan=2, padx=(0, 20), sticky="n")

        self._graph = FaultGraph(left)
        self._graph.pack()

        stats = tk.Frame(left, bg=PANEL, highlightbackground=BORDER, highlightthickness=1)
        stats.pack(fill="x", pady=(6, 0))

        for col, (lbl, attr, default_color) in enumerate([
            ("RAW BYTES",     "_raw_lbl",        SUBTEXT),
            ("PKTS RX",       "_rx_lbl",          ACCENT),
            ("FRAME ERR",     "_err_lbl",         SUBTEXT),
            ("FAULTS LOGGED", "_fault_count_lbl", ACCENT2),
        ]):
            tk.Label(stats, text=lbl, bg=PANEL, fg=SUBTEXT, font=("Courier", 7)).grid(
                row=0, column=col * 2, padx=(8 if col == 0 else 6, 2), pady=5, sticky="w")
            w = tk.Label(stats, text="0", bg=PANEL, fg=default_color, font=("Courier", 9, "bold"))
            w.grid(row=0, column=col * 2 + 1, padx=(0, 6), pady=5, sticky="w")
            setattr(self, attr, w)

        tk.Label(stats, text="LAST RX", bg=PANEL, fg=SUBTEXT, font=("Courier", 7)).grid(
            row=0, column=8, padx=(6, 2), pady=5, sticky="w")
        self._age_lbl = tk.Label(stats, text="--", bg=PANEL, fg=SUBTEXT, font=("Courier", 9, "bold"))
        self._age_lbl.grid(row=0, column=9, padx=(0, 8), pady=5, sticky="w")

        # ── Right: tiles + gauges ────────────────────────────────────────────
        right = tk.Frame(body, bg=BG)
        right.grid(row=0, column=1, sticky="n")

        temp_row = tk.Frame(right, bg=BG)
        temp_row.pack(fill="x", pady=(0, 6))
        self._temp_tile  = StatusTile(temp_row, "TEMPERATURE  (I2C sensor)")
        self._temp_tile.pack(side="left", fill="both", expand=True, padx=(0, 8))
        self._temp_gauge = ArcGauge(temp_row, "TEMP", "C", min_val=0, max_val=120, color="#ff6b6b")
        self._temp_gauge.pack(side="left")

        thr_row = tk.Frame(right, bg=BG)
        thr_row.pack(fill="x", pady=(0, 6))
        self._thr_tile  = StatusTile(thr_row, "ENCODER POSITION  enc_pos_rf  (0 – 200)")
        self._thr_tile.pack(side="left", fill="both", expand=True, padx=(0, 8))
        self._thr_gauge = ArcGauge(thr_row, "THROTTLE", "%", min_val=0, max_val=100, color=GREEN)
        self._thr_gauge.pack(side="left")

        self._trunk_tile = StatusTile(right, "REED SENSOR  reed_voted")
        self._trunk_tile.pack(fill="x", pady=(0, 6))

        self._fail_tile  = StatusTile(right, "TMR VOTER  fail_flag")
        self._fail_tile.pack(fill="x", pady=(0, 6))

        self._inj_tile   = StatusTile(right, "FAULT REGISTER  faults_any")
        self._inj_tile.pack(fill="x", pady=(0, 6))

        self._raw_tile   = StatusTile(right, "RAW  pkt[3]  {reed,fail,inj}")
        self._raw_tile.pack(fill="x")

        # ── Note about FPGA-side permanent fail_flag ─────────────────────────
        self._hw_warn = tk.Label(right, text="", bg=BG, fg=YELLOW,
                                 font=("Courier", 8), wraplength=400, justify="left")
        self._hw_warn.pack(fill="x", pady=(6, 0))

        tk.Frame(self, bg=BORDER, height=1).pack(fill="x", padx=20, pady=8)

        tk.Label(self, text="UART FAULT INJECTION  ->  18-bit register  (PC -> FPGA RX)",
                 bg=BG, fg=SUBTEXT, font=("Courier", 8, "bold")).pack(anchor="w", padx=20)
        self._inject = FaultInjectPanel(self, self._fpga)
        self._inject.pack(padx=20, pady=(4, 16), anchor="w")

    # ── Connection callbacks ─────────────────────────────────────────────────
    def _on_connect(self):
        self._fault_count = 0
        self._fault_count_lbl.config(text="0")
        self._hyst_fail.reset(False)
        self._hyst_inj.reset(False)
        self._hyst_reed.reset(False)
        self._prev_fail = False
        self._hw_warn.config(text="")
        self._resend_tick = 0
        # Send 4 consecutive clears.  The FPGA RX byte counter can be off by
        # at most 3 positions; 4 sends guarantee it realigns before the first
        # real command arrives, regardless of starting state.
        for _ in range(4):
            self._fpga.send_fault_cmd(0)

    def _on_disconnect(self):
        for tile in (self._temp_tile, self._thr_tile, self._trunk_tile,
                     self._fail_tile, self._inj_tile, self._raw_tile):
            tile.set("--")
        self._hw_warn.config(text="")

    # ── Polling loop ─────────────────────────────────────────────────────────
    def _poll(self):
        self._clock_lbl.config(text=time.strftime("%H:%M:%S"))

        rx_cnt, err_cnt, raw_bytes, last_rx_t = self._fpga.stats
        self._raw_lbl.config(text=str(raw_bytes))
        self._rx_lbl.config(text=str(rx_cnt))
        self._err_lbl.config(text=str(err_cnt), fg=(RED if err_cnt > 0 else SUBTEXT))

        if self._fpga.connected:
            if last_rx_t == 0.0:
                self._age_lbl.config(text="waiting...", fg=YELLOW)
            else:
                age_ms = int((time.monotonic() - last_rx_t) * 1000)
                if age_ms < 300:
                    age_txt, age_col = f"{age_ms} ms", GREEN
                elif age_ms < 1000:
                    age_txt, age_col = f"{age_ms} ms", YELLOW
                else:
                    age_txt, age_col = f"{age_ms//1000}.{(age_ms%1000)//100}s  STALE", RED
                self._age_lbl.config(text=age_txt, fg=age_col)
        else:
            self._age_lbl.config(text="--", fg=SUBTEXT)

        data = self._fpga.read()
        if data is not None:
            self._update_ui(data)

        # Periodically resend the current fault mask so the FPGA RX byte
        # counter re-locks even after line noise or a partial first packet.
        if self._fpga.connected:
            self._resend_tick += 1
            if self._resend_tick >= RESEND_INTERVAL:
                self._resend_tick = 0
                self._fpga.send_fault_cmd(self._inject.get_mask())

        self.after(UPDATE_MS, self._poll)

    def _update_ui(self, data: dict):
        # Feed raw signals through hysteresis filters.
        # Tiles show debounced state; graph shows raw for full fidelity.
        fail_disp = self._hyst_fail.update(data["fail_flag"])
        inj_disp  = self._hyst_inj.update(data["faults_any"])
        reed_disp = self._hyst_reed.update(data["trunk_open"])

        # Raw values → graph (unfiltered so every glitch is visible)
        self._graph.push(data["fail_flag"], data["faults_any"])

        # ── Temperature ──────────────────────────────────────────────────────
        t     = data["temperature"]
        t_col = GREEN if t < 50 else (YELLOW if t < 80 else RED)
        self._temp_tile.set(f"{t} C", t_col)
        self._temp_gauge.set(t)

        # ── Encoder / throttle ───────────────────────────────────────────────
        pos     = data["enc_pos"]
        pct     = round(pos / ENC_MAX * 100)
        pct_col = GREEN if pct < 70 else (YELLOW if pct < 90 else RED)
        self._thr_tile.set(f"{pct} %  (pos {pos})", pct_col)
        self._thr_gauge.set(pct)

        # ── Reed sensor ──────────────────────────────────────────────────────
        self._trunk_tile.set("TRIGGERED  [1]" if reed_disp else "CLEAR  [0]",
                             YELLOW if reed_disp else GREEN)

        # ── TMR voter fail — rising-edge detection (post-hysteresis) ─────────
        # Counting only on the rising edge means a sustained assertion counts
        # as ONE fault event, not one per poll cycle.
        rising_edge     = fail_disp and not self._prev_fail
        self._prev_fail = fail_disp

        if fail_disp:
            self._fail_tile.set("DISAGREE  !", RED)
            if rising_edge:
                self._fault_count += 1
                self._fault_count_lbl.config(text=str(self._fault_count))
        else:
            self._fail_tile.set("AGREE  OK", GREEN)

        # ── Persistent fail_flag warning (FPGA-side issue) ───────────────────
        # If fail_flag has been asserted continuously since connect without any
        # injection active, the issue is almost certainly in the FPGA's TMR
        # wrapper (AN mux counter skew between the three top instances) rather
        # than a Python parsing error or a genuine SEU.
        if fail_disp and not inj_disp and self._fault_count == 1 and rising_edge:
            self._hw_warn.config(
                text="⚠  FPGA NOTE: fail_flag is asserted with no injection active. "
                     "This is likely clock-routing skew between the 3 TMR top instances "
                     "causing permanent AN mux disagreement. "
                     "See top_tmr_wrapper.v — the AN counter in each replica must reset "
                     "to the same state, or AN should be excluded from the voter comparison.",
                fg=YELLOW
            )

        # ── Fault injection echo ─────────────────────────────────────────────
        mask = self._inject.get_mask()
        if inj_disp:
            self._inj_tile.set(f"ACTIVE  0x{mask:05X}", ACCENT2)
        else:
            self._inj_tile.set("INACTIVE  [0]", SUBTEXT)

        # ── Raw pkt[3] diagnostic ────────────────────────────────────────────
        s       = data["status_raw"]
        reed_b  = (s >> 2) & 1
        fail_b  = (s >> 1) & 1
        inj_b   =  s       & 1
        raw_col = ACCENT if (fail_b or inj_b) else SUBTEXT
        self._raw_tile.set(f"0x{s:02X}  r={reed_b} f={fail_b} i={inj_b}", raw_col)


# ── Entry point ────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    if not SERIAL_AVAILABLE:
        print("WARNING: pyserial not installed.")
        print("         Run:  pip install pyserial")
        print("         The GUI will open but cannot connect to hardware.\n")
    app = EVHub()
    app.mainloop()