import argparse
import bisect
from dataclasses import dataclass
from datetime import datetime
import math
import os
import struct
import sys
import time
import serial
import serial.tools.list_ports

AUTO_THETA_START = -math.pi
AUTO_THETA_END = math.pi
AUTO_MAX_EXP = 11
AUTO_MIN_EXP = 1
AUTO_NUM_SAMPLES = 1 << AUTO_MAX_EXP  # 2^16 = 65,536 deterministic samples across [-pi, +pi]

DEFAULT_PORT = "COM10"
BAUD_RATE = 115200
CMD_NOP = 0x00
CMD_CALC = 0x01
ZERO_GUARD = 1.0e-4

# ANSI color codes for console output (plain text is always written to .log files)
ANSI_RESET = "\033[0m"
ANSI_BOLD = "\033[1m"
ANSI_INIT = "\033[1;35m"     # Bold Magenta
ANSI_CONFIG = "\033[1;36m"   # Bold Cyan
ANSI_HOST = "\033[1;94m"     # Bold Bright Blue
ANSI_FPGA = "\033[1;92m"     # Bold Bright Green
ANSI_WARN = "\033[1;93m"     # Bold Bright Yellow
ANSI_ERROR = "\033[1;91m"    # Bold Bright Red


def _enable_win_ansi() -> bool:
  """Enable VT100 ANSI escape processing on Windows 10/11 consoles."""
  if os.name != "nt":
    return True
  try:
    import ctypes
    kernel32 = ctypes.windll.kernel32
    ok = True
    for handle_id in (-11, -12):  # STD_OUTPUT_HANDLE, STD_ERROR_HANDLE
      handle = kernel32.GetStdHandle(handle_id)
      mode = ctypes.c_uint32()
      if kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
        kernel32.SetConsoleMode(handle, mode.value | 0x0004)
    return ok
  except Exception:
    return False


@dataclass(frozen=True)
class CordicProfile:
  """Fixed-point scaling and UART wire-format profile for a CORDIC RTL revision."""

  name: str
  ang_frac: int
  out_frac: int
  in_bits: int
  desc: str
  frame_len: int = 3
  pkt_len: int = 4

  @property
  def ang_scale(self) -> int:
    return 1 << self.ang_frac

  @property
  def out_scale(self) -> int:
    return 1 << self.out_frac

  @property
  def in_min(self) -> int:
    return -(1 << (self.in_bits - 1))

  @property
  def in_max(self) -> int:
    return (1 << (self.in_bits - 1)) - 1

  @property
  def min_rad(self) -> float:
    return self.in_min / float(self.ang_scale)

  @property
  def max_rad(self) -> float:
    return self.in_max / float(self.ang_scale)

  @property
  def ang_q_str(self) -> str:
    return f"Q{self.in_bits - self.ang_frac}.{self.ang_frac}"

  @property
  def out_q_str(self) -> str:
    return f"Q{16 - self.out_frac if self.out_frac <= 14 else 4}.{self.out_frac}"

  @property
  def pack_fmt(self) -> str:
    """Struct format string for downlink command frame (3B short vs 5B int)."""
    return ">Bh" if self.frame_len == 3 else ">Bi"


PROFILES = {
    "uart_3b4b": CordicProfile(
        name="uart_3b4b",
        ang_frac=13,
        out_frac=14,
        in_bits=16,
        desc="16-bit Pure-UART (Q3.13 angle in / Q2.14 cos,sin out)",
        frame_len=3,
        pkt_len=4,
    ),
}


def wrap_angle_pi(theta: float) -> float:
  """Wrap angle in radians into [-pi, +pi)."""
  return (theta + math.pi) % (2.0 * math.pi) - math.pi


def _sv_fix(r: float, frac: int) -> int:
  """Match SystemVerilog cordic_pkg::fix() (round half away from zero)."""
  val = r * (1 << frac)
  if val >= 0.0:
    return int(math.floor(val + 0.5))
  return -int(math.floor(-val + 0.5))


class DemoLogger:
  """Dual colorized console + plain-text UTF-8 file logger."""

  def __init__(self, log_dir: str = "logs", use_color: bool = True):
    if hasattr(sys.stdout, "reconfigure"):
      sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    os.makedirs(log_dir, exist_ok=True)
    self.start_dt = datetime.now()
    ts = self.start_dt.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(log_dir, f"cordic_uart_demo_{ts}")
    candidate = f"{base}.log"
    suffix = 1
    while os.path.exists(candidate):
      candidate = f"{base}_{suffix}.log"
      suffix += 1
    self.log_path = candidate
    self._auto_run_count = 0
    self._fh = open(self.log_path, "w", encoding="utf-8", buffering=1)

    win_ok = _enable_win_ansi()
    no_color_env = bool(os.environ.get("NO_COLOR"))
    force_color = os.environ.get("FORCE_COLOR") == "1"
    self.use_color = bool(use_color and not no_color_env and win_ok and (sys.stdout.isatty() or force_color))

  def next_auto_run_id(self) -> int:
    self._auto_run_count += 1
    return self._auto_run_count

  def _emit(self, tag: str, color: str, message: str) -> None:
    plain_line = f"[{tag}] {message}"
    if self.use_color:
      console_msg = message
      if tag == "HOST PC" and "TX -->" in console_msg:
        console_msg = console_msg.replace("TX -->", f"{ANSI_HOST}TX -->{ANSI_RESET}", 1)
      elif tag == "FPGA   " and "RX <--" in console_msg:
        console_msg = console_msg.replace("RX <--", f"{ANSI_FPGA}RX <--{ANSI_RESET}", 1)
      print(f"{color}[{tag}]{ANSI_RESET} {console_msg}", flush=True)
    else:
      print(plain_line, flush=True)
    self._fh.write(plain_line + "\n")

  def init(self, message: str) -> None:
    self._emit("INIT   ", ANSI_INIT, message)

  def config(self, message: str) -> None:
    self._emit("CONFIG ", ANSI_CONFIG, message)

  def host(self, message: str) -> None:
    self._emit("HOST PC", ANSI_HOST, message)

  def fpga(self, message: str) -> None:
    self._emit("FPGA   ", ANSI_FPGA, message)

  def warn(self, message: str) -> None:
    self._emit("WARN   ", ANSI_WARN, message)

  def error(self, message: str) -> None:
    self._emit("ERROR  ", ANSI_ERROR, message)

  def section(self, title: str, border_char: str = "=", width: int = 78, color: str = ANSI_CONFIG) -> None:
    rule = "+" + (border_char * width) + "+"
    centered = f"|{title.center(width)}|"
    for line in (rule, centered, rule):
      if self.use_color:
        print(f"{color}{line}{ANSI_RESET}", flush=True)
      else:
        print(line, flush=True)
      self._fh.write(line + "\n")

  def raw(self, message: str, color: str = "") -> None:
    if self.use_color and color:
      print(f"{color}{message}{ANSI_RESET}", flush=True)
    else:
      print(message, flush=True)
    self._fh.write(message + "\n")

  def close(self) -> None:
    if not self._fh.closed:
      end_dt = datetime.now()
      duration_s = (end_dt - self.start_dt).total_seconds()
      rule = "+" + ("=" * 78) + "+"
      self.raw("")
      self.raw(rule, ANSI_INIT)
      self.init(
          f"End Time     : {end_dt.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]} "
          f"(Total Duration: {duration_s:.3f} s)"
      )
      self.raw(rule, ANSI_INIT)
      self._fh.flush()
      self._fh.close()


class ScalarErrorStats:
  """Streaming error accumulator for ED, WCE, MED, NMED, and MRED."""

  def __init__(self, range_span: float = 2.0):
    self.range_span = range_span
    self.count = 0
    self.nz_count = 0
    self.last_ed = 0.0
    self.wce = 0.0
    self.sum_ed = 0.0
    self.sum_rel = 0.0

  def update(self, approx: float, exact: float) -> None:
    ed = abs(approx - exact)
    self.count += 1
    self.last_ed = ed
    if ed > self.wce:
      self.wce = ed
    self.sum_ed += ed
    if abs(exact) > ZERO_GUARD:
      self.nz_count += 1
      self.sum_rel += ed / abs(exact)

  @property
  def ed(self) -> float:
    return self.last_ed

  @property
  def med(self) -> float:
    return (self.sum_ed / self.count) if self.count > 0 else 0.0

  @property
  def nmed(self) -> float:
    return self.med / self.range_span

  @property
  def mred(self) -> float:
    return (self.sum_rel / self.nz_count) if self.nz_count > 0 else 0.0


class ErrorMetricsTracker:
  """Tracks Cos and Sin live error metrics across an acquisition run."""

  def __init__(self):
    self.cos_stats = ScalarErrorStats(range_span=2.0)
    self.sin_stats = ScalarErrorStats(range_span=2.0)

  def update(self, cos_hw: float, sin_hw: float, cos_ref: float, sin_ref: float) -> None:
    self.cos_stats.update(cos_hw, cos_ref)
    self.sin_stats.update(sin_hw, sin_ref)

  @property
  def samples(self) -> int:
    return self.cos_stats.count


@dataclass
class AutoRunResult:
  samples: int
  theta_0: float
  theta_end: float
  elapsed_s: float
  tracker: ErrorMetricsTracker
  plot_png: str


def _is_interactive_backend(plt_mod) -> bool:
  """Return True when the active Matplotlib backend can open GUI windows."""
  backend = str(plt_mod.get_backend()).strip().lower()
  return backend not in ("agg", "svg", "pdf", "ps", "cairo", "template", "pgf")


def _format_pi_tick(val: float, _pos) -> str:
  """Format X-axis ticks at integer multiples of pi/2 cleanly."""
  k = round(val / (math.pi / 2.0))
  if abs(val - k * (math.pi / 2.0)) < 1e-6:
    if k == 0:
      return "0"
    if k == 1:
      return "π/2"
    if k == -1:
      return "-π/2"
    if k % 2 == 0:
      m = k // 2
      if m == 1:
        return "π"
      if m == -1:
        return "-π"
      return f"{m}π"
    return f"{k}π/2"
  return f"{val:.2f}"


def _select_uniform_indices(total_count: int, target_count: int) -> list:
  """Select up to target_count evenly spaced ascending indices spanning [0, total_count - 1]."""
  if total_count <= 0:
    return []
  m = min(max(1, target_count), total_count)
  if m == total_count:
    return list(range(total_count))
  if m == 1:
    return [0]
  return [int(round(j * (total_count - 1) / float(m - 1))) for j in range(m)]


def _compute_subset_stats(hw_vals: list, ref_vals: list, indices: list, np_mod=None) -> tuple:
  """Compute (wce, med, nmed, mred) matching ScalarErrorStats over selected sample indices."""
  if not indices:
    return 0.0, 0.0, 0.0, 0.0
  if np_mod is not None:
    if len(indices) == len(hw_vals):
      hw_a = np_mod.asarray(hw_vals, dtype=float)
      ref_a = np_mod.asarray(ref_vals, dtype=float)
    else:
      idx_a = np_mod.asarray(indices, dtype=int)
      hw_a = np_mod.asarray(hw_vals, dtype=float)[idx_a]
      ref_a = np_mod.asarray(ref_vals, dtype=float)[idx_a]
    ed = np_mod.abs(hw_a - ref_a)
    wce = float(np_mod.max(ed))
    med = float(np_mod.mean(ed))
    nmed = med / 2.0
    abs_ref = np_mod.abs(ref_a)
    nz_mask = abs_ref > ZERO_GUARD
    mred = float(np_mod.mean(ed[nz_mask] / abs_ref[nz_mask])) if bool(np_mod.any(nz_mask)) else 0.0
    return wce, med, nmed, mred
  wce = 0.0
  sum_ed = 0.0
  sum_rel = 0.0
  nz_cnt = 0
  for i in indices:
    ed = abs(hw_vals[i] - ref_vals[i])
    if ed > wce:
      wce = ed
    sum_ed += ed
    ar = abs(ref_vals[i])
    if ar > ZERO_GUARD:
      nz_cnt += 1
      sum_rel += ed / ar
  med = sum_ed / float(len(indices))
  return wce, med, med / 2.0, (sum_rel / float(nz_cnt)) if nz_cnt > 0 else 0.0


class SideBySideTrigPlotter:
  """Single-window 2-column Matplotlib plotter (SIN | COS) with k=1..16 selector & zoom lock."""

  def __init__(
      self,
      profile_name: str = "uart_3b4b",
      enable_plot: bool = True,
      logger: DemoLogger = None,
      total_samples: int = AUTO_NUM_SAMPLES,
  ):
    self.enable_plot = enable_plot
    self.profile_name = profile_name
    self._logger = logger
    self._interactive = False
    self._total_samples = max(1, int(total_samples))
    self._display_exp = AUTO_MAX_EXP
    self.thetas = []
    self.cos_hw = []
    self.cos_ref = []
    self.sin_hw = []
    self.sin_ref = []
    self.thetas_fine = []
    self.cos_ref_fine = []
    self.sin_ref_fine = []
    self._disp_indices = []
    self._disp_thetas = []
    self._stats_cache = {}
    self._last_tracker = None
    self._fine_substeps = 1 if self._total_samples >= 512 else 8
    self._plt = None
    self._mticker = None
    self._np = None
    self._draw_every = max(1, self._total_samples // 16)
    self._fig = None
    self._ax_sin = None
    self._ax_cos = None
    self._suptitle = None
    self._legend = None
    self._slider_ax = None
    self._slider = None
    self._subplots = {}
    self._user_zoomed = {"sin": False, "cos": False}
    self._closed = False
    self._active_drag_key = None

    if not enable_plot:
      return

    try:
      from matplotlib.patches import FancyBboxPatch
      import matplotlib.pyplot as plt
      import matplotlib.ticker as mticker
      from matplotlib.widgets import Slider
    except ImportError as exc:
      msg = (
          f"matplotlib not installed ({exc}) — running without live plot "
          f"(install via: ./run_demo_uart_win.sh --install-deps or pip install matplotlib)"
      )
      if logger is not None:
        logger.warn(msg)
      else:
        print(f"[WARN   ] {msg}", flush=True)
      self.enable_plot = False
      return

    try:
      import numpy as np
    except ImportError:
      np = None

    self._plt = plt
    self._mticker = mticker
    self._np = np
    backend = plt.get_backend()
    self._interactive = _is_interactive_backend(plt)

    if not self._interactive:
      warn_msg = (
          f"Matplotlib backend '{backend}' is non-interactive — no GUI window will open "
          f"(PNG file will still be saved; run ./run_demo_uart_win.sh for Windows TkAgg GUI)."
      )
      if logger is not None:
        logger.warn(warn_msg)
      else:
        print(f"[WARN   ] {warn_msg}", flush=True)

    plt.ion()

    fig_title = "CORDIC PIPELINE"
    if plt.fignum_exists(fig_title):
      plt.close(fig_title)

    fig, (ax_sin, ax_cos) = plt.subplots(1, 2, num=fig_title, figsize=(15.0, 7.6))
    self._fig = fig
    self._ax_sin = ax_sin
    self._ax_cos = ax_cos
    self._suptitle = fig.suptitle(
        "CORDIC PIPELINE",
        x=0.518,
        y=0.972,
        fontsize=13.5,
        fontweight="bold",
        color="#0f172a",
    )

    self._subplots["sin"] = self._init_subplot(
        key="sin",
        ax=ax_sin,
        title="Sin(θ)",
        ylabel="Sin(θ)",
        ref_label="Red Line: Y Exact (Ideal Reference)",
        hw_label="Blue Line: Y Approx (FPGA CORDIC Digital)",
    )
    self._subplots["cos"] = self._init_subplot(
        key="cos",
        ax=ax_cos,
        title="Cos(θ)",
        ylabel="Cos(θ)",
        ref_label="Red Line: Y Exact (Ideal Reference)",
        hw_label="Blue Line: Y Approx (FPGA CORDIC Digital)",
    )
    self._legend = fig.legend(
        handles=[self._subplots["sin"]["l_ref"], self._subplots["sin"]["l_hw"]],
        loc="upper center",
        bbox_to_anchor=(0.518, 0.934),
        ncol=2,
        frameon=True,
        fontsize=9.3,
        framealpha=0.98,
        edgecolor="#cbd5e1",
        facecolor="#f8fafc",
        borderpad=0.45,
        handlelength=2.4,
    )
    fig.subplots_adjust(left=0.065, right=0.97, top=0.825, bottom=0.32, wspace=0.16)

    footer_panel = FancyBboxPatch(
        (0.14, 0.020),
        0.756,
        0.088,
        boxstyle="round,pad=0.0,rounding_size=0.010",
        mutation_aspect=15.0 / 7.6,
        transform=fig.transFigure,
        facecolor="#f8fafc",
        edgecolor="#cbd5e1",
        linewidth=1.0,
        zorder=0,
    )
    fig.add_artist(footer_panel)

    self._slider_ax = fig.add_axes([0.230, 0.060, 0.450, 0.024], facecolor="none")
    self._slider = Slider(
        ax=self._slider_ax,
        label="Points (k)  ",
        valmin=AUTO_MIN_EXP,
        valmax=AUTO_MAX_EXP,
        valinit=self._display_exp,
        valstep=1,
        color="#2563eb",
        track_color="#cbd5e1",
        initcolor="none",
        handle_style={
            "size": 12,
            "facecolor": "#ffffff",
            "edgecolor": "#1d4ed8",
            "edgewidth": 2.0,
        },
    )
    x_trans = self._slider_ax.get_xaxis_transform()
    for tick_k in range(AUTO_MIN_EXP, AUTO_MAX_EXP + 1):
      self._slider_ax.plot(
          [tick_k, tick_k],
          [0.02, 0.22],
          transform=x_trans,
          color="#94a3b8",
          linewidth=0.8,
          clip_on=False,
      )
      self._slider_ax.text(
          tick_k,
          -0.14,
          str(tick_k),
          transform=x_trans,
          ha="center",
          va="top",
          fontsize=8.0,
          color="#475569",
          clip_on=False,
      )
    self._slider.label.set_fontsize(9.4)
    self._slider.label.set_fontweight("bold")
    self._slider.label.set_color("#1e293b")
    self._slider.valtext.set_position((1.035, 0.5))
    self._slider.valtext.set_fontsize(9.1)
    self._slider.valtext.set_family("monospace")
    self._slider.valtext.set_fontweight("bold")
    self._slider.valtext.set_color("#1e3a8a")
    self._slider.valtext.set_bbox(
        dict(
            boxstyle="round,pad=0.32",
            facecolor="#eff6ff",
            edgecolor="#93c5fd",
            linewidth=0.9,
        )
    )
    self._slider.valtext.set_text(self._format_exp_label(self._display_exp, 0))
    self._slider.on_changed(self._on_exp_changed)

    self._attach_events()
    if self._interactive:
      self._position_and_show_window()

  @staticmethod
  def _format_exp_label(exp_k: int, shown_n: int) -> str:
    target_n = 1 << exp_k
    if shown_n > 0 and shown_n < target_n:
      return f"k = {exp_k} => {shown_n:,}/{target_n:,} points"
    return f"k = {exp_k} => {target_n:,} points"

  def set_display_exp(self, exp_k: int) -> None:
    """Update displayed sample density to 2^k points (k in 1..16) and recompute HUD stats."""
    clamped = max(AUTO_MIN_EXP, min(AUTO_MAX_EXP, int(exp_k)))
    if self._slider is not None:
      if int(round(self._slider.val)) != clamped:
        self._slider.set_val(clamped)
      else:
        self._display_exp = clamped
        self._refresh_display()
    else:
      self._display_exp = clamped
      self._refresh_display()

  def _on_exp_changed(self, val: float) -> None:
    new_k = max(AUTO_MIN_EXP, min(AUTO_MAX_EXP, int(round(val))))
    self._display_exp = new_k
    for st in self._subplots.values():
      st["sel_marker"].set_visible(False)
      st["ed_annot"].set_visible(False)
      st["selected_idx"] = None
    self._refresh_display()

  def _set_default_xaxis_ticks(self, ax) -> None:
    if self._mticker is None:
      return
    ax.xaxis.set_major_locator(self._mticker.MultipleLocator(math.pi / 2.0))
    ax.xaxis.set_major_formatter(self._mticker.FuncFormatter(_format_pi_tick))

  def _init_subplot(
      self,
      key: str,
      ax,
      title: str,
      ylabel: str,
      ref_label: str,
      hw_label: str,
  ) -> dict:
    default_xlim = (AUTO_THETA_START, AUTO_THETA_END)
    default_ylim = (-1.05, 1.05)
    ax.set_title(title, fontsize=11.5, fontweight="bold", color="#0f172a", pad=8)
    ax.set_xlabel("Angle θ (rad)", fontsize=9.8, color="#1e293b", labelpad=4)
    ax.set_ylabel(ylabel, fontsize=9.8, color="#1e293b")
    ax.set_xlim(*default_xlim)
    ax.set_ylim(*default_ylim)
    self._set_default_xaxis_ticks(ax)
    ax.grid(True, linestyle=":", color="#cbd5e1", alpha=0.75)
    ax.axhline(0.0, color="#94a3b8", linewidth=0.8, alpha=0.55, zorder=1)
    ax.axvline(0.0, color="#94a3b8", linewidth=0.8, alpha=0.55, zorder=1)
    for spine in ax.spines.values():
      spine.set_color("#64748b")
      spine.set_linewidth(0.9)

    dense = self._total_samples > 256
    ref_lw = 2.0 if dense else 1.8
    hw_lw = 1.35 if dense else 1.5
    hw_marker = "None" if dense else "o"
    hw_ms = 0.0 if dense else 2.4

    (l_ref,) = ax.plot(
        [], [], color="#dc2626", linestyle="-", linewidth=ref_lw, label=ref_label, zorder=3
    )
    (l_hw,) = ax.plot(
        [],
        [],
        color="#2563eb",
        linestyle="-",
        drawstyle="steps-post",
        marker=hw_marker,
        markersize=hw_ms,
        linewidth=hw_lw,
        label=hw_label,
        zorder=4,
    )

    (sel_marker,) = ax.plot(
        [],
        [],
        marker="o",
        markersize=7.5,
        markerfacecolor="#facc15",
        markeredgecolor="#b45309",
        markeredgewidth=1.6,
        linestyle="None",
        zorder=11,
        visible=False,
    )
    ed_annot = ax.annotate(
        "",
        xy=(0.0, 0.0),
        xytext=(14, 14),
        textcoords="offset points",
        fontsize=8.3,
        family="monospace",
        ha="left",
        va="bottom",
        zorder=12,
        visible=False,
        bbox=dict(
            boxstyle="round,pad=0.35",
            facecolor="#fffbeb",
            edgecolor="#d97706",
            alpha=0.95,
        ),
        arrowprops=dict(arrowstyle="->", color="#d97706", lw=1.2),
    )

    hud = ax.text(
        1.0,
        -0.155,
        "Waiting for data...",
        transform=ax.transAxes,
        ha="right",
        va="top",
        multialignment="left",
        fontsize=8.6,
        family="monospace",
        color="#0f172a",
        zorder=10,
        bbox=dict(
            boxstyle="round,pad=0.42",
            facecolor="#f8fafc",
            edgecolor="#94a3b8",
            linewidth=0.9,
            alpha=0.98,
        ),
    )

    state = {
        "key": key,
        "ax": ax,
        "l_ref": l_ref,
        "l_hw": l_hw,
        "hud": hud,
        "sel_marker": sel_marker,
        "ed_annot": ed_annot,
        "selected_idx": None,
        "user_zoomed": False,
        "default_xlim": default_xlim,
        "default_ylim": default_ylim,
    }
    self._set_user_zoomed(state, False)
    return state

  def _position_and_show_window(self) -> None:
    """Position the single 2-column window cleanly on screen and raise it."""
    fig = self._fig
    if fig is None:
      return
    mgr = getattr(fig.canvas, "manager", None)
    if mgr is None:
      return
    try:
      win = getattr(mgr, "window", None)
      if win is not None and hasattr(win, "wm_geometry"):
        try:
          win.update_idletasks()
        except Exception:
          pass
        screen_w = int(win.winfo_screenwidth()) if hasattr(win, "winfo_screenwidth") else 1600
        screen_h = int(win.winfo_screenheight()) if hasattr(win, "winfo_screenheight") else 900
        req_w = int(win.winfo_reqwidth()) if hasattr(win, "winfo_reqwidth") else 1500
        req_h = int(win.winfo_reqheight()) if hasattr(win, "winfo_reqheight") else 760
        if req_w > screen_w - 40 or req_h > screen_h - 100:
          w = min(req_w, max(960, screen_w - 40))
          h = min(req_h, max(460, screen_h - 100))
          win.wm_geometry(f"{w}x{h}+20+30")
        else:
          x = max(10, (screen_w - req_w) // 2) if req_w > 300 else 30
          win.wm_geometry(f"+{x}+40")
    except Exception:
      pass
    try:
      if hasattr(mgr, "show"):
        mgr.show()
    except Exception:
      pass
    try:
      fig.canvas.draw_idle()
      fig.canvas.flush_events()
    except Exception:
      pass

  def _set_user_zoomed(self, state: dict, zoomed: bool) -> None:
    state["user_zoomed"] = bool(zoomed)
    self._user_zoomed[state["key"]] = bool(zoomed)
    if self._fig is not None:
      self._fig._user_zoomed = any(self._user_zoomed.values())

  def _subplot_for_axes(self, ax):
    if ax is None:
      return None
    for state in self._subplots.values():
      if state["ax"] is ax:
        return state
    return None

  def _get_toolbar(self):
    if self._fig is None:
      return None
    canvas = self._fig.canvas
    toolbar = getattr(canvas, "toolbar", None)
    if toolbar is None:
      toolbar = getattr(getattr(canvas, "manager", None), "toolbar", None)
    return toolbar

  def _is_toolbar_zoom_or_pan(self) -> bool:
    toolbar = self._get_toolbar()
    if toolbar is None:
      return False
    mode_str = str(getattr(toolbar, "mode", "")).strip().lower()
    if not mode_str or mode_str == "none":
      return False
    return ("zoom" in mode_str) or ("pan" in mode_str)

  def _apply_zoom(self, state: dict, scale: float, cx=None, cy=None) -> None:
    ax = state["ax"]
    x0, x1 = ax.get_xlim()
    y0, y1 = ax.get_ylim()
    if cx is None:
      cx = 0.5 * (x0 + x1)
    if cy is None:
      cy = 0.5 * (y0 + y1)
    new_x0 = cx - (cx - x0) * scale
    new_x1 = cx + (x1 - cx) * scale
    new_y0 = cy - (cy - y0) * scale
    new_y1 = cy + (y1 - cy) * scale
    ax.set_xlim(new_x0, new_x1)
    ax.set_ylim(new_y0, new_y1)
    if self._mticker is not None:
      if (new_x1 - new_x0) < (math.pi / 2.0):
        ax.xaxis.set_major_locator(self._mticker.AutoLocator())
        ax.xaxis.set_major_formatter(self._mticker.ScalarFormatter(useOffset=False))
      else:
        self._set_default_xaxis_ticks(ax)
    self._set_user_zoomed(state, True)
    if self._fig is not None:
      self._fig.canvas.draw_idle()

  def _reset_zoom(self, state: dict) -> None:
    self._set_user_zoomed(state, False)
    ax = state["ax"]
    ax.set_xlim(*state["default_xlim"])
    ax.set_ylim(*state["default_ylim"])
    self._set_default_xaxis_ticks(ax)
    if self._fig is not None:
      self._fig.canvas.draw_idle()

  def _clear_point_ed(self, state: dict) -> None:
    state["sel_marker"].set_visible(False)
    state["ed_annot"].set_visible(False)
    state["selected_idx"] = None
    if self._fig is not None:
      self._fig.canvas.draw_idle()

  def _show_point_ed(self, state: dict, idx: int) -> None:
    if not self.thetas or idx < 0 or idx >= len(self.thetas):
      return
    ax = state["ax"]
    theta_i = self.thetas[idx]
    if state["key"] == "sin":
      y_hw, y_ref = self.sin_hw[idx], self.sin_ref[idx]
    else:
      y_hw, y_ref = self.cos_hw[idx], self.cos_ref[idx]
    ed_val = abs(y_hw - y_ref)

    state["sel_marker"].set_data([theta_i], [y_hw])
    state["sel_marker"].set_visible(True)

    x0, x1 = ax.get_xlim()
    y0, y1 = ax.get_ylim()
    x_mid = 0.5 * (x0 + x1)
    y_mid = 0.5 * (y0 + y1)
    dx = -14 if theta_i >= x_mid else 14
    ha = "right" if theta_i >= x_mid else "left"
    dy = -16 if y_hw >= y_mid else 16
    va = "top" if y_hw >= y_mid else "bottom"

    annot = state["ed_annot"]
    annot.xy = (theta_i, y_hw)
    annot.set_position((dx, dy))
    annot.set_ha(ha)
    annot.set_va(va)
    annot.set_text(
        f"#{idx + 1}  θ = {theta_i:+.4f} rad\n"
        f"Y (Approx) = {y_hw:+.5f}\n"
        f"Y (Exact)  = {y_ref:+.5f}\n"
        f"ED         = {ed_val:.7f}"
    )
    annot.set_visible(True)
    state["selected_idx"] = idx
    if self._fig is not None:
      self._fig.canvas.draw_idle()

  def _pick_nearest_point(self, state: dict, event, max_dist_px: float = 35.0):
    if not self.thetas or event.x is None or event.y is None:
      return None
    ax = state["ax"]
    y_arr = self.sin_hw if state["key"] == "sin" else self.cos_hw
    disp_indices = self._disp_indices if self._disp_indices else list(range(len(self.thetas)))
    disp_thetas = self._disp_thetas if self._disp_thetas else self.thetas
    n_disp = len(disp_indices)
    if n_disp >= 2 and disp_thetas[0] <= disp_thetas[-1]:
      x_lo, x_hi = sorted(ax.get_xlim())
      lo = max(0, bisect.bisect_left(disp_thetas, x_lo) - 2)
      hi = min(n_disp, bisect.bisect_right(disp_thetas, x_hi) + 2)
      cand_pos = range(lo, hi)
    else:
      cand_pos = range(n_disp)
    if not cand_pos:
      return None
    cand_idxs = [disp_indices[p] for p in cand_pos]
    pts_data = [(self.thetas[i], y_arr[i]) for i in cand_idxs]
    pts_px = ax.transData.transform(pts_data)
    best_idx = None
    best_dist = max_dist_px
    for idx, (px, py) in zip(cand_idxs, pts_px):
      d = math.hypot(float(px) - float(event.x), float(py) - float(event.y))
      if d <= best_dist:
        best_dist = d
        best_idx = idx
    return best_idx

  def _attach_events(self) -> None:
    fig = self._fig
    canvas = fig.canvas

    def on_scroll(event):
      if getattr(event, "button", None) == "up" or getattr(event, "step", 0) > 0:
        scale = 0.8
        step_k = 1
      elif getattr(event, "button", None) == "down" or getattr(event, "step", 0) < 0:
        scale = 1.25
        step_k = -1
      else:
        return
      inax = getattr(event, "inaxes", None)
      if self._slider_ax is not None and inax is self._slider_ax:
        self.set_display_exp(self._display_exp + step_k)
        return
      target = self._subplot_for_axes(inax)
      if target is not None and event.xdata is not None and event.ydata is not None:
        self._apply_zoom(target, scale, event.xdata, event.ydata)
      elif target is not None:
        self._apply_zoom(target, scale)
      else:
        for st in self._subplots.values():
          self._apply_zoom(st, scale)

    def on_key(event):
      key = str(getattr(event, "key", "") or "").lower()
      target = self._subplot_for_axes(getattr(event, "inaxes", None))
      if key in ("+", "="):
        if target is not None and event.xdata is not None and event.ydata is not None:
          self._apply_zoom(target, 0.8, event.xdata, event.ydata)
        elif target is not None:
          self._apply_zoom(target, 0.8)
        else:
          for st in self._subplots.values():
            self._apply_zoom(st, 0.8)
      elif key in ("-", "_"):
        if target is not None and event.xdata is not None and event.ydata is not None:
          self._apply_zoom(target, 1.25, event.xdata, event.ydata)
        elif target is not None:
          self._apply_zoom(target, 1.25)
        else:
          for st in self._subplots.values():
            self._apply_zoom(st, 1.25)
      elif key in ("r", "home"):
        if target is not None:
          self._reset_zoom(target)
        else:
          for st in self._subplots.values():
            self._reset_zoom(st)
      elif key in ("left", "["):
        self.set_display_exp(self._display_exp - 1)
      elif key in ("right", "]"):
        self.set_display_exp(self._display_exp + 1)
      elif key == "escape":
        if target is not None:
          self._clear_point_ed(target)
        else:
          for st in self._subplots.values():
            self._clear_point_ed(st)

    def on_button_press(event):
      self._hook_toolbar_home()
      target = self._subplot_for_axes(getattr(event, "inaxes", None))
      if self._is_toolbar_zoom_or_pan():
        if target is not None:
          self._active_drag_key = target["key"]
          self._set_user_zoomed(target, True)
        return
      if target is not None:
        btn = getattr(event, "button", None)
        if btn == 1:
          idx = self._pick_nearest_point(target, event)
          if idx is not None:
            self._show_point_ed(target, idx)
          else:
            self._clear_point_ed(target)
        elif btn == 3:
          self._clear_point_ed(target)

    def on_button_release(event):
      self._hook_toolbar_home()
      if self._is_toolbar_zoom_or_pan():
        if self._active_drag_key in self._subplots:
          self._set_user_zoomed(self._subplots[self._active_drag_key], True)
        else:
          target = self._subplot_for_axes(getattr(event, "inaxes", None))
          if target is not None:
            self._set_user_zoomed(target, True)
          else:
            for st in self._subplots.values():
              self._set_user_zoomed(st, True)
      self._active_drag_key = None

    def on_close(_event):
      self._closed = True

    canvas.mpl_connect("scroll_event", on_scroll)
    canvas.mpl_connect("key_press_event", on_key)
    canvas.mpl_connect("button_press_event", on_button_press)
    canvas.mpl_connect("button_release_event", on_button_release)
    canvas.mpl_connect("close_event", on_close)
    self._hook_toolbar_home()

  def _hook_toolbar_home(self) -> None:
    toolbar = self._get_toolbar()
    if toolbar is not None and hasattr(toolbar, "home") and not getattr(toolbar, "_cordic_home_hooked", False):
      orig_home = toolbar.home

      def wrapped_home(*args, **kwargs):
        res = orig_home(*args, **kwargs)
        for st in self._subplots.values():
          self._reset_zoom(st)
        return res

      toolbar.home = wrapped_home
      toolbar._cordic_home_hooked = True

  @property
  def all_closed(self) -> bool:
    if not self.enable_plot or self._fig is None or self._plt is None:
      return False
    if not self._closed and not self._plt.fignum_exists(self._fig.number):
      self._closed = True
    return self._closed

  def update(
      self,
      theta: float,
      cos_hw: float,
      sin_hw: float,
      cos_ref: float,
      sin_ref: float,
      tracker: ErrorMetricsTracker,
      force_draw: bool = False,
  ) -> None:
    if self.thetas and self._fine_substeps > 1:
      theta_prev = self.thetas[-1]
      for step_idx in range(1, self._fine_substeps):
        frac = step_idx / float(self._fine_substeps)
        t_interp = theta_prev + frac * (theta - theta_prev)
        self.thetas_fine.append(t_interp)
        self.cos_ref_fine.append(math.cos(t_interp))
        self.sin_ref_fine.append(math.sin(t_interp))
    self.thetas_fine.append(theta)
    self.cos_ref_fine.append(math.cos(theta))
    self.sin_ref_fine.append(math.sin(theta))

    self.thetas.append(theta)
    self.cos_hw.append(cos_hw)
    self.cos_ref.append(cos_ref)
    self.sin_hw.append(sin_hw)
    self.sin_ref.append(sin_ref)

    if not self.enable_plot or self._plt is None or self.all_closed:
      return

    if not force_draw and (tracker.samples % self._draw_every != 0):
      return

    self._redraw(tracker)

  def _refresh_display(self, tracker: ErrorMetricsTracker = None) -> None:
    if tracker is not None:
      self._last_tracker = tracker

    if not self.enable_plot or self._plt is None or self.all_closed:
      return

    if not self.thetas:
      if self._slider is not None:
        self._slider.valtext.set_text(self._format_exp_label(self._display_exp, 0))
      return

    n_total = len(self.thetas)
    target_n = 1 << self._display_exp
    indices = _select_uniform_indices(n_total, target_n)
    self._disp_indices = indices
    m = len(indices)

    if m == n_total:
      disp_th = self.thetas
      disp_sin_hw = self.sin_hw
      disp_cos_hw = self.cos_hw
    else:
      disp_th = [self.thetas[i] for i in indices]
      disp_sin_hw = [self.sin_hw[i] for i in indices]
      disp_cos_hw = [self.cos_hw[i] for i in indices]
    self._disp_thetas = disp_th

    show_markers = m <= 256
    hw_marker = "o" if show_markers else "None"
    hw_ms = 3.2 if show_markers else 0.0
    hw_lw = 1.6 if show_markers else 1.35

    cache_key = (self._display_exp, n_total)
    if (
        m == n_total
        and self._last_tracker is not None
        and self._last_tracker.samples == n_total
    ):
      s_st = self._last_tracker.sin_stats
      c_st = self._last_tracker.cos_stats
      sin_metrics = (s_st.wce, s_st.med, s_st.nmed, s_st.mred)
      cos_metrics = (c_st.wce, c_st.med, c_st.nmed, c_st.mred)
    elif cache_key in self._stats_cache:
      sin_metrics, cos_metrics = self._stats_cache[cache_key]
    else:
      sin_metrics = _compute_subset_stats(self.sin_hw, self.sin_ref, indices, self._np)
      cos_metrics = _compute_subset_stats(self.cos_hw, self.cos_ref, indices, self._np)
      self._stats_cache[cache_key] = (sin_metrics, cos_metrics)

    sin_state = self._subplots["sin"]
    cos_state = self._subplots["cos"]

    if self._suptitle is not None:
      self._suptitle.set_text("CORDIC PIPELINE")

    for st, y_ref_fine, disp_hw, metrics in (
        (sin_state, self.sin_ref_fine, disp_sin_hw, sin_metrics),
        (cos_state, self.cos_ref_fine, disp_cos_hw, cos_metrics),
    ):
      st["l_ref"].set_data(self.thetas_fine, y_ref_fine)
      st["l_hw"].set_data(disp_th, disp_hw)
      st["l_hw"].set_marker(hw_marker)
      st["l_hw"].set_markersize(hw_ms)
      st["l_hw"].set_linewidth(hw_lw)
      if not st["user_zoomed"]:
        st["ax"].set_xlim(*st["default_xlim"])
        st["ax"].set_ylim(*st["default_ylim"])
      wce_v, med_v, nmed_v, mred_v = metrics
      st["hud"].set_text(
          f"WCE  = {wce_v:.7f}\n"
          f"MED  = {med_v:.7f}\n"
          f"NMED = {nmed_v:.7f}\n"
          f"MRED = {mred_v:.7f}"
      )

    if self._slider is not None:
      self._slider.valtext.set_text(self._format_exp_label(self._display_exp, m))

    self._fig.canvas.draw_idle()
    if self._interactive:
      try:
        self._fig.canvas.flush_events()
      except Exception:
        pass

  def _redraw(self, tracker: ErrorMetricsTracker) -> None:
    self._refresh_display(tracker)

  def finalize(
      self,
      tracker: ErrorMetricsTracker,
      save_path: str = "",
      keep_open: bool = True,
  ) -> None:
    if (
        not self.enable_plot
        or self._plt is None
        or self._fig is None
        or not self.thetas
        or self.all_closed
    ):
      return

    self._redraw(tracker)

    if save_path:
      out_dir = os.path.dirname(os.path.abspath(save_path))
      if out_dir:
        os.makedirs(out_dir, exist_ok=True)
      self._fig.savefig(save_path, dpi=150)

    if keep_open and self._interactive and not self.all_closed:
      msg = (
          "Sweep complete! Plot window (SIN | COS) open for inspection "
          "(Slider/Left/Right=k points, Click point=ED, Scroll/+/-/Toolbar=Zoom, r=Reset). "
          "Close window or press Ctrl+C to return to menu..."
      )
      if self._logger is not None:
        self._logger.host(msg)
      else:
        print(f"[HOST PC] {msg}", flush=True)
      try:
        while not self.all_closed:
          if self._fig is not None and self._plt.fignum_exists(self._fig.number):
            try:
              self._fig.canvas.flush_events()
            except Exception:
              pass
          time.sleep(0.02)
      except KeyboardInterrupt:
        if self._logger is not None:
          self._logger.host("Ctrl+C received: closing plot window and returning to menu.")
        self._plt.close("all")

    self._plt.ioff()


class MockCordicSerial:
  """Bit-accurate offline serial mock modeling the 16-bit pure-UART CORDIC."""

  def __init__(self, profile: CordicProfile):
    self.profile = profile
    self._rx_buf = bytearray()
    self._iters = 14
    self._guard = 2
    self._k_gain = 1.0
    for i in range(self._iters):
      self._k_gain *= math.sqrt(1.0 + 2.0 ** (-2 * i))
    self._inv_k = 1.0 / self._k_gain
    self._zf = profile.out_frac + self._guard
    self._pio2 = _sv_fix(math.pi / 2.0, self._zf)
    self._gain = _sv_fix(self._inv_k, self._zf)
    self._thr = _sv_fix(math.pi, self._zf)
    self._sub = _sv_fix(2.0 * math.pi, self._zf)
    self._atan_vec = [_sv_fix(math.atan(2.0 ** (-i)), self._zf) for i in range(self._iters)]

  def _cordic_fixed(self, phi_code: int) -> tuple:
    p = self.profile
    shl = self._zf - p.ang_frac
    phi_rad = (phi_code >> (-shl)) if shl < 0 else (phi_code << shl)

    if phi_rad > self._thr:
      phi_rad -= self._sub
    elif phi_rad < -self._thr:
      phi_rad += self._sub

    if phi_rad > self._pio2:
      x, y, z = 0, self._gain, phi_rad - self._pio2
    elif phi_rad < -self._pio2:
      x, y, z = 0, -self._gain, phi_rad + self._pio2
    else:
      x, y, z = self._gain, 0, phi_rad

    for i in range(self._iters):
      atan_i = self._atan_vec[i]
      dx = x >> i
      dy = y >> i
      if z >= 0:
        x, y, z = x - dy, y + dx, z - atan_i
      else:
        x, y, z = x + dy, y - dx, z + atan_i

    if self._guard > 0:
      rnd = (1 << self._guard) >> 1
      cos_q = (x + rnd) >> self._guard
      sin_q = (y + rnd) >> self._guard
    else:
      cos_q, sin_q = x, y
    return cos_q, sin_q

  def _encode_pkt(self, cos_q: int, sin_q: int) -> bytes:
    ch_bytes = self.profile.pkt_len // 2
    return cos_q.to_bytes(ch_bytes, "big", signed=True) + sin_q.to_bytes(
        ch_bytes, "big", signed=True
    )

  def reset_input_buffer(self) -> None:
    self._rx_buf.clear()

  def write(self, data: bytes) -> int:
    if len(data) != self.profile.frame_len:
      return len(data)
    cmd, val_int = struct.unpack(self.profile.pack_fmt, data)
    p = self.profile
    if cmd == CMD_CALC:
      mask = (1 << p.in_bits) - 1
      uval = val_int & mask
      if uval & (1 << (p.in_bits - 1)):
        uval -= 1 << p.in_bits
      c_q, s_q = self._cordic_fixed(uval)
      self._rx_buf.extend(self._encode_pkt(c_q, s_q))
    return len(data)

  def read(self, nbytes: int) -> bytes:
    out = bytes(self._rx_buf[:nbytes])
    del self._rx_buf[:nbytes]
    return out

  def close(self) -> None:
    self._rx_buf.clear()


def find_or_select_port(target_port: str, logger: DemoLogger) -> str:
  """Scan serial ports cleanly and prompt or auto-select if default is absent."""
  ports = list(serial.tools.list_ports.comports())
  port_names = [p.device for p in ports]
  if target_port in port_names:
    return target_port

  logger.warn(f"Serial port '{target_port}' not found on system.")
  if not ports:
    logger.warn("No Serial/COM ports detected (check USB cable and FPGA board power).")
    return target_port

  for idx, p in enumerate(ports):
    logger.config(f"Detected Port [{idx + 1}] {p.device}: {p.description} [{p.hwid}]")
  for p in ports:
    if any(k in (p.description + p.hwid).lower() for k in ["digilent", "ftdi", "uart", "usb serial"]):
      logger.init(f"Auto-selected USB-UART adapter: {p.device}")
      return p.device

  choice = input(f"Select [1-{len(ports)}] or enter port name (Enter keeps '{target_port}'): ").strip()
  if choice.isdigit() and 1 <= int(choice) <= len(ports):
    return ports[int(choice) - 1].device
  return choice or target_port


def encode_q3_13(angle_rad: float, profile: CordicProfile = PROFILES["uart_3b4b"]) -> tuple:
  """Quantize angle_rad to profile fixed-point and pack 3B CMD_CALC frame."""
  scale = float(profile.ang_scale)
  if profile.min_rad <= angle_rad <= profile.max_rad:
    wrapped_flag = False
    tx_angle = angle_rad
  else:
    wrapped_flag = True
    tx_angle = wrap_angle_pi(angle_rad)

  val_int = int(round(tx_angle * scale))
  val_int = max(profile.in_min, min(profile.in_max, val_int))
  frame = struct.pack(profile.pack_fmt, CMD_CALC, val_int)
  quant_ang_rad = val_int / scale
  return frame, quant_ang_rad, wrapped_flag


def send_command_frame(ser, profile: CordicProfile, cmd_byte: int, angle_rad: float = 0.0) -> tuple:
  """Pack and transmit 3B UART command frame."""
  if cmd_byte == CMD_CALC:
    frame, quant_ang_rad, wrapped_flag = encode_q3_13(angle_rad, profile)
  else:
    frame = struct.pack(profile.pack_fmt, cmd_byte, 0)
    quant_ang_rad = 0.0
    wrapped_flag = False
  ser.write(frame)
  return frame, quant_ang_rad, wrapped_flag


def decode_rx_packet(raw_pkt: bytes, profile: CordicProfile) -> tuple:
  """Decode profile.pkt_len-byte [Cos, Sin] big-endian packet using profile out_frac."""
  ch_bytes = profile.pkt_len // 2
  cos_int = int.from_bytes(raw_pkt[0:ch_bytes], byteorder="big", signed=True)
  sin_int = int.from_bytes(raw_pkt[ch_bytes:profile.pkt_len], byteorder="big", signed=True)
  scale = float(profile.out_scale)
  return cos_int / scale, sin_int / scale


def _fmt_bytes(raw: bytes) -> str:
  """Format raw bytes as space-separated uppercase hex pairs."""
  return " ".join(f"{b:02X}" for b in raw)


def _fmt_tx_frame(tx_frame: bytes, profile: CordicProfile) -> str:
  """Format TX frame separating CMD byte and spaced DATA payload."""
  return f"Frame({profile.frame_len}B) [CMD: {tx_frame[0]:02X} | DATA: {_fmt_bytes(tx_frame[1:])}]"


def _fmt_rx_pkt(rx_pkt: bytes, profile: CordicProfile) -> str:
  """Format RX packet with spaced DATA bytes and COS/SIN channel breakdown."""
  ch = profile.pkt_len // 2
  return (
      f"Pkt({profile.pkt_len}B) [DATA: {_fmt_bytes(rx_pkt)} "
      f"(COS: {_fmt_bytes(rx_pkt[:ch])} | SIN: {_fmt_bytes(rx_pkt[ch:])})]"
  )


def run_mode_auto(
    ser,
    profile: CordicProfile,
    logger: DemoLogger,
    enable_plot: bool = True,
    keep_plot_open: bool = True,
) -> AutoRunResult:
  """Mode [1] AUTO: sweep deterministic [-pi, +pi] range with 2^16 samples and plot live."""
  num_samples = AUTO_NUM_SAMPLES
  theta_0 = AUTO_THETA_START
  step_rad = (AUTO_THETA_END - AUTO_THETA_START) / float(num_samples - 1)
  log_stride = max(1, num_samples // 8)

  logger.raw("")
  logger.section("MODE 1 [AUTO] — SWEEP CONFIGURATION", "-", 78, ANSI_CONFIG)
  logger.config(
      f"Sweep Range  : [-pi, +pi] ({theta_0:+.6f} -> {AUTO_THETA_END:+.6f} rad, 1 cycle)"
  )
  logger.config(
      f"Sweep Grid   : {num_samples} samples (step = {step_rad:.7f} rad, k = {AUTO_MIN_EXP}..{AUTO_MAX_EXP})"
  )

  ser.reset_input_buffer()
  tracker = ErrorMetricsTracker()
  plotter = SideBySideTrigPlotter(
      profile_name=profile.name,
      enable_plot=enable_plot,
      logger=logger,
      total_samples=num_samples,
  )

  t_start = time.perf_counter()
  theta_cur = theta_0
  cnt = 0

  try:
    for idx in range(num_samples):
      if plotter.all_closed:
        logger.host("Plot window closed by user — stopping Mode 1 AUTO cleanly.")
        break

      theta_cur = AUTO_THETA_END if idx == num_samples - 1 else (theta_0 + idx * step_rad)
      tx_frame, quant_ang, wrapped = send_command_frame(ser, profile, CMD_CALC, theta_cur)

      rx_pkt = ser.read(profile.pkt_len)
      if len(rx_pkt) != profile.pkt_len:
        logger.error(
            f"FPGA RX timeout at theta={theta_cur:+.4f} rad ("
            f"expected {profile.pkt_len}B, got {len(rx_pkt)}B)."
        )
        break

      hw_cos, hw_sin = decode_rx_packet(rx_pkt, profile)
      ref_cos, ref_sin = math.cos(quant_ang), math.sin(quant_ang)
      cnt += 1

      tracker.update(hw_cos, hw_sin, ref_cos, ref_sin)
      plotter.update(theta_cur, hw_cos, hw_sin, ref_cos, ref_sin, tracker)

      if cnt <= 4 or cnt == num_samples or (cnt % log_stride == 0):
        mode_tag = "WRAP" if wrapped else "DIRECT"
        logger.host(
            f"TX --> {_fmt_tx_frame(tx_frame, profile)} | "
            f"theta={theta_cur:+.4f} rad (quant={quant_ang:+.5f}, {mode_tag})"
        )
        logger.fpga(
            f"RX <-- {_fmt_rx_pkt(rx_pkt, profile)} | "
            f"cos={hw_cos:+.5f} (ref {ref_cos:+.5f}) | sin={hw_sin:+.5f} (ref {ref_sin:+.5f})"
        )
  except KeyboardInterrupt:
    logger.warn("Ctrl+C received: stopping Mode 1 AUTO cleanly...")

  elapsed_s = time.perf_counter() - t_start
  run_idx = logger.next_auto_run_id()
  run_suffix = "" if run_idx == 1 else f"_run{run_idx}"
  plot_png = logger.log_path.replace(".log", f"{run_suffix}_auto_sin_cos.png")

  if plotter.enable_plot:
    plotter.finalize(
        tracker,
        save_path=plot_png,
        keep_open=keep_plot_open,
    )
    if os.path.exists(plot_png):
      logger.host(f"Saved plot PNG: {plot_png}")

  saved_str = plot_png if (plotter.enable_plot and os.path.exists(plot_png)) else "N/A (--no-plot)"

  logger.raw("")
  logger.section("MODE 1 [AUTO] EXECUTION SUMMARY", "-", 78, ANSI_HOST)
  logger.raw(
      f"| Profile     : {profile.name} ({profile.frame_len}B TX / {profile.pkt_len}B RX) | "
      f"Samples: {cnt}/{num_samples} | Elapsed: {elapsed_s:.3f} s"
  )
  logger.raw(
      f"| Sweep Range : {theta_0:+.6f} rad ({math.degrees(theta_0):+.2f} deg) -> "
      f"{theta_cur:+.6f} rad ({math.degrees(theta_cur):+.2f} deg)"
  )
  logger.raw(f"| Saved Plot  : {saved_str}")

  return AutoRunResult(
      samples=cnt,
      theta_0=theta_0,
      theta_end=theta_cur,
      elapsed_s=elapsed_s,
      tracker=tracker,
      plot_png=plot_png if plotter.enable_plot and os.path.exists(plot_png) else "",
  )


def run_mode_manual(ser, profile: CordicProfile, logger: DemoLogger) -> None:
  """Mode [2] MANUAL: interactive angle entry, sending CMD_CALC and logging Sin/Cos."""
  logger.raw("")
  logger.section("MODE 2 [MANUAL] — INTERACTIVE ANGLE QUERY", "-", 78, ANSI_CONFIG)
  logger.config(f"Input Format : {profile.ang_q_str} [{profile.min_rad:+.4f}, {profile.max_rad:+.4f}] rad (auto-wrap outside)")

  while True:
    try:
      unit = input(
          "Select angle unit — Degrees (d) or Radians (r) [d/r, Enter or b to return]: "
      ).strip().lower()
    except (EOFError, KeyboardInterrupt):
      logger.host("Exiting Mode 2 MANUAL to main menu.")
      return

    if unit in ("", "b", "back"):
      return
    if unit not in ("d", "r"):
      logger.warn("Invalid unit: enter 'd' (Degrees), 'r' (Radians), or 'b'/Enter to return.")
      continue

    try:
      raw_str = input("Enter angle value (Enter or b to return): ").strip()
    except (EOFError, KeyboardInterrupt):
      logger.host("Exiting Mode 2 MANUAL to main menu.")
      return

    if raw_str == "" or raw_str.lower() in ("b", "back"):
      return

    try:
      raw_val = float(raw_str)
    except ValueError:
      logger.warn("Invalid number: please enter a numeric angle value.")
      continue

    angle_rad = math.radians(raw_val) if unit == "d" else raw_val

    ser.reset_input_buffer()
    tx_frame, quant_ang, wrapped = send_command_frame(ser, profile, CMD_CALC, angle_rad)
    wrap_note = "WRAPPED -> [-pi,+pi)" if wrapped else f"DIRECT {profile.ang_q_str}"
    logger.host(
        f"TX --> {_fmt_tx_frame(tx_frame, profile)} | "
        f"in={raw_val:+.6f} {'deg' if unit == 'd' else 'rad'} ({angle_rad:+.6f} rad) | "
        f"quant={quant_ang:+.6f} rad ({math.degrees(quant_ang):+.2f} deg) [{wrap_note}]"
    )

    rx_pkt = ser.read(profile.pkt_len)
    if len(rx_pkt) != profile.pkt_len:
      logger.error(
          f"FPGA RX timeout: expected {profile.pkt_len}-byte response, received {len(rx_pkt)}B."
      )
      continue

    hw_cos, hw_sin = decode_rx_packet(rx_pkt, profile)
    ref_cos, ref_sin = math.cos(quant_ang), math.sin(quant_ang)
    norm2 = hw_cos * hw_cos + hw_sin * hw_sin

    logger.fpga(
        f"RX <-- {_fmt_rx_pkt(rx_pkt, profile)} | "
        f"Approx: COS={hw_cos:+.6f}, SIN={hw_sin:+.6f} | "
        f"Exact: COS={ref_cos:+.6f}, SIN={ref_sin:+.6f} | |v|^2={norm2:.6f}"
    )


def main():
  parser = argparse.ArgumentParser(description="CORDIC Nexys A7 Pure-UART Demo Controller")
  parser.add_argument("port", nargs="?", default=DEFAULT_PORT, help="Serial port (e.g. COM8)")
  parser.add_argument("--baud", type=int, default=BAUD_RATE, help="UART baud rate (default 115200)")
  parser.add_argument("--mock", action="store_true", help="Run against bit-accurate offline CORDIC mock")
  parser.add_argument("--no-plot", action="store_true", help="Disable Matplotlib plotting")
  parser.add_argument(
      "--no-wait",
      action="store_true",
      help="Do not wait for interactive plot window to close after Mode 1 AUTO",
  )
  parser.add_argument("--no-color", action="store_true", help="Disable ANSI colorized console output")
  parser.add_argument("--log-dir", default="logs", help="Directory for demo log files and saved PNG plots")
  args = parser.parse_args()

  logger = DemoLogger(log_dir=args.log_dir, use_color=not args.no_color)
  profile = PROFILES["uart_3b4b"]

  logger.section("CORDIC PIPELINE UART CONTROLLER — SYSTEM INIT", "=", 78, ANSI_INIT)
  logger.init(f"Start Time   : {logger.start_dt.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]}")
  logger.init(f"Session Log  : {logger.log_path}")
  logger.config(f"RTL Profile  : {profile.name} — {profile.desc}")
  logger.config(
      f"Fixed-Point  : Angle {profile.ang_q_str} [{profile.min_rad:+.4f}, {profile.max_rad:+.4f}] rad "
      f"-> Sin/Cos {profile.out_q_str}"
  )
  logger.config(
      f"Wire Format  : Downlink {profile.frame_len}B [CMD(1B) | DATA: Angle({profile.frame_len - 1}B)] / "
      f"Uplink {profile.pkt_len}B [DATA: Cos({profile.pkt_len // 2}B) | Sin({profile.pkt_len // 2}B)]"
  )

  if args.mock:
    ser = MockCordicSerial(profile)
    logger.init("Transport    : Connected to Offline Bit-Accurate Mock FPGA")
  else:
    port = find_or_select_port(args.port, logger)
    try:
      ser = serial.Serial(port, args.baud, timeout=2.0)
      logger.init(f"Transport    : Connected to Nexys A7 on {port} @ {args.baud} bps (8N1)")
    except serial.SerialException as e:
      logger.error(f"Failed to open serial port '{port}': {e}")
      logger.close()
      sys.exit(1)

  try:
    while True:
      logger.raw("")
      logger.section(f"MAIN CONTROL MENU [{profile.name}]", "=", 78, ANSI_BOLD)
      logger.raw(
          f"  [1] AUTO   : Sweep [-pi, +pi] ({AUTO_NUM_SAMPLES:,} samples, "
          f"k = {AUTO_MIN_EXP}..{AUTO_MAX_EXP} selector) + Sin | Cos plot"
      )
      logger.raw("  [2] MANUAL : Enter angle (Degrees / Radians) -> Sin/Cos Result")
      logger.raw("  [q] Quit")
      try:
        choice = input("Select mode [1/2/q]: ").strip().lower()
      except (EOFError, KeyboardInterrupt):
        tx_frame, _, _ = send_command_frame(ser, profile, CMD_NOP, 0.0)
        logger.host(f"EOF/Ctrl+C received: TX --> {_fmt_tx_frame(tx_frame, profile)} | CMD_NOP — exiting.")
        break

      if choice == "1":
        run_mode_auto(
            ser,
            profile,
            logger,
            enable_plot=not args.no_plot,
            keep_plot_open=not args.no_wait,
        )
      elif choice == "2":
        run_mode_manual(ser, profile, logger)
      elif choice == "q":
        tx_frame, _, _ = send_command_frame(ser, profile, CMD_NOP, 0.0)
        logger.host(f"TX --> {_fmt_tx_frame(tx_frame, profile)} | CMD_NOP — exiting.")
        break
  finally:
    ser.close()
    logger.close()


if __name__ == "__main__":
  main()
