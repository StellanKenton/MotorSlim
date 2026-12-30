"""Stacked time plots with one shared time axis: one quantity and one unit per plot."""

from __future__ import annotations

import warnings
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QLabel, QVBoxLayout, QWidget

from msupper.store import sample_at
from msupper.theme import THEME, Palette, qcolor, ui_font
from msupper.widgets import Card

from .motorcmd import MODE_POSITION, MODE_SPEED
from .tracker import CHANNELS

AXIS_WIDTH = 62
HOVER_HZ = 30
LINE_WIDTH = 2
Y_MARGIN = 1.1                  # Axis range over curve span
Y_SHRINK = 1.6                  # Fit again when the range is this many times too large
# Checked against the card color for contrast and color blindness, light and dark
SECOND_COLOR = {"light": "#E07A00", "dark": "#D97E00"}


@dataclass(frozen=True)
class Trace:
    channel: str
    label: str
    role: str       # "main", "second" or "target"


@dataclass(frozen=True)
class PlotSpec:
    key: str
    title: str
    unit: str
    decimals: int
    min_span: float     # Smallest y range, keeps sensor noise from filling the plot
    traces: Tuple[Trace, ...]


SPECS = (
    PlotSpec("pos", "位置", "°", 2, 4.0, (Trace("pos_ref", "目标", "target"), Trace("pos", "实测", "main"))),
    PlotSpec("speed", "转速", "rpm", 1, 40.0, (Trace("speed_ref", "目标", "target"), Trace("speed", "实测", "main"))),
    PlotSpec("current", "电流", "mA", 1, 40.0, (Trace("id", "id", "second"), Trace("iq", "iq（出力）", "main"))),
)
# Shown plots and their share of the height; the controlled quantity gets the most
LAYOUTS: Dict[str, Dict[str, int]] = {
    MODE_SPEED: {"speed": 3, "current": 2},
    MODE_POSITION: {"pos": 3, "speed": 2, "current": 2},
}


def step_vertices(t: np.ndarray, v: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Keep the samples where a piecewise constant signal changes, and both ends.

    A dashed line with one vertex per sample is slow to paint.
    """
    if len(t) < 3:
        return t, v
    same = (v[1:] == v[:-1]) | (np.isnan(v[1:]) & np.isnan(v[:-1]))
    keep = np.ones(len(t), dtype=bool)
    keep[1:-1] = ~(same[:-1] & same[1:])
    return t[keep], v[keep]


def envelope(t: np.ndarray, v: np.ndarray, buckets: int) -> Tuple[np.ndarray, np.ndarray]:
    """Smallest and largest value of each time slot, so a short spike stays visible.

    v: channels x samples. The slots sit at fixed times, otherwise the curve would flicker
    while it scrolls. A slot with a NaN keeps its other samples.
    """
    n = len(t)
    if n <= 2 * buckets:
        return t, v
    slot = np.floor(t * (buckets / max(float(t[-1] - t[0]), 1e-9)))
    first = np.concatenate(([0], np.flatnonzero(np.diff(slot)) + 1))
    last = np.concatenate((first[1:], [n])) - 1
    out_t = np.column_stack((t[first], t[last])).ravel()
    low = np.fmin.reduceat(v, first, axis=1)
    high = np.fmax.reduceat(v, first, axis=1)
    # In the direction of the signal, or a falling edge would look like a saw
    falls = v[:, last] < v[:, first]
    pair = np.where(falls, high, low), np.where(falls, low, high)
    return out_t, np.stack(pair, axis=2).reshape(v.shape[0], -1)


class WavePlot(QWidget):
    """Title with legend on top, plot below."""

    def __init__(self, spec: PlotSpec) -> None:
        super().__init__()
        self.spec = spec
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(2)
        self.header = QLabel()
        self.header.setTextFormat(Qt.TextFormat.RichText)
        self.header.setContentsMargins(8, 0, 8, 0)
        lay.addWidget(self.header)
        self.plot = pg.PlotWidget()
        self.plot.hideButtons()
        self.plot.setMenuEnabled(False)
        self.plot.setMouseEnabled(x=False, y=False)
        self.plot.getPlotItem().layout.setContentsMargins(2, 2, 10, 2)
        self.plot.getAxis("left").setWidth(AXIS_WIDTH)
        # The unit is in the title, so the axis must not switch to "krpm"
        self.plot.getAxis("left").enableAutoSIPrefix(False)
        # pyqtgraph fits the axis while it paints and then has to paint again: done in _fit()
        self.plot.getViewBox().disableAutoRange()
        self._y_auto = True
        lay.addWidget(self.plot, 1)
        self.curves: List[pg.PlotDataItem] = []
        for trace in spec.traces:
            curve = self.plot.plot()
            if trace.role != "target":
                # One wide smooth path of 5000 points takes 100 ms on a 4K screen, its
                # segments one by one 10 ms. Dashes need the path, but have few points.
                curve.curve.setSegmentedLineMode("on")
            curve.setZValue(1 if trace.role == "main" else 0)
            self.curves.append(curve)
        self.cursor = pg.InfiniteLine(angle=90, movable=False)
        self.cursor.setVisible(False)
        self.plot.addItem(self.cursor, ignoreBounds=True)

    @staticmethod
    def color(role: str, p: Palette) -> str:
        return {"main": p.blue, "second": SECOND_COLOR[p.name]}.get(role, p.label2)

    def retheme(self, p: Palette) -> None:
        self.plot.setBackground(qcolor(p.card))
        for name in ("left", "bottom"):
            axis = self.plot.getAxis(name)
            axis.setPen(pg.mkPen(qcolor(p.separator)))
            axis.setTextPen(pg.mkPen(qcolor(p.label2)))
            axis.setTickFont(ui_font(9))
        self.plot.showGrid(x=True, y=True, alpha=p.plot_grid / 255)
        for trace, curve in zip(self.spec.traces, self.curves):
            target = trace.role == "target"
            style = Qt.PenStyle.DashLine if target else Qt.PenStyle.SolidLine
            curve.setPen(pg.mkPen(qcolor(self.color(trace.role, p)), width=1.5 if target else LINE_WIDTH, style=style))
        self.cursor.setPen(pg.mkPen(qcolor(p.label3), width=1))

    def set_y_auto(self, on: bool) -> None:
        """Off keeps the present range; the wheel over the axis then sets a new one."""
        self._y_auto = on

    def _fit(self, low: float, high: float) -> None:
        """Keep the range while it suits the curves, so noise does not move the axis."""
        y0, y1 = self.plot.getViewBox().viewRange()[1]
        span = max(high - low, self.spec.min_span) * Y_MARGIN
        if low < y0 or high > y1 or y1 - y0 > Y_SHRINK * span:
            middle = (low + high) / 2
            self.plot.setYRange(middle - span / 2, middle + span / 2, padding=0)

    def set_data(self, t: np.ndarray, v: np.ndarray, slim_t: np.ndarray, slim_v: np.ndarray) -> None:
        """All samples for the targets, the envelope of the same span for the rest."""
        bounds = []
        for trace, curve in zip(self.spec.traces, self.curves):
            i = CHANNELS.index(trace.channel)
            x, y = step_vertices(t, v[i]) if trace.role == "target" else (slim_t, slim_v[i])
            if len(y) == 0 or np.isnan(y).all():
                x, y = [], []
            else:
                bounds += [float(np.nanmin(y)), float(np.nanmax(y))]
            curve.setData(x, y, connect="finite")
        if self._y_auto and bounds:
            self._fit(min(bounds), max(bounds))

    def set_header(self, p: Palette, values: Optional[Sequence[float]], note: str = "") -> None:
        """`values`: all channels at the cursor, None without a cursor."""
        parts = [f"<b>{self.spec.title}</b> <span style='color:{p.label2}'>{self.spec.unit}</span>"]
        for trace in reversed(self.spec.traces):
            mark = "╌╌" if trace.role == "target" else "━━"
            text = f"<span style='color:{self.color(trace.role, p)}'>{mark}</span> {trace.label}"
            if values is not None:
                value = values[CHANNELS.index(trace.channel)]
                shown = "—" if np.isnan(value) else f"{value:.{self.spec.decimals}f}"
                text += f" <b>{shown}</b>"
            parts.append(text)
        if note:
            parts.append(f"<span style='color:{p.label2}'>{note}</span>")
        self.header.setText("&nbsp;&nbsp;&nbsp;&nbsp;".join(parts))


class WavePanel(Card):
    """The plots of one mode. Zooming and panning are on while paused."""

    def __init__(self) -> None:
        super().__init__(margins=12, spacing=8)
        # The shadow makes Qt paint the whole card again for every frame
        self._shadow.setEnabled(False)
        self._y_auto = True
        self._navigate = False
        self._t = np.empty(0)
        self._v = np.empty((len(CHANNELS), 0), dtype=np.float32)
        self._cursor_x: Optional[float] = None
        self._mode = MODE_SPEED
        self.plots: Dict[str, WavePlot] = {}
        self._proxies = []
        first: Optional[WavePlot] = None
        for spec in SPECS:
            plot = WavePlot(spec)
            self.body.addWidget(plot)
            self.plots[spec.key] = plot
            if first is None:
                first = plot
            else:
                plot.plot.setXLink(first.plot)
            self._proxies.append(pg.SignalProxy(plot.plot.scene().sigMouseMoved, rateLimit=HOVER_HZ,
                                                slot=lambda args, p=plot: self._hover(p, args[0])))
            plot.plot.setMouseTracking(True)
        self.plots["speed"].plot.getViewBox().sigXRangeChanged.connect(self._on_range)
        self.set_mode(MODE_SPEED)
        THEME.changed.connect(self.retheme)
        self.retheme(THEME.palette)

    def set_mode(self, mode: str) -> None:
        self._mode = mode
        layout = LAYOUTS[mode]
        shown = [spec.key for spec in SPECS if spec.key in layout]
        for i, spec in enumerate(SPECS):
            plot = self.plots[spec.key]
            plot.setVisible(spec.key in layout)
            self.body.setStretch(i, layout.get(spec.key, 0))
            last = spec.key == shown[-1]
            plot.plot.getAxis("bottom").setStyle(showValues=last)
            plot.plot.setLabel("bottom", "时间 (s)" if last else None)
            plot.plot.getAxis("bottom").showLabel(last)
        self._draw()

    def retheme(self, p: Palette) -> None:
        for plot in self.plots.values():
            plot.retheme(p)
        self._headers()

    def set_data(self, t: np.ndarray, v: np.ndarray) -> None:
        # The store knows no channels before the first frame
        self._t, self._v = (t, v) if len(t) else (np.empty(0), np.empty((len(CHANNELS), 0), dtype=np.float32))
        self._draw()

    def _draw(self) -> None:
        x0, x1 = self.view()
        first = max(0, int(np.searchsorted(self._t, x0)) - 1)
        last = int(np.searchsorted(self._t, x1)) + 1
        t, v = self._t[first:last], self._v[:, first:last]
        slim_t, slim_v = envelope(t, v, max(200, (self.plots["speed"].plot.width() - AXIS_WIDTH) // LINE_WIDTH))
        with warnings.catch_warnings():
            # Stretches without a position are NaN on purpose
            warnings.simplefilter("ignore", RuntimeWarning)
            for key in LAYOUTS[self._mode]:
                self.plots[key].set_data(t, v, slim_t, slim_v)
                # Otherwise the new range is applied during the paint, which causes a second one
                self.plots[key].plot.scene().prepareForPaint()
        self._headers()

    def _on_range(self, *_args) -> None:
        if self._navigate:      # Live, new data follow anyway
            self._draw()

    def set_view(self, x0: float, x1: float) -> None:
        # The other plots are linked to this axis
        self.plots["speed"].plot.setXRange(x0, x1, padding=0)

    def view(self) -> Tuple[float, float]:
        x0, x1 = self.plots["speed"].plot.getViewBox().viewRange()[0]
        return x0, x1

    def set_navigation(self, on: bool) -> None:
        """Wheel and drag move the time axis."""
        self._navigate = on
        self._enable_mouse()

    def set_y_auto(self, on: bool) -> None:
        """On: the y axes fit the visible curves. Off: they stay, wheel and drag change them."""
        self._y_auto = on
        for plot in self.plots.values():
            plot.set_y_auto(on)
        self._enable_mouse()
        self._draw()

    def _enable_mouse(self) -> None:
        for plot in self.plots.values():
            plot.plot.setMouseEnabled(x=self._navigate, y=not self._y_auto)

    # -- cursor ---------------------------------------------------------------

    def _hover(self, plot: WavePlot, pos) -> None:
        view = plot.plot.getViewBox()
        inside = view.sceneBoundingRect().contains(pos)
        self._cursor_x = view.mapSceneToView(pos).x() if inside else None
        self._headers()

    def leaveEvent(self, event) -> None:
        self._cursor_x = None
        self._headers()
        super().leaveEvent(event)

    def _headers(self) -> None:
        x = self._cursor_x
        values = None if x is None else sample_at(self._t, self._v, x)
        note = "" if values is None else f"t = {x:.3f} s"
        for key, plot in self.plots.items():
            plot.cursor.setVisible(values is not None)
            if values is not None:
                plot.cursor.setValue(x)
            plot.set_header(THEME.palette, values, note if key == next(iter(LAYOUTS[self._mode])) else "")
