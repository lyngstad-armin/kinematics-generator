import math
import pyqtgraph as pg
from PyQt5.QtCore import Qt, QEvent, pyqtSignal
from PyQt5.QtWidgets import QWidget, QVBoxLayout, QComboBox, QHBoxLayout, QToolButton
from PyQt5.QtGui import QFont

pg.setConfigOptions(antialias=True)

CARD, BORDER, GRID, QUIET, LINE = "#f7f7f5", "#d6d6d0", "#dcdcd6", "#7a7a74", "#2f6fd0"

def signal_choices(order, coord_frame, system=0):
    choices = []
    for i,k in enumerate(coord_frame):
        body = order[k]
        revolute = body.joint.kind == "revolute"
        to_screen = math.degrees(1.0) if revolute else 1e3
        choices.append((f"{body.name} · position", system, "q", i, "°" if revolute else "mm", to_screen))
        choices.append((f"{body.name} · velocity", system, "qd", i, "°/s" if revolute else "mm/s", to_screen))
        choices.append((f"{body.name} · {'torque' if revolute else 'force'}", system, "tau", i,
                         "N·m" if revolute else "N", 1.0))
    return choices

class CornerPanel(QWidget):
    def __init__(self,parent, margin=12):
        super().__init__(parent)
        self.margin = margin
        self.setAttribute(Qt.WA_StyledBackground)
        self.setStyleSheet(f"CornerPanel {{ background: {CARD}; border: 1px solid {BORDER}; border-radius: 6px; }}")
        parent.installEventFilter(self)

    def place(self):
        parent = self.parentWidget()
        self.move(parent.width() - self.width() - self.margin, self.margin)

    def fit(self):
        self.layout().activate()
        self.adjustSize()
        self.place()

    def eventFilter(self, watched,event):
        if event.type() == QEvent.Resize:
            self.place()
        return False

class ShortPlot(pg.PlotWidget):
    def __init__(self,parent=None,window =5.0):
        super().__init__(parent,background=CARD)
        self.window = window
        self.signal = None
        self.curve = self.plot([],[], pen=pg.mkPen(LINE,width=2))
        self.showGrid(x=True,y=True,alpha=0.3)
        font = QFont()
        font.setPointSize(8)
        for side in ("left","bottom"):
            axis = self.getAxis(side)
            axis.setPen(pg.mkPen(GRID))
            axis.setTextPen(pg.mkPen(QUIET))
            axis.setStyle(tickFont=font)
        self.getPlotItem().setContentsMargins(2,4,8,2)
        self.hideButtons()
        self.setMenuEnabled(False)
        self.setMouseEnabled(False,False)

    def show_signal(self, system, what, coordinate, scale =1.0):
        self.signal = (system,what,coordinate,scale)
        self.curve.setData([],[])

    def update_from(self,recorder):
        if self.signal is None or not recorder.t:
            return
        system, what, i, scale = self.signal
        start = recorder.index_at(recorder.t[-1] - self.window)
        t, values = recorder.series(system, what, start)
        self.curve.setData(t, values[:, i] * scale)

class PlotSlot(QWidget):
    closed = pyqtSignal(object)

    def __init__(self, parent=None, height=180):
        super().__init__(parent)
        self.setFixedHeight(height)
        self.choices = []
        self.choice = QComboBox()
        close = QToolButton()
        close.setText("\u00d7")
        close.setAutoRaise(True)
        close.clicked.connect(lambda: self.closed.emit(self))
        self.plot = ShortPlot()

        header = QHBoxLayout()
        header.addWidget(self.choice, 1)
        header.addWidget(close)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0,0,0,0)
        layout.setSpacing(2)
        layout.addLayout(header)
        layout.addWidget(self.plot,1)
        self.choice.currentIndexChanged.connect(self.on_choice)

    def set_choices(self,choices, default = 0):
        self.choices = choices
        self.choice.blockSignals(True)
        self.choice.clear()
        self.choice.addItems([f"{label} [{unit}]" for label, _, _, _, unit, _ in choices])
        self.choice.blockSignals(False)
        index = min(default, len(choices) -1)
        self.choice.setCurrentIndex(index)
        self.on_choice(index)

    def on_choice(self, index):
        if 0 <= index < len(self.choices):
            _, system, what, coordinate, _, scale = self.choices[index]
            self.plot.show_signal(system,what,coordinate,scale)

    def update_from(self, recorder):
        self.plot.update_from(recorder)