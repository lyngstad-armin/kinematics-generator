import pyqtgraph as pg
from PyQt5.QtCore import QEvent
from PyQt5.QtWidgets import QWidget

class CornerPanel(QWidget):
    def __init__(self,parent, margin=12):
        super().__init__(parent)
        self.margin = margin
        parent.installEventFilter(self)

    def eventFilter(self,watched,event):
        if event.type() == QEvent.Resize:
            self.move(watched.width() - self.width() - self.margin, self.margin)
        return False

class ShortPlot(pg.PlotWidget):
    def __init__(self,parent=None,window =5.0):
        super().__init__(parent)
        self.window = window
        self.signal = None
        self.curve = self.plot([],[])
        self.setMenuEnabled(False)
        self.setMouseEnabled(False,False)

    def show_signal(self, system, what, coordinate):
        self.signal = (system,what,coordinate)
        self.setTitle(f"{what}{coordinate + 1}")
        self.curve.setData([],[])

    def update_from(self,recorder):
        if self.signal is None or not recorder.t:
            return
        system, what, i = self.signal
        start = recorder.index_at(recorder.t[-1] - self.window)
        t, values = recorder.series(system, what, start)
        self.curve.setData(t, values[:, i])