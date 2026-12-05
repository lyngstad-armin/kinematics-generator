from PyQt5.QtWidgets import QGroupBox, QHBoxLayout, QToolButton, QToolBar, QAction

def make_group(title, actions):
    box = QGroupBox(title)
    row = QHBoxLayout(box)
    row.setContentsMargins(4, 2, 4, 2)
    for action in actions:
        button = QToolButton()
        button.setDefaultAction(action)
        row.addWidget(button)
    return box


def make_view_toolbar(scene, parent):
    views = []
    for text, view in [("Fit", "FitAll"), ("Iso", "View_Iso"), ("Front", "View_Front"),
                       ("Top", "View_Top"), ("Right", "View_Right")]:
        a = QAction(text, parent)
        a.triggered.connect(lambda checked=False, v=view: getattr(scene.display, v)())
        views.append(a)

    visibility = []
    for text, flag in [("Frames", "show_frames"), ("Motion Links", "show_axes"), ("Gravity", "show_gravity")]:
        a = QAction(text, parent)
        a.setCheckable(True)
        a.setChecked(getattr(scene, flag))
        a.toggled.connect(lambda on, f=flag: scene.set_view_flag(f, on))
        visibility.append(a)

    bar = QToolBar()
    bar.addWidget(make_group("View", views))
    bar.addSeparator()
    bar.addWidget(make_group("Show", visibility))
    return bar