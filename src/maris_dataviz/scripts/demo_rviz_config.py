#!/usr/bin/env python3
"""Full-screen RViz configuration for a given screen size.

Takes an RViz config without side panels (e.g. config/demo.rviz), sets
the window to the screen size and docks the image displays on the right,
taking ~image_fraction of the width, stacked vertically. The dock layout
is the Qt main window state RViz restores at start-up; it is generated
here with an off-screen Qt window.

Usage: demo_rviz_config.py SRC.rviz DST.rviz WIDTH HEIGHT [--image-fraction F]
"""

import argparse
import os

import yaml


def dock_state(names, width, height, dock_width):
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtCore import Qt
    from PyQt5.QtWidgets import QApplication, QDockWidget, QMainWindow, QToolBar, QWidget

    app = QApplication.instance() or QApplication([])
    win = QMainWindow()
    win.setCentralWidget(QWidget())
    tools = QToolBar('Tools')
    tools.setObjectName('Tools')
    win.addToolBar(Qt.TopToolBarArea, tools)
    docks = []
    for name in names:
        d = QDockWidget(name)
        d.setObjectName(name)
        d.setWidget(QWidget())
        win.addDockWidget(Qt.RightDockWidgetArea, d, Qt.Vertical)
        docks.append(d)
    win.resize(width, height)
    win.show()
    if docks:
        win.resizeDocks(docks, [dock_width] * len(docks), Qt.Horizontal)
    app.processEvents()
    state = bytes(win.saveState().toHex()).decode()
    win.close()
    return state


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('src')
    p.add_argument('dst')
    p.add_argument('width', type=int)
    p.add_argument('height', type=int)
    p.add_argument('--image-fraction', type=float, default=0.34)
    a = p.parse_args()

    c = yaml.safe_load(open(a.src))
    names = []

    def walk(displays):
        for d in displays:
            if d.get('Class') == 'rviz/Image' and d.get('Enabled', True):
                names.append(d['Name'])
            walk(d.get('Displays', []))
    walk(c['Visualization Manager']['Displays'])
    g = c.setdefault('Window Geometry', {})
    g.update({'X': 0, 'Y': 0, 'Width': a.width, 'Height': a.height,
              'Hide Left Dock': True, 'Hide Right Dock': not names,
              'QMainWindow State': dock_state(names, a.width, a.height, int(a.width * a.image_fraction))})
    for name in names:
        g[name] = {'collapsed': False}
    yaml.safe_dump(c, open(a.dst, 'w'), sort_keys=False)


if __name__ == '__main__':
    main()
