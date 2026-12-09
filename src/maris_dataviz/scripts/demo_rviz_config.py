#!/usr/bin/env python3
"""Full-screen RViz configuration for a given screen size.

Takes an RViz config (e.g. config/demo.rviz), keeps only the Displays
panel on the left (to show or hide each display; --no-displays removes it
too), sets the window to the screen size and docks the image displays on
the right,
taking ~image_fraction of the width, stacked vertically. The dock layout
is the Qt main window state RViz restores at start-up; it is generated
here with an off-screen Qt window.

With --stats, the mission data panel of stats_panel.py (image display
"Mission data") is added if the configuration lacks it; --stats-size FILE
writes the size in px of its dock ("WIDTH HEIGHT"), so that the panel is
rendered at the size it is shown and RViz does not rescale its text.

Usage: demo_rviz_config.py SRC.rviz DST.rviz WIDTH HEIGHT [--image-fraction F] [--stats]
       [--stats-size FILE] [--fullscreen] [--no-displays]
"""

import argparse
import os

import yaml

STATS = {'Class': 'rviz/Image', 'Enabled': True, 'Image Topic': '/maris_dataviz/stats/image',
         'Max Value': 1, 'Median window': 5, 'Min Value': 0, 'Name': 'Mission data',
         'Normalize Range': False, 'Queue Size': 2, 'Transport Hint': 'raw', 'Unreliable': False,
         'Value': True}


DISPLAYS = {'Class': 'rviz/Displays', 'Help Height': 0, 'Name': 'Displays',
            'Property Tree Widget': {'Expanded': [], 'Splitter Ratio': 0.6}, 'Tree Height': 600}


def dock_state(names, width, height, dock_width, toolbar=True, displays_width=0):
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtCore import Qt
    from PyQt5.QtWidgets import QApplication, QDockWidget, QMainWindow, QToolBar, QWidget

    app = QApplication.instance() or QApplication([])
    win = QMainWindow()
    win.setCentralWidget(QWidget())
    tools = QToolBar('Tools')
    tools.setObjectName('Tools')
    win.addToolBar(Qt.TopToolBarArea, tools)
    if displays_width:
        d = QDockWidget('Displays')
        d.setObjectName('Displays')
        d.setWidget(QWidget())
        win.addDockWidget(Qt.LeftDockWidgetArea, d)
    docks = []
    for name in names:
        d = QDockWidget(name)
        d.setObjectName(name)
        d.setWidget(QWidget())
        win.addDockWidget(Qt.RightDockWidgetArea, d, Qt.Vertical)
        docks.append(d)
    win.resize(width, height)
    win.show()
    tools.setVisible(toolbar)
    if docks:
        win.resizeDocks(docks, [dock_width] * len(docks), Qt.Horizontal)
    if displays_width:
        win.resizeDocks([win.findChild(QDockWidget, 'Displays')], [displays_width], Qt.Horizontal)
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
    p.add_argument('--stats', action='store_true', help='add the mission data panel')
    p.add_argument('--fullscreen', action='store_true', help='hide the tool bar; the window is made full screen by replay_keys.py')
    p.add_argument('--no-displays', action='store_true', help='hide the Displays panel')
    p.add_argument('--stats-size', metavar='FILE', help='write the size of the mission data dock to FILE')
    a = p.parse_args()

    c = yaml.safe_load(open(a.src))
    displays = c['Visualization Manager']['Displays']
    if a.stats and not any(d.get('Image Topic') == STATS['Image Topic'] for d in displays):
        displays.append(dict(STATS))
    names = []

    def walk(displays):
        for d in displays:
            if d.get('Class') == 'rviz/Image' and d.get('Enabled', True):
                names.append(d['Name'])
            walk(d.get('Displays', []))
    walk(c['Visualization Manager']['Displays'])
    # Full-screen view: only the Displays panel (to show / hide each display),
    # no Time / Views panels.
    c['Panels'] = [] if a.no_displays else [dict(DISPLAYS, **{'Tree Height': a.height - 150})]
    g = c.setdefault('Window Geometry', {})
    g.update({'X': 0, 'Y': 0, 'Width': a.width, 'Height': a.height,
              'Hide Left Dock': a.no_displays, 'Hide Right Dock': not names,
              'QMainWindow State': dock_state(names, a.width, a.height, int(a.width * a.image_fraction),
                                          toolbar=not a.fullscreen,
                                          displays_width=0 if a.no_displays else int(a.width * 0.13))})
    for name in names:
        g[name] = {'collapsed': False}
    yaml.safe_dump(c, open(a.dst, 'w'), sort_keys=False)
    if a.stats_size and names:
        # Dock of one stacked image display: width minus frame, height minus
        # menu, tool (unless hidden) and status bars and dock title (measured
        # on RViz 1.14).
        w = int(a.width * a.image_fraction) - 10
        h = (a.height - (50 if a.fullscreen else 80)) // len(names) - 20
        open(a.stats_size, 'w').write('%d %d\n' % (w, h))


if __name__ == '__main__':
    main()
