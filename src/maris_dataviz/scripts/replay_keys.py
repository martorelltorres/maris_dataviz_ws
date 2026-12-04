#!/usr/bin/env python3
"""Pause / resume the replay with a key pressed in the RViz window.

Grabs Space and Enter (main and keypad) on the RViz windows only (X11
windows whose title contains "RViz"), so the keys keep working normally in
any other window. Each press toggles the player between paused and playing
through its pause_playback service (std_srvs/SetBool).

The current state is read from and written to a state file ("paused" or
"playing"), shared with the script that starts the replay; while the file
does not exist the replay is not ready and key presses are ignored. RViz
windows that appear later (e.g. after a restart) are picked up.

Usage: replay_keys.py STATE_FILE [--service /player/pause_playback]
"""

import argparse
import ctypes
import os
import time

import rospy
from std_srvs.srv import SetBool

KEYSYMS = (0x0020, 0xff0d, 0xff8d)  # space, Return, KP_Enter
ANY_MODIFIER = 1 << 15
GRAB_MODE_ASYNC = 1
KEY_PRESS = 2


class X11(object):
    def __init__(self):
        x = ctypes.CDLL('libX11.so.6')
        x.XOpenDisplay.restype = ctypes.c_void_p
        x.XOpenDisplay.argtypes = [ctypes.c_char_p]
        x.XDefaultRootWindow.restype = ctypes.c_ulong
        x.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        x.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong),
                                 ctypes.POINTER(ctypes.c_ulong),
                                 ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong)),
                                 ctypes.POINTER(ctypes.c_uint)]
        x.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_char_p)]
        x.XFree.argtypes = [ctypes.c_void_p]
        x.XKeysymToKeycode.restype = ctypes.c_ubyte
        x.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        x.XGrabKey.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_uint, ctypes.c_ulong,
                               ctypes.c_int, ctypes.c_int, ctypes.c_int]
        x.XPending.argtypes = [ctypes.c_void_p]
        x.XNextEvent.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        x.XSync.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.x = x
        self.dpy = x.XOpenDisplay(None)
        if not self.dpy:
            raise RuntimeError('cannot open display %s' % os.environ.get('DISPLAY'))
        # Windows may disappear between listing and grabbing: ignore X errors.
        self._handler = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)(lambda d, e: 0)
        x.XSetErrorHandler(self._handler)
        self.root = x.XDefaultRootWindow(self.dpy)
        self.keycodes = [x.XKeysymToKeycode(self.dpy, k) for k in KEYSYMS]

    def windows(self, w=None):
        """All windows below w (default: root), depth first."""
        w = self.root if w is None else w
        root, parent = ctypes.c_ulong(), ctypes.c_ulong()
        children, n = ctypes.POINTER(ctypes.c_ulong)(), ctypes.c_uint()
        if not self.x.XQueryTree(self.dpy, w, ctypes.byref(root), ctypes.byref(parent),
                                 ctypes.byref(children), ctypes.byref(n)):
            return []
        kids = [children[i] for i in range(n.value)]
        if children:
            self.x.XFree(children)
        out = []
        for k in kids:
            out.append(k)
            out.extend(self.windows(k))
        return out

    def name(self, w):
        p = ctypes.c_char_p()
        if not self.x.XFetchName(self.dpy, w, ctypes.byref(p)) or not p.value:
            return ''
        s = p.value.decode('utf-8', 'replace')
        self.x.XFree(p)
        return s

    def grab(self, w):
        for kc in self.keycodes:
            self.x.XGrabKey(self.dpy, kc, ANY_MODIFIER, w, 1, GRAB_MODE_ASYNC, GRAB_MODE_ASYNC)
        self.x.XSync(self.dpy, 0)

    def key_presses(self):
        """Number of key press events queued."""
        n = 0
        ev = ctypes.create_string_buffer(192)  # sizeof(XEvent)
        while self.x.XPending(self.dpy):
            self.x.XNextEvent(self.dpy, ev)
            if ctypes.c_int.from_buffer(ev).value == KEY_PRESS:
                n += 1
        return n


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('state_file')
    p.add_argument('--service', default='/player/pause_playback')
    a = p.parse_args(rospy.myargv()[1:])
    rospy.init_node('replay_keys', anonymous=True, disable_signals=False)
    x = X11()
    grabbed, last_scan, last_toggle = set(), 0.0, 0.0
    print('replay_keys: Space / Enter in the RViz window toggle pause')
    while not rospy.is_shutdown():
        now = time.time()
        if now - last_scan > 1.0:
            last_scan = now
            current = {w for w in x.windows() if 'RViz' in x.name(w)}
            for w in current - grabbed:
                x.grab(w)
            grabbed = current
        if x.key_presses() and now - last_toggle > 0.4:  # also skips auto-repeat
            last_toggle = now
            try:
                state = open(a.state_file).read().strip()
            except IOError:
                print('replay_keys: replay not ready, key ignored')
                continue
            pause = state != 'paused'
            try:
                rospy.ServiceProxy(a.service, SetBool)(pause)
            except (rospy.ServiceException, rospy.ROSException) as e:
                print('replay_keys: %s' % e)
                continue
            with open(a.state_file, 'w') as f:
                f.write('paused\n' if pause else 'playing\n')
            print('replay_keys: %s' % ('paused' if pause else 'playing'))
        time.sleep(0.03)


if __name__ == '__main__':
    main()
