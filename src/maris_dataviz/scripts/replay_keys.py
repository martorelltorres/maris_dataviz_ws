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

F11 in the RViz window toggles it full screen (window manager full screen:
no title bar, no desktop panels). With --fullscreen, RViz windows start
full screen.

Usage: replay_keys.py [STATE_FILE] [--paused] [--service /player/pause_playback] [--fullscreen]
"""

import argparse
import ctypes
import os
import time

import rospy
from std_srvs.srv import SetBool

KEYSYMS = (0x0020, 0xff0d, 0xff8d)  # space, Return, KP_Enter
KEYSYM_F11 = 0xffc8
ANY_MODIFIER = 1 << 15
GRAB_MODE_ASYNC = 1
KEY_PRESS = 2
CLIENT_MESSAGE = 33
NET_WM_STATE_TOGGLE, NET_WM_STATE_ADD = 2, 1
SUBSTRUCTURE_MASK = (1 << 19) | (1 << 20)  # SubstructureNotify | SubstructureRedirect


class XClientMessageEvent(ctypes.Structure):
    _fields_ = [('type', ctypes.c_int), ('serial', ctypes.c_ulong), ('send_event', ctypes.c_int),
                ('display', ctypes.c_void_p), ('window', ctypes.c_ulong), ('message_type', ctypes.c_ulong),
                ('format', ctypes.c_int), ('data', ctypes.c_long * 5), ('pad', ctypes.c_char * 96)]


class XKeyEvent(ctypes.Structure):
    _fields_ = [('type', ctypes.c_int), ('serial', ctypes.c_ulong), ('send_event', ctypes.c_int),
                ('display', ctypes.c_void_p), ('window', ctypes.c_ulong), ('root', ctypes.c_ulong),
                ('subwindow', ctypes.c_ulong), ('time', ctypes.c_ulong), ('x', ctypes.c_int),
                ('y', ctypes.c_int), ('x_root', ctypes.c_int), ('y_root', ctypes.c_int),
                ('state', ctypes.c_uint), ('keycode', ctypes.c_uint), ('same_screen', ctypes.c_int)]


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
        x.XInternAtom.restype = ctypes.c_ulong
        x.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        x.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long, ctypes.c_void_p]
        self.x = x
        self.dpy = x.XOpenDisplay(None)
        if not self.dpy:
            raise RuntimeError('cannot open display %s' % os.environ.get('DISPLAY'))
        # Windows may disappear between listing and grabbing: ignore X errors.
        self._handler = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)(lambda d, e: 0)
        x.XSetErrorHandler(self._handler)
        self.root = x.XDefaultRootWindow(self.dpy)
        self.keycodes = [x.XKeysymToKeycode(self.dpy, k) for k in KEYSYMS]
        self.f11 = x.XKeysymToKeycode(self.dpy, KEYSYM_F11)
        self.wm_state = x.XInternAtom(self.dpy, b'_NET_WM_STATE', 0)
        self.wm_fullscreen = x.XInternAtom(self.dpy, b'_NET_WM_STATE_FULLSCREEN', 0)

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
        for kc in self.keycodes + [self.f11]:
            self.x.XGrabKey(self.dpy, kc, ANY_MODIFIER, w, 1, GRAB_MODE_ASYNC, GRAB_MODE_ASYNC)
        self.x.XSync(self.dpy, 0)

    def fullscreen(self, w, action):
        """Ask the window manager to add / toggle full screen on window w."""
        ev = XClientMessageEvent(type=CLIENT_MESSAGE, send_event=1, window=w,
                                 message_type=self.wm_state, format=32)
        ev.data[:] = [action, self.wm_fullscreen, 0, 1, 0]
        self.x.XSendEvent(self.dpy, self.root, 0, SUBSTRUCTURE_MASK, ctypes.byref(ev))
        self.x.XSync(self.dpy, 0)

    def key_presses(self):
        """(window, keycode) of the key press events queued."""
        out = []
        ev = ctypes.create_string_buffer(192)  # sizeof(XEvent)
        while self.x.XPending(self.dpy):
            self.x.XNextEvent(self.dpy, ev)
            if ctypes.c_int.from_buffer(ev).value == KEY_PRESS:
                k = XKeyEvent.from_buffer(ev)
                out.append((k.window, k.keycode))
        return out


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('state_file', nargs='?', default='',
                   help='shared state file; without it the state is kept internally (see --paused)')
    p.add_argument('--paused', action='store_true', help='without state file: the replay starts paused')
    p.add_argument('--service', default='/player/pause_playback')
    p.add_argument('--fullscreen', action='store_true', help='make RViz windows full screen')
    a = p.parse_args(rospy.myargv()[1:])
    rospy.init_node('replay_keys', anonymous=True, disable_signals=False)
    x = X11()
    grabbed, last_scan, last_toggle = set(), 0.0, 0.0
    state = 'paused' if a.paused else 'playing'  # used without state file
    print('replay_keys: Space / Enter in the RViz window toggle pause, F11 full screen')
    while not rospy.is_shutdown():
        now = time.time()
        if now - last_scan > 1.0:
            last_scan = now
            current = {w for w in x.windows() if 'RViz' in x.name(w)}
            for w in current - grabbed:
                x.grab(w)
                if a.fullscreen:
                    x.fullscreen(w, NET_WM_STATE_ADD)
            grabbed = current
        keys = x.key_presses()
        for w, kc in keys:
            if kc == x.f11 and now - last_toggle > 0.4:
                last_toggle = now
                x.fullscreen(w, NET_WM_STATE_TOGGLE)
        if any(kc != x.f11 for _, kc in keys) and now - last_toggle > 0.4:  # also skips auto-repeat
            last_toggle = now
            if a.state_file:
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
            state = 'paused' if pause else 'playing'
            if a.state_file:
                with open(a.state_file, 'w') as f:
                    f.write(state + '\n')
            print('replay_keys: %s' % ('paused' if pause else 'playing'))
        time.sleep(0.03)


if __name__ == '__main__':
    main()
