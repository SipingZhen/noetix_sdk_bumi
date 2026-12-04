"""Map Linux joystick events to the SDK's axes and buttons."""

import errno
import os
import struct
import time


DEFAULT_BUTTON_MAP = {2: 4, 5: 2, 6: 3, 7: 1, 8: 0, 9: 7, 10: 6, 11: 9}
EVENT = struct.Struct("=IhBB")
DISCONNECT_ERRORS = {errno.ENODEV, errno.ENXIO, errno.EIO}


def button_binding(value):
    logical, separator, physical = value.partition("=")
    if separator and logical.isdecimal() and physical.isdecimal():
        logical, physical = int(logical), int(physical)
        if logical in DEFAULT_BUTTON_MAP and physical < 256:
            return logical, physical
    raise ValueError(f"invalid button map {value!r}; expected LOGICAL=PHYSICAL "
                     "(logical: 2,5,6,7,8,9,10,11; physical: 0..255)")


class LinuxJoystick:
    def __init__(self, path, *, forward_axis, yaw_axis, forward_sign, yaw_sign, button_map, debug):
        self.path = path
        self.axes = [0.0] * 256
        self.buttons = [0] * 256
        self.forward_axis = forward_axis
        self.yaw_axis = yaw_axis
        self.forward_sign = forward_sign
        self.yaw_sign = yaw_sign
        self.button_map = DEFAULT_BUTTON_MAP | button_map
        self.debug = debug
        self.fd = None
        self.retry_at = 0.0
        self.waiting = False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def connect(self):
        now = time.monotonic()
        if now < self.retry_at:
            return
        try:
            self.fd = os.open(self.path, os.O_RDONLY | os.O_NONBLOCK)
        except OSError as error:
            if error.errno not in DISCONNECT_ERRORS | {errno.ENOENT}:
                raise
            if not self.waiting:
                print(f"[joystick] waiting for {self.path}", flush=True)
            self.waiting = True
            self.retry_at = now + 0.5
        else:
            self.waiting = False
            print(f"[joystick] connected: {self.path}", flush=True)

    def disconnect(self):
        self.close()
        self.axes = [0.0] * len(self.axes)
        self.buttons = [0] * len(self.buttons)
        self.retry_at = time.monotonic() + 0.5
        self.waiting = True
        print(f"[joystick] disconnected, waiting for {self.path}", flush=True)

    def poll(self):
        while True:
            try:
                event = os.read(self.fd, EVENT.size)
            except BlockingIOError:
                return
            except OSError as error:
                if error.errno not in DISCONNECT_ERRORS:
                    raise
                self.disconnect()
                return
            if not event:
                self.disconnect()
                return
            if len(event) != EVENT.size:
                raise RuntimeError(f"Incomplete Linux joystick event from {self.path}")
            _, value, kind, number = EVENT.unpack(event)
            kind &= 0x7f  # Initial-state events have the same payload.
            if kind == 2:
                axis = value / (32768 if value < 0 else 32767)
                if self.debug and axis != self.axes[number]:
                    print(f"joystick axis {number}: {axis:+.2f}", flush=True)
                self.axes[number] = axis
            elif kind == 1:
                pressed = int(value != 0)
                if self.debug and pressed != self.buttons[number]:
                    print(f"joystick button {number}: {pressed}", flush=True)
                self.buttons[number] = pressed

    def read(self, axes, buttons):
        if self.fd is None:
            self.connect()
        if self.fd is not None:
            self.poll()
        axes[:] = (self.yaw_sign * self.axes[self.yaw_axis],
                   self.forward_sign * self.axes[self.forward_axis])
        buttons.fill(0)
        for logical, physical in self.button_map.items():
            buttons[logical] = self.buttons[physical]
