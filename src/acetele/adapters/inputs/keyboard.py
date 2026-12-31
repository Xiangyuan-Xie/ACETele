"""Local POSIX terminal input. One fresh key press produces one small jog."""

import os
import select
import termios
import tty

from acetele.sdk import Input, InputFrame, InputInfo, Jog


class Terminal:
    def __init__(self):
        self.fd = os.open("/dev/tty", os.O_RDONLY | os.O_NONBLOCK)
        try:
            self.original = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        except BaseException:
            os.close(self.fd)
            raise

    def read(self):
        if not select.select([self.fd], [], [], 0)[0]:
            return None
        keys = os.read(self.fd, 64)
        return "!" if b"!" in keys else keys[-1:].decode("ascii", "ignore")

    def close(self):
        try:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.original)
        finally:
            os.close(self.fd)


class KeyboardInput(Input):
    def describe(self):
        return InputInfo("Local keyboard", ("joint", "ee_pose"), jog=True, has_gripper=True)

    def connect(self):
        self.info = None
        self.terminal = Terminal()
        print("qwerty / asdfgh: + / -   [ / ]: gripper   space: hold   !: STOP", flush=True)

    def feedback(self, info, state, phase):
        self.info = info

    def read(self):
        key = self.terminal.read()
        if key is None:
            return None
        if key == "!":
            return InputFrame(action="stop")
        if key in ("[", "]") and self.info and self.info.has_gripper:
            return InputFrame(jog=Jog("gripper", "gripper", 1.0 if key == "]" else -1.0))
        if not self.info or not key or key not in "qwertyasdfgh":
            return InputFrame(action="hold")
        mode = self.options.get("mode", "joint")
        axes = (
            self.info.joint_names
            if mode == "joint"
            else (*self.info.translation_axes, *self.info.rotation_axes)
        )
        i = "qwertyasdfgh".index(key)
        if i % 6 >= len(axes):
            return InputFrame(action="hold")
        return InputFrame(jog=Jog(mode, axes[i % 6], 1.0 if i < 6 else -1.0))

    def close(self):
        if hasattr(self, "terminal"):
            self.terminal.close()
