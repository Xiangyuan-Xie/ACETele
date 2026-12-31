"""Dead-man jog control with the existing passive pygame poller."""

from acetele.sdk import Input, InputFrame, InputInfo, Jog


class JoystickInput(Input):
    def describe(self):
        return InputInfo("Gamepad", ("joint", "ee_pose"), has_gripper=True, jog=True)

    def connect(self):
        from .gamepad import XboxDriver

        self.pad = XboxDriver(device_name_pattern=self.options.get("name", "Xbox"))
        self.last = None
        self.info = None

    def feedback(self, info, state, phase):
        self.info = info

    def read(self):
        data = self.pad.act()
        if not self.pad.is_connected() or not data or self.info is None:
            return InputFrame(action="hold")
        if self.last is not None and data["timestamp"] <= self.last:
            return None
        self.last = data["timestamp"]
        keys = data["mapped"]
        if keys.get("Back"):
            return InputFrame(action="stop")
        if not keys.get("LeftBumper"):
            return InputFrame(action="hold")
        if self.info.has_gripper and (keys.get("A") or keys.get("B")):
            if keys.get("A") and keys.get("B"):
                return InputFrame(action="hold")
            return InputFrame(jog=Jog("gripper", "gripper", 1 if keys.get("A") else -1))
        alternate = keys.get("RightBumper")
        if self.options.get("mode") == "ee_pose":
            axes = {
                "LeftStickY": "x",
                "LeftStickX": "y",
                "RightStickY": "z",
                "RightStickX": "pitch",
            }
            if alternate:
                axes = {"RightStickX": "roll", "RightStickY": "yaw"}
            axes = {
                k: a
                for k, a in axes.items()
                if a in (*self.info.translation_axes, *self.info.rotation_axes)
            }
            space = "ee_pose"
        else:
            axes = dict(
                zip(
                    ("LeftStickX", "LeftStickY", "RightStickX", "RightStickY"),
                    self.info.joint_names[4:] if alternate else self.info.joint_names,
                )
            )
            space = "joint"
        if not axes:
            return InputFrame(action="hold")
        key = max(axes, key=lambda k: abs(keys.get(k, 0)))
        value = keys.get(key, 0.0)
        if abs(value) < 0.15:
            return InputFrame(action="hold")
        return InputFrame(jog=Jog(space, axes[key], max(-1.0, min(1.0, value))))

    def close(self):
        if hasattr(self, "pad"):
            self.pad.close()
