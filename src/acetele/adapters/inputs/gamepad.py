"""Pygame joystick polling with bounded startup and shutdown lifecycle."""

import copy
import os
import threading
import time

import numpy as np

os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "hide"
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
import pygame


class JoystickDriver:
    """
    Unified Joystick Driver using threading and Pygame.
    Can be configured for specific devices via name matching and axis/button mapping.
    """

    def __init__(
        self,
        device_name_pattern: str | None = None,
        axis_map: dict[int, str] | None = None,
        button_map: dict[int, str] | None = None,
        hat_map: dict[int, str] | None = None,
        connect_timeout: float = 3.0,
    ):
        """
        Initialize the Joystick Driver.

        Args:
            device_name_pattern: Substring to match the device name (e.g. "Xbox", "JDK").
                                 If None, connects to the first available joystick.
            axis_map: Dictionary mapping axis index to name (e.g. {0: "Roll", 1: "Pitch"}).
            button_map: Dictionary mapping button index to name (e.g. {0: "A", 1: "B"}).
            hat_map: Dictionary mapping hat index to name.
        """
        self.device_name_pattern = device_name_pattern
        self.axis_map = axis_map or {}
        self.button_map = button_map or {}
        self.hat_map = hat_map or {}

        # Thread control
        self._stop_event = threading.Event()
        self._data_lock = threading.Lock()
        self._pygame_cleanup_lock = threading.Lock()
        self._pygame_cleaned = False

        # Shared data
        self._latest_data: dict | None = None
        self._connected_device_name: str | None = None
        self._is_connected = False

        # Start worker thread
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

        if connect_timeout and connect_timeout > 0:
            deadline = time.monotonic() + connect_timeout
            while time.monotonic() < deadline:
                with self._data_lock:
                    if self._is_connected:
                        break
                time.sleep(0.1)
            else:
                try:
                    self.close()
                except RuntimeError as cleanup_error:
                    raise RuntimeError(
                        "No joystick detected, and the joystick worker thread did not stop."
                    ) from cleanup_error
                raise RuntimeError(
                    "No joystick detected; please check USB/IP mapping and device name."
                )

    def _worker(self):
        """Own pygame polling, reconnection, and publication of atomic snapshots."""

        try:
            pygame.init()
            pygame.joystick.init()
            joystick = self._connect_joystick()

            while not self._stop_event.is_set():
                if not joystick:
                    # Reinitialize the joystick subsystem after unplug/replug; callers
                    # retain the same driver object while the worker reconnects.
                    pygame.joystick.quit()
                    pygame.joystick.init()
                    joystick = self._connect_joystick()
                    if not joystick:
                        self._stop_event.wait(1.0)
                        continue
                    print(f"JoystickDriver connected to: {joystick.get_name()}")

                if any(
                    event.instance_id == joystick.get_instance_id()
                    for event in pygame.event.get(pygame.JOYDEVICEREMOVED)
                ):
                    with self._data_lock:
                        self._is_connected = False
                        self._latest_data = None
                    joystick = None
                    continue

                if not pygame.joystick.get_init():
                    joystick = None
                    continue

                if not joystick.get_init():
                    joystick.init()

                num_axes = joystick.get_numaxes()
                num_buttons = joystick.get_numbuttons()
                num_hats = joystick.get_numhats()

                raw_axes = np.array([joystick.get_axis(i) for i in range(num_axes)])
                raw_buttons = np.array([joystick.get_button(i) for i in range(num_buttons)])
                raw_hats = np.array([joystick.get_hat(i) for i in range(num_hats)])

                # Build a complete sample locally before acquiring the shared-data lock.
                # Readers see either the old frame or the new frame, never a partial one.
                mapped_data = {
                    "timestamp": time.monotonic_ns(),
                    "connected": True,
                    "name": self._connected_device_name,
                    "raw": {"axes": raw_axes, "buttons": raw_buttons, "hats": raw_hats},
                    "mapped": {},
                }

                for source, mapping in (
                    (raw_axes, self.axis_map),
                    (raw_buttons, self.button_map),
                    (raw_hats, self.hat_map),
                ):
                    for index, value in enumerate(source):
                        if index in mapping:
                            mapped_data["mapped"][mapping[index]] = value

                with self._data_lock:
                    self._latest_data = mapped_data
                    self._is_connected = True

                self._stop_event.wait(0.01)
        finally:
            with self._data_lock:
                self._is_connected = False
                self._latest_data = None
            self._cleanup_pygame()

    def _cleanup_pygame(self):
        """Release pygame once even when startup failure and close race."""

        with self._pygame_cleanup_lock:
            if self._pygame_cleaned:
                return
            try:
                pygame.joystick.quit()
            finally:
                self._pygame_cleaned = True
                pygame.quit()

    def _connect_joystick(self):
        """Return the first matching initialized joystick, skipping broken handles."""

        if pygame.joystick.get_count() == 0:
            return None

        target_joystick = None

        # Enumeration can retain stale handles after hot-plug. A failed candidate must
        # not prevent a later matching controller from connecting.
        for i in range(pygame.joystick.get_count()):
            try:
                js = pygame.joystick.Joystick(i)
                js.init()
                name = js.get_name()

                if self.device_name_pattern:
                    if self.device_name_pattern.lower() in name.lower():
                        target_joystick = js
                        break
                else:
                    target_joystick = js
                    break
            except pygame.error:
                continue

        if target_joystick:
            self._connected_device_name = target_joystick.get_name()
            return target_joystick

        return None

    def act(self) -> dict | None:
        """Return an independent copy of the latest joystick snapshot."""

        with self._data_lock:
            return copy.deepcopy(self._latest_data)

    def is_connected(self) -> bool:
        """Return the worker's current device connection state."""

        with self._data_lock:
            return self._is_connected

    def close(self):
        """Stop the polling worker and release pygame within one second."""

        self._stop_event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._thread.is_alive():
            raise RuntimeError("Timed out waiting for joystick worker thread to stop")
        self._cleanup_pygame()


# --------------------------------------------------------------------------------
# Specific Implementations
# --------------------------------------------------------------------------------


class XboxDriver(JoystickDriver):
    """
    Pre-configured driver for Xbox Controllers.
    """

    # Mapping based on standard Xbox controller layout
    default_axis_map = {
        0: "LeftStickX",
        1: "LeftStickY",
        2: "RightStickX",
        3: "RightStickY",
        4: "LeftTrigger",
        5: "RightTrigger",
    }

    default_button_map = {
        0: "A",
        1: "B",
        2: "X",
        3: "Y",
        4: "LeftBumper",
        5: "RightBumper",
        6: "Back",
        7: "Start",
        8: "Guide",
        9: "LeftStickButton",
        10: "RightStickButton",
    }

    def __init__(self, device_name_pattern="Xbox"):
        super().__init__(
            device_name_pattern=device_name_pattern,
            axis_map=self.default_axis_map,
            button_map=self.default_button_map,
        )


class JDKFPVDriver(JoystickDriver):
    """
    Pre-configured driver for JDKFPV remote controller.
    """

    # Common FPV Dongle Mapping (Mode 2 default)
    default_axis_map = {
        0: "Yaw",  # Left Stick X
        1: "Throttle",  # Left Stick Y
        2: "Roll",  # Right Stick X
        3: "Pitch",  # Right Stick Y
        4: "Aux1",  # 3-pos Switch 1
        5: "Aux2",  # Button 1
        6: "Aux3",  # Button 2
        7: "Aux4",  # 3-pos Switch 2
    }

    def __init__(self, device_name_pattern="FPV"):
        super().__init__(
            device_name_pattern=device_name_pattern,
            axis_map=self.default_axis_map,
        )


if __name__ == "__main__":
    driver = JDKFPVDriver()
    try:
        while True:
            data = driver.act()
            if data and data["connected"]:
                name = data["name"]
                print(f"\r[{name}] {' '.join([f'{k}:{v:.2f}' for k, v in data['mapped'].items()])}")
            else:
                print("\rWaiting for connection...")
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        driver.close()
