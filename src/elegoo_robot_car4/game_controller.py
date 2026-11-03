# Copyright (c) Michele De Stefano - 2026.
"""SDL2 game-controller input for the robot GUI."""

from dataclasses import dataclass

import pygame as pg
from pygame._sdl2 import controller as sdl_controller


@dataclass(frozen=True)
class ControllerState:
    left_right: float
    forward_back: float
    head: float
    speed: float
    dpad_left: bool = False
    dpad_right: bool = False
    dpad_up: bool = False
    dpad_down: bool = False
    reset_head: bool = False


class GameControllerManager:
    """Own SDL2 GameController and raw-joystick discovery and polling."""

    def __init__(self) -> None:
        self._controllers = {}
        self._joysticks = {}
        sdl_controller.init()
        self._open_controllers()

    def handle_events(self, events: list[pg.Event]) -> None:
        for event in events:
            if event.type == pg.CONTROLLERDEVICEADDED:
                index = getattr(
                    event, "device_index", getattr(event, "which", None)
                )
                if index is not None:
                    self._open_controller(index)
            elif event.type == pg.CONTROLLERDEVICEREMOVED:
                instance_id = getattr(
                    event, "instance_id", getattr(event, "which", None)
                )
                gamepad = self._controllers.pop(instance_id, None)
                if gamepad is not None:
                    gamepad.quit()
            elif event.type == pg.JOYDEVICEADDED:
                joystick = pg.joystick.Joystick(event.device_index)
                self._joysticks[joystick.get_instance_id()] = joystick
            elif event.type == pg.JOYDEVICEREMOVED:
                self._joysticks.pop(event.instance_id, None)

    def states(self) -> list[ControllerState]:
        states = []
        for gamepad in self._controllers.values():
            if not gamepad.attached():
                continue
            states.append(
                ControllerState(
                    left_right=gamepad.get_axis(0) / 32767.0,
                    forward_back=gamepad.get_axis(1) / 32767.0,
                    # Right-stick horizontal axis pans the camera head.
                    head=gamepad.get_axis(2) / 32767.0,
                    # SDL reports triggers either as 0..32767 or as a signed
                    # axis depending on the backend. Both map correctly with
                    # this clamped conversion.
                    speed=max(0.0, min(1.0, gamepad.get_axis(5) / 32767.0)),
                    dpad_left=gamepad.get_button(
                        pg.CONTROLLER_BUTTON_DPAD_LEFT
                    ),
                    dpad_right=gamepad.get_button(
                        pg.CONTROLLER_BUTTON_DPAD_RIGHT
                    ),
                    dpad_up=gamepad.get_button(pg.CONTROLLER_BUTTON_DPAD_UP),
                    dpad_down=gamepad.get_button(pg.CONTROLLER_BUTTON_DPAD_DOWN),
                    reset_head=gamepad.get_button(pg.CONTROLLER_BUTTON_X),
                )
            )
        if states:
            return states

        # Raw joystick fallback for controllers without an SDL2 mapping.
        for joystick in self._joysticks.values():
            states.append(
                ControllerState(
                    left_right=joystick.get_axis(0),
                    forward_back=joystick.get_axis(1),
                    head=joystick.get_axis(2),
                    speed=0.5 * (joystick.get_axis(5) + 1.0),
                    dpad_left=joystick.get_hat(0)[0] < 0
                    if joystick.get_numhats()
                    else False,
                    dpad_right=joystick.get_hat(0)[0] > 0
                    if joystick.get_numhats()
                    else False,
                    dpad_up=joystick.get_hat(0)[1] > 0
                    if joystick.get_numhats()
                    else False,
                    dpad_down=joystick.get_hat(0)[1] < 0
                    if joystick.get_numhats()
                    else False,
                    reset_head=joystick.get_numbuttons() > 2
                    and joystick.get_button(2),
                )
            )
        return states

    def close(self) -> None:
        for gamepad in self._controllers.values():
            gamepad.quit()
        self._controllers.clear()
        sdl_controller.quit()

    def _open_controllers(self) -> None:
        for index in range(sdl_controller.get_count()):
            self._open_controller(index)

    def _open_controller(self, index: int) -> None:
        if not sdl_controller.is_controller(index):
            return
        try:
            gamepad = sdl_controller.Controller(index)
            self._controllers[gamepad.id] = gamepad
            print(f"SDL2 controller connected: {gamepad.name}")
        except (IndexError, RuntimeError):
            pass
