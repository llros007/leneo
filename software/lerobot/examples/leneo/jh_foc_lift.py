"""JH_FOC_42V3 lift motor for LeNeo."""


class LiftController:
    """Velocity-mode lift: hold R up / ZR down (MOVE mode only)."""

    def __init__(
        self,
        port: str,
        baud: int = 115200,
        motor_type: str = "60",
        speed_rpm: float = 80.0,
    ):
        from motor_keyboard_control import DEFAULT_MOTOR, MOTOR_PRESETS, JHFocMotor

        motor_type = motor_type or DEFAULT_MOTOR
        preset = MOTOR_PRESETS[motor_type]
        self.speed_rpm = abs(speed_rpm)
        self.motor = JHFocMotor(port, baud=baud)
        self.motor.motor_name = preset["name"]
        self.motor.log_enabled = False
        try:
            self.motor.enter_speed_mode(current=float(preset["current"]), accel=float(preset["acc"]))
        except Exception:
            self.motor.close()
            raise
        self._last_cmd: float | None = None

    def update(self, up: bool, down: bool, active: bool, speed_rpm: float | None = None) -> None:
        speed = self.speed_rpm if speed_rpm is None else abs(speed_rpm)
        if not active:
            cmd = 0.0
        elif up and not down:
            cmd = speed
        elif down and not up:
            cmd = -speed
        else:
            cmd = 0.0
        if cmd != self._last_cmd:
            self.motor.set_speed(cmd)
            self._last_cmd = cmd

    def stop(self) -> None:
        self.update(False, False, active=True)

    def close(self) -> None:
        self.motor.close()
