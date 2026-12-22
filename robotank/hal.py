"""Hardware access through the pigpio daemon, plus a stand-in for testing."""
import logging

log = logging.getLogger(__name__)
DEADMAN_TICKS = 10  # x 50 ms = motors cut 0.5 s after the last heartbeat


def deadman_script(en_a, en_b):
    """Runs inside pigpiod, so it still stops the motors if this program is killed."""
    return (f"ld p0 1 tag 0 mils 50 dcr p0 jp 0 "
            f"pwm {en_a} 0 pwm {en_b} 0 ld p0 1 jmp 0")


class PigpioHardware:
    def __init__(self, cfg):
        import pigpio
        self._pigpio = pigpio
        self.pi = pigpio.pi()
        if not self.pi.connected:
            raise SystemExit("Cannot reach pigpiod. Run: sudo systemctl enable --now pigpiod")
        self.enables = (cfg.left_en, cfg.right_en)
        self.motor_pins = (cfg.left_in1, cfg.left_in2, cfg.right_in1, cfg.right_in2)
        self.servo_pins = (cfg.pan_pin, cfg.tilt_pin)
        for pin in self.enables + self.motor_pins:
            self.pi.set_mode(pin, pigpio.OUTPUT)
            self.pi.write(pin, 0)
        for pin in self.enables:
            self.pi.set_PWM_frequency(pin, 1000)
            self.pi.set_PWM_range(pin, 255)
        self._clear_old_scripts()
        self.script = self.pi.store_script(deadman_script(*self.enables).encode())
        while self.pi.script_status(self.script)[0] == pigpio.PI_SCRIPT_INITING:
            pass
        self.pi.run_script(self.script, [1])

    def _clear_old_scripts(self):
        # A killed run leaves its script in the daemon, which only has 32 slots.
        for sid in range(32):
            try:
                self.pi.stop_script(sid)
                self.pi.delete_script(sid)
            except self._pigpio.error:
                pass

    def heartbeat(self):
        self.pi.update_script(self.script, [DEADMAN_TICKS])

    def motor(self, in1, in2, en, value):
        """value: -1..1 duty, sign is direction."""
        self.pi.write(in1, 1 if value > 0 else 0)
        self.pi.write(in2, 1 if value < 0 else 0)
        self.pi.set_PWM_dutycycle(en, round(min(abs(value), 1.0) * 255))

    def servo(self, pin, pulse_us):
        self.pi.set_servo_pulsewidth(pin, round(pulse_us))

    def close(self):
        for pin in self.enables:
            self.pi.set_PWM_dutycycle(pin, 0)
        for pin in self.motor_pins:
            self.pi.write(pin, 0)
        for pin in self.servo_pins:
            self.pi.set_servo_pulsewidth(pin, 0)
        self.pi.stop_script(self.script)
        self.pi.delete_script(self.script)
        self.pi.stop()


class FakeHardware:
    """Records outputs instead of driving pins."""

    def __init__(self, cfg=None):
        self.motors = {}
        self.servos = {}

    def heartbeat(self):
        pass

    def motor(self, in1, in2, en, value):
        self.motors[en] = value

    def servo(self, pin, pulse_us):
        self.servos[pin] = pulse_us

    def close(self):
        self.motors = {k: 0.0 for k in self.motors}
        self.servos = {k: 0 for k in self.servos}
