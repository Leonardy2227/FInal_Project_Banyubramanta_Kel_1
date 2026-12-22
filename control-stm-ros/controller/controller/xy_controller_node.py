import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String
import serial

US_MIN = 1100
US_MAX = 1900


class XYControllerNode(Node):
    """Mode 1 (normal): Y=maju, A=mundur, X=tambah kecepatan.
    Mode 2 (dinamis): stick kiri vertikal, makin jauh makin kencang (halus + ramp).
    RB = nyalakan/matikan mode slow (khusus mode dinamis).
    D-pad atas = ganti mode. B=stop, Back=KILL, Start=lepas KILL.

    Kirim 'T,<us>' ke STM32 (20 Hz).
    """

    def __init__(self):
        super().__init__('xy_controller_node')

        self.declare_parameter('forward_button_index', 0)   # Y = maju
        self.declare_parameter('reverse_button_index', 3)   # A = mundur
        self.declare_parameter('speed_button_index', 2)     # X = tambah kecepatan
        self.declare_parameter('stop_button_index', 1)      # B = stop
        self.declare_parameter('slow_button_index', 5)      # RB = toggle slow
        self.declare_parameter('kill_button_index', 6)      # Back = KILL
        self.declare_parameter('reset_button_index', 7)     # Start = lepas KILL
        self.declare_parameter('stick_axis_index', 1)       # stick kiri vertikal (atas = +1)
        self.declare_parameter('stick_invert', False)       # True kalau atas malah -1
        self.declare_parameter('stick_deadzone', 0.1)
        self.declare_parameter('dpad_axis_index', 7)        # D-pad vertikal (atas = +1)
        self.declare_parameter('pulse_neutral', 1500)
        self.declare_parameter('base_offset', 100)          # normal: awal 1500 +/- 100
        self.declare_parameter('step', 20)                  # normal: tiap tekan X naik 20
        self.declare_parameter('max_offset', 400)           # normal: mentok 1500 +/- 400
        # --- mode dinamis ---
        self.declare_parameter('dynamic_min_offset', 40)    # power awal pas stick baru keluar deadzone
        self.declare_parameter('dynamic_max_offset', 350)   # mentok dinamis: 1850/1150
        self.declare_parameter('dynamic_slow_max_offset', 150)  # mentok slow: 1650/1350
        self.declare_parameter('dynamic_expo', 2.0)         # 1.0 = linear, makin besar makin halus di awal
        self.declare_parameter('dynamic_accel', 300.0)      # us/detik, kecepatan naik power
        self.declare_parameter('dynamic_decel', 800.0)      # us/detik, kecepatan turun power
        self.declare_parameter('send_rate_hz', 20.0)
        self.declare_parameter('reverse_delay', 0.5)        # detik netral saat ganti arah
        self.declare_parameter('joy_timeout', 2.0)          # detik; 0 = nonaktif
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)

        p = self.get_parameter
        self.fwd_index = p('forward_button_index').value
        self.rev_index = p('reverse_button_index').value
        self.speed_index = p('speed_button_index').value
        self.stop_index = p('stop_button_index').value
        self.slow_index = p('slow_button_index').value
        self.kill_index = p('kill_button_index').value
        self.reset_index = p('reset_button_index').value
        self.stick_index = p('stick_axis_index').value
        self.stick_sign = -1.0 if p('stick_invert').value else 1.0
        self.deadzone = min(0.9, max(0.0, float(p('stick_deadzone').value)))
        self.dpad_index = p('dpad_axis_index').value
        self.neutral = self._clamp(p('pulse_neutral').value)
        self.base_offset = int(p('base_offset').value)
        self.step = max(1, int(p('step').value))
        self.max_off = min(int(p('max_offset').value),
                           US_MAX - self.neutral, self.neutral - US_MIN)
        self.max_level = max(0, (self.max_off - self.base_offset) // self.step)

        hard_max = min(US_MAX - self.neutral, self.neutral - US_MIN)
        self.dyn_max = min(int(p('dynamic_max_offset').value), hard_max)
        self.dyn_min = min(int(p('dynamic_min_offset').value), self.dyn_max)
        self.dyn_slow_max = max(self.dyn_min,
                                min(int(p('dynamic_slow_max_offset').value), self.dyn_max))
        self.dyn_expo = max(1.0, float(p('dynamic_expo').value))
        self.dyn_accel = max(1.0, float(p('dynamic_accel').value))
        self.dyn_decel = max(1.0, float(p('dynamic_decel').value))
        self.dt = 1.0 / float(p('send_rate_hz').value)

        self.reverse_delay = float(p('reverse_delay').value)
        self.joy_timeout = float(p('joy_timeout').value)
        serial_port = p('serial_port').value
        baud_rate = p('baud_rate').value

        self._mode = 0              # 0 = normal, 1 = dinamis
        self._slow = False          # mode slow (khusus dinamis)
        self._dir = 0               # 1 = maju, -1 = mundur, 0 = berhenti (mode normal)
        self._level = 0             # tingkat kecepatan (0 = awal)
        self._pending = None
        self._pending_at = 0.0
        self._killed = False
        self._prev = {}
        self._first_joy = True
        self._last_joy = time.monotonic()

        self._serial = None

        try:
            self._serial = serial.Serial(serial_port, baud_rate, timeout=0.1)
            self.get_logger().info(f'Connected to serial {serial_port} at {baud_rate} baud')
        except serial.SerialException as exc:
            self.get_logger().warn(
                f'Could not open serial port {serial_port}: {exc}. '
                'Running without serial output.'
            )

        self.subscription = self.create_subscription(Joy, 'joy', self.joy_callback, 10)

        self.event_pub = self.create_publisher(String, 'controller/xy_event', 10)

        self.timer = self.create_timer(self.dt, self._tick)

        self.get_logger().info(
            f'Started (MODE NORMAL): Y=maju({self._pulse(1)}) A=mundur({self._pulse(-1)}) '
            f'X=+{self.step} (maks {self._pulse_at(self.max_level, 1)}/'
            f'{self._pulse_at(self.max_level, -1)}) B=stop '
            f'Back(btn {self.kill_index})=KILL Start(btn {self.reset_index})=lepas KILL '
            f'D-pad atas (axis {self.dpad_index})=ganti mode | '
            f'Dinamis: {self.neutral + self.dyn_min}..{self.neutral + self.dyn_max} / '
            f'{self.neutral - self.dyn_min}..{self.neutral - self.dyn_max} | '
            f'RB(btn {self.slow_index})=slow (maks {self.neutral + self.dyn_slow_max}/'
            f'{self.neutral - self.dyn_slow_max})'
        )

    # ---------- util ----------
    @staticmethod
    def _clamp(v):
        return max(US_MIN, min(US_MAX, int(v)))

    def _pulse_at(self, level, direction):
        off = self.base_offset + self.step * level
        return self._clamp(self.neutral + direction * off)

    def _pulse(self, direction):
        if direction == 0:
            return self.neutral
        return self._pulse_at(self._level, direction)

    def _button(self, msg, index):
        return 1 if 0 <= index < len(msg.buttons) and msg.buttons[index] else 0

    def _axis(self, msg, index):
        return msg.axes[index] if 0 <= index < len(msg.axes) else 0.0

    def _rise(self, name, now):
        """True hanya saat berubah dari 0 ke 1."""
        was = self._prev.get(name, 0)
        self._prev[name] = now
        return bool(now and not was)

    def _event(self, text):
        self.event_pub.publish(String(data=text))

    def _log_state(self):
        nama = {1: 'MAJU', -1: 'MUNDUR', 0: 'BERHENTI'}[self._dir]
        self.get_logger().info(f'{nama}: PWM {self._pulse(self._dir)} us dikirim ke STM32')
        self._event(nama)

    # ---------- aksi ----------
    def _stop(self):
        if self._dir != 0 or self._pending is not None:
            self._dir = 0
            self._pending = None
            self._log_state()

    def _request(self, direction):
        if self._pending is not None:               # lagi jeda balik arah
            self._pending = direction
            return
        if direction == self._dir:
            return
        if self._dir != 0:                          # balik arah: netral dulu
            self._dir = 0
            self._pending = direction
            self._pending_at = time.monotonic() + self.reverse_delay
        else:
            self._dir = direction
        self._log_state()

    def _next_speed(self):
        self._level = self._level + 1 if self._level < self.max_level else 0
        self.get_logger().info(
            f'Kecepatan: maju {self._pulse(1)} / mundur {self._pulse(-1)}'
            + (' (kembali ke awal)' if self._level == 0 and self.max_level > 0 else ''))
        self._event(f'SPEED_{self._pulse(1)}')

    def _toggle_slow(self):
        self._slow = not self._slow
        top = self.dyn_slow_max if self._slow else self.dyn_max
        status = 'ON' if self._slow else 'OFF'
        self.get_logger().info(
            f'SLOW {status}: maks {self.neutral + top}/{self.neutral - top}')
        self._event(f'SLOW_{status}')

    def _reset_dynamic(self):
        self._dyn_v = 0.0
        self._dyn_out = 0.0
        self._armed = False         # tunggu stick balik ke tengah
        self._last_sign = 0
        self._lock_until = 0.0
        self._zero_at = None

    def _toggle_mode(self):
        self._dir = 0
        self._pending = None
        self._reset_dynamic()
        self._mode = 1 - self._mode
        nama = 'DINAMIS' if self._mode == 1 else 'NORMAL'
        self.get_logger().info(
            f'MODE {nama}. Netral dulu'
            + (', kembalikan stick ke tengah untuk mulai.' if self._mode == 1 else '.')
            + (' (SLOW masih ON)' if self._mode == 1 and self._slow else ''))
        self._event(f'MODE_{nama}')

    def _dynamic_pulse(self, now):
        v = self._dyn_v

        if self._killed or v == 0.0:
            target = 0.0
            if v == 0.0:
                if self._zero_at is None:
                    self._zero_at = now
                elif now - self._zero_at >= self.reverse_delay:
                    self._last_sign = 0 
        else:
            self._zero_at = None
            sign = 1 if v > 0 else -1
            if self._last_sign and sign != self._last_sign:
                self._lock_until = now + self.reverse_delay
            self._last_sign = sign
            if now < self._lock_until:
                target = 0.0
            else:
                curve = abs(v) ** self.dyn_expo
                top = self.dyn_slow_max if self._slow else self.dyn_max
                target = sign * (self.dyn_min + curve * (top - self.dyn_min))

        if self._dyn_out != 0.0 and target * self._dyn_out < 0:
            target = 0.0

        cur = self._dyn_out
        if abs(target) > abs(cur):
            limit = self.dyn_accel * self.dt 
        else:
            limit = self.dyn_decel * self.dt 
        delta = target - cur
        if abs(delta) > limit:
            delta = limit if delta > 0 else -limit
        self._dyn_out = cur + delta

        return self._clamp(self.neutral + round(self._dyn_out))

    # ---------- callback ----------
    def joy_callback(self, msg: Joy):
        self._last_joy = time.monotonic()
        if self._first_joy:
            self._first_joy = False
            self.get_logger().info(
                f'Joy terbaca: {len(msg.axes)} axes, {len(msg.buttons)} tombol')

        fwd_rise = self._rise('fwd', self._button(msg, self.fwd_index))
        rev_rise = self._rise('rev', self._button(msg, self.rev_index))
        speed_rise = self._rise('speed', self._button(msg, self.speed_index))
        slow_rise = self._rise('slow', self._button(msg, self.slow_index))
        kill_rise = self._rise('kill', self._button(msg, self.kill_index))
        reset_rise = self._rise('reset', self._button(msg, self.reset_index))
        mode_rise = self._rise('mode', 1 if self._axis(msg, self.dpad_index) > 0.5 else 0)
        stop = self._button(msg, self.stop_index)

        if kill_rise:                               # KILL: prioritas tertinggi
            self._killed = True
            self._dir = 0
            self._pending = None
            self._reset_dynamic()                   # _dyn_out = 0 -> netral langsung
            self.get_logger().warn('KILL aktif: semua input diabaikan. Tekan Start untuk lepas.')
            self._event('KILL')
            return
        if self._killed:
            if reset_rise:
                self._killed = False
                self._reset_dynamic()
                self.get_logger().info('KILL dilepas. Siap.')
                self._event('RESET')
            return

        if mode_rise:
            self._toggle_mode()
            return

        if self._mode == 1:                         # ---- mode dinamis ----
            if slow_rise:
                self._toggle_slow()
            if stop:                                # B: netral langsung, tanpa ramp
                self._dyn_v = 0.0
                self._dyn_out = 0.0
                return
            raw = self._axis(msg, self.stick_index) * self.stick_sign
            if abs(raw) < self.deadzone:
                self._armed = True
                v = 0.0
            else:
                s = (abs(raw) - self.deadzone) / (1.0 - self.deadzone)
                v = max(-1.0, min(1.0, s if raw > 0 else -s))
            self._dyn_v = v if self._armed else 0.0
            return

        if stop:                                    # ---- mode normal ----
            self._stop()
            return
        if speed_rise:
            self._next_speed()
        if fwd_rise:
            self._request(1)
        elif rev_rise:
            self._request(-1)

    def _tick(self):
        now = time.monotonic()
        if self._pending is not None and now >= self._pending_at:
            self._dir, self._pending = self._pending, None
            self._log_state()
        if self.joy_timeout > 0 and now - self._last_joy > self.joy_timeout:
            self._stop()
            self._dyn_v = 0.0
            self._dyn_out = 0.0
        if self._mode == 1:
            pulse = self._dynamic_pulse(now)
        else:
            pulse = self._pulse(self._dir)
        self._send(pulse)

    def _send(self, pulse: int):
        if self._serial is None or not self._serial.is_open:
            return
        try:
            self._serial.write(f'T,{pulse}\n'.encode('utf-8'))
        except serial.SerialException as exc:
            self.get_logger().error(f'Serial write failed: {exc}')

    def destroy_node(self):
        if self._serial is not None and self._serial.is_open:
            for _ in range(5):                       # pastikan netral terkirim
                self._send(self.neutral)
                time.sleep(0.05)
            self._serial.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = XYControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()