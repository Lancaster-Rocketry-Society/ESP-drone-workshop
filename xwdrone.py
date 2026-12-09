"""
xwdrone.py - fly the XW micro drones from Python.

This file talks to the drone in exactly the same way as the phone controller
page: it sends small JSON messages, 20 times a second, over the drone's Wi-Fi
to http://192.168.4.1:8080/web_rc

It only uses Python's built-in standard library, so there is nothing to install.

Quick start
-----------
    from xwdrone import Drone

    drone = Drone(practice=True)   # a pretend drone: no Wi-Fi or hardware needed
    drone.check()

    with drone.flight():           # arms the drone; lands and disarms at the end
        drone.go(throttle=55, seconds=2)

    drone.plot()                   # graph of the flight

Remove practice=True to fly a real drone (your laptop must be joined to the
drone's Wi-Fi network first).

Emergency stop: press the stop button (square) in Jupyter's toolbar, or
Kernel -> Interrupt. The motors are cut straight away.

Students: you do not need to understand this file to use it, but you are very
welcome to read it. Please do not edit it unless your organiser says so.
"""

import json
import math
import random
import threading
import time
import urllib.error
import urllib.request

__all__ = ["Drone", "DroneError", "DroneStopped"]
__version__ = "1.0.0"


class DroneError(Exception):
    """Something went wrong talking to the drone."""


class DroneStopped(DroneError):
    """The flight ended early: stop pressed, battery low, contact lost or time limit."""


# How often we send the stick positions. The phone page also sends 20 per second.
SEND_INTERVAL = 0.05

# Battery: below this voltage we refuse to take off (the drone itself refuses at 3.5 V).
MIN_TAKEOFF_VOLTS = 3.6

# The drone's own messages are in Spanish. These are the English versions.
_WARNINGS = [
    ("Gas muy alto", "Throttle was too high, so the drone would not arm."),
    ("autodesarmado", "The battery is low, so the drone disarmed itself. Charge the battery."),
    ("armado bloqueado", "The battery is low, so arming is blocked. Charge the battery."),
    ("aterrizaje", "The battery is nearly empty, so the drone is landing itself."),
    ("descenso", "The battery is nearly empty, so the drone is landing itself."),
    ("no soportado", "That flight mode is not supported."),
]


def _translate(message):
    for spanish, english in _WARNINGS:
        if spanish in message:
            return english
    return "Drone says: " + message


def _battery_percent(volts):
    # Same rough formula as the phone page: 3.2 V = empty, 4.2 V = full.
    return max(0, min(100, round((volts - 3.2) / (4.2 - 3.2) * 100)))


# ---------------------------------------------------------------------------
# Links: how messages reach a drone. _HttpLink is the real drone over Wi-Fi,
# _PracticeLink is a pretend drone that lives inside this file.
# ---------------------------------------------------------------------------

class _HttpLink:
    """Sends messages to a real drone over Wi-Fi."""

    def __init__(self, host, port, timeout=0.5):
        self.base = "http://{}:{}".format(host, port)
        self.timeout = timeout
        # University computers often route web traffic through a proxy server.
        # The drone is on its own little network, so we must go to it directly.
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def post(self, message):
        # The drone's code looks for "t": with no space, so the JSON must be compact.
        body = json.dumps(message, separators=(",", ":")).encode("utf-8")
        request = urllib.request.Request(
            self.base + "/web_rc",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with self._opener.open(request, timeout=self.timeout) as reply:
            text = reply.read().decode("utf-8", "replace")
        return json.loads(text) if text else {}

    def status(self):
        with self._opener.open(self.base + "/web_rc/status", timeout=max(self.timeout, 2.0)) as reply:
            return json.loads(reply.read().decode("utf-8", "replace"))


class _PracticeLink:
    """
    A pretend drone. It obeys the same messages as the real one and has very
    simple physics, so you can test your code on any computer.

    The numbers are made up but sensible: it hovers at about 50 % throttle.
    A real drone's hover throttle depends on its battery and weight.
    """

    G = 9.81
    HOVER_THROTTLE = 50.0      # % throttle that just holds the pretend drone up
    MAX_TILT_DEG = 30.0        # the drone's own tilt limit
    STICK_SCALE = 0.85         # the drone scales roll/pitch sticks by 0.85
    YAW_SCALE = 0.68           # ...and the yaw stick by 0.68
    MAX_YAW_RATE_DEG = 300.0   # degrees per second at full yaw
    DEADZONE = 0.06            # small stick values are ignored, like the real drone

    def __init__(self):
        self.armed = False
        self.buttons = 0
        self.sticks = {"th": -100, "r": 0, "p": 0, "y": 0}
        self.warn = ""
        self.volts = 4.10
        self.x = self.y = self.z = 0.0        # position in metres (z = height)
        self.vx = self.vy = self.vz = 0.0     # velocity in m/s
        self.heading = 0.0                    # radians, 0 = facing along +x
        self.events = []                      # things worth telling the pilot
        self._last = time.monotonic()
        self._airborne = False
        self._warned_high = False
        self._lock = threading.Lock()

    # --- the drone's message handling (copies the real firmware's rules) ---

    def post(self, message):
        with self._lock:
            self._physics()
            kind = message.get("t")
            if kind == 1:
                for key in ("th", "r", "p", "y"):
                    self.sticks[key] = float(message.get(key, 0))
            elif kind == 2:
                index, pressed = int(message.get("b", 0)), int(message.get("s", 0))
                was_pressed = bool(self.buttons & (1 << index))
                if pressed:
                    self.buttons |= 1 << index
                else:
                    self.buttons &= ~(1 << index)
                if pressed and not was_pressed:          # act on the press, not the hold
                    if index == 0:                       # arm
                        if self._throttle_fraction() < 0.05:
                            self.armed = True
                        else:
                            self.warn = "Gas muy alto, no se puede armar"
                    elif index in (1, 2):                # disarm / emergency stop
                        self.armed = False
                        if self.z > 0.02:                # motors off in the air: it drops
                            speed = math.sqrt(self.vz ** 2 + 2 * self.G * self.z) if self.vz < 0 else \
                                math.sqrt(2 * self.G * self.z)
                            self.events.append("motors off at {:.1f} m, so it dropped and hit the floor at "
                                               "{:.1f} m/s".format(self.z, speed))
                            self.z = self.vz = self.vx = self.vy = 0.0
                            self._airborne = False
            reply = {"s": "ok", "m": 2, "arm": int(self.armed)}
            if self.warn:
                reply["warn"], self.warn = self.warn, ""
            return reply

    def status(self):
        with self._lock:
            self._physics()
            return {"enabled": True, "active": True, "voltage": round(self.volts, 2),
                    "throttle": self._throttle_fraction() * 100}

    # --- pretend physics ---

    def _axis(self, raw):
        norm = max(-1.0, min(1.0, raw / 100.0))
        if abs(norm) < self.DEADZONE:
            return 0.0
        return math.copysign((abs(norm) - self.DEADZONE) / (1 - self.DEADZONE), norm)

    def _throttle_fraction(self):
        pct = (max(-100.0, min(100.0, self.sticks["th"])) + 100) / 2   # -100..100 -> 0..100 %
        return 0.0 if pct < 6 else pct / 100.0

    @staticmethod
    def _thrust(throttle_fraction):
        # The drone maps throttle 5-100 % onto motor power 10-100 %, idling at 10 %.
        if throttle_fraction < 0.05:
            return 0.10
        return 0.10 + 0.90 * (throttle_fraction - 0.05) / 0.95

    def _physics(self):
        now = time.monotonic()
        dt, self._last = min(now - self._last, 0.2), now
        if self.armed:
            self.volts = max(3.3, self.volts - 0.0015 * dt)   # battery slowly drains
        thrust = self._thrust(self._throttle_fraction()) if self.armed else 0.0
        hover_thrust = self._thrust(self.HOVER_THROTTLE / 100.0)

        tilt_limit = math.radians(self.MAX_TILT_DEG) * self.STICK_SCALE
        pitch = self._axis(self.sticks["p"]) * tilt_limit       # + = nose down = forward
        roll = self._axis(self.sticks["r"]) * tilt_limit        # + = right side down = right
        yaw_stick = self._axis(self.sticks["y"]) * self.YAW_SCALE
        if abs(yaw_stick) < 0.1:
            yaw_stick = 0.0

        # Vertical: thrust up (reduced a little when tilted), gravity down, air drag.
        lift = thrust / hover_thrust * math.cos(pitch) * math.cos(roll)
        az = self.G * (lift - 1.0) - 1.5 * self.vz

        on_ground = self.z <= 0.0 and az <= 0.0
        if on_ground:
            if self._airborne:
                speed = abs(self.vz)
                note = "hard landing!" if speed > 1.2 else "landed"
                self.events.append("touch-down at {:.1f} m/s ({})".format(speed, note))
                self._airborne = False
            self.z = self.vz = self.vx = self.vy = 0.0
            return

        if not self._airborne:
            self.events.append("lift-off")
            self._airborne = True

        # Turning on the spot (positive yaw stick = clockwise seen from above).
        if self.armed:
            self.heading -= yaw_stick * math.radians(self.MAX_YAW_RATE_DEG) * dt

        # Horizontal: tilting points some of the thrust sideways.
        a_forward = self.G * math.tan(pitch) - 0.8 * self._forward_speed()
        a_right = self.G * math.tan(roll) - 0.8 * self._right_speed()
        cos_h, sin_h = math.cos(self.heading), math.sin(self.heading)
        ax = a_forward * cos_h + a_right * sin_h
        ay = a_forward * sin_h - a_right * cos_h

        self.vx += ax * dt
        self.vy += ay * dt
        self.vz += az * dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z = max(0.0, self.z + self.vz * dt)

        if self.z > 2.0 and not self._warned_high:
            self.events.append("above 2 m - far too high for an indoor flight")
            self._warned_high = True

    def _forward_speed(self):
        return self.vx * math.cos(self.heading) + self.vy * math.sin(self.heading)

    def _right_speed(self):
        return self.vx * math.sin(self.heading) - self.vy * math.cos(self.heading)


# ---------------------------------------------------------------------------
# The Drone class: the part you use.
# ---------------------------------------------------------------------------

class Drone:
    """
    Control one drone.

    Drone(practice=True)  - a pretend drone for testing your code anywhere
    Drone()               - the real drone at 192.168.4.1 (join its Wi-Fi first)

    Safety limits (you can change them, but ask first):
        max_throttle        highest throttle allowed, in % (default 70)
        max_move            biggest forward/right/turn value allowed (default 50)
        max_flight_seconds  the drone lands itself after this long (default 30)
    """

    def __init__(self, practice=False, host="192.168.4.1", port=8080,
                 max_throttle=70, max_move=50, max_flight_seconds=30, verbose=True):
        self.practice = practice
        self.max_throttle = max_throttle
        self.max_move = max_move
        self.max_flight_seconds = max_flight_seconds
        self.verbose = verbose
        self.hover_throttle = None   # set this once you have measured it
        self.log = []                # one entry every 0.05 s while flying

        self._link = _PracticeLink() if practice else _HttpLink(host, port)
        self._lock = threading.Lock()
        self._sticks = {"throttle": 0.0, "forward": 0.0, "right": 0.0, "turn": 0.0}
        self._thread = None
        self._quit = threading.Event()
        self._flying = False
        self._armed = False
        self._seen_armed = False
        self._abort = None           # reason the flight must end, set by the sender thread
        self._takeover = False       # True while the sender thread is landing by itself
        self._last_ok = 0.0
        self._t0 = time.monotonic()
        self._flight_start = None
        self._capped = set()

    # ----- simple information -----

    def check(self):
        """Check the drone answers, and show its battery. Returns the battery voltage."""
        try:
            status = self._link.status()
        except (OSError, ValueError) as error:
            raise DroneError(
                "Cannot reach the drone at {}.\n"
                "Is this computer joined to the drone's Wi-Fi (for example XW_Drone_01)?\n"
                "Is the drone switched on with a charged battery?\n"
                "Is the phone controller page closed?\n(Details: {})".format(
                    getattr(self._link, "base", "the drone"), error)) from None
        volts = float(status.get("voltage", 0.0))
        name = "Pretend drone" if self.practice else "Drone"
        if volts < 0.5:
            print("{} connected. No battery reading (is the battery plugged in?).".format(name))
        else:
            print("{} connected. Battery {:.2f} V (about {}%).".format(name, volts, _battery_percent(volts)))
            if volts < MIN_TAKEOFF_VOLTS:
                print("Battery too low to fly. Charge it first.")
        return volts

    def battery(self):
        """Return the battery voltage, in volts."""
        return float(self._link.status().get("voltage", 0.0))

    # ----- flying -----

    def flight(self):
        """
        Use with a 'with' block:

            with drone.flight():
                drone.go(throttle=55, seconds=2)

        Arms the drone at the start. At the end it lands and disarms, even if
        your code has an error. Press Jupyter's stop button to cut the motors.
        """
        return _Flight(self)

    def go(self, throttle=None, forward=0, right=0, turn=0, seconds=1.0):
        """
        Set all four sticks, then keep them there for 'seconds'.

        throttle  0 to 100 (%). Leave it out to keep the current throttle.
        forward   -100 to 100. Positive tilts forward, negative tilts backward.
        right     -100 to 100. Positive tilts right, negative tilts left.
        turn      -100 to 100. Positive turns clockwise, negative anticlockwise.
        seconds   how long to hold these sticks.
        """
        self._need_flight("go")
        with self._lock:
            if throttle is None:
                throttle = self._sticks["throttle"]
        throttle = self._limit("throttle", throttle, 0, self.max_throttle)
        forward = self._limit("forward", forward, -self.max_move, self.max_move)
        right = self._limit("right", right, -self.max_move, self.max_move)
        turn = self._limit("turn", turn, -self.max_move, self.max_move)
        if seconds < 0:
            raise ValueError("seconds cannot be negative")
        self._say("throttle {:g}%, forward {:g}, right {:g}, turn {:g} for {:g} s".format(
            throttle, forward, right, turn, seconds))
        self._set(throttle, forward, right, turn)
        self._wait(seconds)

    def land(self, seconds=4.0):
        """
        Come down gently and stop the motors' push, ready to disarm.

        Sets the throttle a little below hover so the drone sinks slowly, holds
        it there, then brings it to zero. It works best once you have set
        drone.hover_throttle to the value you measured.
        """
        self._need_flight("land")
        with self._lock:
            start = self._sticks["throttle"]
        if start < 6:                          # already at idle: nothing to bring down
            return
        if not self.hover_throttle and not self.practice:
            print("Tip: set drone.hover_throttle to your measured value for a gentler landing.")
        self._say("landing")
        sink = self._sink_throttle(start)
        self._ramp(start, sink, 1.0)
        self._set(sink, 0.0, 0.0, 0.0)
        self._wait(max(0.0, seconds - 1.5))
        self._ramp(sink, 0.0, 0.5)
        self._wait(0.3)

    def _sink_throttle(self, start):
        # A throttle a little below hover makes the drone sink slowly.
        if self.hover_throttle:
            return max(0.0, min(start, self.hover_throttle - 6))
        return 0.85 * start

    def stop(self):
        """EMERGENCY STOP: cut the motors now. The drone will drop."""
        for attempt in range(3):              # a second click of Stop must not undo the first
            try:
                self._flying = False
                with self._lock:
                    self._sticks.update(throttle=0.0, forward=0.0, right=0.0, turn=0.0)
                self._press(2)
                self._stop_sender()
                self._armed = False
                break
            except KeyboardInterrupt:
                continue
        print("EMERGENCY STOP: motors cut.")

    def spin_test(self, seconds=3):
        """Arm the drone so the propellers spin slowly, without lifting off, then disarm."""
        with self.flight():
            self._say("propellers spinning at idle")
            self._wait(seconds)

    # ----- after a flight -----

    def plot(self):
        """Draw graphs of your last flight (needs matplotlib, which Jupyter normally has)."""
        if not self.log:
            print("Nothing to plot yet: fly first.")
            return
        import matplotlib.pyplot as plt

        t = [entry["time"] for entry in self.log]
        if self.practice:
            figure, (left, right) = plt.subplots(1, 2, figsize=(11, 4))
            left.plot(t, [e["height"] for e in self.log], color="tab:blue", label="height")
            left.set_xlabel("time (s)")
            left.set_ylabel("height (m)", color="tab:blue")
            throttle_axis = left.twinx()
            throttle_axis.plot(t, [e["throttle"] for e in self.log], color="tab:orange", label="throttle")
            throttle_axis.set_ylabel("throttle (%)", color="tab:orange")
            left.set_title("Height and throttle")
            right.plot([e["x"] for e in self.log], [e["y"] for e in self.log], color="tab:green")
            right.plot([self.log[0]["x"]], [self.log[0]["y"]], "ko", label="start")
            right.set_xlabel("x (m)")
            right.set_ylabel("y (m)")
            right.set_title("Path seen from above")
            right.set_aspect("equal", adjustable="datalim")
            right.legend()
        else:
            figure, axis = plt.subplots(figsize=(9, 4))
            for key in ("throttle", "forward", "right", "turn"):
                axis.plot(t, [e[key] for e in self.log], label=key)
            axis.set_xlabel("time (s)")
            axis.set_ylabel("stick value")
            axis.set_title("What your code told the drone")
            axis.legend()
        figure.tight_layout()
        plt.show()

    # ----- the machinery (you do not need to call these) -----

    def _need_flight(self, name):
        if self._abort:
            raise DroneStopped(self._abort)
        if not self._flying:
            raise DroneError("drone.{}() only works inside a 'with drone.flight():' block.".format(name))

    def _limit(self, name, value, low, high):
        value = float(value)
        if not math.isfinite(value):
            raise ValueError("{} must be an ordinary number".format(name))
        if value > high or value < low:
            clipped = max(low, min(high, value))
            if name not in self._capped:
                print("Note: {} {:g} is outside the safety limit, so {:g} was used.".format(name, value, clipped))
                self._capped.add(name)
            return clipped
        return value

    def _set(self, throttle, forward, right, turn):
        with self._lock:
            self._sticks.update(throttle=throttle, forward=forward, right=right, turn=turn)

    def _wait(self, seconds):
        end = time.monotonic() + seconds
        while True:
            if self._abort:
                raise DroneStopped(self._abort)
            left = end - time.monotonic()
            if left <= 0:
                return
            time.sleep(min(0.05, left))

    def _ramp(self, start, finish, seconds):
        steps = max(1, int(seconds / SEND_INTERVAL))
        for i in range(1, steps + 1):
            with self._lock:
                self._sticks["throttle"] = start + (finish - start) * i / steps
                self._sticks.update(forward=0.0, right=0.0, turn=0.0)
            self._wait(seconds / steps)

    def _say(self, text):
        if self.verbose:
            print("[{:5.1f} s] {}".format(time.monotonic() - self._t0, text))

    def _send(self, message):
        try:
            reply = self._link.post(message)
        except (OSError, ValueError):
            return None
        self._last_ok = time.monotonic()
        armed = bool(reply.get("arm"))
        if armed:
            self._seen_armed = True
        if self._flying and self._seen_armed and self._armed and not armed and not self._abort:
            self._abort = "The drone disarmed itself."
        self._armed = armed
        if reply.get("warn"):
            print("Warning:", _translate(str(reply["warn"])))
            if self._flying and not self._abort and "autodesarmado" in str(reply["warn"]):
                self._abort = _translate(str(reply["warn"]))
        return reply

    def _press(self, button):
        # Buttons work like the phone page: press, then release 0.2 s later.
        # 0 = arm, 1 = disarm, 2 = emergency stop.
        self._send({"t": 2, "b": button, "s": 1})
        time.sleep(0.2)
        self._send({"t": 2, "b": button, "s": 0})

    def _sticks_message(self):
        with self._lock:
            s = dict(self._sticks)
        return {
            "t": 1,
            "th": round(s["throttle"] * 2 - 100),   # the drone wants -100 (zero) to +100 (full)
            "r": round(s["right"]),
            "p": round(s["forward"]),
            "y": round(s["turn"]),
        }, s

    def _start_sender(self):
        self._quit.clear()
        self._thread = threading.Thread(target=self._sender, name="xwdrone-sender", daemon=True)
        self._thread.start()

    def _stop_sender(self):
        self._quit.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=2)
        self._thread = None
        if self.practice:
            while self._link.events:
                self._say("pretend drone: " + self._link.events.pop(0))

    def _sender(self):
        """Runs in the background: sends the sticks 20 times a second and watches for trouble."""
        next_time = time.monotonic()
        while not self._quit.is_set():
            try:
                self._sender_tick()
            except Exception as error:        # never let the sender die quietly mid-flight
                print("Warning: sender problem:", error)
            next_time += SEND_INTERVAL
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_time = time.monotonic()

    def _sender_tick(self):
        """One round of the sender: send the sticks, then check for trouble."""
        message, sticks = self._sticks_message()
        self._send(message)
        now = time.monotonic()

        if self._flying and self._armed and not self._abort:
            if now - self._last_ok > 1.5:
                self._abort = ("Lost contact with the drone. It will slow its motors and come down "
                               "by itself within about 15 s. Keep clear of it.")
                print("Warning:", self._abort)
            elif (self._flight_start is not None and self.max_flight_seconds
                  and now - self._flight_start > self.max_flight_seconds):
                self._abort = "Flight time limit ({} s) reached, so the drone landed.".format(
                    self.max_flight_seconds)
                print("Note:", self._abort)
                self._takeover = True
                threading.Thread(target=self._auto_land, daemon=True).start()

        entry = {"time": round(now - (self._flight_start or now), 3), **sticks, "armed": self._armed}
        if self.practice:
            link = self._link
            entry.update(x=link.x, y=link.y, height=link.z)
            while link.events:
                self._say("pretend drone: " + link.events.pop(0))
        if self._flying:
            self.log.append(entry)

    def _auto_land(self):
        with self._lock:
            start = self._sticks["throttle"]
        sink = self._sink_throttle(start)
        for begin, end, seconds in ((start, sink, 1.0), (sink, sink, 2.5), (sink, 0.0, 0.5)):
            steps = int(seconds / SEND_INTERVAL)
            for i in range(1, steps + 1):
                with self._lock:
                    self._sticks.update(throttle=begin + (end - begin) * i / steps,
                                        forward=0.0, right=0.0, turn=0.0)
                time.sleep(SEND_INTERVAL)
        self._press(1)
        self._takeover = False

    def _arm(self):
        self._abort = None
        self._seen_armed = False
        self._capped = set()
        self.log = []
        self._set(0.0, 0.0, 0.0, 0.0)
        self._last_ok = 0.0
        self._start_sender()
        time.sleep(0.4)                      # let the drone see a few "throttle zero" messages
        if time.monotonic() - self._last_ok > 1.0:
            self._stop_sender()
            raise DroneError("No reply from the drone. Run drone.check() to see what is wrong.")
        self._press(0)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not self._armed:
            time.sleep(0.05)
        if not self._armed:
            self._stop_sender()
            raise DroneError("The drone did not arm. Is the battery charged? Is the phone page closed?")
        self._flight_start = time.monotonic()
        self._t0 = self._flight_start
        self._flying = True
        self._say("armed: propellers spinning slowly")

    def _disarm(self):
        self._flying = False
        with self._lock:
            self._sticks.update(throttle=0.0, forward=0.0, right=0.0, turn=0.0)
        self._press(1)
        time.sleep(0.2)
        self._stop_sender()
        self._say("disarmed: motors off")


class _Flight:
    """What 'with drone.flight():' uses behind the scenes."""

    def __init__(self, drone):
        self.drone = drone

    def __enter__(self):
        drone = self.drone
        if drone._flying:
            raise DroneError("The drone is already flying.")
        if drone.practice:
            volts = drone._link.volts
        else:
            try:
                volts = drone.battery()
            except (OSError, ValueError):
                raise DroneError("No reply from the drone. Run drone.check() to see what is wrong.") from None
        if 0.5 < volts < MIN_TAKEOFF_VOLTS:
            raise DroneError("Battery is {:.2f} V. Charge it before flying (it needs at least {} V).".format(
                volts, MIN_TAKEOFF_VOLTS))
        try:
            drone._arm()
        except BaseException:                 # stop pressed (or anything else) while arming
            drone.stop()
            raise
        return drone

    def __exit__(self, kind, error, traceback):
        drone = self.drone
        if kind is KeyboardInterrupt:
            drone.stop()
            print("You pressed the stop button, so the flight was ended.")
            return True                       # hide the long error message

        try:
            try:
                if drone._flying and drone._armed and not drone._abort:
                    drone.land()              # finish gently, even after an error in your code
            except DroneStopped:
                pass
            while drone._takeover:            # the time limit is already landing it
                time.sleep(0.05)
            if drone._flying:
                drone._disarm()
        except KeyboardInterrupt:
            drone.stop()
            print("You pressed the stop button, so the flight was ended.")
            return True
        finally:
            drone._flying = False
            drone._stop_sender()

        if kind is not None and issubclass(kind, DroneStopped):
            print("Flight ended early:", error)
            return True
        return False                          # any other error is shown to you
