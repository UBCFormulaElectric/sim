"""
Steps the vehicle dynamics on its own thread, in real time, with the controller's most recent control, so the physics
neither depends on the frame rate nor stalls when drawing does. The draw loop and the controller read copies of the
state via snapshot().
"""
import math
import threading
import time
from typing import Callable
from playsound3 import playsound

from Controller import ControlOutput, VehicleState, sim_step
from mdf_logger import MdfLogger

def start_command(s: VehicleState) -> str:
    """the main.py command that starts the sim from state s"""
    return (f"python main.py --x {s.x:.6g} --y {s.y:.6g} --psi {s.psi:.6g} "
            f"--v-x {s.v_x:.6g} --v-y {s.v_y:.6g} --r {s.r:.6g}")


MAX_LAG_S = 0.1  # if stepping falls further behind real time than this (e.g. a stall), skip ahead instead of catching up


class SimThread:
    def __init__(self, state: VehicleState, step_ms: int, logger: MdfLogger | None = None):
        """
        steps `state` by step_ms (sim_step takes whole ms) every step_ms of wall clock time, once start()ed, logging each
        step to `logger`. anything else that changes the state must hold `lock` while doing so
        """
        self.state = state
        self.initial_state = VehicleState(state)  # to print how to restart this run
        self.time_s = 0.0
        self.lock = threading.Lock()
        self._step_ms = step_ms
        self._logger = logger
        self._control: Callable[[], ControlOutput] | None = None
        self._control_manual: Callable[[], ControlOutput] | None = None
        self._error: BaseException | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="sim", daemon=True)
        self._manual_control = True
        self._paused = False

    @property
    def paused(self) -> bool:
        return self._paused

    @property
    def manual_control(self) -> bool:
        return self._manual_control

    def toggle_pause(self):
        """freeze (or resume) the sim: the state and sim time stop advancing until unpaused. dumps the state on pausing"""
        # under the lock, so the dumped state is exactly the one the sim froze at (no step can land in between)
        with self.lock:
            self._paused = not self._paused
            if not self._paused:
                print("RESUMED")
                return
            s = self.state
            print(
                f"PAUSED at t = {self.time_s:.3f} s ({'manual' if self._manual_control else 'autosteer'})\n"
                f"  x   = {s.x:10.4f} m        y   = {s.y:10.4f} m\n"
                f"  psi = {s.psi:10.4f} rad      ({math.degrees(s.psi):.2f} deg)\n"
                f"  v_x = {s.v_x:10.4f} m/s      v_y = {s.v_y:10.4f} m/s      |v| = {math.hypot(s.v_x, s.v_y):.4f} m/s\n"
                f"  r   = {s.r:10.4f} rad/s    ({math.degrees(s.r):.2f} deg/s)\n"
                f"  start from here:  {start_command(s)}"
            )

    def toggle_manual_control(self):
        self._manual_control = not self._manual_control
        if self._manual_control:
            playsound("autosteer_disabled.mp3", block=False)
        else:
            playsound("autosteer_enabled.mp3", block=False)

    def start(self, control: Callable[[], ControlOutput], control_manual: Callable[[], ControlOutput]):
        """start stepping, applying control() at each step"""
        self._control = control
        self._control_manual = control_manual
        self._thread.start()

    def snapshot(self) -> tuple[VehicleState, float]:
        """a copy of the vehicle state, and its sim time"""
        with self.lock:
            if self._error is not None:
                raise RuntimeError("sim thread failed") from self._error
            return VehicleState(self.state), self.time_s

    def stop(self):
        self._stop.set()
        self._thread.join()

    def _run(self):
        step_s = self._step_ms / 1000
        assert self._control is not None
        assert self._control_manual is not None
        try:
            self._control()  # wait for the first control (e.g. the controller's first solve) before starting the clock
            next_s = time.monotonic()
            while not self._stop.wait(max(0.0, next_s - time.monotonic())):
                next_s = max(next_s + step_s, time.monotonic() - MAX_LAG_S)
                control = self._control_manual() if self._manual_control else self._control()
                with self.lock:
                    if self._paused:
                        # keep the clock at now, so resuming doesn't try to catch up on the time spent paused
                        next_s = time.monotonic() + step_s
                        continue
                    sim_step(self.state, control, self._step_ms)
                    self.time_s += step_s
                    if self._logger is not None:
                        self._logger.log_sim_step(self.time_s, self.state, control)
        except BaseException as e:
            # hand the error to whoever reads the state next, instead of silently freezing the car
            with self.lock:
                self._error = e
