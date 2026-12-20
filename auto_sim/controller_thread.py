"""
Runs the controller's compute() on its own thread, on its own clock: every period it snapshots the vehicle state and
solves from it, so neither the sampling rate nor a slow solve depend on the sim or the draw loop. The sim drives with the
most recent plan, holding it until the next one is ready (like the real car, where the controller runs at its own rate).
"""
import threading
import time
from typing import Callable

from Controller import ControlOutput, VehicleState, compute, get_control, get_trajectory, init as controller_init, Parameters, write_matrices_to_file
from mdf_logger import MdfLogger

params = Parameters(
    deltaT_s=0.08,
    w_1=120.0, # crank this, cuz this reduces projection error. don't crank too high as this will cause numerical instability
    w_2=15.0, # how close you have to follow the line (lateral error). below ~8 the car carries too much speed into corners and spins
    w_3=30, # how motivated you are to move forward
    w_a_x=0.01, # regularization 1
    w_r_dot=0.01, # regularization 2
    w_delta=3.0, # regularization 3
    w_v_theta=0.01, # regularization 4
    w_prox=500.0,
    w_delta_rate=300.0, # steering rate. without it, repeated solves on one state (sim paused) march to a bang-bang steering plan
    A_X_MIN=-10.0, # minimum acceleration in x-direction
    A_X_MAX=10.0, # maximum acceleration in x-direction
    R_DOT_MIN=-0.5, # minimum yaw velocity
    R_DOT_MAX=0.5, # maximum yaw velocity
    DELTA_MIN=-0.6, # minimum steering angle
    DELTA_MAX=0.6, # maximum steering angle
    V_THETA_MIN=0.0, # minimum longitudinal velocity
    V_THETA_MAX=100.0, # maximum longitudinal velocity
)

class ControllerThread:
    def __init__(self, snapshot: Callable[[], tuple[VehicleState, float]], period_s: float, logger: MdfLogger | None = None):
        """
        solves every period_s seconds (wall clock), from snapshot(): a copy of the vehicle state, and its sim time,
        logging each solve to `logger`
        """
        self._snapshot = snapshot
        self._period_s = period_s
        self._logger = logger
        self._cond = threading.Condition()
        self._plan: tuple[ControlOutput, list[VehicleState]] | None = None
        self._error: BaseException | None = None
        self._stop = threading.Event()
        # pausing stops the periodic solves (the sim keeps driving with the last plan). while paused, step() runs one
        # solve at a time. guarded by _control
        self._control = threading.Condition()
        self._paused = False
        self._step_requested = False
        self._thread = threading.Thread(target=self._run, name="controller", daemon=True)
        self._thread.start()

    def latest(self) -> tuple[ControlOutput, list[VehicleState]]:
        """the next control and the predicted trajectory of the most recent plan. only blocks until the first plan"""
        with self._cond:
            self._cond.wait_for(lambda: self._plan is not None or self._error is not None)
            if self._error is not None:
                raise RuntimeError("controller thread failed") from self._error
            assert self._plan is not None
            return self._plan

    @property
    def paused(self) -> bool:
        return self._paused

    def set_paused(self, paused: bool):
        """
        stop (or resume) solving periodically. the sim keeps applying the most recent plan while paused. the first solve
        always runs, even if paused before it, since the sim waits for the first plan before it starts
        """
        with self._control:
            if paused == self._paused:
                return
            self._paused = paused
            self._step_requested = False
            self._control.notify_all()
        print("CONTROLLER PAUSED (n to run one solve)" if paused else "CONTROLLER RESUMED")

    def step(self):
        """while paused, run one solve from the current state. does nothing when not paused"""
        with self._control:
            if self._paused:
                self._step_requested = True
                self._control.notify_all()

    def stop(self):
        self._stop.set()
        with self._control:
            self._control.notify_all()
        self._thread.join()

    def _wait_for_step(self) -> bool:
        """while paused, block until step() (True), or until unpaused or stopped (False)"""
        with self._control:
            self._control.wait_for(lambda: self._step_requested or not self._paused or self._stop.is_set())
            stepped = self._step_requested and self._paused and not self._stop.is_set()
            self._step_requested = False
            return stepped

    def _run(self):
        controller_init(params)
        prev_time_s = None
        next_s = time.monotonic()
        try:
            while not self._stop.wait(max(0.0, next_s - time.monotonic())):
                if self._paused and self._plan is not None:
                    if not self._wait_for_step():
                        next_s = time.monotonic()  # unpaused (or stopping): solve right away, then at the usual rate
                        continue
                    print("CONTROLLER STEP")
                else:
                    next_s = max(next_s + self._period_s, time.monotonic())  # fixed rate, unless a solve overran it
                state, time_s = self._snapshot()
                # compute() releases the GIL while solving. its dt is the sim time since the previous snapshot
                dt_s = 0.0 if prev_time_s is None else time_s - prev_time_s
                prev_time_s = time_s
                solve_start_s = time.perf_counter()
                # only the first solve moves the plan forward by dt_s. the rest re-solve the same snapshot (dt 0), which
                # converges the plan instead of shifting it another dt_s each time
                output = compute(state, dt_s)
                for _ in range(4):
                    if output is None:
                        break
                    output = compute(state, 0.0)
                solve_s = time.perf_counter() - solve_start_s
                if 2*solve_s > self._period_s:
                    print(f"CONTROLLER SOLVE TOO SLOW: dt = {dt_s:.3f} s, solve time = {solve_s:.3f} s")
                if output is not None:
                    plan = (get_control(output), get_trajectory(output))
                    # write_matrices_to_file("matrices.txt")
                    if self._logger is not None:
                        self._logger.log_solve(time_s, dt_s, solve_s, plan[0])
                    with self._cond:
                        self._plan = plan
                        self._cond.notify_all()
                else:
                    # controller_init(params)
                    with self._cond:
                        self._plan = (ControlOutput(0, 0, 0), [])
                        self._cond.notify_all()
        except BaseException as e:
            # hand the error to whoever asks for the plan next, instead of silently driving with the last plan forever
            with self._cond:
                self._error = e
                self._cond.notify_all()
