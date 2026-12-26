"""Advances the simulation by one step and returns its time.

Normal mode: CARLA runs freely and we follow it. When the computer is busy the
simulation time can jump by seconds, which shortens or stretches signal phases.

Steady mode (main.py --steady-time): CARLA waits for us and every step is exactly
STEADY_STEP_S long, so time can never jump; a busy computer only makes the run
slower. close() MUST run at the end, otherwise CARLA keeps waiting for ticks; a
simulator left in that state by a killed run is repaired at the next start.
"""

import logging
import time

import config

logger = logging.getLogger(__name__)


class SimClock:
    def __init__(self, world, traffic_manager, steady=False, step_s=None,
                 wall=time.perf_counter, sleep=time.sleep):
        self._world = world
        self._tm = traffic_manager
        self._step = config.STEADY_STEP_S if step_s is None else step_s
        self._wall = wall
        self._sleep = sleep
        self._next_wall = None
        self.steady = False
        if world.get_settings().synchronous_mode:
            logger.warning("The simulator was left waiting for ticks by an earlier run; "
                           "switching it back to normal.")
            self._apply(False)
        if steady:
            self.steady = True               # set first: close() must undo a partial switch
            self._apply(True)
            logger.info("Steady time is on: every step is %.2f s", self._step)

    def _apply(self, synchronous):
        settings = self._world.get_settings()
        settings.synchronous_mode = synchronous
        settings.fixed_delta_seconds = self._step if synchronous else None
        self._world.apply_settings(settings)
        self._tm.set_synchronous_mode(synchronous)

    def wait(self):
        """Move on by one step; returns the simulation time in seconds."""
        if not self.steady:
            return self._world.wait_for_tick(10.0).timestamp.elapsed_seconds
        now = self._wall()                   # never run faster than real time
        if self._next_wall is not None and self._next_wall > now:
            self._sleep(self._next_wall - now)
            now = self._next_wall
        self._next_wall = now + self._step
        self._world.tick(10.0)
        return self._world.get_snapshot().timestamp.elapsed_seconds

    def close(self):
        """Give CARLA its own clock back (safe to call twice)."""
        if not self.steady:
            return
        self.steady = False
        try:
            self._apply(False)
        except RuntimeError as exc:
            logger.error("Could not switch the simulator back to normal time: %s", exc)
