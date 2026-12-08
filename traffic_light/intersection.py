"""
intersection.py - Extended-state wrapper around the DFA (optional extension).

The DFA itself stays 5-state. The extras live HERE, as "context" data:
  * green_axis      : which road (NS or EW) gets the next green
  * waiting         : vehicles reported by the sensor
  * outputs         : light colour for North-South and East-West
A safety check guarantees we never show conflicting greens.
"""
import logging
from .dfa import TrafficDFA, State, Symbol

log = logging.getLogger("traffic")

NS, EW = "NS", "EW"
RED, YELLOW, GREEN = "RED", "YELLOW", "GREEN"


class SafetyError(Exception):
    pass


class Intersection:
    def __init__(self, use_recovery_state=False):
        self.dfa = TrafficDFA(use_recovery_state)
        self.green_axis = NS      # axis that will receive the next green
        self.emergency_axis = None
        self.waiting = 0          # vehicles detected by the sensor
        self.history = []         # list of (old, symbol, new)

    @property
    def state(self):
        return self.dfa.state

    def lights(self):
        """Output function: DFA state (+ extended data) -> signal colours."""
        s, ax = self.state, self.green_axis
        other = EW if ax == NS else NS
        if s == State.GREEN:
            out = {ax: GREEN, other: RED}
        elif s == State.YELLOW:
            out = {ax: YELLOW, other: RED}
        elif s == State.EMERGENCY_ACTIVE:
            axis = self.emergency_axis or self.green_axis
            other = EW if axis == NS else NS
            out = {axis: GREEN, other: RED}
        else:
            out = {NS: RED, EW: RED}
        return out

    def _check_safety(self):
        l = self.lights()
        if l[NS] != RED and l[EW] != RED:
            raise SafetyError(f"Unsafe configuration: {l}")

    def process(self, symbol, emergency_axis=None):
        """Feed one symbol; returns (old_state, new_state)."""
        # The DFA keeps one emergency symbol; direction is extended intersection context.
        if symbol == Symbol.EMERGENCY_TRIGGER:
            if emergency_axis not in (None, NS, EW):
                raise ValueError(f"Invalid emergency axis: {emergency_axis!r}")
            if emergency_axis is not None:
                self.emergency_axis = emergency_axis
            elif self.emergency_axis is None:
                self.emergency_axis = self.green_axis
        old, new = self.dfa.step(symbol)

        # --- extended-state updates ---
        if symbol == Symbol.SENSOR and new != State.EMERGENCY_ACTIVE:
            self.waiting += 1
        if old == State.YELLOW and new == State.RED:   # cycle finished -> swap roads
            self.green_axis = EW if self.green_axis == NS else NS
        if old == State.RED and new == State.GREEN:
            self.waiting = 0                           # waiting cars get to go
        if symbol == Symbol.EMERGENCY_CLEAR:
            self.emergency_axis = None

        self._check_safety()
        self.history.append((old, symbol, new))
        if old != new:
            log.info("%s --%s--> %s", old.value, symbol.value, new.value)
        else:
            log.info("%s stays (input: %s)", old.value, symbol.value)
        return old, new
