"""
Finite-State Machine (FSM) Based Traffic Controller
Embedded CPU Control Unit Analogy & Synchronous Simulation Model

Models a 4-way intersection traffic controller as a synchronous Moore FSM:
  - State Register (Flip-Flops): holds current_state and cycle_timer on rising clock edge
  - Next-State Combinational Logic: computes next_state from (current_state, inputs, timer)
  - Output Combinational Logic: decodes current_state -> (NS_lights, EW_lights, PED_walk)

Author: Generated Project Deliverable
Python: 3.11+
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import dataclass, asdict
from enum import Enum
from pathlib import Path
from typing import List, Dict


class State(str, Enum):
    """FSM States (encoded as 3-bit state register values in hardware)."""
    S0_NS_GREEN = "S0_NS_GREEN"       # 000: North-South Green, East-West Red
    S1_NS_YELLOW = "S1_NS_YELLOW"     # 001: North-South Yellow, East-West Red
    S2_ALL_RED_1 = "S2_ALL_RED_1"     # 010: Safety clearance before E/W Green
    S3_EW_GREEN = "S3_EW_GREEN"       # 011: North-South Red, East-West Green
    S4_EW_YELLOW = "S4_EW_YELLOW"     # 100: North-South Red, East-West Yellow
    S5_ALL_RED_2 = "S5_ALL_RED_2"     # 101: Safety clearance before N/S Green
    S6_PED_WALK = "S6_PED_WALK"       # 110: All vehicle Red, Pedestrian Walk Green


class LightColor(str, Enum):
    RED = "RED"
    YELLOW = "YELLOW"
    GREEN = "GREEN"


@dataclass(frozen=True)
class TrafficInputs:
    """Synchronous inputs sampled at each rising clock edge."""
    rst: bool = False          # Active-high synchronous reset
    ns_sensor: bool = False    # Vehicle waiting on North-South approach
    ew_sensor: bool = False    # Vehicle waiting on East-West approach
    ped_req: bool = False      # Pedestrian crossing button pressed
    emergency: bool = False    # Emergency vehicle preemption (forces NS/All-Red safe path)


@dataclass(frozen=True)
class TrafficOutputs:
    """Moore outputs determined solely by current_state."""
    ns_light: LightColor
    ew_light: LightColor
    ped_walk: bool

    def is_safe(self) -> bool:
        """Safety invariant: NS and EW must never be non-RED simultaneously."""
        ns_active = self.ns_light in (LightColor.GREEN, LightColor.YELLOW)
        ew_active = self.ew_light in (LightColor.GREEN, LightColor.YELLOW)
        if ns_active and ew_active:
            return False
        if self.ped_walk and (ns_active or ew_active):
            return False
        return True


# Moore Output Decode Table: State -> TrafficOutputs
MOORE_OUTPUT_TABLE: Dict[State, TrafficOutputs] = {
    State.S0_NS_GREEN:  TrafficOutputs(LightColor.GREEN,  LightColor.RED,    False),
    State.S1_NS_YELLOW: TrafficOutputs(LightColor.YELLOW, LightColor.RED,    False),
    State.S2_ALL_RED_1: TrafficOutputs(LightColor.RED,    LightColor.RED,    False),
    State.S3_EW_GREEN:  TrafficOutputs(LightColor.RED,    LightColor.GREEN,  False),
    State.S4_EW_YELLOW: TrafficOutputs(LightColor.RED,    LightColor.YELLOW, False),
    State.S5_ALL_RED_2: TrafficOutputs(LightColor.RED,    LightColor.RED,    False),
    State.S6_PED_WALK:  TrafficOutputs(LightColor.RED,    LightColor.RED,    True),
}


# State duration parameters (in clock cycles)
DEFAULT_DURATIONS: Dict[State, int] = {
    State.S0_NS_GREEN:  4,
    State.S1_NS_YELLOW: 2,
    State.S2_ALL_RED_1: 1,
    State.S3_EW_GREEN:  4,
    State.S4_EW_YELLOW: 2,
    State.S5_ALL_RED_2: 1,
    State.S6_PED_WALK:  3,
}


@dataclass
class SimulationStep:
    cycle: int
    state_before: str
    timer_before: int
    inputs: Dict[str, bool]
    next_state: str
    ns_light: str
    ew_light: str
    ped_walk: bool
    safe: bool


class TrafficControllerFSM:
    """
    Synchronous Moore FSM Traffic Controller.

    Embedded CPU Analogy:
      - `current_state` & `timer` act like the Control Unit's State Register / PC.
      - `compute_next_state()` acts like the Combinational Next-State Logic.
      - `get_outputs()` acts like the Instruction/Control Signal Decoder.
      - `step()` models a single rising clock edge (posedge clk).
    """

    def __init__(self, durations: Dict[State, int] | None = None) -> None:
        self.durations = durations or dict(DEFAULT_DURATIONS)
        self.current_state: State = State.S0_NS_GREEN
        self.timer: int = 0
        self.ped_latched: bool = False
        self.history: List[SimulationStep] = []

    def reset(self) -> None:
        self.current_state = State.S0_NS_GREEN
        self.timer = 0
        self.ped_latched = False

    def get_outputs(self, state: State | None = None) -> TrafficOutputs:
        """Pure Moore output decode logic: f_out(state)."""
        target = state if state is not None else self.current_state
        return MOORE_OUTPUT_TABLE[target]

    def compute_next_state(self, inputs: TrafficInputs) -> State:
        """
        Pure combinational next-state logic: f_next(current_state, timer, inputs).
        Evaluated before the rising clock edge updates the state register.
        """
        if inputs.rst:
            return State.S0_NS_GREEN

        # Emergency preemption: safely clear active green via yellow, or hold ALL_RED_2 -> NS_GREEN
        if inputs.emergency:
            if self.current_state == State.S3_EW_GREEN:
                return State.S4_EW_YELLOW
            if self.current_state == State.S4_EW_YELLOW:
                return State.S4_EW_YELLOW if (self.timer + 1) < self.durations[State.S4_EW_YELLOW] else State.S5_ALL_RED_2
            if self.current_state == State.S6_PED_WALK:
                return State.S5_ALL_RED_2
            if self.current_state in (State.S1_NS_YELLOW, State.S2_ALL_RED_1):
                return State.S5_ALL_RED_2
            return State.S0_NS_GREEN

        duration = self.durations[self.current_state]
        timer_done = (self.timer + 1) >= duration
        ped_pending = self.ped_latched or inputs.ped_req

        if self.current_state == State.S0_NS_GREEN:
            # Stay green until min duration expires; extend if NS has traffic and EW/Ped do not
            if not timer_done:
                return State.S0_NS_GREEN
            if inputs.ns_sensor and not inputs.ew_sensor and not ped_pending:
                return State.S0_NS_GREEN
            return State.S1_NS_YELLOW

        if self.current_state == State.S1_NS_YELLOW:
            return State.S2_ALL_RED_1 if timer_done else State.S1_NS_YELLOW

        if self.current_state == State.S2_ALL_RED_1:
            if not timer_done:
                return State.S2_ALL_RED_1
            if ped_pending:
                return State.S6_PED_WALK
            return State.S3_EW_GREEN

        if self.current_state == State.S3_EW_GREEN:
            if not timer_done:
                return State.S3_EW_GREEN
            if inputs.ew_sensor and not inputs.ns_sensor and not ped_pending:
                return State.S3_EW_GREEN
            return State.S4_EW_YELLOW

        if self.current_state == State.S4_EW_YELLOW:
            return State.S5_ALL_RED_2 if timer_done else State.S4_EW_YELLOW

        if self.current_state == State.S5_ALL_RED_2:
            if not timer_done:
                return State.S5_ALL_RED_2
            if ped_pending:
                return State.S6_PED_WALK
            return State.S0_NS_GREEN

        if self.current_state == State.S6_PED_WALK:
            return State.S3_EW_GREEN if timer_done else State.S6_PED_WALK

        return State.S0_NS_GREEN

    def step(self, cycle: int, inputs: TrafficInputs) -> SimulationStep:
        """Advance simulation by one clock cycle (posedge clk)."""
        state_before = self.current_state
        timer_before = self.timer

        if inputs.ped_req and not inputs.rst:
            self.ped_latched = True

        next_state = self.compute_next_state(inputs)

        # Update state register and timer on clock edge
        if inputs.rst:
            self.reset()
        else:
            if next_state != self.current_state:
                self.current_state = next_state
                self.timer = 0
                if next_state == State.S6_PED_WALK:
                    self.ped_latched = False
            else:
                self.timer += 1

        outputs = self.get_outputs()
        record = SimulationStep(
            cycle=cycle,
            state_before=state_before.value,
            timer_before=timer_before,
            inputs=asdict(inputs),
            next_state=self.current_state.value,
            ns_light=outputs.ns_light.value,
            ew_light=outputs.ew_light.value,
            ped_walk=outputs.ped_walk,
            safe=outputs.is_safe(),
        )
        self.history.append(record)
        return record

    def run_workload(self, workload: List[TrafficInputs]) -> List[SimulationStep]:
        """Run a sequence of clock-cycle inputs and return full trace."""
        self.history.clear()
        for cycle, inp in enumerate(workload):
            self.step(cycle, inp)
        return self.history


def load_workload_json(path: Path) -> List[TrafficInputs]:
    data = json.loads(path.read_text(encoding="utf-8"))
    return [
        TrafficInputs(
            rst=bool(item.get("rst", False)),
            ns_sensor=bool(item.get("ns_sensor", False)),
            ew_sensor=bool(item.get("ew_sensor", False)),
            ped_req=bool(item.get("ped_req", False)),
            emergency=bool(item.get("emergency", False)),
        )
        for item in data["cycles"]
    ]


def print_trace(trace: List[SimulationStep]) -> None:
    header = (
        f"{'Cyc':>3} | {'Prev State':<13} | {'T':>1} | "
        f"{'Inputs (R/N/E/P/Em)':<19} | {'Next State':<13} | "
        f"{'NS':<6} | {'EW':<6} | {'PED':<3} | {'Safe'}"
    )
    print(header)
    print("-" * len(header))
    for s in trace:
        inp = s.inputs
        flags = (
            f"{int(inp['rst'])}/{int(inp['ns_sensor'])}/"
            f"{int(inp['ew_sensor'])}/{int(inp['ped_req'])}/{int(inp['emergency'])}"
        )
        print(
            f"{s.cycle:>3} | {s.state_before:<13} | {s.timer_before:>1} | "
            f"{flags:<19} | {s.next_state:<13} | "
            f"{s.ns_light:<6} | {s.ew_light:<6} | "
            f"{'ON' if s.ped_walk else 'OFF':<3} | {s.safe}"
        )


def export_trace_csv(trace: List[SimulationStep], out_csv: Path) -> None:
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "cycle", "state_before", "timer_before",
            "rst", "ns_sensor", "ew_sensor", "ped_req", "emergency",
            "next_state", "ns_light", "ew_light", "ped_walk", "safe"
        ])
        for s in trace:
            inp = s.inputs
            writer.writerow([
                s.cycle, s.state_before, s.timer_before,
                int(inp["rst"]), int(inp["ns_sensor"]), int(inp["ew_sensor"]),
                int(inp["ped_req"]), int(inp["emergency"]),
                s.next_state, s.ns_light, s.ew_light, int(s.ped_walk), int(s.safe)
            ])


def main() -> None:
    parser = argparse.ArgumentParser(description="FSM Traffic Controller Simulator")
    parser.add_argument("--workload", type=Path, required=True, help="Path to workload JSON")
    parser.add_argument("--csv", type=Path, default=None, help="Optional CSV trace output")
    args = parser.parse_args()

    workload = load_workload_json(args.workload)
    fsm = TrafficControllerFSM()
    trace = fsm.run_workload(workload)
    print_trace(trace)

    # Summary metrics
    total = len(trace)
    ns_green = sum(1 for s in trace if s.ns_light == "GREEN")
    ew_green = sum(1 for s in trace if s.ew_light == "GREEN")
    ped_on = sum(1 for s in trace if s.ped_walk)
    all_safe = all(s.safe for s in trace)
    print("\nSimulation Summary:")
    print(f"  Total Clock Cycles : {total}")
    print(f"  NS Green Cycles    : {ns_green} ({100.0 * ns_green / total:.1f}%)")
    print(f"  EW Green Cycles    : {ew_green} ({100.0 * ew_green / total:.1f}%)")
    print(f"  Pedestrian Walk    : {ped_on} ({100.0 * ped_on / total:.1f}%)")
    print(f"  Safety Invariant   : {'PASS (100% safe)' if all_safe else 'FAIL'}")

    if args.csv:
        export_trace_csv(trace, args.csv)
        print(f"  Exported CSV trace : {args.csv}")


if __name__ == "__main__":
    main()
