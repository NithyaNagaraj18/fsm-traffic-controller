"""
Unit & Functional Test Suite for the FSM Traffic Controller
Verifies reset, normal sequencing, sensor extension, pedestrian latching,
emergency preemption, safety invariants, and determinism.
"""

import unittest
from traffic_fsm import (
    TrafficControllerFSM,
    TrafficInputs,
    State,
    LightColor,
    MOORE_OUTPUT_TABLE,
)


class TestTrafficControllerFSM(unittest.TestCase):
    def setUp(self) -> None:
        self.fsm = TrafficControllerFSM()

    def test_01_initial_state_and_moore_outputs(self) -> None:
        self.assertEqual(self.fsm.current_state, State.S0_NS_GREEN)
        out = self.fsm.get_outputs()
        self.assertEqual(out.ns_light, LightColor.GREEN)
        self.assertEqual(out.ew_light, LightColor.RED)
        self.assertFalse(out.ped_walk)
        self.assertTrue(out.is_safe())

    def test_02_synchronous_reset_from_ew_green(self) -> None:
        # Advance to S3_EW_GREEN
        for c in range(7):
            self.fsm.step(c, TrafficInputs(ew_sensor=True))
        self.assertEqual(self.fsm.current_state, State.S3_EW_GREEN)

        # Assert synchronous reset
        step = self.fsm.step(7, TrafficInputs(rst=True))
        self.assertEqual(step.next_state, State.S0_NS_GREEN.value)
        self.assertEqual(self.fsm.timer, 0)
        self.assertEqual(step.ns_light, "GREEN")
        self.assertEqual(step.ew_light, "RED")

    def test_03_normal_full_cycle_without_pedestrian(self) -> None:
        expected_sequence = (
            [State.S0_NS_GREEN] * 3 +   # cycles 0,1,2 stay in S0 (timer 0->1->2->3)
            [State.S1_NS_YELLOW] * 2 +  # cycle 3->S1, cycle 4->S1
            [State.S2_ALL_RED_1] * 1 +  # cycle 5->S2
            [State.S3_EW_GREEN] * 4 +   # cycle 6->S3, 7,8,9 stay in S3
            [State.S4_EW_YELLOW] * 2 +  # cycle 10->S4, 11 stay in S4
            [State.S5_ALL_RED_2] * 1 +  # cycle 12->S5
            [State.S0_NS_GREEN]         # cycle 13->S0
        )
        actual = []
        for c in range(len(expected_sequence)):
            step = self.fsm.step(c, TrafficInputs(ns_sensor=True, ew_sensor=True))
            actual.append(State(step.next_state))
            self.assertTrue(step.safe)
        self.assertEqual(actual, expected_sequence)

    def test_04_sensor_driven_ns_green_extension(self) -> None:
        # Keep ns_sensor=True, ew_sensor=False beyond min duration (4 cycles)
        for c in range(6):
            step = self.fsm.step(c, TrafficInputs(ns_sensor=True, ew_sensor=False))
            self.assertEqual(step.next_state, State.S0_NS_GREEN.value)

        # Once ew_sensor arrives, transition to S1_NS_YELLOW
        step = self.fsm.step(6, TrafficInputs(ns_sensor=True, ew_sensor=True))
        self.assertEqual(step.next_state, State.S1_NS_YELLOW.value)

    def test_05_pedestrian_request_latching_and_walk_phase(self) -> None:
        # Press ped_req during cycle 1 while in S0_NS_GREEN
        self.fsm.step(0, TrafficInputs())
        self.fsm.step(1, TrafficInputs(ped_req=True))
        self.assertTrue(self.fsm.ped_latched)

        # Run until S2_ALL_RED_1 completes (cycles 2..6)
        states = []
        for c in range(2, 10):
            s = self.fsm.step(c, TrafficInputs())
            states.append((s.next_state, s.ped_walk))

        self.assertIn((State.S6_PED_WALK.value, True), states)
        walk_cycles = sum(1 for st, pw in states if st == State.S6_PED_WALK.value and pw)
        self.assertEqual(walk_cycles, 3)

    def test_06_emergency_preemption_safe_transition(self) -> None:
        # Move into S3_EW_GREEN
        for c in range(7):
            self.fsm.step(c, TrafficInputs(ew_sensor=True))
        self.assertEqual(self.fsm.current_state, State.S3_EW_GREEN)

        # Trigger emergency: must transition S3 -> S4_EW_YELLOW -> S5_ALL_RED_2 -> S0_NS_GREEN
        s1 = self.fsm.step(7, TrafficInputs(emergency=True))
        self.assertEqual(s1.next_state, State.S4_EW_YELLOW.value)
        s2 = self.fsm.step(8, TrafficInputs(emergency=True))
        self.assertEqual(s2.next_state, State.S4_EW_YELLOW.value)
        s3 = self.fsm.step(9, TrafficInputs(emergency=True))
        self.assertEqual(s3.next_state, State.S5_ALL_RED_2.value)
        s4 = self.fsm.step(10, TrafficInputs(emergency=True))
        self.assertEqual(s4.next_state, State.S0_NS_GREEN.value)

    def test_07_all_states_satisfy_safety_invariant(self) -> None:
        for state, out in MOORE_OUTPUT_TABLE.items():
            self.assertTrue(out.is_safe(), f"Unsafe output in {state}")

    def test_08_determinism_across_identical_runs(self) -> None:
        workload = [
            TrafficInputs(ns_sensor=True, ew_sensor=False),
            TrafficInputs(ns_sensor=True, ew_sensor=True),
            TrafficInputs(ped_req=True),
            TrafficInputs(),
            TrafficInputs(emergency=True),
            TrafficInputs(),
        ]
        fsm_a = TrafficControllerFSM()
        fsm_b = TrafficControllerFSM()
        trace_a = fsm_a.run_workload(workload)
        trace_b = fsm_b.run_workload(workload)
        self.assertEqual(trace_a, trace_b)


if __name__ == "__main__":
    unittest.main(verbosity=2)