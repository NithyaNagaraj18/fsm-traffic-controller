# Finite-State Machine (FSM) Based Traffic Controller

**Topic:** H – Digital Logic & Processor Building Blocks

**Model:** 7-State Synchronous Moore FSM (Embedded CPU Control Unit Analogy)

## Project Files

* `traffic_fsm.py` — Core synchronous Moore FSM simulator, output decoder, safety invariant checker, and CLI workload runner.

* `test_traffic_fsm.py` — Automated 8-case `unittest` verification suite (reset, normal cycle, sensor extension, pedestrian latching, emergency preemption, safety invariants, determinism).

* `sample_workload.json` — 40-cycle test workload covering baseline operation, North-South rush extension, pedestrian crossing, emergency preemption, and synchronous reset.

* `simulation_trace.csv` — Complete 40-cycle input/state/output trace exported from `traffic_fsm.py`.

* `Traffic_Controller_FSM_Report.pdf` — Final project report with CPU control-unit analogy, architecture & state diagrams, state transition table, Boolean output equations, waveforms, performance analysis, limitations, and viva Q&A.

## How to Run (Python 3 / VS Code / Terminal)

### 1. Run the Automated Test Suite

```
python3 test_traffic_fsm.py

```

Expected result: `Ran 8 tests in ~0.001s — OK`.

### 2. Run the 40-Cycle Sample Workload

```
python3 traffic_fsm.py --workload sample_workload.json --csv simulation_trace.csv

```

Outputs the cycle-by-cycle state/output table, utilization summary, and `100% safe` invariant check.