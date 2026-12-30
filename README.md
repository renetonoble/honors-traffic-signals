# Adaptive Traffic Signal Optimization Using Reinforcement Learning

**Honors miniproject — initial research prototype.** An isolated four-way traffic signal controlled using tabular Q-learning in Eclipse SUMO. This is simulated straight-through traffic, not a controller for a real intersection. No novel-algorithm, real-world safety, or performance-improvement claim is made.

## What is working

- Reproducible four-arm network generated using SUMO `netconvert`.
- Three synthetic demand profiles: balanced arrivals; heavier north–south traffic; and a demand shift from north–south to east–west halfway through a run.
- Three interchangeable policies: fixed-cycle, queue-responsive, and tabular Q-learning.
- Shared demand files and random seeds for each comparison; separate training and evaluation seeds.
- Restricted signal transitions: a 10-second minimum green, 3-second yellow, and 1-second all-red clearance. At the first decision point at or after 60 green seconds the controller must switch. This is an illustrative simulation safety constraint, not a real traffic-engineering specification.
- CSV metrics, a saved Q-table, and a second-by-second trace.

## How the system works

```mermaid
flowchart LR
  A[SUMO simulated intersection] --> B[TraCI reads approach queues]
  B --> C[Discretize NS/EW queues and phase]
  C --> D[Select keep or switch action]
  D --> E[Minimum green and clearance rules]
  E --> F[TraCI changes signal]
  F --> A
  A --> G[Negative stopped-vehicle-seconds]
  G --> H[Q-table update during training]
  H --> D
```

The system uses **Q-learning**, not a deep neural network. A traffic state is `(NS queue bin, EW queue bin, current green axis, green-age category)`; queue bins are 0, 1–3, 4–8, 9+ stopped vehicles. The green-age category distinguishes below-minimum, eligible, and maximum-threshold states. This is a deliberately approximate observation; it does not capture all vehicle positions or upcoming arrivals. The agent chooses to hold or switch every five simulated seconds. Switching spends three seconds on yellow, one all-red and the remaining second on the new green. Every policy uses the same timing constraints; thus the fixed controller switches at the first eligible decision at or after 30 green seconds rather than a literal fixed 30-second timer.

Reward is the negative sum of stopped vehicles over the decision interval: a five-second interval with queues totaling 2, 3, 3, 4, 4 contributes -16. Q-learning estimates expected discounted future reward:

```
Q(s,a) <- Q(s,a) + alpha * (r + gamma * max_allowed Q(s',a') - Q(s,a))
```

`alpha=0.2`, `gamma=0.95`, exploration decreases from 0.4 to 0.1. Terminal steps have no bootstrap value. The learned policy is frozen during test runs; it cannot learn from the evaluation scenarios. The comparison uses independent test seeds 1000–1001, not the training seeds 100–117.

## Reproduce the experiment

Python 3.10+ (tested on Python 3.12), no GPU required. Install the pinned SUMO binaries and Python TraCI bindings in a virtual environment. On platforms where the pip SUMO distribution is unavailable, install a compatible SUMO 1.29 binary and its Python bindings following the [official installation guide](https://sumo.dlr.de/docs/Installing/).

```bash
python -m venv .venv
source .venv/bin/activate  # Windows: .venv\Scripts\activate
python -m pip install -r requirements.txt
python -m unittest -v
python traffic.py --out runs/pilot --horizon 600 --train-episodes 18 --eval-seeds 2
```

See the network in SUMO-GUI (desktop installation required) or run without `--gui` for headless replay:

```bash
python demo.py --policy qlearning --scenario unbalanced --seed 1000 --gui
python demo.py --policy fixed --scenario unbalanced --seed 1000 --gui
```

To quickly test setup: `python traffic.py --out runs/smoke --horizon 60 --train-episodes 1 --eval-seeds 1`.

## Metrics and evaluation

Record each simulation's scheduled, inserted and completed vehicles separately. The average queue is the time mean of the stopped vehicles across all four incoming lanes (SUMO considers speeds <0.1 m/s stopped). The pilot's waiting measure is the accumulated stopped-vehicle-seconds on incoming lanes divided by vehicles actually inserted, including partial wait of trips unfinished at cutoff; it is **not** a completed-trip average or end-to-end trip delay. Throughput is vehicles reaching the end of the simulated route within the common horizon. Pending insertions and unfinished vehicles must be considered alongside waiting and throughput. `collisions` counts SUMO-reported involved vehicles across steps, not unique collision incidents; `teleports` counts reported teleport starts.

The output includes `training.csv`, `evaluation.csv`, `summary.csv`, `settings.json`, `q_table.json`, and `sample_trace.csv`. See `results/pilot/` for the real initial experiment and its limitations. Run longer and vary seeds before claiming any effectiveness.

## Files and learning order

| File | Purpose |
|---|---|
| `traffic.py` | Network and demand creation, observations, policies, Q-learning, run/evaluate |
| `demo.py` | Replay and visualization in SUMO-GUI |
| `test_traffic.py` | Unit tests for actions, signal safety, Q updates, reproducibility |
| `docs/walkthrough.md` | Walkthrough for the team and review |
| `results/pilot/` | Initial real run settings, metrics, trace and model |

## Next milestones

Increase training episodes; evaluate across many independent seeds and demand intensities; add confidence intervals and plots; evaluate different queue-bin choices; test turning traffic and more realistic route distributions; compare queue-responsive and fixed settings fairly. The current pilot does not implement DQN, multi-intersection optimization, camera-based perception, or physical deployment.

## References

- Watkins, C. J. C. H., & Dayan, P. (1992). [Q-learning](https://doi.org/10.1007/BF00992698). *Machine Learning* 8, 279–292.
- López, P. A., et al. (2018). [Microscopic Traffic Simulation using SUMO](https://doi.org/10.1109/ITSC.2018.8569938). IEEE ITSC.
- Eclipse SUMO: [TraCI traffic-light tutorial](https://sumo.dlr.de/docs/Tutorials/TraCI4Traffic_Lights.html), [traffic-light control](https://sumo.dlr.de/docs/Simulation/Traffic_Lights.html), [lane value retrieval](https://sumo.dlr.de/docs/TraCI/Lane_Value_Retrieval.html).

**Initial real pilot:** see [measured results](results/pilot/README.md). Q-learning is not yet better than the queue-responsive controller; it also underperforms the fixed controller on time-varying demand.
