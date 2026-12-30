# Initial pilot results — 30 December 2026

Real SUMO 1.29.0 simulations, 600 simulated seconds each, with 18 training episodes and 18 held-out evaluation episodes (3 traffic profiles × 2 seeds × 3 policies). Seed list and hyperparameters are in `settings.json`. No test-time Q-table updates.

| Demand | Policy | Mean stopped seconds per inserted car | Mean queue (cars) | Mean completed trips | Mean uninserted cars |
|---|---|---:|---:|---:|---:|
| Balanced | Fixed | 11.18 | 5.45 | 260.5 | 0 |
| Balanced | Queue | 5.33 | 2.58 | 266.5 | 0 |
| Balanced | Q-learning | 7.59 | 3.73 | 265.0 | 0 |
| Unbalanced | Fixed | 17.46 | 10.12 | 299.5 | 0 |
| Unbalanced | Queue | 8.65 | 5.00 | 307.0 | 0 |
| Unbalanced | Q-learning | 15.78 | 9.19 | 299.0 | 0 |
| Time-varying | Fixed | 17.72 | 10.38 | 311.0 | 0 |
| Time-varying | Queue | 8.83 | 5.13 | 312.5 | 0 |
| Time-varying | Q-learning | 33.92 | 18.83 | 252.0 | 14 |

![Average queue by policy and demand profile](queue_comparison.svg)

**Interpretation:** the initial Q-learning agent improves average queue versus fixed time on the balanced and unbalanced profiles but does not outperform the queue-responsive baseline in any of the three profiles. It performs poorly when demand changes mid-run, where some scheduled vehicles cannot enter before cutoff. This is precisely why the stronger baseline and insertion/throughput counts are needed. Do not infer general performance from two test seeds. The next experiment should vary training duration and demand, evaluate on more independent seeds, and investigate whether the approximate queue-only observation and exploration schedule contribute to the poor switching behavior. This is an early research result, not a completed optimization system.

Metrics use partial waits for all inserted vehicles and report unfinished trips separately. No collision or teleport reports were recorded in these 18 evaluation episodes; this does not establish real-world safety.
