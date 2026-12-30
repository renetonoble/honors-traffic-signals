# Understanding the prototype

## 1. What are we solving?

A signal with fixed green times may waste time when one direction is empty while vehicles wait in another. We want to discover whether an agent using current queue information can choose better green intervals, under the same basic timing rules as simpler controllers. We investigate in simulation, not on a real road.

## 2. Why SUMO and TraCI?

SUMO simulates individual vehicles, including acceleration, braking and interaction with a signal. The Python TraCI interface lets us observe queues and change the traffic light during each step. `make_network` creates four incoming and four outgoing roads with one lane each, plus explicitly allowed straight-through movements. `netconvert` transforms these into a SUMO network. `make_routes` samples arrivals in a seeded random generator before any policy runs. Reusing the route file matters: changing demand between methods would invalidate the comparison.

## 3. State, action and reward

Suppose north–south has 6 stopped cars, east–west has 2, north–south is green, and it has been green for 20 seconds. `observe` turns that into `(2,1,0,1)` using the four queue bins, current axis and eligibility category. It is a small table, not an image or neural network.

An action is HOLD or SWITCH. `legal_actions` prevents switching before the minimum green and requires a switch when reaching the maximum threshold on a decision boundary. A switch goes through yellow then all red before the opposite green. `signals` derives the signal string from the actual SUMO movement order; it never assumes that north is the first signal index. Each decision covers up to five seconds.

A reward of -16 means 16 stopped-vehicle-seconds accumulated during a decision, so less stopping is better. We measure the entire decision including clearing the intersection, not only the successful green seconds.

## 4. What Q-learning actually learns

Each table entry is an estimated long-term reward for a state and action. At first each entry is zero. When exploration selects an action, we observe a reward and next state. `QAgent.update` nudges the estimate toward the reward plus discounted value of the next state. For a terminal step there is no next reward. If an action is not allowed, it is excluded from the next-state maximum. `QAgent.choose` uses epsilon-greedy exploration during training and greedy choice in evaluation. Ties favor holding; this can matter with little training and is a limitation worth testing.

## 5. Why compare two baselines?

Fixed-cycle is our simplest control: switch after approximately 30 green seconds. Queue-responsive is stronger and reacts if the opposite axis has more stopped vehicles than the active axis. The RL model must beat meaningful baselines, not merely appear adaptive. All three see identical generated arrivals and use the same clearance rules. Training seeds differ from test seeds to avoid reporting memorized test results.

## 6. How to read the results

Look at `summary.csv`: lower average queue or waiting can be good, but only when throughput, unfinished trips and vehicles not yet inserted are also checked. A controller that leaves more cars outside the simulation may appear deceptively good. Results are a tiny initial experiment, not proof of generalization. If RL does not beat queue-responsive, report that honestly, improve training and test on more seeds rather than changing the claimed result.

## 7. Review questions to practice

- Why use reinforcement learning rather than supervised learning? Where would the correct action labels come from?
- Why does discretization help tabular learning? What information does this state representation lose?
- Why penalize stopping throughout a yellow interval? What other rewards could we investigate?
- How can a model look effective simply because fewer vehicles enter the junction?
- Why does the test agent not update its Q-table? Why are test seeds different?
- Can this work on a real junction? What validation, sensing, turning movement, pedestrian phases and engineering safeguards are missing?

**Suggested division for learning:** one teammate studies `make_network` and baseline controllers; the other studies the Q-table update and reward. Swap explanations, then jointly replay a test seed and interpret the exported metrics. Both should be able to describe the whole pipeline.
