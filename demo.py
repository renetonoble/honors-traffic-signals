"""Replay a single controller, optionally in SUMO's graphical simulator."""
import argparse
import json
from pathlib import Path
from dataclasses import asdict
from traffic import QAgent, POLICIES, SCENARIOS, make_network, make_routes, run_episode


def load_agent(path):
    data=json.loads(path.read_text())
    agent=QAgent(alpha=data['alpha'],gamma=data['gamma'])
    for row in data['values']:
        agent.q[(tuple(row['state']),row['action'])]=row['value']
    return agent


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--policy',choices=POLICIES,default='qlearning')
    p.add_argument('--scenario',choices=SCENARIOS,default='unbalanced')
    p.add_argument('--seed',type=int,default=1000)
    p.add_argument('--horizon',type=int,default=600)
    p.add_argument('--model',type=Path,default=Path('results/pilot/q_table.json'))
    p.add_argument('--gui',action='store_true')
    p.add_argument('--out',type=Path,default=Path('runs/demo'))
    a=p.parse_args()
    if a.horizon<30:
        p.error('--horizon must be at least 30 seconds')
    folder=a.out.resolve()
    net=make_network(folder)
    routes,count=make_routes(folder,a.scenario,a.seed,a.horizon)
    agent=load_agent(a.model) if a.policy=='qlearning' else None
    metrics=run_episode(net,routes,a.scenario,a.seed,count,a.horizon,a.policy,agent,gui=a.gui,trace_path=folder/'trace.csv')
    print(json.dumps(asdict(metrics),indent=2))

if __name__=='__main__': main()
