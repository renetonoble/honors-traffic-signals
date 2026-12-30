"""Reproducible SUMO traffic-control pilot, using only simulated straight traffic."""
import argparse
import csv
import json
import random
import statistics
import subprocess
from dataclasses import dataclass, asdict
from pathlib import Path
import xml.etree.ElementTree as ET

DIRECTIONS = ('N', 'S', 'E', 'W')
OPPOSITE = {'N':'S', 'S':'N', 'E':'W', 'W':'E'}
SCENARIOS = ('balanced', 'unbalanced', 'time_varying')
POLICIES = ('fixed', 'queue', 'qlearning')
HOLD, SWITCH = 0, 1
INTERVAL, MIN_GREEN, MAX_GREEN, YELLOW, ALL_RED = 5, 10, 60, 3, 1


def write_xml(path, root):
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def make_network(folder):
    """Build a symmetric four-arm junction with explicit straight connections."""
    from sumolib import checkBinary
    folder.mkdir(parents=True, exist_ok=True)
    nodes = ET.Element('nodes')
    for name, xy in {'J':(0,0),'N':(0,300),'S':(0,-300),'E':(300,0),'W':(-300,0)}.items():
        ET.SubElement(nodes,'node',id=name,x=str(xy[0]),y=str(xy[1]),type='traffic_light' if name=='J' else 'priority')
    edges, connections = ET.Element('edges'), ET.Element('connections')
    for d in DIRECTIONS:
        ET.SubElement(edges,'edge',{'id':f'{d}_in','from':d,'to':'J','numLanes':'1','speed':'13.9'})
        ET.SubElement(edges,'edge',{'id':f'{d}_out','from':'J','to':d,'numLanes':'1','speed':'13.9'})
        ET.SubElement(connections,'connection',{'from':f'{d}_in','to':f'{OPPOSITE[d]}_out','fromLane':'0','toLane':'0'})
    for name,root in [('nodes',nodes),('edges',edges),('connections',connections)]:
        write_xml(folder/f'{name}.xml',root)
    net = folder/'junction.net.xml'
    subprocess.run([checkBinary('netconvert'),'--node-files',str(folder/'nodes.xml'),'--edge-files',str(folder/'edges.xml'), '--connection-files',str(folder/'connections.xml'),'--output-file',str(net),'--no-turnarounds','true'],check=True,capture_output=True,text=True)
    return net


def rate(profile, direction, second, horizon):
    """Arrival probability per approach per second (not an empirical dataset)."""
    if profile == 'balanced':
        return .12
    if profile == 'unbalanced':
        return .23 if direction in ('N','S') else .05
    if profile == 'time_varying':
        ns_busy = second < horizon/2
        return .23 if (direction in ('N','S')) == ns_busy else .05
    raise ValueError(profile)


def make_routes(folder, profile, seed, horizon):
    """Precompute demand; all policies receive *exactly* the same route file."""
    rng = random.Random(seed)
    root = ET.Element('routes')
    ET.SubElement(root,'vType',id='car',accel='2.6',decel='4.5',length='5',minGap='2.5',maxSpeed='13.9',sigma='0')
    for d in DIRECTIONS:
        ET.SubElement(root,'route',id=d,edges=f'{d}_in {OPPOSITE[d]}_out')
    count = 0
    for sec in range(horizon):
        for d in DIRECTIONS:
            if rng.random() < rate(profile,d,sec,horizon):
                ET.SubElement(root,'vehicle',id=f'{d}_{sec}',type='car',route=d,depart=str(sec),departSpeed='max')
                count += 1
    path = folder/f'{profile}_{seed}_{horizon}.rou.xml'
    write_xml(path,root)
    return path,count


def legal_actions(age):
    if age < MIN_GREEN:
        return (HOLD,)
    if age >= MAX_GREEN:
        return (SWITCH,)
    return (HOLD,SWITCH)


def queue_bin(n):
    return 0 if n==0 else 1 if n<=3 else 2 if n<=8 else 3


def observe(ns, ew, phase, age):
    age_bin = 0 if age < MIN_GREEN else 2 if age >= MAX_GREEN else 1
    return queue_bin(ns), queue_bin(ew), phase, age_bin


class QAgent:
    """Tabular Q-learning; no neural network or pre-trained model."""
    def __init__(self, seed=73, alpha=.2, gamma=.95):
        self.q = {}
        self.rng = random.Random(seed)
        self.alpha, self.gamma = alpha, gamma

    def value(self, state, action):
        return self.q.get((state,action),0.)

    def choose(self, state, allowed, epsilon=0.):
        if epsilon and self.rng.random() < epsilon:
            return self.rng.choice(allowed)
        # Stable tie-break: keep the current green when values match.
        return max(allowed,key=lambda a:self.value(state,a))

    def update(self, state, action, reward, next_state, allowed, terminal=False):
        old = self.value(state,action)
        future = 0. if terminal else max(self.value(next_state,a) for a in allowed)
        self.q[(state,action)] = old + self.alpha*(reward + self.gamma*future - old)

    def save(self,path):
        rows = [{'state':list(s),'action':a,'value':v} for (s,a),v in sorted(self.q.items())]
        path.write_text(json.dumps({'alpha':self.alpha,'gamma':self.gamma,'values':rows},indent=2)+'\n')


def policy_action(policy, ns, ew, phase, age, agent, epsilon):
    allowed = legal_actions(age)
    if len(allowed)==1:
        return allowed[0]
    if policy=='fixed':
        return SWITCH if age>=30 else HOLD
    if policy=='queue':
        active,other = (ns,ew) if phase==0 else (ew,ns)
        return SWITCH if other>active else HOLD
    if policy=='qlearning':
        return agent.choose(observe(ns,ew,phase,age),allowed,epsilon)
    raise ValueError(policy)


def signals(links, phase, color='G'):
    """Only a single axis can be green or yellow; map SUMO link indices by lane ID."""
    active = ('N_in_0','S_in_0') if phase==0 else ('E_in_0','W_in_0')
    return ''.join(color if lane in active else 'r' for lane in links)


@dataclass
class Metrics:
    scenario: str
    seed: int
    policy: str
    horizon: int
    scheduled: int
    departed: int
    arrived: int
    pending_insertion: int
    unfinished: int
    average_wait_seconds_per_departed: float
    average_queue_vehicles: float
    halted_vehicle_seconds: int
    switches: int
    collisions: int
    teleports: int


def run_episode(net, routes, scenario, seed, scheduled, horizon, policy, agent=None, epsilon=0., train=False, trace_path=None, gui=False):
    import traci
    from sumolib import checkBinary
    if policy=='qlearning' and agent is None:
        raise ValueError('Q-learning requires a QAgent')
    traci.start([checkBinary('sumo-gui' if gui else 'sumo'),'-n',str(net),'-r',str(routes),'--seed',str(seed),'--step-length','1','--no-step-log','true','--duration-log.disable','true','--time-to-teleport','-1','--collision.action','warn','--no-warnings','true']+(['--start','true','--quit-on-end','true'] if gui else []))
    try:
        tls = traci.trafficlight.getIDList()
        if len(tls)!=1:
            raise RuntimeError(f'Expected one traffic light, got {tls}')
        light=tls[0]
        raw=traci.trafficlight.getControlledLinks(light)
        if len(raw)!=4 or any(len(link)!=1 for link in raw):
            raise RuntimeError('Expected exactly four straight movements')
        lanes=[link[0][0] for link in raw]
        if set(lanes)!={f'{d}_in_0' for d in DIRECTIONS}:
            raise RuntimeError(f'Unexpected incoming lanes: {lanes}')
        phase, age, elapsed = 0, 0, 0
        departed=arrived=halted=switches=collisions=teleports=0
        trace=[]
        traci.trafficlight.setRedYellowGreenState(light, signals(lanes,phase))
        def queues():
            vals={d:traci.lane.getLastStepHaltingNumber(f'{d}_in_0') for d in DIRECTIONS}
            return vals['N']+vals['S'],vals['E']+vals['W']
        while elapsed<horizon:
            ns,ew=queues()
            state=observe(ns,ew,phase,age)
            action=policy_action(policy,ns,ew,phase,age,agent,epsilon)
            old_phase,old_age=phase,age
            decision_cost=0
            if action==SWITCH:
                switches+=1
            for i in range(min(INTERVAL,horizon-elapsed)):
                if action==SWITCH:
                    if i<YELLOW:
                        signal=signals(lanes,old_phase,'y')
                    elif i<YELLOW+ALL_RED:
                        signal='r'*len(lanes)
                    else:
                        if i==YELLOW+ALL_RED:
                            phase=1-old_phase
                            age=0
                        signal=signals(lanes,phase)
                        age+=1
                else:
                    signal=signals(lanes,phase)
                    age+=1
                traci.trafficlight.setRedYellowGreenState(light,signal)
                traci.simulationStep()
                elapsed+=1
                qn,qe=queues()
                decision_cost+=qn+qe
                departed+=traci.simulation.getDepartedNumber()
                arrived+=traci.simulation.getArrivedNumber()
                collisions+=traci.simulation.getCollidingVehiclesNumber()
                teleports+=traci.simulation.getStartingTeleportNumber()
                if trace_path is not None:
                    trace.append((elapsed,old_phase,old_age,action,signal,qn,qe,arrived))
            halted+=decision_cost
            if train:
                nns,new=queues()
                next_state=observe(nns,new,phase,age)
                agent.update(state,action,-decision_cost,next_state,legal_actions(age),elapsed==horizon)
        if trace_path is not None:
            with trace_path.open('w',newline='') as f:
                writer=csv.writer(f);writer.writerow(['second','decision_phase','green_age_at_decision','action','signal','queue_ns','queue_ew','cumulative_arrivals']);writer.writerows(trace)
        return Metrics(scenario,seed,policy,horizon,scheduled,departed,arrived,scheduled-departed,departed-arrived,round(halted/max(1,departed),4),round(halted/horizon,4),halted,switches,collisions,teleports)
    finally:
        traci.close()


def write_csv(path,rows):
    if not rows:
        return
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


def experiment(output, horizon, train_episodes, eval_seeds):
    if train_episodes<1 or horizon<30 or eval_seeds<1:
        raise ValueError('Need positive training/eval counts and >=30 seconds simulation')
    output.mkdir(parents=True,exist_ok=True)
    folder=output/'network'
    net=make_network(folder)
    agent=QAgent()
    training=[]
    for i in range(train_episodes):
        profile=SCENARIOS[i%len(SCENARIOS)]
        seed=100+i
        routes,count=make_routes(folder,profile,seed,horizon)
        epsilon=.4-.3*i/max(1,train_episodes-1)
        m=run_episode(net,routes,profile,seed,count,horizon,'qlearning',agent,epsilon,True)
        training.append(dict(asdict(m),epsilon=round(epsilon,4)))
        print(f'Train {i+1}/{train_episodes}: {profile}, waiting={m.halted_vehicle_seconds}',flush=True)
    agent.save(output/'q_table.json')
    write_csv(output/'training.csv',training)
    rows=[]
    for profile in SCENARIOS:
        for i in range(eval_seeds):
            seed=1000+i
            routes,count=make_routes(folder,profile,seed,horizon)
            for policy in POLICIES:
                trace=output/'sample_trace.csv' if profile=='balanced' and i==0 and policy=='qlearning' else None
                m=run_episode(net,routes,profile,seed,count,horizon,policy,agent,trace_path=trace)
                rows.append(asdict(m))
                print(f'Eval {profile}/{seed}/{policy}: queue={m.average_queue_vehicles}, arrived={m.arrived}/{m.scheduled}',flush=True)
    write_csv(output/'evaluation.csv',rows)
    summary=[]
    for profile in SCENARIOS:
        for policy in POLICIES:
            group=[r for r in rows if r['scenario']==profile and r['policy']==policy]
            metrics=['average_wait_seconds_per_departed','average_queue_vehicles','arrived','pending_insertion','unfinished','switches','collisions','teleports']
            summary.append({'scenario':profile,'policy':policy,'runs':len(group),**{k:round(statistics.mean(r[k] for r in group),4) for k in metrics}})
    write_csv(output/'summary.csv',summary)
    (output/'settings.json').write_text(json.dumps({'horizon':horizon,'train_episodes':train_episodes,'test_seeds':list(range(1000,1000+eval_seeds)),'alpha':agent.alpha,'gamma':agent.gamma,'decision_interval_s':INTERVAL,'min_green_s':MIN_GREEN,'max_green_decision_threshold_s':MAX_GREEN,'yellow_s':YELLOW,'all_red_s':ALL_RED,'q_state_action_entries':len(agent.q)},indent=2)+'\n')
    return rows


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=Path('runs/pilot'))
    p.add_argument('--horizon',type=int,default=600)
    p.add_argument('--train-episodes',type=int,default=18)
    p.add_argument('--eval-seeds',type=int,default=2)
    args=p.parse_args()
    experiment(args.out.resolve(),args.horizon,args.train_episodes,args.eval_seeds)

if __name__=='__main__':
    main()
