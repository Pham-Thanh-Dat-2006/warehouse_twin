"""Replan a locally blocked task around actual vehicle positions, without dropping cargo."""
import math
from warehouse_routes import tracking_plan

def recover_waiters(active,positions,navigator,traffic,grants,sim,extra_avoid=()):
    for i,state in active.items():
        if i in grants:
            state.pop('blocked_since',None);continue
        state.setdefault('blocked_since',sim)
        if sim-state['blocked_since']<4 or sim<state.get('retry_at',0):continue
        if state.get('wait') is not None or state.get('until'):continue
        future=state.get('future')
        if future is not None and not future.done():continue
        state['retry_at']=sim+4
        task=state['task'];phase=state['phase'];goal=task['routes'][phase][1][-1]
        other=[p[:2] for j,p in positions.items() if j!=i]
        if any(math.dist(p,goal)<2.5 for p in other):continue
        base=navigator.by_robot.get(i,navigator)
        nav=base.avoiding(other,2.5).avoiding(extra_avoid,2.8);nav.relaxed=True
        try:points=nav.plan(positions[i][:2],goal)
        except ValueError:continue
        if len(points)<2 or all(math.dist(points[0],p)<1e-8 for p in points):continue
        task['routes'][phase]=(task['routes'][phase][0],points)
        state['index']=1;state['reroutes']=state.get('reroutes',0)+1
        if 'points' in state:
            state['points'],state['reach_radii'],state['corridors']=tracking_plan(points)
            state['future']=None;state['goal']=None;state['may_move']=False
            state['best']=math.inf;state['last_progress']=sim
        state['blocked_since']=sim
        traffic.owners.discard(i);traffic.serial+=1;traffic.tickets[i]=traffic.serial
        return i
    return None
