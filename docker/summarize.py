#!/usr/bin/env python
"""Combine the planner's own per-stage timing prints (b_traj_node ROS_WARN lines)
with the runner's trajectory evaluation and print the final RESULT line."""
import json, re, sys
import numpy as np

log, rj = sys.argv[1], sys.argv[2]
txt = open(log).read()
pat = {
    'EDT (distance field)': r'time in generate EDT is ([0-9.eE+-]+)',
    'FMM path search': r'Time in Fast Marching computing is ([0-9.eE+-]+)',
    'corridor generation': r'Time consume in corridor generation is ([0-9.eE+-]+)',
    'QP (setup+solve)': r'The time consumation of the program is ([0-9.eE+-]+)',
    'OSQP solve only': r'osqp_time=([0-9.eE+-]+)s',
}
print('\n[demo] ===== per-stage computation time (all planning calls, ms) =====')
stage = {}
for k, p in pat.items():
    v = np.array([float(x) for x in re.findall(p, txt)]) * 1000.0
    stage[k] = v
    if len(v):
        print('[demo] %-22s n=%3d  mean=%8.2f  median=%8.2f  max=%8.2f' % (k, len(v), v.mean(), np.median(v), v.max()))
import collections; print('[demo] OSQP statuses: %s' % dict(collections.Counter(re.findall(r"status=(.*?) iter=", txt))))
print('[demo] solver failures in log: %d' % len(re.findall(r'In solver, falied', txt)))
try:
    R = json.load(open(rj))
except Exception as e:
    print('[demo] no runner results: %s' % e); print('[demo] RESULT: FAIL'); sys.exit(1)
if 'goals' not in R:
    print('[demo] runner error: %s' % R); print('[demo] RESULT: FAIL'); sys.exit(1)
print('\n[demo] ===== per-goal results (first trajectory of each goal + executed flight) =====')
print('[demo] %-4s %-22s %-7s %6s %7s %7s %7s %8s %8s %8s %6s %8s' % (
    'goal', 'target', 'success', 'replan', 'T[s]', 'L[m]', 'line[m]', 'max|v|', 'max|a|', 'corr_ok', 'coll', 'clear[m]'))
allt = []
for i, g in enumerate(R['goals']):
    t = g['trajectories'][0] if g['trajectories'] else {}
    allt += g['trajectories']
    print('[demo] %-4d %-22s %-7s %6d %7.2f %7.2f %7.2f %8.3f %8.3f %8s %6d %8.2f' % (
        i + 1, '(%.1f,%.1f,%.1f)' % tuple(g['goal']), g['success'], max(0, g['n_trajectories'] - 1),
        t.get('duration', float('nan')), t.get('length', float('nan')), g['straight_line'],
        t.get('max_abs_vel_axis', float('nan')), t.get('max_abs_acc_axis', float('nan')),
        t.get('corridor_ok'), g['executed_in_obstacle'], g['executed_min_clearance']))
n_ok = sum(g['success'] for g in R['goals'])
vel_ok = all(t['vel_ok'] for t in allt)
corr = [t['corridor_ok'] for t in allt if t['corridor_ok'] is not None]
print('\n[demo] trajectories evaluated: %d; velocity limit (|v_axis|<=%.1f on control points) satisfied: %d/%d '
      '(max ctrl-pt %.4f, max sampled %.4f); corridor containment: %d/%d (max violation %.2e m); '
      'trajectory samples inside true obstacles: %d inside the planner local-map box (20x16 m), %d outside it (unknown space)' % (
    len(allt), R['max_vel'], sum(t['vel_ok'] for t in allt), len(allt),
    max(t['max_abs_vel_ctrlpt'] for t in allt) if allt else float('nan'),
    max(t['max_abs_vel_axis'] for t in allt) if allt else float('nan'),
    sum(corr), len(corr), max([t['corridor_max_violation'] for t in allt if t['corridor_max_violation'] is not None] or [float('nan')]),
    sum(t.get('samples_in_obstacle_sensed', 0) for t in allt),
    sum(t.get('samples_in_obstacle', 0) - t.get('samples_in_obstacle_sensed', 0) for t in allt)))
print('[demo] goals reached collision-free: %d/%d' % (n_ok, len(R['goals'])))
tol_v = sum(t['max_abs_vel_ctrlpt'] <= R['max_vel'] + 0.05 for t in allt)
tol_c = sum(t['corridor_max_violation'] <= 0.05 for t in allt if t['corridor_max_violation'] is not None)
print('[demo] within 5 cm/s / 5 cm (OSQP tolerance): velocity %d/%d, corridor %d/%d' % (tol_v, len(allt), tol_c, len(corr)))
# PASS = every goal reached without touching a ground-truth obstacle (executed flight)
ok = n_ok == len(R['goals']) and len(allt) > 0
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
sys.exit(0 if ok else 1)
