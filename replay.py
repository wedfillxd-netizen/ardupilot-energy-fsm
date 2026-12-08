#!/usr/bin/env python3
"""Offline replay of recorded flight phases and a diagnostic resource state.
No connection to SITL or autopilot, no mission commands or flight control.
"""
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RESERVE = 7.326
BUDGETS = (36.63, 15.0, 14.0, 13.9, 10.0, 7.326, 5.0)


def load(name):
    with (ROOT / name).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def save(name, rows):
    with (ROOT / name).open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def classify(initial, consumed):
    if consumed is None or not all(math.isfinite(x) and x >= 0 for x in (initial, consumed)):
        return 'UNKNOWN'
    remaining = initial - consumed
    if remaining <= 0:
        return 'EXHAUSTED'
    if remaining < RESERVE:
        return 'RESERVE_LOW'
    return 'RESERVE_OK'


def prepare():
    samples = []
    prev_t = 0.0
    prev_p = 0.0  # first recorded power is zero
    energy = 0.0
    native_start = None
    for row in load('battery_telemetry.csv'):
        t = float(row['time_from_arm_s'])
        p = float(row['voltage_V']) * float(row['current_A'])
        native = float(row['onboard_energy_Wh'])
        if not all(math.isfinite(x) for x in (t, p, native)) or t <= prev_t:
            raise ValueError('Invalid or nonmonotonic BAT sample')
        if native_start is None:
            native_start = native
            if abs(p) > 1e-9:
                raise ValueError('First sample is not zero power; check initial interval')
        energy += (prev_p + p) * (t - prev_t) / 7200
        samples.append((t, 'BAT', energy, native - native_start))
        prev_t, prev_p = t, p
    events = []
    for row in load('fsm_events.csv'):
        msg = row['message']
        if msg.startswith('FSM V2: '):
            old, new = msg[len('FSM V2: '):].split(' -> ')
            events.append((float(row['time_from_arm_s']), 'FSM', old, new))
    assert samples and events
    return samples, events


def replay(samples, events, initial):
    phase = 'IDLE'
    consumed = None
    last_sample = None
    rows = []
    transitions = []
    previous = None
    for t, kind, a, b in sorted(samples + events, key=lambda x: (x[0], x[1] != 'FSM')):
        if kind == 'BAT':
            consumed, last_sample = a, t
        else:
            if phase != a:
                raise ValueError(f'FSM event mismatch: {phase} != {a}')
            phase = b
        resource = classify(initial, consumed)
        state = phase + '+' + resource
        row = dict(initial_Wh=initial, time_s=round(t, 6), source=kind,
                   flight_state=phase, energy_state=resource,
                   consumed_Wh=None if consumed is None else round(consumed, 8),
                   remaining_Wh=None if consumed is None else round(initial-consumed, 8),
                   last_BAT_s=last_sample,
                   BAT_age_s=None if last_sample is None else round(t-last_sample, 6))
        rows.append(row)
        if state != previous:
            transitions.append(row.copy())
            previous = state
    return rows, transitions


def main():
    samples, events = prepare()
    assert classify(10, None) == 'UNKNOWN'
    assert classify(RESERVE, 0) == 'RESERVE_OK'
    assert classify(RESERVE-0.001, 0) == 'RESERVE_LOW'
    assert classify(1, 1) == 'EXHAUSTED'
    assert classify(1, -1) == 'UNKNOWN'
    assert classify(float('nan'), 0) == 'UNKNOWN'
    assert [x[3] for x in events] == ['ARMED', 'FLIGHT', 'LANDING', 'FINISH', 'IDLE']
    all_rows, all_transitions, summaries = [], [], []
    for budget in BUDGETS:
        rows, transitions = replay(samples, events, budget)
        low = next((r for r in rows if r['source']=='BAT' and r['energy_state'] in ('RESERVE_LOW','EXHAUSTED')), None)
        exhausted = next((r for r in rows if r['source']=='BAT' and r['energy_state']=='EXHAUSTED'), None)
        end = rows[-1]
        assert end['flight_state'] == 'IDLE'
        summaries.append(dict(initial_Wh=budget, last_BAT_s=samples[-1][0],
                              final_consumed_Wh=end['consumed_Wh'], final_remaining_Wh=end['remaining_Wh'],
                              final_energy_state=end['energy_state'],
                              first_below_reserve_s=None if low is None else low['time_s'],
                              phase_at_first_below_reserve=None if low is None else low['flight_state'],
                              first_exhausted_s=None if exhausted is None else exhausted['time_s']))
        all_rows.extend(rows)
        all_transitions.extend(transitions)
    save('replay_timeline.csv', all_rows)
    save('composite_transitions.csv', all_transitions)
    save('scenario_summary.csv', summaries)
    errors = [x[2]-x[3] for x in samples]
    rmse = math.sqrt(sum(x*x for x in errors)/len(errors))
    mae = sum(abs(x) for x in errors)/len(errors)
    print(f'BAT samples: {len(samples)}; FSM transitions: {len(events)}')
    print(f'Last BAT: t={samples[-1][0]:.6f} s, E_trap={samples[-1][2]:.8f} Wh, E_native={samples[-1][3]:.8f} Wh')
    print(f'RMSE={rmse:.8f} Wh; MAE={mae:.8f} Wh; max_abs={max(map(abs,errors)):.8f} Wh (same simulated battery source)')
    for r in summaries:
        print(r)
    print('PASS: 6 classifier checks, recorded FSM sequence and 7 terminal-state checks')


if __name__ == '__main__':
    main()
