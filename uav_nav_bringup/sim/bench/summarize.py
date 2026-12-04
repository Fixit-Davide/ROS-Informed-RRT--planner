#!/usr/bin/env python3
"""Summarise benchmark runs (run_bench.sh): one column per configuration directory.

usage: summarize.py OUT [OUT2 ...]

Runs whose setup failed (the stack never hovered) or that have no result are left out and
counted. Times are the whole tour's, of the runs that reached every goal; medians with the
range in brackets. Per run: contacts and near misses (bench.py), and the stack's events.
"""
import json
import statistics
import sys
from pathlib import Path


def load(d):
    rows = [json.loads(line) for line in (Path(d) / 'results.jsonl').read_text().splitlines()
            if line.strip()]
    ok = [r for r in rows if r.get('setup_ok') and r.get('run')]
    return rows, ok


def med(values, fmt='{:.1f}'):
    if not values:
        return '-'
    m = statistics.median(values)
    return f'{fmt.format(m)} [{fmt.format(min(values))}-{fmt.format(max(values))}]'


def tracked(runs):
    """Share of the samples within 0.7 m of a mover in which perception reported it."""
    close = sum(r.get('close_samples', 0) for r in runs)
    if not close:
        return '-'
    return f"{100 * sum(r.get('close_tracked', 0) for r in runs) / close:.0f} % of {close}"


def column(d):
    rows, ok = load(d)
    runs = [r['run'] for r in ok]
    full = [r for r in runs if r['reached'] == r['legs']]
    legs = sum(r['legs'] for r in runs)
    out = {
        'runs (left out)': f'{len(ok)} ({len(rows) - len(ok)})',
        'goals reached': f"{sum(r['reached'] for r in runs)}/{legs}",
        'tours completed': f'{len(full)}/{len(runs)}',
        'tour time [s]': med([r['time_s'] for r in full]),
        'distance [m]': med([r['distance_m'] for r in full]),
        'closest mover [m]': med([r['mover_clear_m'] for r in runs if r['mover_clear_m'] < 1e8],
                                 '{:.2f}'),
        'closest static [m]': med([r['static_clear_m'] for r in runs], '{:.2f}'),
        'mover contacts': sum(r['mover_contacts'] for r in runs),
        'mover near misses': sum(r['mover_near_misses'] for r in runs),
        'static contacts': sum(r['static_contacts'] for r in runs),
        'static near misses': sum(r['static_near_misses'] for r in runs),
        'tracked when close': tracked(runs),
    }
    for k in ('blocks', 'blocks_by_moving', 'replans', 'recoveries', 'no_path', 'dodges',
              'filter_episodes', 'filter_infeasible', 'unseen_slowdowns'):
        out[f'{k} / run'] = med([r[k] for r in ok], '{:.0f}')
    out['crashed (process died)'] = sum(r['died'] > 0 for r in ok)
    return out


def main():
    dirs = sys.argv[1:]
    if not dirs:
        sys.exit(__doc__)
    cols = [column(d) for d in dirs]
    names = [Path(d).name for d in dirs]
    width = max(len(k) for k in cols[0])
    cw = [max(len(n), *(len(str(c[k])) for k in c)) for n, c in zip(names, cols)]
    print(' ' * width + ' | ' + ' | '.join(n.ljust(w) for n, w in zip(names, cw)))
    for k in cols[0]:
        print(k.ljust(width) + ' | ' + ' | '.join(str(c[k]).ljust(w) for c, w in zip(cols, cw)))


main()
