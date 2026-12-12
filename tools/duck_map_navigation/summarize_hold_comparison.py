"""Report the user's baseline-relative acceptance; never infer hardware readiness."""
import argparse
import json
from pathlib import Path
from relative_acceptance import assess


def aggregate(paths):
    fields = ['completed_episodes', 'completed_safe_goal_episodes', 'collision_events',
              'fall_events', 'completed_retained_goal_episodes', 'completed_goal_held_1s_episodes']
    reports = [json.loads(p.read_text()) for p in paths]
    totals = {k: sum(r[k] for r in reports) for k in fields}
    n = totals['completed_episodes']
    totals['safe_rate'] = totals['completed_safe_goal_episodes'] / n if n else None
    totals['retained_rate'] = totals['completed_retained_goal_episodes'] / n if n else None
    totals['seeds'] = [r['seed'] for r in reports]
    totals['post_arrival_falls'] = sum(e['fall'] and e['had_reached_goal_before_step']
                                      for r in reports for e in r['failure_events'])
    cohort = []
    for r in reports:
        first = {}
        for e in r['episode_results']:
            first.setdefault(e['env_id'], e)
        cohort.extend(first.values())
    totals['first_episode_cohort'] = dict(completed=len(cohort),
        safe=sum(e['safe_arrival'] for e in cohort), collisions=sum(e['collision'] for e in cohort),
        falls=sum(e['fall'] for e in cohort), retained=sum(e['retained_inside_goal'] for e in cohort),
        note='Supplement only; does not replace the preregistered all-completed-episode criterion')
    totals['reports'] = [str(p) for p in paths]
    return totals


def compare(official, candidate):
    result = assess([json.loads(Path(p).read_text()) for p in candidate['reports']],
                    [json.loads(Path(p).read_text()) for p in official['reports']])
    return dict(official=official, candidate=candidate, **result)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--job', type=Path, required=True)
    args = p.parse_args()
    job = args.job
    comparisons = {}
    seeds = [s for s in [9274, 9374, 9474] if (job/f'official-mixed-{s}/report.json').exists()]
    if seeds:
        official = aggregate([job/f'official-mixed-{s}/report.json' for s in seeds])
        candidate = aggregate([job/f'candidate-nav-mixed-{s}/report.json' for s in seeds])
        comparisons['r7_selected_vs_official'] = compare(official, candidate)
    handoff_seeds = [s for s in seeds if (job/f'handoff-mixed-{s}/report.json').exists()]
    if handoff_seeds:
        comparisons['stand_handoff_vs_official'] = compare(
            aggregate([job/f'official-mixed-{s}/report.json' for s in handoff_seeds]),
            aggregate([job/f'handoff-mixed-{s}/report.json' for s in handoff_seeds]))
    arrival_seeds = [s for s in seeds if (job/f'arrival-stand-mixed-{s}/report.json').exists()]
    if arrival_seeds:
        comparisons['arrival_stand_vs_official'] = compare(
            aggregate([job/f'official-mixed-{s}/report.json' for s in arrival_seeds]),
            aggregate([job/f'arrival-stand-mixed-{s}/report.json' for s in arrival_seeds]))
    if (job/'official-barrier-9275/report.json').exists():
        comparisons['barrier'] = compare(aggregate([job/'official-barrier-9275/report.json']),
                                          aggregate([job/'candidate-nav-barrier-9275/report.json']))
        if (job/'arrival-stand-barrier-9275/report.json').exists():
            comparisons['arrival_stand_barrier'] = compare(aggregate([job/'official-barrier-9275/report.json']),
                                                  aggregate([job/'arrival-stand-barrier-9275/report.json']))
    for name in ['original-open', 'handoff-open']:
        if (job/name/'report.json').exists():
            comparisons[name] = aggregate([job/name/'report.json'])
    result = dict(comparisons=comparisons, mixed_seed_count=len(seeds),
                  full_baseline_complete=len(seeds)==3 and 'barrier' in comparisons,
                  deployment_ready=False, robot_commands_sent=0,
                  interpretation='10 percentage points below official; better than official is acceptable.',
                  fairness='Same seeds/settings; early collision resets change subsequent sampled episodes.')
    (job/'comparison.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
