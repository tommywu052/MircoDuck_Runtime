"""User-selected official-baseline acceptance, separate from hardware readiness."""
import math


def assess(candidate_reports, official_reports, allowed_shortfall=.10):
    if not 0 <= allowed_shortfall <= 1:
        raise ValueError('Invalid allowed shortfall')
    if not candidate_reports or len(candidate_reports) != len(official_reports):
        raise ValueError('A paired official report is required for every candidate report')
    key = lambda r: (r['seed'], r.get('layout'))
    official = {key(r): r for r in official_reports}
    if len(official) != len(official_reports) or len({key(r) for r in candidate_reports}) != len(candidate_reports):
        raise ValueError('Duplicate seed/layout report')
    for c in candidate_reports:
        o = official.get(key(c))
        if o is None:
            raise ValueError('Unmatched seed/layout')
        for field in ['seconds', 'num_envs', 'episode_length_s', 'goal_tolerance_m',
                      'official_play_mode', 'deployment_profile', 'zero_residual', 'layout_weights']:
            if field not in c or field not in o or c[field] != o[field]:
                raise ValueError('Evaluation protocol mismatch: ' + field)
        for r in [c, o]:
            n, successes = r['completed_episodes'], r['completed_safe_goal_episodes']
            if n <= 0 or not 0 <= successes <= n:
                raise ValueError('Invalid episode counts')
    def rate(reports):
        return sum(r['completed_safe_goal_episodes'] for r in reports)/sum(r['completed_episodes'] for r in reports)
    cr, official_rate = rate(candidate_reports), rate(official_reports)
    lower = max(0., official_rate - allowed_shortfall)
    return dict(candidate_safe_rate=cr, official_safe_rate=official_rate,
                difference_percentage_points=100*(cr-official_rate),
                allowed_shortfall_percentage_points=100*allowed_shortfall,
                minimum_accepted_safe_rate=lower,
                safe_rate_criterion_met=cr >= lower or math.isclose(cr, lower, abs_tol=1e-12),
                alternative_relative_10_percent_minimum=.9*official_rate,
                alternative_relative_10_percent_met=cr >= .9*official_rate or math.isclose(cr,.9*official_rate,abs_tol=1e-12),
                hardware_ready=False,
                scope='Paired seed/layout point estimate; report retention/falls separately; not statistical equivalence.')
