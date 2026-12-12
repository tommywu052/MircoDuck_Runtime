"""Sequential, bounded official open-field hardware ablations; no robot access."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--cases", nargs="+", required=True)
    p.add_argument("--seed", type=int, default=6174)
    p.add_argument("--num-envs", type=int, default=16)
    p.add_argument("--out", required=True)
    a = p.parse_args()
    root = a.root.resolve()
    out = root / a.out
    out.mkdir(exist_ok=True)
    state = dict(pid=os.getpid(), results=[], robot_commands_sent=0, deployment_ready=False)
    env = dict(os.environ, PYTHONPATH=str(root), DUCK1_TRAINING_DATA=str(root), PYTHONUNBUFFERED="1")
    def save(phase, **kw):
        state.update(phase=phase, updated_unix=time.time(), **kw)
        temporary = out / "pipeline.tmp"
        temporary.write_text(json.dumps(state, indent=2))
        temporary.replace(out / "pipeline.json")
    state["sources"] = {n: hashlib.sha256((root/n).read_bytes()).hexdigest() for n in
                        ("isaac_duck1_adapter.py", "evaluate_isaac_navigation.py", "isaac_duck1_training.py")}
    try:
        for case in a.cases:
            target = out / case
            target.mkdir(exist_ok=False)
            command = ["/home/tommywu/.local/bin/uv", "run", "python", str(root / "evaluate_isaac_navigation.py"),
                       "--task", "IsaacContrib-ObstacleAvoidance-Flat-MicroDuck", "--num_envs", str(a.num_envs),
                       "--device", "cuda:0", "--seconds", "20", "--zero-residual", "--layout", "open",
                       "--eval-seed", str(a.seed), "--adapter-variant", case, "--out", str(target/"report.json"),
                       "presets=backlash"]
            save("evaluating", case=case, command=command)
            with (target / "run.log").open("w") as log:
                subprocess.run(command, cwd=root/"IsaacLab", env=env, stdout=log, stderr=subprocess.STDOUT,
                               timeout=600, check=True)
            report = json.loads((target/"report.json").read_text())
            state["results"].append(dict(case=case, **{k: report[k] for k in (
                "goal_arrivals", "completed_episodes", "fall_events", "collision_events", "moving_twist_mae")}))
            save("evaluating")
        save("complete_diagnostic_only")
    except Exception as exc:
        save("failed", error=repr(exc))
        raise


if __name__ == "__main__":
    main()
