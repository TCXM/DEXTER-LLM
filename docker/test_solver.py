#!/usr/bin/env python3
"""Check the HiGHS stand-in for Gurobi under the authors' unmodified TaskAllocSolver.

Random problems of the kind task_manager.py builds (2 to 4 subtasks, 4 to 8 robots) plus free
mixtures are solved as the authors do (MIPGap 0.99, then 0.2) and compared with a brute force
that shares no code with the model; with a gap near 0, HiGHS, GLPK and brute force must agree.
Environment: SOLVER_CASES (default 200), SOLVER_SEED (default 1), SOLVER_OUT (JSON file).
"""
import contextlib
import io
import json
import math
import os
import random
import sys
import time

import cvxpy as cp

from schedule_model import assignment_errors, brute_force, best_order
from task_alloc_dataclasses import MetaTask, Robot, TA_Problem
from task_alloc_solver import TaskAllocSolver

KINDS = ["extinguisher", "cart", "transporter", "operator"]


def random_problem(rng, late):
    robots = [{"id": i, "type": KINDS[i // 2], "speed": 1.0,
               "initial_location": [rng.uniform(-28, 28), rng.uniform(-18, 18), 1.0],
               "free_time": late + rng.uniform(0, 150)} for i in range(8)]
    spot = [[rng.uniform(-28, 28), rng.uniform(-18, 18), 1.0] for _ in range(4)]
    shape = rng.choice(["pair", "rescue", "mixed"])
    same, different = [], []
    if shape == "pair":
        kind = rng.choice(KINDS)
        rows = [(kind, spot[0]), (kind, spot[1])]
        deps, same = [(0, 1)], [(1, 0)]
    elif shape == "rescue":
        rows = [("operator", spot[0]), ("transporter", spot[0]),
                ("operator", spot[0]), ("transporter", spot[1])]
        deps, same = [(0, 2), (1, 2), (2, 3)], [(2, 0), (3, 1)]
    else:
        rows = [(rng.choice(KINDS[:2]), spot[i]) for i in range(rng.choice([3, 4]))]
        deps = [(i, j) for j in range(len(rows)) for i in range(j) if rng.random() < 0.3]
        if rng.random() < 0.4:
            different = [(0, 1)]
    tasks = [{"id": 100 + i, "location": place, "required_robot_type": kind, "action": "a {b}",
              "duration": 10.0, "belong_to": 99} for i, (kind, place) in enumerate(rows)]
    return {"robots": robots, "meta_tasks": tasks, "task_simultaneity": [],
            "task_dependencies": [(100 + a, 100 + b) for a, b in deps],
            "task_consistency": [(100 + a, 100 + b) for a, b in same],
            "task_exclusivity": [(100 + a, 100 + b) for a, b in different]}


def as_dataclass(problem):
    links = {k: v for k, v in problem.items() if k.startswith("task_")}
    return TA_Problem(meta_tasks=[MetaTask(**t) for t in problem["meta_tasks"]],
                      robots=[Robot(**r) for r in problem["robots"]], **links)


def exact(solver, name):
    """Solve again the model the authors' code left in solver.problem, with a gap near 0."""
    options = {"MIPGap": 1e-6} if name == cp.GUROBI else {}
    solver.problem.solve(solver=name, warm_start=False, **options)
    return float(solver.problem.value)


def main():
    rng = random.Random(int(os.environ.get("SOLVER_SEED", "1")))
    cases = int(os.environ.get("SOLVER_CASES", "200"))
    rows, bad = [], 0
    for case in range(cases):
        late = 1000.0 if case % 4 == 3 else 0.0
        problem = random_problem(rng, late)
        optimum = brute_force(problem)
        solver = TaskAllocSolver()
        begin = time.monotonic()
        with contextlib.redirect_stdout(io.StringIO()):
            answer = solver.solve(as_dataclass(problem))
        seconds = time.monotonic() - begin
        order = {r: [t.id for t in chain] for r, chain in answer.robot_schedule.items() if chain}
        errors = assignment_errors(problem, order)
        reachable = math.inf if errors else best_order(problem, order)
        row = {"case": case, "late": late, "tasks": len(problem["meta_tasks"]),
               "optimum": optimum, "T_max": answer.T_max, "assignment_best": reachable,
               "highs": exact(solver, cp.GUROBI), "glpk": exact(solver, cp.GLPK_MI),
               "errors": errors, "seconds": seconds}
        # the model separates start times by 0.01 s, hence the 0.1 s of slack
        row["ok"] = (not errors and optimum - 0.1 <= answer.T_max <= optimum / 0.8 + 0.1
                     and reachable <= answer.T_max + 0.1
                     and abs(row["highs"] - optimum) < 0.1 and abs(row["glpk"] - optimum) < 0.1)
        bad += not row["ok"]
        rows.append(row)
        if not row["ok"]:
            print("[solver] case not ok:", row)
    if os.environ.get("SOLVER_OUT"):
        with open(os.environ["SOLVER_OUT"], "w", encoding="utf-8") as out:
            json.dump(rows, out, indent=1)
    for late in (0.0, 1000.0):
        part = [r for r in rows if r["late"] == late]
        extra = [r["T_max"] - r["optimum"] for r in part]
        print("[solver] free times from %4.0f s: %d cases, T_max above optimum: mean %.2f s, max %.2f s"
              % (late, len(part), sum(extra) / len(part), max(extra)))
    print("[solver] %d of %d cases ok (gap 0.2 kept; HiGHS, GLPK and brute force agree at gap 0)"
          % (cases - bad, cases))
    met = not bad and cases >= 200
    print("[criterion] C1 solver stand-in: %s: %d of %d cases (the criterion asks for at least 200, all ok)"
          % ("met" if met else "NOT MET", cases - bad, cases))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
