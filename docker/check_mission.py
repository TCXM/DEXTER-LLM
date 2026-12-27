#!/usr/bin/env python3
"""Check a recorded DEXTER-LLM mission independently of the planner's own bookkeeping.

Usage: check_mission.py <Factory|Ice> <run folder> <folder with the authors' script files>

Prints the criteria of docker/REPLICATION_LOG.md that a single mission can answer, with their original
limits. The exit code is 0 if the working parts work: every task and subtask performed, also with the
authors' recover command, and no rule broken (C3). With STRICT=1 in the environment, C2 (no recover
command) and, for Factory, C4 (Fig. 7) must hold too.
"""
import ast
import json
import os
import statistics
import sys

from schedule_model import assignment_errors, best_order, brute_force

SUBTASKS = {"extinguish": 2, "remove": 2, "rescue": 4}  # shortest strategies of the preset files
VIDEO = {"Factory": [51.49, 56.28, 94.49], "Ice": [49.91, 63.09, 82.13]}  # read from docs/static/videos
FIG7 = {"first": 51.49, "block": 163.11, "objects": [8, 27, 39]}  # paper, Fig. 7 (Factory)
REACH = 0.5 + 0.3  # arrival radius of the simulator + motion between two 1 Hz samples


def to_plain(node):
    """Python literal or dataclass repr (as in the authors' log files) to plain data."""
    if isinstance(node, ast.Call):
        return {k.arg: to_plain(k.value) for k in node.keywords}
    if isinstance(node, (ast.List, ast.Tuple)):
        return [to_plain(e) for e in node.elts]
    if isinstance(node, ast.Dict):
        return {to_plain(k): to_plain(v) for k, v in zip(node.keys, node.values)}
    return ast.literal_eval(node)


def parse(text):
    return to_plain(ast.parse(text.strip(), mode="eval").body)


def table(folder, name):
    rows = {}
    with open(os.path.join(folder, "authors_logs", name), encoding="utf-8") as lines:
        for line in lines:
            key, value = line.split(": ", 1)
            rows[int(key)] = parse(value)
    return rows


def performed(record):
    """What each robot really did: one entry per assignment message, from the simulator's log."""
    done = []
    for stamp, message in record["assign"]:
        for robot, actions in message.items():
            for action in actions:
                done.append({"robot": int(robot), "id": action["id"], "sent": stamp,
                             "place": action["location"], "action": action["action"]})
    for robot in {d["robot"] for d in done}:
        mine = [d for d in done if d["robot"] == robot]
        cycles, current = [], None
        for stamp, who, state in record["state"]:
            if int(who) != robot:
                continue
            if state == "performing":
                current = stamp
            elif state == "idle" and current is not None:
                cycles.append((current, stamp))
                current = None
        for i, entry in enumerate(mine):
            if i < len(cycles):
                entry["begin"], entry["end"] = cycles[i]
        if len(cycles) != len(mine):
            mine[-1]["mismatch"] = "%d assignments, %d executions" % (len(mine), len(cycles))
    return done


def check_execution(record, subtasks, robots):
    errors, done = [], performed(record)
    by_id = {}
    for entry in done:
        if entry["id"] in by_id:
            errors.append("subtask %d sent twice" % entry["id"])
        by_id[entry["id"]] = entry
        if "mismatch" in entry:
            errors.append("robot %d: %s" % (entry["robot"], entry["mismatch"]))
    for tid, task in subtasks.items():
        entry = by_id.get(tid)
        if entry is None or "end" not in entry:
            errors.append("subtask %d never performed" % tid)
            continue
        if robots[entry["robot"]]["robot_type"] != task["required_robot_type"]:
            errors.append("subtask %d done by a robot of the wrong type" % tid)
        if entry["end"] - entry["begin"] < task["duration"] - 0.1:
            errors.append("subtask %d performed for only %.1f s" % (tid, entry["end"] - entry["begin"]))
        if entry["begin"] < entry["sent"]:
            errors.append("subtask %d performed before it was sent" % tid)
        near = [p[str(entry["robot"])] for t, p in record["position"]
                if entry["begin"] <= t <= entry["end"]]
        gap = min((sum((a - b) ** 2 for a, b in zip(p, entry["place"])) ** 0.5 for p in near),
                  default=float("inf"))
        entry["distance"] = gap
        if gap > REACH:
            errors.append("subtask %d performed %.2f m from its target" % (tid, gap))
        for other in task["dependencies"]:
            before = by_id.get(other, {})
            if "end" not in before or before["end"] > entry["begin"]:
                errors.append("subtask %d began before %s ended" % (tid, other))
        same = task["done_by_same_robot_as"]
        if same != "None" and by_id.get(same, {}).get("robot") != entry["robot"]:
            errors.append("subtasks %d and %s on different robots" % (tid, same))
    for robot in robots:
        mine = sorted((e["begin"], e["end"]) for e in by_id.values()
                      if e["robot"] == robot and "end" in e)
        if any(a[1] > b[0] for a, b in zip(mine, mine[1:])):
            errors.append("robot %d performs two subtasks at once" % robot)
    return errors, by_id


def check_solver_logs(folder):
    """Every problem sent to the MILP node: rules kept? how far from the brute-force optimum?"""
    rows, errors = [], []
    for name in sorted(os.listdir(folder)):
        with open(os.path.join(folder, name), encoding="utf-8") as log:
            question, answer = log.read().split("\nSolution:\n")
        problem = parse(question.replace("Problem:\n", ""))
        solution = parse(answer)
        order = {r: [t["id"] for t in chain] for r, chain in solution["robot_schedule"].items() if chain}
        broken = assignment_errors(problem, order)
        errors += ["%s: %s" % (name, b) for b in broken]
        free = [r["free_time"] for r in problem["robots"]]
        rows.append({"T_max": solution["T_max"], "optimum": brute_force(problem),
                     "spread": max(free) - min(free),
                     "reachable": float("inf") if broken else best_order(problem, order)})
    return rows, errors


def names(chart):
    return {p["legend"] for p in chart["packages"] if p.get("legend")}


def horizon(chart):
    return max(p["end"] for p in chart["packages"])


def main():
    name, folder, files = sys.argv[1:4]
    with open(os.path.join(folder, "record.json"), encoding="utf-8") as source:
        record = json.load(source)
    with open(os.path.join(files, name + "_script.txt"), encoding="utf-8") as source:
        script = [line.strip() for line in source if line.startswith("task")]
    kinds = [line.split(": ")[1].split()[0] for line in script]
    want = (len(script), sum(SUBTASKS[k] for k in kinds))
    subtasks = table(folder, "db_sub_task_instances_log.txt")
    tasks = table(folder, "db_task_instances_log.txt")
    robots = table(folder, "db_robots_log.txt")
    finished = [t for t in tasks.values() if t["sub_task_instances"] and all(
        subtasks[s]["state"] == "done" for s in t["sub_task_instances"])]
    states = sum(s["state"] == "done" for s in subtasks.values())
    found, runs = check_execution(record, subtasks, robots)
    # what an unfinished mission leaves open is no broken rule (it fails C2 and the working parts)
    unfinished = [e for e in found if e.endswith("never performed") or "assignments," in e]
    errors = [e for e in found if e not in unfinished]
    solved, solver_errors = check_solver_logs(os.path.join(folder, "milp"))
    ends = [e["end"] for e in runs.values() if "end" in e]
    # zero of the planner's clock, from any chart (its current_time is seconds since then)
    zero = statistics.median(w - c["current_time"] for w, c in record["gantt"])

    def say(text):
        print("[check] %s: %s" % (name, text))

    say("end of recording: %s; tasks done %d of %d, subtasks done %d of %d"
        % (record["end"], len(finished), want[0], states, want[1]))
    say("subtasks really performed: %d; last one ends %.1f s after the start"
        % (len(ends), max(ends) - zero if ends else float("nan")))
    helped = record.get("recover", [])
    say("robots found stuck: %d, helped by the operator command: %d %s" % (
        len(helped), sum(h[4] for h in helped),
        [("%.0f s" % (h[0] - zero), "robot " + h[1], [round(v, 1) for v in h[2]], h[3]) for h in helped[:8]]))
    say("execution rules broken: %d %s" % (len(errors), errors[:8]))
    if unfinished:
        say("left open: %s" % unfinished[:8])
    say("solver answers: %d, rules broken: %d %s" % (len(solved), len(solver_errors), solver_errors[:3]))
    # the authors' model uses 500 as "infinity" (big M), so it is only right for times closer than that
    for late, part in (("robot free times less than 400 s apart", [r for r in solved if r["spread"] < 400]),
                       ("robot free times 400 s or more apart", [r for r in solved if r["spread"] >= 400])):
        if part:
            extra = [r["T_max"] - r["optimum"] for r in part]
            say("%s: %d solver answers, end time above the optimum: mean %.1f s, max %.1f s"
                % (late, len(part), statistics.mean(extra), max(extra)))
    starts = [t for t, text in record["calls"] if "Calling" in text]
    stops = [t for t, text in record["calls"] if "Solution" in text]
    if starts and len(starts) == len(stops):
        took = [b - a for a, b in zip(starts, stops)]
        say("time per solver call: median %.2f s, max %.2f s, total %.1f s; task generation calls: %d"
            % (statistics.median(took), max(took), sum(took),
               sum("task generation" in text for _, text in record["calls"])))
    gaps = [b - a for a, b in zip(record["odom"], record["odom"][1:])]
    if gaps:
        say("odometry of robot 0: %.1f Hz (nominal 100), longest gap %.2f s"
            % (1 / statistics.mean(gaps), max(gaps)))
    objects = {k: v["object_type"] for k, v in table(folder, "db_objects_log.txt").items()}
    say("objects: %s" % objects)
    first = []
    for count in (1, 2, 3):
        for _, chart in record["gantt"]:
            if len(names(chart)) == count:
                first.append(round(horizon(chart), 1))
                break
    say("predicted end of the schedule after 1, 2, 3 tasks: %s s; authors' video: %s s" % (first, VIDEO[name]))
    complete = (record["end"] == "finished" and (len(finished), states) == want and len(ends) == want[1])
    rules = not errors and not solver_errors
    unaided = complete and not helped
    figure = True

    def criterion(label, met, text):
        print("[criterion] %s %s: %s: %s" % (label, name, "met" if met else "NOT MET", text))

    criterion("C2", unaided, "this run %s (the criterion asks for 6 of 6 runs)" % (
        "reached the end without help" if unaided else
        "reached the end only with the recover command" if complete else "did not reach the end"))
    criterion("C3", rules, "%d rules broken in %d subtasks, %d in %d solver answers"
              % (len(errors), len(ends), len(solver_errors), len(solved)))
    if name == "Factory":
        sand = [t for t, text in record["script"] if "sand_heap" in text][:1]
        block = [horizon(c) for t, c in record["gantt"] if sand and t > sand[0] and len(names(c)) >= 11][:1]
        numbers = [k for k, v in objects.items() if v in ("{flame}", "{injured_person}")][:3]
        figure = (bool(first and block) and abs(first[0] / FIG7["first"] - 1) <= 0.10
                  and abs(block[0] / FIG7["block"] - 1) <= 0.25 and numbers == FIG7["objects"])
        criterion("C4", figure, "schedule end after the first flame %s s (Fig. 7: 51.49, limit 10%%), after the first "
                  "block %s s (163.11, limit 25%%), object numbers %s (8, 27, 39); one run, the criterion is the "
                  "median of 3" % (first[:1], [round(b, 1) for b in block], numbers))
    working = complete and rules and not unfinished
    say("working parts: %s%s" % ("PASS" if working else "FAIL", " (with the recover command)" if helped else ""))
    if os.environ.get("STRICT", "0") == "1":
        return 0 if working and unaided and figure else 1
    return 0 if working else 1


if __name__ == "__main__":
    sys.exit(main())
