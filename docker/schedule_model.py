"""Independent model of the scheduling problem of task_alloc_solver.py (no solver, no big-M).

Works on plain dictionaries, as sent to the /alloc_tasks service. One robot does its subtasks
one after the other; a subtask k that depends on j starts at least duration(j) + travel(j, k)
after the start of j, also when another robot does j (rule of the authors' model).
"""
import itertools
import math


def _travel(p, q, speed):
    return math.dist(p, q) / speed


def _start_times(problem, order):
    """Earliest start times when each robot follows its given order; None if circular."""
    tasks = {t["id"]: t for t in problem["meta_tasks"]}
    speed = problem["robots"][0]["speed"]  # the authors' model uses the first robot's speed
    earliest, before = {}, {tid: [] for tid in tasks}
    for robot in problem["robots"]:
        chain = order.get(robot["id"], [])
        for tid in chain:
            earliest[tid] = max(0.0, robot["free_time"] + _travel(
                robot["initial_location"], tasks[tid]["location"], speed))
        for first, second in zip(chain, chain[1:]):
            before[second].append(first)
    for first, second in problem["task_dependencies"]:
        before[second].append(first)
    start = {}
    while len(start) < len(tasks):
        ready = [t for t in tasks if t not in start and all(b in start for b in before[t])]
        if not ready:
            return None
        for tid in ready:
            start[tid] = max([earliest[tid]] + [
                start[b] + tasks[b]["duration"] + _travel(
                    tasks[b]["location"], tasks[tid]["location"], speed) for b in before[tid]])
    return start


def makespan(problem, order):
    start = _start_times(problem, order)
    if start is None:
        return math.inf
    return max(start[t["id"]] + t["duration"] for t in problem["meta_tasks"])


def assignment_errors(problem, order):
    """Broken rules of an assignment: list of texts, empty if all hold."""
    tasks = {t["id"]: t for t in problem["meta_tasks"]}
    kinds = {r["id"]: r["type"] for r in problem["robots"]}
    where, errors = {}, []
    for robot, chain in order.items():
        for tid in chain:
            if tid in where:
                errors.append("subtask %s assigned twice" % tid)
            where[tid] = robot
            if kinds[robot] != tasks[tid]["required_robot_type"]:
                errors.append("subtask %s on robot of wrong type" % tid)
    errors += ["subtask %s not assigned" % t for t in tasks if t not in where]
    errors += ["subtasks %s, %s not on one robot" % (a, b)
               for a, b in problem["task_consistency"] if where.get(a) != where.get(b)]
    errors += ["subtasks %s, %s on one robot" % (a, b)
               for a, b in problem["task_exclusivity"] if where.get(a) == where.get(b)]
    return errors


def best_order(problem, assignment):
    """Best makespan over all orders for a given {robot: [subtasks]}."""
    robots = list(assignment)
    return min(makespan(problem, dict(zip(robots, chains))) for chains in itertools.product(
        *(itertools.permutations(assignment[r]) for r in robots)))


def brute_force(problem):
    """Optimal makespan over all assignments and orders (inf if there is none)."""
    tasks = problem["meta_tasks"]
    able = [[r["id"] for r in problem["robots"] if r["type"] == t["required_robot_type"]]
            for t in tasks]
    best = math.inf
    for choice in itertools.product(*able):
        assignment = {}
        for task, robot in zip(tasks, choice):
            assignment.setdefault(robot, []).append(task["id"])
        if not assignment_errors(problem, assignment):
            best = min(best, best_order(problem, assignment))
    return best
