#!/usr/bin/env python3
"""Show two remarks of the pull request with the authors' own classes, without a ROS master (seconds).

1. Free time: predict_robot_free_time() of a robot that worked until t = 100 s, asked at t = 1100 s,
   and what the assignment MILP answers with M = 500 for that free time and for the present time.
2. T_max = -1: TaskManager.alloc_task() with two strategies, one of which no robot can do.

Usage: docker run --rm -e REMARKS=1 <image>
"""
import contextlib
import io
import json
import sys

import rospy

import task_manager as tm
from task_alloc_milp.srv import TaskAllocSrvResponse
from schedule_model import brute_force
from task_alloc_ros import TaskAllocServer
from task_alloc_solver import TaskAllocSolver
from task_database import (SubTaskInstance, SubTaskType, TaskDatabase, TaskInstance, TaskType, WorldObject,
                           WorldRobot)

NOW = 1100.0
FLEET = [("drone", (0, 0, 1)), ("drone", (10, 0, 1)), ("cart", (0, 5, 1))]


class LocalServer(TaskAllocServer):
    """The authors' MILP service, called as a function."""

    def __init__(self):
        self.solver = TaskAllocSolver()
        self.problem = None

    def wait_for_service(self):
        pass

    def __call__(self, text):
        self.problem = json.loads(text)
        with contextlib.redirect_stdout(io.StringIO()):
            solution = self.solver.solve(self.json_2_problem(text))
        return TaskAllocSrvResponse(self.solution_2_json(solution), True)


def database():
    db = TaskDatabase()
    db.global_start_time = 0.0
    db.robots = {i: WorldRobot(kind, place, "idle", 1.0) for i, (kind, place) in enumerate(FLEET)}
    db.objects = {100: WorldObject("{flame}", "", (20, 0, 1), "active")}
    return db


def manager(db, strategies):
    """A TaskManager without its ROS connections, with one task 'extinguish {flame}'."""
    made = tm.TaskManager.__new__(tm.TaskManager)
    made.task_db, made.global_id, made.task_alloc_client = db, 1000, LocalServer()
    db.sub_task_types = {200 + i: SubTaskType(300, kind, "extinguish {flame}", "{flame}", [], "None")
                         for i, kind in enumerate(strategies)}
    db.task_types = {300: TaskType("extinguish {flame}", [[200 + i] for i in range(len(strategies))])}
    db.task_instances = {301: TaskInstance("extinguish {flame}", {"{flame}": 100}, [], [])}
    return made


def main():
    rospy.rostime.set_rostime_initialized(True)
    rospy.rostime._set_rostime(rospy.Time.from_sec(NOW))

    db = database()
    db.sub_task_instances = {1: SubTaskInstance(2, "drone", 0, "extinguish_x {flame}", 100, [], "None", "done", 90.0)}
    db.task_instances = {2: TaskInstance("extinguish {flame}", {"{flame}": 100}, [1], [])}
    free = [db.predict_robot_free_time(i) for i in db.robots]
    print("[remark free time] at t = %.0f s: robot 0 (idle since 100 s) %.0f s, robots 1 and 2 (never worked) %.0f, %.0f s"
          % (NOW, *free))
    server = LocalServer()
    for text, times in (("as returned", free), ("not before the present", [max(NOW, t) for t in free])):
        problem = {"meta_tasks": [{"id": 5, "location": [20, 0, 1], "required_robot_type": "drone", "action": "a b",
                                   "duration": 10.0, "belong_to": 4}],
                   "robots": [{"id": i, "type": kind, "initial_location": place, "speed": 1.0, "free_time": times[i]}
                              for i, (kind, place) in enumerate(FLEET)],
                   "task_dependencies": [], "task_consistency": [], "task_simultaneity": [], "task_exclusivity": []}
        answer = json.loads(server(json.dumps(problem)).ta_solution_json)
        chosen = [r for r, chain in answer["robot_schedule"].items() if chain]
        print("[remark free time] free times %s: robot %s, T_max %.1f s; optimum of the problem as posed %.1f s"
              % (text, chosen, answer["T_max"], brute_force(problem)))

    for strategies in (["drone"], ["drone", "boat"]):
        db = database()
        made = manager(db, strategies)
        made.alloc_task(301)
        given = [(s.required_robot_type, s.allocated_robot) for s in db.sub_task_instances.values()]
        print("[remark T_max] strategies for %s: tasks kept %d, subtasks assigned %s"
              % (strategies, len(db.task_instances), given))
    return 0


if __name__ == "__main__":
    sys.exit(main())
