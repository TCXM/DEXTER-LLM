#!/usr/bin/env python3
"""Record a DEXTER-LLM mission and stop when it is over.

Writes <out>/record.json: script events, assignments, robot states (from the log of the world
simulator), 1 Hz robot positions, solver and task-generation calls, predicted schedules
(the /robots_gantt service every 2 s) and the arrival times of one odometry topic (load check).
The mission is over when the whole script was sent and all robots have been idle for QUIET
seconds, when nothing changes any more for STALLED seconds, or after the given time limit.

ego_planner sometimes leaves a robot hovering for ever inside the safety margin of an obstacle
("First 3 control points in obstacles"). The authors' traj_server has a command for a human
operator for this case (topic /drone_N_traj_server/recover, text "move_x_1.0"). With the option
"operator" this node gives it when a moving robot has not moved for STUCK seconds: 1 m back
along the axis on which it came; if that does not help, up, then to one side, then to the other. Every such command is recorded and counted.
"""
import json
import math
import re
import sys

import rospy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from std_msgs.msg import String
from std_srvs.srv import Trigger

QUIET = 45.0
STALLED = 240.0
STUCK = 40.0
STATE = re.compile(r"Robot (\d+) change state to (\w+)")
EVENT = re.compile(r"^\x1b\[35m((?:task|resource).*)", re.S)  # scripts_player.py logs every event in magenta
WATCHED = ("Calling MILP Solver", "Solution Received", "Received a task generation",
           "Skip task allocation", "No valid task")


class Recorder:
    def __init__(self, expected_events, operator):
        self.expected = expected_events
        self.operator = operator
        self.recover = {i: rospy.Publisher("/drone_%d_traj_server/recover" % i, String, queue_size=1)
                        for i in range(8)}
        self.track = {}
        self.data = {"script": [], "assign": [], "state": [], "position": [], "calls": [],
                     "problems": [], "gantt": [], "odom": [], "recover": []}
        self.busy = {}
        self.last_activity = rospy.get_time()
        rospy.Subscriber("/assign_tasks", String, self.on_assign)
        rospy.Subscriber("/robot_state", String, self.on_positions)
        rospy.Subscriber("/rosout", Log, self.on_log, queue_size=1000)
        rospy.Subscriber("/drone_0_visual_slam/odom", Odometry, self.on_odom)
        self.gantt = rospy.ServiceProxy("/robots_gantt", Trigger)

    def on_assign(self, msg):
        self.data["assign"].append([rospy.get_time(), json.loads(msg.data)])
        self.last_activity = rospy.get_time()

    def on_positions(self, msg):
        now, robots = rospy.get_time(), json.loads(msg.data)
        self.data["position"].append([now, {r["id"]: r["initial_location"] for r in robots}])
        for robot in robots:
            self.watch(now, robot["id"], robot["initial_location"], robot["state"] == "moving")

    def watch(self, now, robot, place, moving):
        """Note where a robot stopped, and from where it came; call the operator if it is stuck."""
        origin, stop, since = self.track.get(robot, (place, place, now))
        if not moving or max(abs(a - b) for a, b in zip(place, stop)) > 0.3:
            if max(abs(a - b) for a, b in zip(place, origin)) > 1.5:
                origin = stop
            stop, since = place, now
        elif now - since > STUCK:
            axis = max(range(2), key=lambda i: abs(origin[i] - stop[i]))
            back = 1.0 if origin[axis] > stop[axis] else -1.0
            tries = [(axis, back), (2, 1.0), (1 - axis, 1.0), (1 - axis, -1.0)]
            earlier = sum(r[1] == robot and math.dist(r[2], place) < 1.0 for r in self.data["recover"])
            command = "move_%s_%.1f" % ("xyz"[tries[earlier % 4][0]], tries[earlier % 4][1])
            self.data["recover"].append([now, robot, place, command, self.operator])
            if self.operator:
                self.recover[int(robot)].publish(command)
            since = now
        self.track[robot] = (origin, stop, since)

    def on_odom(self, _msg):
        self.data["odom"].append(rospy.get_time())

    def on_log(self, msg):
        stamp = msg.header.stamp.to_sec()
        found, event = STATE.search(msg.msg), EVENT.search(msg.msg)
        if event:
            # from the log and not from /script, whose publisher has queue_size=1: when two events follow
            # each other without a pause, a busy subscriber can miss the first one
            self.data["script"].append([stamp, event.group(1).replace("\x1b[0m", "").strip()])
            self.last_activity = rospy.get_time()
        elif found:
            self.data["state"].append([stamp, found.group(1), found.group(2)])
            self.busy[found.group(1)] = found.group(2) != "idle"
            self.last_activity = rospy.get_time()
        elif any(text in msg.msg for text in WATCHED):
            self.data["calls"].append([stamp, msg.msg])
        elif msg.level >= Log.ERROR:
            self.data["problems"].append([stamp, msg.name, msg.msg[:300]])

    def over(self):
        return (len(self.data["script"]) >= self.expected and not any(self.busy.values())
                and rospy.get_time() - self.last_activity > QUIET)

    def run(self, timeout):
        begin = rospy.get_time()
        while not rospy.is_shutdown():
            if self.over():
                return "finished"
            if (len(self.data["script"]) >= self.expected
                    and rospy.get_time() - self.last_activity > STALLED):
                return "stalled"
            if rospy.get_time() - begin > timeout:
                return "timeout"
            try:
                answer = self.gantt()
                if answer.success:
                    self.data["gantt"].append([rospy.get_time(), json.loads(answer.message)])
            except (rospy.ServiceException, rospy.ROSException):
                pass  # the planner is not up yet, or is changing its tables
            rospy.sleep(2.0)
        return "interrupted"


def main():
    out, events, timeout, operator = rospy.myargv(sys.argv)[1:5]
    rospy.init_node("mission_recorder")
    recorder = Recorder(int(events), operator == "1")
    recorder.data["end"] = recorder.run(float(timeout))
    with open(out, "w", encoding="utf-8") as record:
        json.dump(recorder.data, record)
    print("[recorder]", recorder.data["end"], flush=True)


if __name__ == "__main__":
    main()
