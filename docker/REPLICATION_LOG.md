---
venue: IROS
year: 2025
repo: TCXM__DEXTER-LLM
url: https://github.com/TCXM/DEXTER-LLM
commit: 03bcfaa
paper: "DEXTER-LLM: Dynamic and Explainable Coordination of Multi-Robot Systems in Unknown Environments via Large Language Models"
languages: Python, C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: "Dockerfile, docker/ (run_demo.sh, fetch_maps.sh, gurobi_highs/gurobipy.py, schedule_model.py, test_solver.py, mission_recorder.py, check_mission.py, check_remarks.py, Factory_script_video.txt)"
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: the authors' two point-cloud maps (Google Drive, 50 MB); events and recorded LLM answers are bundled"
demo: solver test against brute force and GLPK, then the chemical-plant and arctic missions with 8 simulated robots, headless, with an independent check of every subtask
run_command: "git submodule update --init && docker/fetch_maps.sh <maps> && docker build -t osrr/tcxm__dexter-llm:demo . && docker run --rm --cpus=3 --memory=24g -v <maps>:/maps:ro osrr/tcxm__dexter-llm:demo"
result: partial
result_detail: "preset mode, LLM not tested, HiGHS instead of Gurobi: with the event order of the authors' video 30 tasks and 82 subtasks end after 448.6 s in the run without a stuck robot, 742.5 s in the other (video 453.0 s); 554 performed subtasks without a broken rule; pre-set criterion FAILED on C2: only 1 of 6 released-script runs ended without help, robots stop for ever next to obstacles (3 of 3 Factory runs complete with the authors' recover command); Tables I and II not reproducible"
fixes: "Gurobi replaced by a HiGHS stand-in for the gurobipy names cvxpy uses; missing src/test/logs folder created; message headers built first (wrong target name in multi_map_server); roslint and cmake_modules added; Python packages pinned (the README's requirements.txt is not in the repository); ROS apt source and key renewed; stuck robots freed with the authors' own recover command (counted)"
image_size: 5.3 GB
build_minutes: 12
work_minutes: 170
date: "2026-12-25"
---

## Summary

DEXTER-LLM lets an LLM split tasks (fires, injured persons, algae, injured animals) into subtasks, assigns the subtasks
to 8 robots with a MILP, and re-plans when new tasks or resources appear. The whole ROS simulation was run headless for
both scenarios of the paper, in the repository's default `preset` mode. In that mode the LLM is replaced by answers
recorded by the authors: **the LLM part of the paper was not tested here.** Gurobi was not installed either; a small
adapter passes the same model to the free solver HiGHS.

**Result: partial, and the pre-set criterion as a whole FAILED on one of its four parts (C2).** The planner side reproduces the
paper's example closely: with the events in the order of the authors' video, the mission of 30 tasks and 82 subtasks ended after
448.6 s, against 453.0 s on the video's schedule (one of two such runs; in the other, two robots got stuck and it took 742.5 s). In nine runs no rule on robot type, order or timing was broken in the 554 subtasks
that were performed. However, only 1 of the 6 runs with the released scripts ended without help: in the others one or two robots
stopped next to an obstacle and never moved again. With the authors' own operator command, given automatically, all 3 Factory runs
and the last Ice run were completed.

## Repository

- `src/test`: launch files, timed event scripts, recorded answers, `task_manager.py`. `src/task_gen_llm`: LLM node.
  `src/simple_world_sim`: robot state machines. `src/gantt_ros`: schedule drawing.
- Submodules at their pinned commits: `src/ego_planner` 2dfe3b9 (motion planning, simulated flight), `src/task_alloc_milp`
  c9ac55f (cvxpy model, `solver=cp.GUROBI`).
- One branch (`master`), one closed issue ("Looking forward to the code release!"), one merged pull request (web hosting).
- Not in the repository: the five baselines, the ablation variants, and the task sets of Tables I and II (three trials
  of about 200 tasks in 10000 s). SR, SPL, Length and Tasks of those tables can therefore not be recomputed.

## Steps

1. **Pass criterion**, written before the first run and not changed:
   - C1: at least 200 random small problems; every schedule valid and within the MIP gap the code asks for (0.2) of a
     brute-force optimum; with a gap near 0, HiGHS, GLPK and brute force agree within 0.1 s.
   - C2: 3 Factory and 3 Ice runs of the released scripts reach the end (31 tasks / 84 subtasks; 13 / 36).
   - C3: no rule broken, checked from recorded topics: robot type, same-robot pairs, precedence, one subtask at a time per
     robot, every subtask performed for its 10 s next to its target.
   - C4: against Fig. 7: schedule horizon after the first flame within 10% of 51.49 s; horizon after the first block of
     events within 25% of 163.11 s (median of the Factory runs); object numbers 8, 27, 39 as in the figure.
2. **Build.** Four problems: pip 20.0 of Ubuntu 20.04 tried to compile packages (`TomlDecodeError`; pip updated);
   `Could not find the required component 'roslint'` (installed, with `cmake_modules`);
   `fatal error: multi_map_server/MultiOccupancyGrid.h: No such file or directory`, because `multi_map_server/CMakeLists.txt:167`
   depends on `multi_map_server_messages_cpp`, a target that does not exist (`..._generate_messages_cpp` does; the file is in the submodule `ego_planner`): message
   headers are now built first; and the `requirements.txt` of the README does not exist, so the imported packages were pinned.
   The CPU sensor node is already the default (`ENABLE_CUDA false`), so no GPU is used.
3. **Solver.** cvxpy finds `docker/gurobi_highs/gurobipy.py` and uses its normal Gurobi interface; the authors' solver
   file is unchanged. MIPGap (0.99, then 0.2), the 30 s limit and start values are passed on.
4. **First start of a fresh clone.** The mission never begins: `src/test/logs/` is missing (git-ignored), so
   `task_manager.py:523` fails with `FileNotFoundError` at each robot message, before line 525 starts the event script
   (47 such errors in 50 s). The demo creates the folder.
5. **Missions.** `ice1` was run as released. One robot stopped inside the safety margin of the terrain and never moved again
   (`First 3 control points in obstacles! return false`). The authors' `traj_server` has a command for a human operator for
   this (`/drone_N_traj_server/recover`, e.g. `move_x_1.0`). From `ice2` on, the recorder gives it when a moving robot has
   stood still for 40 s, and counts it; a run counts for C2 only if no command was needed. `ice3` and `video1` used a first
   version (always the same direction when repeated); later runs try another direction at each repetition.
6. **The authors' video.** The project page's video of Scenario-I shows the final schedule. Its events differ from the released script: the third
   and fourth victims are swapped (the severe one comes fourth, as in Fig. 7), there is no `sleep 1000` in the middle, and it
   has 30 tasks and 82 subtasks (the paper's numbers) while the script has 31 and 84, with one flame position twice.
   `docker/Factory_script_video.txt` (`-e VIDEO_ORDER=1`) makes these three changes. This file is a reconstruction: the times between
   the later events are those of the released script and may differ from the authors' run.

## Result

| Criterion | Outcome |
| --- | --- |
| C1 solver stand-in | met: 200 of 200 random problems valid, within the gap, and equal to GLPK and brute force at gap 0 |
| C2 all 6 released-script runs reach the end unaided | **not met: 1 of 6** (Ice 1 of 3, Factory 0 of 3; Factory 3 of 3 with the recover command) |
| C3 no rule broken | met: 0 violations in the subtasks performed |
| C4 Fig. 7 | met: 50.5 s (paper 51.49 s, -2%); 176.2 s (paper 163.11 s, +8%); object numbers 8, 27, 39 equal |

All runs (time = end of the last subtask, from the simulator's log; "stuck" = places where a robot had to be freed):

| Run | Script | Tasks | Subtasks | End | Stuck |
| --- | --- | --- | --- | --- | --- |
| `factory1` | released | 31/31 | 84/84 | 1411.5 s | 1 |
| `factory2` | released | 31/31 | 84/84 | 1343.5 s | 1 |
| `factory3` | released | 31/31 | 84/84 | 1395.5 s | 2 |
| `video1` | order of the video | 30/30 | 82/82 | 742.5 s | 2 (first version of the operator, 8 commands) |
| `video2` | order of the video | 30/30 | 82/82 | **448.6 s** | 0 |
| `ice1` | released | 11/13 | 33/36 | not finished | 1, no operator; ended by hand after 6 min without movement |
| `ice2` | released | 13/13 | 36/36 | 240.5 s | 0 |
| `ice3` | released | 11/13 | 33/36 | not finished | 2, not freed (first version of the operator) |
| `ice4` | released | 13/13 | 36/36 | 294.5 s | 2 (extra run, not one of the six) |

The released Factory script contains a pause of 1000 s; its first block ended after 186 to 216 s.

Comparison with the paper and the authors' videos (`docs/static/videos`, numbers read from the time axis):

| Quantity | Authors | Here |
| --- | --- | --- |
| Scenario-I, tasks / subtasks completed | 30 / 82 | 30 / 82 (order of the video) |
| Scenario-I, end of the mission | 453.0 s (video) | 448.6 s without a stuck robot; 742.5 s with |
| Schedule end after 1, 2, 3 tasks, Scenario-I | 51.5, 56.3, 94.5 s (video) | 52.4, 57.7, 94.6 s (`video2`) |
| Same, Scenario-II | 49.9, 63.1, 82.1 s (video) | 50.8, 62.7, 81.9 s (`ice2`) |
| Robots chosen for the first three tasks, Scenario-I | 3; 4 and 6; 5 and 7 | the same |
| Object numbers, order of the video | 8, 27, 39, 51, 63, 126, 140, 154 | the same (later ones differ) |
| Effect of the closer rescue station on the end time | -13.5% (paper), 181.0 to 158.1 s = -12.7% (video) | 191.2 to 163.7 s = -14.4% (`video2`, solver end times) |
| Assignment after a new flame / a new rescue task | 1.0 s / 1.2 s | 0.1 to 0.4 s / 0.5 to 1.9 s (HiGHS, 1 thread) |
| Assignment after the new rescue station | 3 s | 2.4 s (`video1`); 8.4 s (`video2`, together with the severe victim) |
| Average adaptation time | 66.21 s (mostly LLM) | not comparable: no LLM |
| Table I, II (SR, SPL, Length, Tasks), baselines | yes | not in the repository |

Times are indicative, the host was shared. `video2`:

```
[check] Factory: end of recording: finished; tasks done 30 of 30, subtasks done 82 of 82
[check] Factory: subtasks really performed: 82; last one ends 448.6 s after the start
[check] Factory: robots found stuck: 0, helped by the operator command: 0 []
[check] Factory: execution rules broken: 0 []
[check] Factory: solver answers: 217, rules broken: 0 []
[demo] RESULT: PASS
```

The demo prints PASS also when robots were freed; it then adds "(with operator commands)" and lists them. This is
weaker than criterion C2.

## How to reproduce

These are the commands of the tested fork branch, whose demo runs both missions by default. In this branch the default is the
solver test and the arctic mission, and `-e FULL=1` adds the chemical plant (see "Additions").

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TCXM__DEXTER-LLM.git
cd TCXM__DEXTER-LLM
git submodule update --init
pip install gdown && docker/fetch_maps.sh <maps>          # 50 MB
docker build -t osrr/tcxm__dexter-llm:demo .
docker run --rm --cpus=3 --memory=24g -v <maps>:/maps:ro osrr/tcxm__dexter-llm:demo                       # about 35 min
docker run --rm --cpus=3 --memory=24g -v <maps>:/maps:ro -e SCENARIOS=Ice osrr/tcxm__dexter-llm:demo      # about 8 min
docker run --rm --cpus=3 --memory=24g -v <maps>:/maps:ro -e SCENARIOS=Factory -e VIDEO_ORDER=1 osrr/tcxm__dexter-llm:demo
```

`-e OPERATOR=0` leaves stuck robots alone. `-e DEMO_OUT=/out -v <out>:/out` keeps all recordings (`<out>` must be writable
for user 1000).

## Limitations / notes

- **Preset answers do not test the LLM.** The recorded answers are always valid, so nothing here speaks for the paper's
  success rate, the prompts, or the comparison of LLMs. The times spent by the LLM (about 60 s per new task type in the paper) are absent too.
- **Not Gurobi.** Same model and MIP gap, other solver. With a gap of 0.2 both solvers may return different valid
  schedules, so assignments can differ from the authors' for reasons that are not in their code.
- **Mission time.** The robots need time that no schedule contains (states polled every 1 to 2 s, 11 s per subtask instead of 10 s).
- **Robots that stop for ever.** It happened in 7 of the 9 runs, to one or two robots; in the arctic scenario always to robot 3 on the same leg. All stopping points lie
  0.03 to 0.19 m from a point of the map (the planner's margin is 0.1 m, on a 0.1 m grid) and ego_planner then rejects every start
  point. Cause of getting so close: not found. The host was shared (load 1 to 23 on 16 threads) and the container limited to 3 CPUs. Odometry stayed at
  99.6 to 99.9 Hz, and the simulated range sensor, measured in one run, gave 12 Hz, the rate its code computes from the launch values, so the
  load did not slow these; whether it matters for the planner is not known. A first guess, that goals sent next to a robot block its planner, was
  tested with one robot and is wrong.
- **Free time in the past** (`task_database.py`, `predict_robot_free_time`). For a robot that is idle but has worked before, the
  function returns the end of its last subtask, not the present time (a robot that never worked does get the present time). The MILP
  then believes that it can start in the past. With the released Factory script, after the 1000 s pause, robot 3 had
  free time 112 s at t = 1094 s. The code compares strategies by these end times, so it can prefer a robot only because it has been idle for long.
- **Big M = 500** (`task_alloc_solver.py:10`). When free times differ by more than about 500 s, `t >= free + travel - 500 (1 - x)` also
  binds for robots that do not do the task. In each Factory run this hit 22 solver calls after the pause: the returned end times were 405 s too late on average (at most 552 s) for the problem as posed. The same 22 problems of `factory1` were solved again: with M = 5000, or with free times not before the present, the error is 0.0 s. This follows from the item above: with the present time as lower limit the spread stays small in these missions.
  Schedules remained valid; only the predicted end times, and so the choice between strategies, are affected.
- `task_alloc_solver.py:163` appends a constraint to `problem.constraints`, which in cvxpy is a copy: tested, the constraint has no effect.
- For a problem without solution the solver returns `T_max = -1` (tested), and `task_manager.py:481` takes the smallest `T_max`: an
  impossible strategy would win over possible ones. This did not happen in the bundled scenarios.
- The Gantt prediction starts "move to station" as soon as "lay down" ends, without the travel in between
  (`gen_robot_gantt_chart`). First rescue in `video2`: predicted end 57.7 s, MILP 67.7 s, real 78.6 s.
- Memory: about 5 GB for the 8 robots. CPU: about 1 core on average, more when robots are stuck. No GPU.
- No keys were found in the repository (`API_KEY`, `BASE_URL` and `MODEL` are empty).

## Additions (2026-12-25)

Made while this branch was prepared. The results above are unchanged.

**Demo.** The default is now the solver test and the arctic mission; `-e FULL=1` adds the chemical plant. Each criterion is printed
with its original limit. The exit code covers only the working parts: solver test, all subtasks performed (also with the
`recover` command) and no rule broken. `-e STRICT=1` asks for all criteria, as far as single runs can answer them.
`docker/fetch_maps.sh` now makes the maps readable for the user of the container. The recorder counted the events on the topic
`/script`; in one run it missed the first of two events sent without a pause (the publisher in `scripts_player.py` has `queue_size=1`,
the computer was busy) and did not see the end of a complete mission. It now reads the events from the log. The planner itself missed none.

**Four more runs** (released scripts). All were completed, all needed the `recover` command:

| Run | Tasks | Subtasks | End | Stuck |
| --- | --- | --- | --- | --- |
| Factory, with the three changes below | 31/31 | 84/84 | 1327.5 s | robot 4, 1 command |
| Ice, busy computer (load 9 to 20 on 16 threads) | 13/13 | 36/36 | 705.6 s | robot 3, 12 commands, 11 of them at nearly one place |
| Ice, first part of the full demo | 13/13 | 36/36 | 408.5 s | robots 3 and 5, 6 commands |
| Factory, second part of the full demo | 31/31 | 84/84 | 1380.5 s | robot 4, 1 command |

No rule was broken in these 240 subtasks. The full demo as one command took 2081 s. So robots got stuck in 11 of 13 runs. A clear relation with the load of
the computer was not seen: `ice1` got stuck at a load of 2 to 4, and `video2` started at a load of 23 and had no stuck robot. A test with more
than 3 CPUs was not made, because the computer was never quiet enough.

**First start.** Without `src/test/logs` the released script never starts (57 errors in 60 s, 0 events). With
`os.makedirs(log_dir, exist_ok=True)` in `TaskDatabase.log()` it starts (0 errors, 9 events in the same time).

**Build.** Plain `catkin_make -j2` failed twice at `MultiOccupancyGrid.h` and succeeded the third time. With
`multi_map_server_generate_messages_cpp` in line 167 the first build succeeded. The file belongs to the submodule `ego_planner_swarm`.

**Free time.** With `max(present time, end of the last subtask)` in `predict_robot_free_time()`, one Factory run gave no free time in
the past. After the pause, all 103 solver calls returned the right end time, and no chosen plan ended later than the best one. In the three
released runs, the plans for the flames at (3.4, -10.2) and (-14.1, 3.26) ended about 17 s and 29 s later than the best ones. Before the
pause, one to two plans per Factory run ended 8 to 15 s later than the best ones, with and without the change: this is within the MIP gap of 0.2.

**Impossible strategy.** `TaskManager.alloc_task()`, called with one possible strategy and one for a robot type that is not in the team, chose the
impossible one (`T_max = -1`), and the task was removed from the list. When strategies without a schedule count as infinitely late, the possible one is chosen.
`-e REMARKS=1` (`docker/check_remarks.py`) shows this and the free time in a few seconds.

**Test of this branch.** The default demo was run twice from fresh clones of the pushed branch. First: 549 s, arctic mission complete after 332.5 s with 3 `recover`
commands (the output of this run was not kept). Second, with a build from zero: 474 s, mission complete after 240.5 s **without any help**, no rule broken in 36
subtasks. So robots got stuck in 12 of 15 runs in total.

## Reviewer note (2026-12-25)

- **Summary corrected:** 448.6 s was the better of two runs with the event order of the video; the other took 742.5 s. The headline now gives both.
- Read again from the raw logs of all nine runs: tasks, subtasks (554 in total), end times, robots freed, and the solver tests (200 of 200; end times 404.9 s too late with M = 500, 0.0 s with M = 5000). All agree.
- The predicted schedule ends of criterion C4 were computed again from the recorded Gantt messages: 50.4, 50.5 and 50.6 s after the first flame in the three Factory runs (paper 51.49 s); 52.4, 57.7 and 94.6 s in `video2`.
- The findings in `task_alloc_solver.py`, `task_manager.py` and `task_database.py` were confirmed in the source.
- `partial` stays: criterion C2 was not met, and the language model, the subject of the paper, was not run.
