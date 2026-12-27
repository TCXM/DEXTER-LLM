# DEXTER-LLM (Zhu, Chen, Zhang, Guo, Li, IROS 2025) on ROS 1 Noetic, CPU only, headless.
#
# Get the submodules and the maps first (maps: 50 MB, Google Drive links of the README):
#   git submodule update --init
#   pip install gdown && docker/fetch_maps.sh <maps>
# Build:
#   docker build -t dexterllm .
# Run the solver test and the arctic mission with the recorded "preset" answers, no LLM (about 10 minutes):
#   docker run --rm -v <maps>:/maps:ro dexterllm
# With -e FULL=1 also the chemical plant (about 25 minutes more, of which about 17 are the "sleep 1000" of the
# authors' Factory script). All options: docker/run_demo.sh. Keep the outputs: -e DEMO_OUT=/out -v <out>:/out
# (<out> must be writable for user 1000).
#
# Gurobi is not installed: docker/gurobi_highs/gurobipy.py answers cvxpy's Gurobi calls with HiGHS.
# With a Gurobi licence, install gurobipy and remove that folder from PYTHONPATH in docker/run_demo.sh.
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org (apt source of the image) answers 403: use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list
RUN apt-get update && apt-get install -y --no-install-recommends -o Acquire::Retries=5 \
        ros-noetic-jsk-rviz-plugins libarmadillo-dev python3-pip python3-matplotlib python3-requests \
    && rm -rf /var/lib/apt/lists/*

# The README's requirements.txt is not in the repository; these are the packages the code imports.
# (pip 20.0 of Ubuntu 20.04 does not know the current wheel tags and tries to compile: update it first.)
RUN pip3 install --no-cache-dir --retries 10 --timeout 60 pip==24.3.1 \
    && python3 -m pip install --no-cache-dir --retries 10 --timeout 60 --prefer-binary \
        numpy==1.23.5 scipy==1.10.1 cvxpy==1.5.2 highspy==1.7.2 cvxopt==1.3.2 openai==1.59.9

# Needed by CMakeLists.txt files of ego_planner, not named in the README.
RUN apt-get update && apt-get install -y --no-install-recommends -o Acquire::Retries=5 \
        ros-noetic-roslint ros-noetic-cmake-modules \
    && rm -rf /var/lib/apt/lists/*

COPY src /catkin_ws/src
# Message headers first: multi_map_server depends on "multi_map_server_messages_cpp", a target that does not
# exist (it is ..._generate_messages_cpp), so the plain catkin_make stops at a missing header, depending on the order
# of the jobs (with -j2 the third attempt succeeded).
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j2 \
        multi_map_server_generate_messages quadrotor_msgs_generate_messages traj_utils_generate_messages \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j2

COPY docker /catkin_ws/docker
RUN chmod +x /catkin_ws/docker/*.sh /catkin_ws/docker/*.py \
    && useradd -m -u 1000 dexter \
    && chown -R dexter /catkin_ws/src/test

ENV CATKIN_WS=/catkin_ws MPLBACKEND=Agg PYTHONUNBUFFERED=1 ROSCONSOLE_STDOUT_LINE_BUFFERED=1
USER dexter
CMD ["/catkin_ws/docker/run_demo.sh"]
