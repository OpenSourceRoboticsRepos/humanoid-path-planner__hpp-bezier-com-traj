# hpp-bezier-com-traj (CROC, IROS 2018) -- C++ library + Python bindings, built from this
# checkout against robotpkg binaries of its dependencies (hpp-centroidal-dynamics 9.0.2,
# ndcurves, eigenpy, jrl-cmakemodules) on Ubuntu 22.04. Open solvers only: eiquadprog
# (SOLVER_QUADPROG, bundled) and GLPK (SOLVER_GLPK, USE_GLPK=ON). No ROS, no GPU.
#
# Build:   docker build --progress=plain -t osrr/humanoid-path-planner__hpp-bezier-com-traj:demo .
#
# Run the full demo (ctest: C++ unit tests + Python binding test, README zero-step example,
# then a random contact-transition benchmark of CROC vs a quasi-static criterion):
#          docker run --rm --name osrr_croc osrr/humanoid-path-planner__hpp-bezier-com-traj:demo
#
# Other entry points:
#          docker run --rm osrr/humanoid-path-planner__hpp-bezier-com-traj:demo ctest --test-dir /croc/build --output-on-failure
#          docker run --rm osrr/humanoid-path-planner__hpp-bezier-com-traj:demo /croc/build/docker/croc_bench 2000 42
#          docker run --rm osrr/humanoid-path-planner__hpp-bezier-com-traj:demo python3 /croc/docker/readme_example.py

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates curl gnupg build-essential cmake git pkg-config \
        python3 python3-dev python3-numpy libglpk-dev libboost-all-dev libeigen3-dev \
    && mkdir -p /etc/apt/keyrings \
    && curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc -o /etc/apt/keyrings/robotpkg.asc \
    && echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.asc] http://robotpkg.openrobots.org/packages/debian/pub jammy robotpkg" \
        > /etc/apt/sources.list.d/robotpkg.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        robotpkg-jrl-cmakemodules robotpkg-py310-eigenpy \
        robotpkg-py310-hpp-centroidal-dynamics robotpkg-py310-ndcurves \
    && rm -rf /var/lib/apt/lists/*

ENV CMAKE_PREFIX_PATH=/opt/openrobots \
    LD_LIBRARY_PATH=/opt/openrobots/lib \
    PYTHONPATH=/opt/openrobots/lib/python3.10/site-packages \
    PATH=/opt/openrobots/bin:$PATH

COPY . /croc
WORKDIR /croc

ARG JOBS=3
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DUSE_GLPK=ON \
        -DBUILD_PYTHON_INTERFACE=ON -DBUILD_TESTING=ON -DPYTHON_EXECUTABLE=/usr/bin/python3 \
        -DCMAKE_INSTALL_PREFIX=/opt/openrobots \
    && cmake --build build -j${JOBS} \
    && cmake --install build \
    && cmake -S docker -B build/docker -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build/docker -j${JOBS}

CMD ["bash", "/croc/docker/run_demo.sh"]
