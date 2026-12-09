# jps3d (Liu et al., "Planning Dynamically Feasible Trajectories for Quadrotors Using
# Safe Flight Corridors in 3-D Complex Environments", RA-L 2017 / ICRA 2017)
# OSRR replication image: Jump Point Search + A* (this repo) and Safe Flight Corridor
# generation with sikang/DecompUtil (pinned). The QP trajectory optimisation of the
# paper is not public and is not included.
#
# Build:   docker build --progress=plain -t osrr/kumarrobotics__jps3d:demo .
#
# Run the headless demo (ctest + shipped examples + JPS-vs-A*/SFC benchmark):
#          docker run --rm --cpus=3 --name osrr_jps3d osrr/kumarrobotics__jps3d:demo
#          -> ends with "[demo] RESULT: PASS|FAIL"
#
# Other entry points:
#          docker run --rm osrr/kumarrobotics__jps3d:demo /jps3d/build/test_planner_2d /jps3d/data/corridor.yaml
#          docker run --rm osrr/kumarrobotics__jps3d:demo /jps3d/build/test_planner_3d /jps3d/data/simple3d.yaml
#          docker run --rm osrr/kumarrobotics__jps3d:demo /jps3d/build/test_distance_map_planner_2d /jps3d/data/corridor.yaml
#          docker run --rm osrr/kumarrobotics__jps3d:demo /jps3d/build/jps_bench /jps3d/data
#          docker run --rm -v $PWD/out:/out osrr/kumarrobotics__jps3d:demo   # SVG plots copied to /out
FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake pkg-config git ca-certificates \
        libeigen3-dev libyaml-cpp-dev libboost-dev \
    && rm -rf /var/lib/apt/lists/*

# DecompUtil (header-only, public part of the paper's pipeline: SFC via ellipsoid decomposition)
ARG DECOMP_COMMIT=b0836c7
RUN git clone https://github.com/sikang/DecompUtil.git /DecompUtil \
    && cd /DecompUtil && git checkout ${DECOMP_COMMIT} \
    && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3 \
    && ctest --output-on-failure

COPY . /jps3d
WORKDIR /jps3d

# Upstream build exactly as in the README (Release instead of the default RelWithDebInfo for timings)
# (CMake 3.10 on 18.04: no -S/-B)
RUN rm -rf build && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3

# Replication benchmark (JPS vs A*, path cost equality, SFC on the JPS path)
RUN g++ -O3 -DNDEBUG -std=c++11 -Wall -Wno-deprecated-declarations \
        -I/DecompUtil/include -Iinclude -Itest -I/usr/include/eigen3 \
        docker/jps_bench.cpp -o build/jps_bench -Lbuild -ljps_lib -lyaml-cpp -Wl,-rpath,/jps3d/build

CMD ["bash", "/jps3d/docker/run_demo.sh"]
