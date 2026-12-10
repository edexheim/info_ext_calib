# info_ext_calib (RA-L 2022) — Information-Theoretic Online Multi-Camera Extrinsic Calibration.
# Ubuntu 20.04 (Boost 1.71, TBB 2020.1, OpenCV 4.2, Eigen 3.3.7) + GTSAM @ f6ef1d6 + Pangolin @ bcf41ec
# (the exact commits named in the README), CPU only. The GUI (Pangolin) runs under Xvfb/Mesa.
#
# Build (CMakeLists uses -march=native and GTSAM is built with march=native too, so build on the
# machine that runs it):
#   docker/fetch_deps.sh /path/to/deps      # GTSAM f6ef1d6 + Pangolin bcf41ec + Eigen 3.4.0 source tarballs
#   docker build --progress=plain --build-context deps=/path/to/deps -t osrr/edexheim__info_ext_calib:demo .
#
# Data: EuRoC MAV V1_02_medium in ASL format (668 MB zip, range-extracted from the ETH Research Collection):
#   docker/fetch_euroc.sh /path/to/euroc           # -> /path/to/euroc/V1_02_medium/mav0/...
#
# Run the headless demo (clears the segment database, perturbs the cam0/cam1 extrinsics with
# sim.yaml noise, runs online calibration over the whole sequence in real time, prints the final
# absolute/relative extrinsic errors vs. the EuRoC (Kalibr) extrinsics and "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_infoextcalib -v /path/to/euroc:/data:ro -v /path/to/out:/out \
#       osrr/edexheim__info_ext_calib:demo
#   env: SEQS="V1_02_medium [V2_02_medium ...]" (multi-session: database carried over between sequences)
#
# Manual use:
#   docker run --rm -it -v /path/to/euroc:/data osrr/edexheim__info_ext_calib:demo bash
#   cd /calibration/build && xvfb-run -a ./calibrate euroc /data/V1_02_medium/mav0/

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates pkg-config \
        libeigen3-dev libopencv-dev libboost-all-dev libtbb-dev \
        libgl1-mesa-dev libglew-dev libegl1-mesa-dev libepoxy-dev libx11-dev libxkbcommon-dev \
        libgl1-mesa-dri xvfb xauth python3 \
    && rm -rf /var/lib/apt/lists/*

ARG JOBS=4

# Eigen 3.4.0 replaces focal's 3.3.7 (installed over it in /usr): with Eigen 3.3.7 + Boost 1.71,
# BOOST_CLASS_EXPORT(gtsam::Point3) in src/utils/serialization.cpp fails with
# "incomplete type Eigen::internal::traits<boost::serialization::U>". The author built on macOS with newer Eigen/Boost.
COPY --from=deps eigen-3.4.0.tar.gz /opt/
RUN cd /opt && tar xzf eigen-3.4.0.tar.gz && cmake -S eigen-3.4.0 -B eigen-build -DCMAKE_INSTALL_PREFIX=/usr \
         -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF && cmake --install eigen-build && rm -rf /opt/eigen*

# GTSAM and Pangolin at the README commits, from GitHub source tarballs fetched on the host by
# docker/fetch_deps.sh (a full `git clone` of GTSAM kept failing with "index-pack failed" on a slow link)
# and passed as the named build context "deps". ISAM2Custom / DoglegOptimizerImplCustom copy GTSAM internals.
COPY --from=deps gtsam-f6ef1d6d2cdb84286befc3ce686e32ff4d653a6b.tar.gz pangolin-bcf41ec8b2853eb132dbe5cbe65ca8eade31846e.tar.gz /opt/
RUN cd /opt && tar xzf gtsam-*.tar.gz && cd gtsam-f6ef1d6* \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
         -DGTSAM_BUILD_UNSTABLE=ON -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_WITH_TBB=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=ON \
         -DGTSAM_BUILD_PYTHON=OFF -DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF \
    && cmake --build build -j${JOBS} && cmake --install build && cd /opt && rm -rf gtsam-*

# pango_python has no sources without pybind11 but still has an install rule -> drop that component
RUN cd /opt && tar xzf pangolin-*.tar.gz && cd Pangolin-bcf41ec* && rm -rf components/pango_python \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF \
         -DBUILD_TESTS=OFF -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_FFMPEG=OFF \
    && cmake --build build -j${JOBS} && cmake --install build && cd /opt && rm -rf Pangolin-* pangolin-*.tar.gz && ldconfig

# keypoints.cpp includes opencv2/xfeatures2d.hpp, which Ubuntu's OpenCV packages lack. The only user,
# describeKeypointsBrief(), is never called, so docker/shim/opencv2/xfeatures2d.hpp provides a stub.
# The binary writes ../calibration/logs/<dataset>.txt relative to build/, so the repo must live at /calibration
COPY . /calibration
WORKDIR /calibration
RUN mkdir -p logs/timing build && cd build && cmake -DCMAKE_CXX_FLAGS="-isystem /calibration/docker/shim" .. && make -k -j${JOBS} calibrate

ENV LIBGL_ALWAYS_SOFTWARE=1
CMD ["bash", "/calibration/docker/run_demo.sh"]
