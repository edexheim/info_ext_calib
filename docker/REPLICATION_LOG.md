---
venue: RAL
year: 2022
repo: edexheim__info_ext_calib
url: https://github.com/edexheim/info_ext_calib
commit: 88b5b43
paper: Information-Theoretic Online Multi-Camera Extrinsic Calibration
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/summarize.py, docker/euroc_to_opencv.py, docker/fetch_euroc.sh, docker/remote_zip.py, docker/fetch_deps.sh, docker/shim/opencv2/xfeatures2d.hpp
base_image: ubuntu:20.04
gpu_required: "no"
data: downloaded EuRoC MAV V1_02_medium ASL zip (668 MB, range-extracted from the ETH Research Collection vicon_room1.zip; reused an existing host copy)
demo: online extrinsic calibration of the EuRoC stereo pair on V1_02_medium (real-time playback, Pangolin GUI under Xvfb, perturbed initial extrinsics, simulated noisy odometry); prints init/final errors vs the Kalibr extrinsics and the segment database stats
run_command: docker/fetch_deps.sh deps && docker build --progress=plain --build-context deps=deps -t osrr/edexheim__info_ext_calib:demo . && docker run --rm --name osrr_infoextcalib -v /path/to/euroc:/data:ro -v /path/to/out:/out osrr/edexheim__info_ext_calib:demo
result: success
result_detail: "V1_02 (89 s, CPU): 40 segments proposed, 14 accepted, 4 kept in the database; rotation error cam0 2.36->1.12 deg, cam1 3.03->0.92 deg; translation cam0 4.0->3.0 cm, cam1 3.2->3.1 cm; relative cam0-cam1 0.74 cm / 0.24 deg (baseline direction 0.85 deg); single sequence and single trial (paper: V1_02+V2_02, 25 trials, plot only)"
fixes: GTSAM git clone failed (index-pack, slow link) -> GitHub tarballs via a named build context; Pangolin bcf41ec install fails on the empty pango_python component -> remove that component; GTSAM_BUILD_UNSTABLE=ON (ProjectionFactorPPP.h); Ubuntu OpenCV has no xfeatures2d -> stub header for the unused BRIEF function; Eigen 3.3.7 + Boost 1.71 serialization compile error -> Eigen 3.4.0; EuRoC sensor.yaml -> sensor_opencv.yaml with T_BS/intrinsics/distortion written as !!opencv-matrix (OpenCV 4.2 cannot read a Mat from a plain sequence); repo copied to /calibration because of the hard-coded ../calibration/logs path
image_size: 2.9 GB
build_minutes: 30
work_minutes: 110
date: "2026-12-06"
---

## Summary

The repository builds on Ubuntu 20.04 with the README's GTSAM commit (f6ef1d6) and Pangolin commit (bcf41ec), plus Eigen 3.4.0. It runs headless on CPU: the mandatory Pangolin GUI runs under Xvfb with Mesa. The demo runs the full online pipeline on EuRoC V1_02_medium in real time (~89 s). The pipeline stages are KLT frontend, entropy keyframe selection, stereo matching every 3 keyframes, 10-keyframe segments, and a min-max-entropy bounded database of 4 segments with iSAM2/Dogleg optimization.

- **Rotation:** the error drops from 2.4/3.0 deg to 1.1/0.9 deg (cam0/cam1).
- **Translation:** the absolute error barely moves (4.0 to 3.0 cm, 3.2 to 3.1 cm).
- **Relative stereo extrinsics:** accurate (0.74 cm, 0.24 deg).

The paper's EuRoC result (Fig. 7a) is a plot of mean error vs. maximum segments over 25 trials on V1_02 and V2_02 in a multi-session setup. It notes that translation only stabilizes at about 8 segments and is biased against Kalibr. It gives no table values, so only a qualitative comparison is possible. With 4 segments and one sequence, the remaining ~3 cm absolute translation error is consistent with that.

## Repository

The code is a C++17 CMake project (no ROS) with a single executable: `calibrate <dataset> <path> [sim.yaml] [max_segments]`.

- **Parameters:** in `params/`. The results database goes to `database/euroc/`. Timing logs go to `logs/timing/`. The final result line is appended to `../calibration/logs/euroc.txt`, which only works if the repository folder is called `calibration`.
- **Initialization:** initial extrinsics are the ground truth perturbed with 3e-2 sigmas from `sim.yaml`. Odometry is the ground-truth relative motion plus 1e-3 noise.
- **Data:** only a EuRoC reader is provided; the README points to V1_02/V2_02. There is no bundled data: `database/` and `logs/` contain only `.gitignore`.

## Steps

1. Read the README, CMake files, `calibrate.cpp`, the params and the EuRoC reader. The paper PDF was downloaded from CMU (very slow server) to check the EuRoC experiment: Fig. 7a gives no numbers.
2. Data: EuRoC V1_02_medium.zip (668 MB, ASL) was already on the host from the Stereo-NEC replication and was copied to scratch. That replication's range-extraction fetcher (`docker/fetch_euroc.sh`, `remote_zip.py`) is reused because the old ETH URLs are dead.
3. First Dockerfile (Ubuntu 20.04, apt deps, `git clone` GTSAM/Pangolin): apt took about 16 min on a slow mirror, and the GTSAM clone failed with `fatal: index-pack failed`. Fix: download commit tarballs from GitHub (the codeload tarball needed 3 attempts) and pass them as the named build context `deps` (`docker/fetch_deps.sh`).
4. The Pangolin bcf41ec install failed with `file INSTALL cannot find .../libpango_python.so`: the component has no sources without pybind11. Fix: `rm -rf components/pango_python` before configuring.
5. The app failed with `gtsam_unstable/slam/ProjectionFactorPPP.h: No such file`. Fix: `GTSAM_BUILD_UNSTABLE=ON`.
6. `opencv2/xfeatures2d.hpp: No such file`: Ubuntu's OpenCV 4.2 contrib packages omit the non-free xfeatures2d module. Its only use is `describeKeypointsBrief()`, which nothing calls. Fix: `docker/shim/opencv2/xfeatures2d.hpp` stub (throws if called), added with `-isystem`.
7. `src/utils/serialization.cpp`: `incomplete type 'Eigen::internal::traits<boost::serialization::U>'` from `BOOST_CLASS_EXPORT(gtsam::Point3)` with Eigen 3.3.7 + Boost 1.71. Fix: install Eigen 3.4.0 over the system Eigen, then rebuild GTSAM (`GTSAM_USE_SYSTEM_EIGEN=ON`, march=native to match the app's `-march=native`). The image then built.
8. The first run aborted with `cv::Exception ... isMap() in function 'operator[]'` (found with gdb in `EurocReader::initialize`). The reader loads `intrinsics` and `distortion_coefficients` into `cv::Mat`, and OpenCV 4.2 only accepts `!!opencv-matrix` maps. Fix: `docker/euroc_to_opencv.py` writes `sensor_opencv.yaml` with T_BS, intrinsics and distortion as opencv-matrix. The demo writes it into a writable shadow of the mounted dataset.
9. Full run: PASS. The segment-count regex in `summarize.py` first reported 0 proposals because segment IDs contain spaces. After fixing it and rebuilding, re-parsing the same log gives 40 proposed and 14 accepted.

## Result

```
[demo] === calibrate euroc V1_02_medium ===
Init error: 0 0.0401797 0.0411201
Init error: 1 0.0320062 0.0528343
Starting to optimize
Saving ../database/euroc/0_9.dat
Saving ../database/euroc/0_13.dat
Saving ../database/euroc/0_22.dat
Saving ../database/euroc/0_26.dat
Final absolute error: 0 0.03012 0.01949
Final absolute error: 1 0.03105 0.01598
Final relative cam pair error: 0 1 0.00739 0.00412 0.01476
[demo] V1_02_medium: exit code 0, 89 s
[demo] V1_02_medium: segments proposed=40 accepted-at-proposal=14 kept in final database=4 optimizing_started=True
[demo] V1_02_medium: cam0 abs error  t 4.02 cm -> 3.01 cm   R 2.356 deg -> 1.117 deg
[demo] V1_02_medium: cam1 abs error  t 3.20 cm -> 3.10 cm   R 3.027 deg -> 0.916 deg
[demo] V1_02_medium: rel cam0-cam1 error  t 0.74 cm  R 0.236 deg  baseline dir 0.846 deg
[demo] RESULT: PASS
```

The 40 proposals cover about 2 Hz of keyframes over 84 s. The database is capped at 4 segments of 10 keyframes each (`max_segments: 4`, as in the paper's real-time setting). The PASS criterion is that every camera's final absolute error (t and R) is below its perturbed initial error.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/edexheim__info_ext_calib.git
cd edexheim__info_ext_calib
docker/fetch_deps.sh /path/to/deps            # GTSAM f6ef1d6, Pangolin bcf41ec, Eigen 3.4.0 tarballs
docker build --progress=plain --build-context deps=/path/to/deps -t osrr/edexheim__info_ext_calib:demo .
docker/fetch_euroc.sh /path/to/euroc          # V1_02_medium ASL (668 MB)
docker run --rm --name osrr_infoextcalib -v /path/to/euroc:/data:ro -v /path/to/out:/out osrr/edexheim__info_ext_calib:demo
# multi-session as in the paper (needs V2_02_medium too): -e SEQS="V1_02_medium V2_02_medium"
```


## Limitations / notes

- Only one trial on one sequence. The paper uses 25 trials on V1_02 + V2_02 (multi-session) and reports Fig. 7a only as a plot. V2_02 was not fetched because of the time box and a slow network; `SEQS` supports it.
- The results are stochastic: the perturbation and odometry noise seeds are fixed in `sim.yaml`, but threads and real-time playback make the frame drops timing-dependent.
- Absolute translation improves only slightly with a 4-segment database. This is consistent with the paper's note that translation needs about 8 segments and is biased against the Kalibr reference.
- CPU-only. The GPU is not used and not needed. `-march=native` means the image should be built on the host that runs it.
- Replication-side changes: Eigen 3.4.0 instead of Ubuntu's 3.3.7, and the xfeatures2d stub (the BRIEF function is never used). No upstream files were modified.
