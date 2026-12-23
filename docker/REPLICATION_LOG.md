---
venue: ICRA
year: 2023
repo: url-kaist__outlier-robust-radar-odometry
url: https://github.com/url-kaist/outlier-robust-radar-odometry
commit: a3d52fa
paper: "ORORA: Outlier-Robust Radar Odometry"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/orora_headless.launch, docker/prepare_mulran_rays.py, docker/prepare_boreas.py, docker/fetch_boreas.py, docker/summarize.py, docker/keypoint_border_fix.patch, docker/eval_lateral_sign.patch
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded public MulRan ParkingLot sample (ray.zip 181 MB + global_pose.csv, no form); Boreas 2021-01-19-15-08 radar (1.34 GB, public S3). Neither is a sequence of the paper"
demo: ORORA and the paper's three RANSAC baselines with Cen2018 and Cen2019 features on the MulRan ParkingLot sample, evaluated with the upstream script and checked against the Table II claim
run_command: docker build -t osrr/url-kaist__outlier-robust-radar-odometry:demo . && docker run --rm osrr/url-kaist__outlier-robust-radar-odometry:demo
result: partial
result_detail: "Not the paper's sequences (behind a request form). MulRan ParkingLot sample (433 m): ORORA t_rel 4.86 % (Cen2018) / 4.39 % (Cen2019), best of 4 methods only with Cen2019; Boreas 7.9 km: 26.1 % / 33.6 %, all methods diverge; paper Table II 2.11-5.07 %; pre-set criterion FAIL on both. Found a keypoint/descriptor misalignment bug; fixing it halves failed Boreas pairs with Cen2018 (312 to 147) but t_rel stays bad"
fixes: ROS apt source moved to packages.ros.org; headless launch without RViz; polar_oxford_form PNGs generated from the public ray CSVs; Boreas converter (us to ns, MulRan ground-truth convention); check_stop_motion=false as the code asks for evaluation; optional patch for keypoints dropped by ORB (BORDER_FIX=true, not in the headline)
image_size: 4.06 GB
build_minutes: 3
work_minutes: 200
date: "2026-12-22"
---

## Summary

ORORA builds unchanged on ROS Noetic and runs headless on CPU. The paper evaluates ten MulRan sequences (DCC, KAIST,
Riverside, Sejong). Their radar data is only available through a request form, so **no number of the paper was
reproduced**. Two public substitutes were used:

- the official MulRan **ParkingLot** sample: same dataset and sensor, but short (433 m) and slow, and not in the paper;
- **Boreas 2021-01-19-15-08**: 7.9 km, a different dataset with a similar Navtech radar, and not in the paper.

The paper's claim (ORORA has the lowest translation error of the four methods, with both extractors, on every sequence)
did not hold on either. On ParkingLot the four methods are within 0.4 points of each other. On Boreas all of them
diverge. The pre-set criterion failed on both and was not changed.

Looking for the cause turned up two problems in the code, described below: ORB drops border keypoints without the
points being updated, and the evaluation files mix two lateral sign conventions.

## Repository

- `src/odometry.cpp` reads polar PNGs from disk and runs `ORORA`, `RANSAC`, `mdRANSAC` or `mdRANSACDoppler`.
- `src/mulran_generate_gt.cpp` interpolates `global_pose.csv` at the scan times.
- `scripts/evaluate_odometry.py` computes KITTI-style t_rel / r_rel (100-800 m) and ATE.
- CMake downloads PMC and TBB. No Docker files, tests, sample data or reference outputs.

## Steps

1. **Paper.** Table II was read from the PDF text and from the page image; they agree. ORORA's t_rel is 2.38-5.07 % with
   Cen2018 and 2.11-4.05 % with Cen2019, the lowest of the four methods in all 20 columns.
2. **Data search.** The MulRan download page has a request form for the full sequences and a public Drive folder with
   ParkingLot. Two Hugging Face datasets with MulRan in the name were checked: the first 1000 entries listed were lidar
   files, no radar. The issues (open and closed) link no data. Oxford Radar RobotCar needs an account and was not used.
3. **Pass criterion, written before the first run**, for each dataset, with the upstream evaluator: for both extractors
   ORORA has the lowest t_rel of the four methods, and its t_rel is at most the worst ORORA value in Table II (5.07 %
   Cen2018, 4.05 % Cen2019).
4. **Input conversion.** The sample's `polar.zip` lacks the per-azimuth times and encoder values that the code reads
   (its PNGs are plain 3360 x 400 images; issue #3 is about the same problem). `ray.zip` has them; `prepare_mulran_rays.py` writes the same layout as MulRan's
   `mulran2oxfordFormat.m`. There are 470 ray files against 477 polar images (the last seven are missing, after or close to the end
   of the ground truth). For Boreas, times are rewritten from us to ns and the ground truth follows the convention of
   `mulran_generate_gt`.
5. **Build**: no source change, `catkin_make -j3`.
6. **Parameters**: `config/orora_params.yaml` as released, except `check_stop_motion=false`, because `ORORA.hpp` prints that
   it should be false for quantitative evaluation. A run with the released value (`true`) was also done. The repository uses a tangential
   bound of 9 deg; the paper states 10.8 deg in widely distributed environments and 1.8 deg, with other voxel settings, in partially distributed ones. The paper's values were not run.
7. **Runs**: ParkingLot, Boreas, ParkingLot again, ParkingLot with the stop check: all FAIL.
8. **Diagnosis** (next section), then an optional patch and a run of both datasets with it. The same criterion was
   applied and also fails. Finally the image was rebuilt (retries and a listing fix in
   `fetch_boreas.py`) and the default demo was run again from a fresh download, with the same outcome.

Containers were limited to 3 CPUs; builds used 3 jobs. OpenMP was limited to 3 threads
(`OMP_THREAD_LIMIT`), because the code asks for 16. The machine was shared, so timings are indicative.

## Result

Upstream evaluator, unpatched code, t_rel [%] / r_rel [deg/100 m]. The paper column is the range over its ten MulRan
sequences; it is **not** the same data.

| Extractor | Method | ParkingLot (433 m) | Boreas (7.9 km) | Paper Table II, range of t_rel |
| --- | --- | --- | --- | --- |
| Cen2018 | RANSAC | 4.95 / 2.47 | nan | 4.43-10.23 |
| Cen2018 | MC-RANSAC | **4.57** / 1.66 | 28.90 / 7.08 | 3.76-9.18 |
| Cen2018 | MC-RANSAC + DPLR | 4.78 / 2.36 | 39.12 / 10.00 | 3.64-12.01 |
| Cen2018 | ORORA | 4.86 / 1.96 | **26.08** / 5.01 | 2.38-5.07 |
| Cen2019 | RANSAC | 4.52 / 1.75 | nan | 3.54-8.65 |
| Cen2019 | MC-RANSAC | 4.74 / 1.84 | **26.65** / 6.50 | 2.70-6.62 |
| Cen2019 | MC-RANSAC + DPLR | 4.62 / 1.66 | 34.79 / 6.88 | 2.70-6.55 |
| Cen2019 | ORORA | **4.39** / 1.78 | 33.59 / 7.26 | 2.11-4.05 |

On Boreas with Cen2018, RANSAC gives nan because 11 pairs return nan; ORORA is the best of the three finite methods there.

ORORA t_rel in every ParkingLot run (Cen2018 / Cen2019): 4.86/4.39, 4.87/4.39, 4.85/4.38, 4.86/4.40, 4.85/4.39 (final image,
fresh download, shown below), 4.83/4.39 (stop check on). The RANSAC outputs of the first two runs are byte-identical; ORORA's vary slightly.

```
[demo] cen2018: ORORA has the lowest t_rel: False; ORORA t_rel 4.85 % <= 5.07 % (paper range on MulRan 2.38-5.07): True
[demo] cen2019: ORORA has the lowest t_rel: True; ORORA t_rel 4.39 % <= 4.05 % (paper range on MulRan 2.11-4.05): False
[demo] RESULT: FAIL
```

### Finding 1: points and descriptors get out of step

`radar_loader.hpp` calls `detector_->compute(img_, kp_, desc_)`. OpenCV's ORB removes keypoints that round onto its border
and shortens `kp_`, but `feat_in_cart_` and `t_` keep their old length. From the removed keypoint on, each descriptor is
paired with the point of an earlier entry in the list.

- Scans affected: 27 of 469 processed scans (Cen2018) and 7 (Cen2019) on ParkingLot; 385 of 3779 and 179 on Boreas. The node
  does not process the last scan of a sequence.
- Unpatched ORORA on Boreas, Cen2018: 312 of 3778 pairs are off by more than 0.5 m, and 187 of them include an affected scan.
- `docker/keypoint_border_fix.patch` (`-e BORDER_FIX=true`) keeps them aligned:

| ORORA | Boreas pairs off by > 0.5 m, unpatched / patched | Boreas t_rel | ParkingLot t_rel |
| --- | --- | --- | --- |
| Cen2018 | 312 / 147 | 26.08 / 26.97 | 4.86 / 4.84 |
| Cen2019 | 225 / 152 | 33.59 / 31.16 | 4.39 / 4.41 |

About 4 % of the Boreas pairs still fail, which is enough to ruin a trajectory built by chaining scan pairs. With the patch
MC-RANSAC has the lowest finite Boreas t_rel for both extractors (24.86 and 28.13 %). The cause of the remaining failures was not found.
The converted scans agree with the ground truth where ORORA fails (phase correlation on the failed pairs: median
forward difference 0.02 m, though 13 % differ by more than 0.5 m, against 10 % on good pairs). Boreas scans start at a varying azimuth and MulRan's do not, but the
failure rate does not depend on that. Would the paper's sequences be affected by the misalignment? Not checked.

### Finding 2: the evaluation mixes two lateral signs

In `*_eval_odom.txt` the ground truth has y to the left and the estimate has y to the right: in turns their lateral motions are
negatively correlated (-0.7) while the yaw correlation is 1.00. Negating the estimated y before running the same upstream script
gives, on ParkingLot, t_rel for RANSAC / MC-RANSAC / MC-RANSAC+DPLR / ORORA:

- Cen2018: 2.66 / **2.19** / 2.60 / 2.73
- Cen2019: **2.14** / 2.47 / 2.21 / 2.18

So about half of the ParkingLot error comes from the evaluation, and ORORA is then not the best with either extractor.
On Boreas it does not change the picture. The likely origin is `XYYaw2SE2` in `include/SE2posemanager.hpp` (lines 184-196): for MulRan it changes the sign of the ground-truth
yaw ("Why minus yaw is required?") but not of y. The radar points have y to the right (azimuths grow clockwise), so both
need the change. `docker/eval_lateral_sign.patch` is a proposal that does this and adapts the yaw that `writePose` stores. It is
**not** applied in the image. It was tested in a separate build: on ParkingLot the unmodified
upstream script then gives, in the same order, 2.66 / 2.19 / 2.60 / 2.76 (Cen2018) and 2.14 / 2.47 / 2.21 / 2.18 (Cen2019).

A separate evaluator, also with a double-precision
ground truth, agrees within 0.1 points on ParkingLot (the upstream tool parses UTM coordinates as `float`).

### Speed

Mean pose estimation time for ORORA: 336 ms per scan on ParkingLot with Cen2018 (107 ms with the stop check), 20 ms with Cen2019;
26 ms and 3 ms on Boreas. The paper reports 5.63 ms with Cen2019 on KAIST03, on another CPU. The time grows with the number of matches.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/url-kaist__outlier-robust-radar-odometry.git
cd url-kaist__outlier-robust-radar-odometry
docker build -t osrr/url-kaist__outlier-robust-radar-odometry:demo .
# ParkingLot, about 9 min; add -v <data>:/data to keep the download and results (writable by uid 1000)
docker run --rm osrr/url-kaist__outlier-robust-radar-odometry:demo
docker run --rm -e BORDER_FIX=true osrr/url-kaist__outlier-robust-radar-odometry:demo
# Boreas, about 50 min plus the 1.3 GB download
docker run --rm -v <data>:/data -e DATASET=boreas osrr/url-kaist__outlier-robust-radar-odometry:demo
# A MulRan sequence obtained through the request form
docker run --rm -v <MulRan>/KAIST03:/seq:ro -e DATASET=mulran -e SEQ_DIR=/seq osrr/url-kaist__outlier-robust-radar-odometry:demo
```

The demo exits with status 1 when it prints FAIL.

## Limitations / notes

- The paper's Tables I and II and Figs. 3-5 were not reproduced: their sequences need a request form.
- ParkingLot is a weak test: slow driving, 252 segments of 100-400 m from one 433 m path. Its ground truth
  starts 7 s after the radar, so 27 of 469 relative poses are zero although the car already moves in the last few of them.
- On Boreas the code's MulRan constants apply (0.05952 m per bin; Boreas uses 0.0596). The estimated forward motion is
  about 1 % too long.
- The Boreas scans had been downloaded earlier. `fetch_boreas.py` was only checked by listing the 3780 scans
  and downloading one. `DATASET=mulran` was not run, for lack of data.
- `evaluate_odometry.py` is run per file; the output name in the README differs from what the code now writes
  (`mulran_ORORA_cen2018_eval_odom.txt`).
- Issue #6 (open) reports t_rel of 118 % on KAIST03. Whether the findings above explain it is not known.

## Reviewer note (2026-12-22)

- Result `partial` confirmed. The code and its three baselines run, but no number of the paper is reproduced, because its sequences are not freely available. The failed criterion says little about the paper: ParkingLot is short and slow, with the four methods within 0.4 points of each other, and Boreas is another dataset that we converted ourselves. The cause of the remaining Boreas failures is unknown, and may be on our side.
- Finding 1 checked in the source: `ORB::compute` can shorten `kp_`, and nothing shortens `feat_in_cart_` and `t_` (`include/radar_loader.hpp`, line 126).
- Finding 2 recomputed from the stored trajectories with a separate evaluator: with the sign of the estimated y changed, t_rel falls by about half for all eight combinations on ParkingLot. The ground truth in the file, read with the evaluator's yaw convention, follows the absolute path; so it is the estimate that is mirrored. The source has a comment next to the related sign change ("Why minus yaw is required?", `include/SE2posemanager.hpp`). Whether the published tables were computed with these files is not known.
- The criterion file is older than the first run; the values of the last run agree with the log.
