#!/usr/bin/env bash
# Runs ORORA and the paper's three RANSAC baselines with both feature extractors, then evaluates them.
# DATASET=parkinglot (default) | boreas | mulran (with SEQ_DIR)
set -eo pipefail
# BORDER_FIX=true runs the build with docker/keypoint_border_fix.patch; the default is the upstream code
WS=/catkin_ws
if [ "${BORDER_FIX:-false}" = true ]; then WS=/catkin_ws_fix; fi
. $WS/devel/setup.bash
PKG=$WS/src/orora
DATASET=${DATASET:-parkinglot}
ALGORITHMS=${ALGORITHMS:-"RANSAC mdRANSAC mdRANSACDoppler ORORA"}
EXTRACTORS=${EXTRACTORS:-"cen2018 cen2019"}
CHECK_STOP_MOTION=${CHECK_STOP_MOTION:-false}
TANGENTIAL_DEG=${TANGENTIAL_DEG:-9.0}
BOREAS_SEQ=boreas-2021-01-19-15-08
WORK=$(mktemp -d)
OUT=${OUT_DIR:-$DATA_DIR/results/$DATASET}
mkdir -p "$OUT"
# odometry.cpp asks for 16 OpenMP threads; keep it to the CPUs given to the container
export OMP_THREAD_LIMIT=${OMP_THREAD_LIMIT:-3}
export ROS_LOG_DIR=$WORK/roslog

drive() { curl -fsSL --retry 3 -o "$2" "https://drive.usercontent.google.com/download?id=$1&export=download&confirm=t"; }

case $DATASET in
parkinglot)
    # Sample linked from https://sites.google.com/view/mulran-pr/download (public folder, no form)
    SEQ=$DATA_DIR/ParkingLot
    if [ ! -f "$SEQ/.ready" ]; then
        mkdir -p "$SEQ" "$WORK/rays"
        drive 1F9UjrP45ky36USw_W3Lj5snLtJm1zNzV "$SEQ/global_pose.csv"
        drive 1MkZuA_muqllnldOVkBqC8tnCq_dKqOpq "$WORK/ray.zip"
        unzip -q "$WORK/ray.zip" -d "$WORK/rays"
        "$PKG/docker/prepare_mulran_rays.py" "$WORK/rays/ray" "$SEQ/polar_oxford_form"
        touch "$SEQ/.ready"
    fi ;;
boreas)
    SEQ=$DATA_DIR/boreas_orora
    if [ ! -f "$SEQ/.ready" ]; then
        RAW=${BOREAS_DIR:-$DATA_DIR/$BOREAS_SEQ}
        [ -f "$RAW/applanix/radar_poses.csv" ] || "$PKG/docker/fetch_boreas.py" "$BOREAS_SEQ" "$RAW"
        "$PKG/docker/prepare_boreas.py" "$RAW" "$SEQ"
        touch "$SEQ/.ready"
    fi ;;
mulran) SEQ=${SEQ_DIR:?set SEQ_DIR to a MulRan sequence} ;;
*) echo "unknown DATASET $DATASET" >&2; exit 2 ;;
esac

# Writable working copy that links to the data (the nodes write gt/ and outputs/ into the sequence)
RUN=$WORK/run/seq
mkdir -p "$RUN"
ln -s "$(realpath "$SEQ")/polar_oxford_form" "$RUN/polar_oxford_form"
echo "[demo] dataset $DATASET: $(find "$RUN/polar_oxford_form/" -name '*.png' | wc -l) radar scans"
if [ "$DATASET" = boreas ]; then
    cp -r "$SEQ/gt" "$RUN/gt"
else
    ln -s "$(realpath "$SEQ")/global_pose.csv" "$RUN/global_pose.csv"
    rosrun orora mulran_generate_gt "$WORK/run" seq > "$OUT/generate_gt.log" 2>&1
fi

for extractor in $EXTRACTORS; do
    for algorithm in $ALGORITHMS; do
        start=$(date +%s)
        roslaunch "$PKG/docker/orora_headless.launch" seq_dir:="$RUN" algorithm:="$algorithm" \
            keypoint_extraction:="$extractor" check_stop_motion:="$CHECK_STOP_MOTION" \
            tangential_deg:="$TANGENTIAL_DEG" > "$OUT/${algorithm}_${extractor}.log" 2>&1 \
            || { tail -20 "$OUT/${algorithm}_${extractor}.log"; echo "[demo] RESULT: FAIL"; exit 1; }
        echo "[demo] $algorithm / $extractor finished in $(( $(date +%s) - start )) s"
    done
done
cp -r "$RUN/outputs" "$RUN/gt" "$OUT/"
"$PKG/docker/summarize.py" --scripts "$PKG/scripts" --outputs "$RUN/outputs" \
    --extractors $EXTRACTORS --algorithms $ALGORITHMS
