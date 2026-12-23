#!/usr/bin/env python3
"""Collect t_rel / r_rel / ATE of every run and check them against the paper's Table II claim.

Headline numbers: scripts/evaluate_odometry.py, unmodified. Second columns ("lateral sign fixed"):
the same metric after negating the estimated lateral translation, because the *_eval_odom.txt files
store the ground truth with y to the left and the estimate with y to the right.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile

import numpy as np

PAPER_RANGE = {"cen2018": (2.38, 5.07), "cen2019": (2.11, 4.05)}  # ORORA t_rel, Table II
LABEL = {"RANSAC": "RANSAC", "mdRANSAC": "MC-RANSAC", "mdRANSACDoppler": "MC-RANSAC+DPLR", "ORORA": "ORORA"}


def evaluate(scripts, path):
    """Run the upstream evaluation script; return t_rel [%], r_rel [deg/100 m], ATE [m]."""
    with tempfile.TemporaryDirectory() as tmp:
        out = subprocess.run([sys.executable, os.path.join(scripts, "evaluate_odometry.py"), "-f", path],
                             cwd=tmp, stdout=subprocess.PIPE, universal_newlines=True, check=True).stdout
    t_rel, r_rel = re.search(r"([\d.]+|nan)/([\d.]+|nan)\x1b", out).groups()
    return float(t_rel), float(r_rel), float(re.search(r"ATE: ([\d.]+|nan)", out).group(1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scripts", required=True)
    parser.add_argument("--outputs", required=True)
    parser.add_argument("--extractors", nargs="+", required=True)
    parser.add_argument("--algorithms", nargs="+", required=True)
    args = parser.parse_args()

    print("[demo] %-8s %-15s %6s %7s %7s %8s | lateral sign fixed: t_rel r_rel ATE | ms/scan"
          % ("extract.", "method", "pairs", "t_rel%", "r_rel", "ATE m"))
    passed = True
    for extractor in args.extractors:
        t_rel = {}
        for algorithm in args.algorithms:
            stem = os.path.join(args.outputs, "mulran_%s_%s_" % (algorithm, extractor))
            data = np.loadtxt(stem + "eval_odom.txt", delimiter=",")
            raw = evaluate(args.scripts, stem + "eval_odom.txt")
            data[:, 4] *= -1
            with tempfile.TemporaryDirectory() as tmp:
                fixed_path = os.path.join(tmp, "eval_odom.txt")
                np.savetxt(fixed_path, data, delimiter=",", fmt="%.9f")
                fixed = evaluate(args.scripts, fixed_path)
            ms = np.loadtxt(stem + "time_taken.txt", delimiter=",")[:, 0].mean() / 1000.0
            t_rel[algorithm] = raw[0]
            print("[demo] %-8s %-15s %6d %7.2f %7.2f %8.2f | %18.2f %5.2f %8.2f | %.2f"
                  % ((extractor, LABEL[algorithm], len(data)) + raw + fixed + (ms,)))
        if "ORORA" in t_rel:
            others = [v for k, v in t_rel.items() if k != "ORORA"]
            best = bool(others) and t_rel["ORORA"] < min(others)
            low, high = PAPER_RANGE[extractor]
            within = t_rel["ORORA"] <= high
            print("[demo] %s: ORORA has the lowest t_rel: %s; ORORA t_rel %.2f %% <= %.2f %% "
                  "(paper range on MulRan %.2f-%.2f): %s" % (extractor, best, t_rel["ORORA"], high, low, high, within))
            passed = passed and best and within
        else:
            passed = False
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
