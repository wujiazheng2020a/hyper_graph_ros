#!/usr/bin/env python3
"""Summarise the benchmark CSV files and check the paper's claims (Figs. 8-11).

The exit code is 0 if every HyperGraph ROS message arrived and is correct;
with STRICT=1 in the environment, only if all scored claims pass.
"""
import csv
import glob
import os
import statistics
import sys

# Digitised from the figures of arXiv:2503.05117v1 (milliseconds; MB/s).
PAPER = {
    "intra": {
        "hypergraph": [0.031, 0.035, 0.033, 0.032, 0.038, 0.034, 0.040],
        "ros1_nodelet": [0.047, 0.041, 0.046, 0.053, 0.133, 0.283, 0.927],
        "ros2_noipc": [0.262, 0.260, 0.232, 0.315, 0.437, 1.083, 2.087],
        "ros2_ipc": [0.083, 0.087, 0.108, 0.189, 0.218, 0.520, 1.252],
    },
    "inter": {
        "hypergraph": [0.594, 0.587, 0.792, 1.150, 2.190, 4.033, 12.12],
        "ros1": [0.216, 0.338, 0.345, 0.460, 0.911, 3.475, 5.619],
        "ros2": [0.397, 0.440, 0.403, 0.546, 0.755, 1.718, 3.975],
    },
    "cross": {
        "hypergraph": [10.33, 8.60, 7.71, 8.85, 11.07, 21.43, 64.2],
        "ros1": [15.18, 15.27, 15.53, 15.94, 17.93, 25.68, 54.8],
        "ros2": [11.23, 11.10, 11.07, 11.33, 36.25, 123.6, 972.4],
    },
}
PAPER_THROUGHPUT = {
    "hypergraph": [30355, 306805, 2887934],
    "ros1_nodelet": [16458, 29293, 34016],
    "ros2_noipc": [3745, 24, 19],
    "ros2_ipc": [489, 38, 33],
}
SIZES = [1024, 4096, 16384, 65536, 262144, 1048576, 4194304]
SIZE_NAMES = ["1KB", "4KB", "16KB", "64KB", "256KB", "1MB", "4MB"]
THROUGHPUT_SIZES = [100000, 1000000, 10000000]


def paper_key(label):
    """Map one of our labels to the paper's curve."""
    return label[:-4] if label.endswith(("_ptr", "_ref")) else label


def load(folder):
    """Return {(scenario, label): {repeat: {size: [row, ...]}}}."""
    data = {}
    for path in sorted(glob.glob(os.path.join(folder, "*__*__r*.csv"))):
        scenario, label, rep = os.path.basename(path)[:-4].split("__")
        sizes = data.setdefault((scenario, label), {}).setdefault(rep, {})
        with open(path, newline="", encoding="utf-8") as handle:
            for row in csv.DictReader(handle):
                sizes.setdefault(int(row["size"]), []).append(row)
    return data


def aggregate(runs, size, column="publish_to_callback_us", how="mean"):
    """Median over the repeats of the per-repeat mean (or median), in ms."""
    values = []
    for sizes in runs.values():
        rows = sizes.get(size, [])
        if how == "mean_wo_first":
            rows = [r for r in rows if r["seq"] != "0"]
        numbers = [float(r[column]) / 1000.0 for r in rows]
        if numbers:
            values.append(statistics.median(numbers) if how == "median"
                          else statistics.fmean(numbers))
    return statistics.median(values) if values else float("nan")


def table(title, names, rows):
    """Print one table."""
    print("\n" + title)
    print(f"{'':34s}" + "".join(f"{n:>10s}" for n in names))
    for name, values in rows:
        print(f"{name:34s}" + "".join(f"{v:10.4g}" for v in values))


def report(data, scenario):
    """Print the latency tables of a scenario; return {label: means}."""
    means = {}
    for how in ("mean", "mean_wo_first", "median"):
        rows = []
        for (scen, label), runs in data.items():
            if scen != scenario:
                continue
            values = [aggregate(runs, s, how=how) for s in SIZES]
            rows.append((label, values))
            if how == "mean":
                means[label] = values
        if how == "mean":
            rows += [("  paper: " + k, v) for k, v in PAPER[scenario].items()]
        if rows:
            table(f"{scenario}: {how} latency publish->callback [ms]",
                  SIZE_NAMES, rows)
    rows = [(label, [aggregate(runs, s, "create_to_callback_us") for s in SIZES])
            for (scen, label), runs in data.items() if scen == scenario]
    table(f"{scenario}: mean latency including creation and filling [ms]",
          SIZE_NAMES, rows)
    return means


def delivery(data, count):
    """Print the messages received; return True if HyperGraph lost none."""
    print("\nMessages received / payload correct / payload at the same address")
    good = True
    for (scenario, label), runs in data.items():
        for rep, sizes in runs.items():
            rows = [r for v in sizes.values() for r in v]
            wanted = len(SIZES) + (3 if scenario == "intra" else 0)
            correct = sum(r["payload_ok"] == "1" for r in rows)
            same = sum(r["same_address"] == "1" for r in rows)
            print(f"  {scenario:6s}{label:18s}{rep}: {len(rows)}/{wanted * count}"
                  f"  {correct}  {same}")
            lost = {s: count - len(v) for s, v in sizes.items()
                    if len(v) < count}
            if lost:
                print(f"         lost (not in the means), by size: {lost}")
            if label == "hypergraph" and correct != wanted * count:
                good = False
    return good


def check(name, passed, detail):
    """Print and return one claim."""
    print(f"[claim] {name}: {'PASS' if passed else 'FAIL'} ({detail})")
    return passed


def main():
    """Entry point: compare.py <folder> [messages per size]."""
    data = load(sys.argv[1])
    count = int(sys.argv[2]) if len(sys.argv) > 2 else 100
    results = [check("F all HyperGraph ROS messages correct",
                     delivery(data, count), "see list")]
    scenarios = {key[0] for key in data}
    if "intra" in scenarios:
        intra = report(data, "intra")
        through = {}
        for (scen, label), runs in data.items():
            if scen == "intra":
                through[label] = [s / 1e6 / (aggregate(runs, s) / 1e3)
                                  for s in THROUGHPUT_SIZES]
        table("intra: throughput = size / mean latency [MB/s]",
              ["100KB", "1MB", "10MB"], list(through.items())
              + [("  paper: " + k, v) for k, v in PAPER_THROUGHPUT.items()])
        print()
        ours = intra["hypergraph"]
        rivals = [k for k in intra if k.endswith("_ptr")]
        for suffix, scored in (("_ptr", True), ("_ref", False)):
            for rival in (k for k in intra if k.endswith(suffix)):
                wins = sum(a < b for a, b in zip(ours, intra[rival]))
                ok = check(f"C1 lower intra-process latency than {rival}"
                           + ("" if scored else " (not scored)"), wins == 7,
                           f"{wins} of 7 sizes")
                if scored:
                    results.append(ok)
        ratio = ours[-1] / ours[0]
        results.append(check("C2 flat: 4 MB / 1 KB <= 2", ratio <= 2,
                             f"ratio {ratio:.2f}, paper 1.3"))
        hyper = through["hypergraph"]
        best = all(hyper[i] > through[k][i] for k in rivals for i in range(3))
        results.append(check("C4 highest throughput, growing with size",
                             best and hyper[0] < hyper[1] < hyper[2],
                             "MB/s " + ", ".join(f"{v:.0f}" for v in hyper)))
    if "inter" in scenarios:
        inter = report(data, "inter")
        print()
        for rival in ("ros1", "ros2"):
            ratios = [a / b for a, b in zip(inter["hypergraph"], inter[rival])]
            results.append(check(
                f"C3 inter-process slower than {rival}, at most 4x",
                all(1 < r <= 4 for r in ratios),
                "ratios " + " ".join(f"{r:.2f}" for r in ratios)))
    if "cross" in scenarios:
        cross = report(data, "cross")
        print()
        r_ros2 = cross["ros2"][-1] / cross["hypergraph"][-1]
        r_ros1 = cross["hypergraph"][-1] / cross["ros1"][-1]
        check("C5 emulated link, 4 MB: ROS 2 >= 3x HyperGraph (not scored)",
              r_ros2 >= 3, f"{r_ros2:.2f}, paper 15")
        check("C5 emulated link, 4 MB: within 2x of ROS 1 (not scored)",
              0.5 <= r_ros1 <= 2, f"{r_ros1:.2f}, paper 1.17")
    # results[0] is F: every HyperGraph ROS message arrived and is correct
    strict = os.environ.get("STRICT", "0") == "1"
    return 0 if (all(results) if strict else results[0]) else 1


if __name__ == "__main__":
    sys.exit(main())
