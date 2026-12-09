"""Summarize a real cascade journal without importing ROS or replaying commands."""

import argparse
import csv
import io
import json
import math
from pathlib import Path
import statistics
import zipfile


def summarize(path):
    """Report pose and internal-loop errors; odometry is not independent truth."""
    with zipfile.ZipFile(Path(path).expanduser()) as z:
        manifest = json.loads(z.read("manifest.json"))
        rows = list(csv.DictReader(io.StringIO(z.read("events.csv").decode())))
    if manifest.get("version") != "paper_cascade_v1":
        raise ValueError("Ce ZIP ne vient pas du lancement paper_hardware.")
    data = [json.loads(r["data"]) for r in rows if r["event"] == "tick"]
    active = [d for d in data if d["state"] == "RUNNING" and "errors" in d]
    if not active:
        raise ValueError("Aucune donnee de suivi actif.")
    dt = [d["control_dt_s"] for d in active]
    if not all(math.isfinite(x) and x > 0 for x in dt):
        raise ValueError("Pas de temps non valides.")

    def rms(values):
        return math.sqrt(sum(w * v * v for w, v in zip(dt, values)) / sum(dt))

    position = [math.hypot(*d["errors"][:2]) for d in active]
    headings = [abs(d["errors"][2]) for d in active]
    errors_v = [d["velocity_error"][0] for d in active]
    errors_w = [d["velocity_error"][1] for d in active]
    limited = [any(d["limited"]) or any(d["kinematic_limited"]) for d in active]
    result = dict(
        state=manifest["final_state"],
        reason=manifest["final_reason"],
        trajectory=manifest["config"]["trajectory"],
        samples=len(active),
        position_rmse_odom_m=rms(position),
        position_max_odom_m=max(position),
        heading_rmse_odom_rad=rms(headings),
        heading_max_odom_rad=max(headings),
        final_position_odom_m=position[-1],
        final_heading_odom_rad=headings[-1],
        dynamic_v_error_rmse_filtered_mps=rms(errors_v),
        dynamic_w_error_rmse_filtered_radps=rms(errors_w),
        limitation_fraction=statistics.mean(limited),
        max_control_dt_s=max(dt),
        last_reference_speed_mps=active[-1]["path_reference"][3],
        world_accuracy_verified=False,
        torque_verified=False,
    )
    result["disturbance_mode"] = manifest["config"].get("disturbance", "none")
    result["disturbance_limited_fraction"] = statistics.mean(
        d.get("disturbance_limited", False) for d in active
    )
    result["disturbance_applied_rms"] = [
        rms([d.get("disturbance_applied", [0, 0])[i] for d in active]) for i in range(2)
    ]
    result["disturbance_applied_peak"] = [
        max(abs(d.get("disturbance_applied", [0, 0])[i]) for d in active) for i in range(2)
    ]
    result["disturbance_quantized_nonzero_fraction_estimate"] = statistics.mean(
        any(abs(x) > 0 for x in d.get("disturbance_quantized_estimate", [0, 0])) for d in active
    )
    result["trial_complete"] = result["state"] == "DONE" and not manifest.get(
        "logging_failed", False
    )
    return result


def compare_runs(path, baseline_path):
    """Compare only completed runs with matching models and control configuration."""
    current, baseline = summarize(path), summarize(baseline_path)
    if not current["trial_complete"] or not baseline["trial_complete"]:
        raise ValueError("Comparaison refusee : les deux essais doivent etre termines.")
    if baseline["disturbance_mode"] != "none":
        raise ValueError("La reference de comparaison doit etre sans perturbation.")
    manifests = []
    for filename in (path, baseline_path):
        with zipfile.ZipFile(Path(filename).expanduser()) as z:
            manifests.append(json.loads(z.read("manifest.json")))
    ignored = {"disturbance", "output_directory", "max_run_time"}
    configs = [{k: v for k, v in m["config"].items() if k not in ignored} for m in manifests]
    if configs[0] != configs[1] or manifests[0].get("models") != manifests[1].get("models"):
        raise ValueError("Comparaison refusee : configurations ou modeles differents.")
    keys = (
        "position_rmse_odom_m",
        "position_max_odom_m",
        "heading_rmse_odom_rad",
        "heading_max_odom_rad",
        "dynamic_v_error_rmse_filtered_mps",
        "dynamic_w_error_rmse_filtered_radps",
    )
    return {
        k: dict(
            baseline=baseline[k],
            current=current[k],
            ratio=current[k] / baseline[k] if baseline[k] else None,
        )
        for k in keys
    }


def main():
    """Display compact measurements rather than a blanket stability verdict."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", nargs="?", type=Path)
    parser.add_argument("--latest", action="store_true")
    parser.add_argument("--baseline", type=Path, help="ZIP sans perturbation pour comparaison")
    parser.add_argument("--directory", type=Path, default=Path.home() / "turtlebot3_results")
    args = parser.parse_args()
    if args.latest:
        if args.archive:
            parser.error("Choisir un fichier OU --latest.")
        files = sorted(args.directory.expanduser().glob("*.zip"), key=lambda p: p.stat().st_mtime)
        if not files:
            parser.error("Aucun ZIP dans ce dossier.")
        args.archive = files[-1]
    if args.archive is None:
        parser.error("Indiquer un ZIP ou --latest.")
    try:
        report = summarize(args.archive)
        if args.baseline:
            report["comparison"] = compare_runs(args.archive, args.baseline)
    except (OSError, ValueError, KeyError, zipfile.BadZipFile) as exc:
        parser.exit(1, f"Analyse impossible : {exc}\n")
    print("Fichier : " + str(args.archive))
    print(json.dumps(report, indent=2, ensure_ascii=False))
    print("Erreurs relatives a l odometrie ; aucune mesure independante du sol ou du couple.")


if __name__ == "__main__":
    main()
