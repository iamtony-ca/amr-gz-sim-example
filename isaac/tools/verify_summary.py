#!/usr/bin/env python3
"""One-line-per-robot summary of verify_fleet.py results (+ run_verify ps.txt CPU, run_fleet stats).
usage: python3 -I tools/verify_summary.py logs/verify_<tag> [...]     (prefix without .verify.json)
       --md   print a markdown table row per run"""
import json
import os
import statistics
import sys

md = "--md" in sys.argv
for pre in [a for a in sys.argv[1:] if not a.startswith("--")]:
    tag = os.path.basename(pre).replace("verify_", "")
    try:
        V = json.load(open(pre + ".verify.json"))
    except Exception as e:
        print(f"{tag}: no verify.json ({e})")
        continue
    F = json.load(open(pre + ".fleet.json")) if os.path.exists(pre + ".fleet.json") else {}
    sub, idle = [], []
    if os.path.exists(pre + ".ps.txt"):
        for line in open(pre + ".ps.txt"):
            if "kit_cpu_pct_one_core=" not in line:
                continue
            v = int(line.split("kit_cpu_pct_one_core=")[1].split()[0])
            (sub if "verify_running" in line else idle).append(v)
    cpu = {"sub_med": statistics.median(sub[2:]) if len(sub) > 3 else None,
           "idle_med": statistics.median(idle[1:-1]) if len(idle) > 3 else None}
    print(f"== {tag}: robots {F.get('robots')} rtf {F.get('rtf_steady')} kit cpu (1 core=100) subscribed {cpu['sub_med']} "
          f"idle {cpu['idle_med']} rss {F.get('maxrss_mb')} MB")
    for rn, R in V["robots"].items():
        rates = R.get("rates", {})
        rs = {k: (v.get("stamp_hz")) for k, v in rates.items()}
        d = R.get("drive", {})
        dv = {}
        for ph, x in d.items():
            dv[ph] = {"cmd": x["cmd"], "v": x["v_achieved"], "w": x["w_achieved"], "dtruth": x["truth_world_delta"],
                      "odom_err": x["odom_vs_truth_err"], "js": x.get("js_vel_mean", x.get("js_vel_end")), "js_std": x.get("js_vel_std")}
        sc = {}
        for tag2, S in R.get("scan_vs_walls", {}).items():
            for t, v in S.items():
                if "roll_pi" not in v:  # topic never received (e.g. RTX lidar with no return on an open floor)
                    sc[f"{tag2}:{t}"] = v
                    continue
                rp = v["roll_pi"]
                rb = rp.get("robot_beams") or {}
                sc[f"{tag2}:{t}"] = {"p95": rp.get("p95_abs_err"), "self<0.3": rp.get("self_hits_lt_0.30"),
                                     "robot_n": rb.get("n"), "robot_p95": rb.get("p95_abs_err"), "robot_max": rb.get("max_abs_err")}
        print(f"  {rn} rates {rs} imu {R.get('imu', {}).get('acc') if R.get('imu') else None} joints {R.get('joint_names')}")
        for k in ("f_scan", "b_scan"):
            if R.get(k):
                s = R[k]
                print(f"    {k}: n {s['n']} [{s['angle_min']}, {s['angle_max']}] inc {s['inc']} dt {rates.get(k, {}).get('stamp_dt_hist')}")
        for k, v in sc.items():
            print(f"    scan {k}: {v}")
        for k, v in dv.items():
            print(f"    drive {k}: {v}")
