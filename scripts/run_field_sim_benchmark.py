"""Head-to-head real-map Webots R2025a + ROS 2 Humble Nav2 + motion_guard benchmark runner.

Compares baseline (unmodified field_sim Nav2 Ackermann MPPI + velocity_adapter) against
opt-in conformal_cbf_mode variants ('shield_only', 'no_sysid', 'full_cbf_mppi') across
the 9 real scanned point-cloud scenarios from scripts/field_sim/trial.py.
Never connects to physical hardware.
"""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from urllib.request import Request, urlopen

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts/field_sim"))
from trial import STEPS, TRIALS  # noqa: E402

DEFAULT_SCENARIOS = [
    "straight", "long", "turnaround", "rock", "uturn", "side", "stepin", "gap", "closed"
]
METHOD_TO_ENV = {
    "baseline": "off",
    "shield_only": "shield_only",
    "no_sysid": "no_sysid",
    "full_cbf_mppi": "full_cbf_mppi",
}
METHOD_LABELS = {
    "baseline": "Baseline (Nav2 MPPI)",
    "shield_only": "Shield-Only (SysID+ACI+CBF)",
    "no_sysid": "No-SysID (Swept-CBF MPPI)",
    "full_cbf_mppi": "Full (SysID+ACI+CBF MPPI)",
}
METHOD_COLORS = {
    "baseline": "#6b7280",
    "shield_only": "#f59e0b",
    "no_sysid": "#3b82f6",
    "full_cbf_mppi": "#10b981",
}

OBSTACLE_REASONS = {"requested_direction_blocked", "obstacle_in_stopping_envelope"}
YAW_FAULT_REASONS = {"wheel_feedback_outside_clearance_model"}


def _find_docker() -> str:
    found = shutil.which("docker.exe") or shutil.which("docker")
    if found:
        return found
    candidate = Path(r"E:\Docker\Docker\resources\bin\docker.exe")
    if candidate.is_file():
        return str(candidate)
    raise FileNotFoundError("Docker CLI not found")


def _find_webots() -> str:
    env_exe = os.environ.get("WEBOTS_EXE")
    if env_exe and Path(env_exe).is_file():
        return env_exe
    candidate = Path(r"E:\Webots\msys64\mingw64\bin\webots.exe")
    if candidate.is_file():
        return str(candidate)
    found = shutil.which("webots.exe") or shutil.which("webots")
    if found:
        return found
    raise FileNotFoundError("Webots R2025a not found")


def _env_with_docker(docker_exe: str, bridge_port: int, page_port: int, webots_exe: str, log_path: Path) -> dict:
    env = os.environ.copy()
    docker_bin = str(Path(docker_exe).parent)
    if docker_bin.lower() not in env.get("PATH", "").lower():
        env["PATH"] = f"{docker_bin};{env.get('PATH', '')}"
    env["FIELD_BRIDGE_PORT"] = str(bridge_port)
    env["FIELD_PORT"] = str(page_port)
    env["FIELD_LOG"] = str(log_path)
    env.pop("FIELD_SMOKE_RESULT", None)
    # E:\Webots\msys64\mingw64\bin\webots.exe -> E:\Webots
    env["WEBOTS_HOME"] = str(Path(webots_exe).parents[3])
    return env


def _http_state(base_url: str, timeout: float = 3.0) -> dict:
    return json.loads(urlopen(f"{base_url}/state", timeout=timeout).read())


def _http_ask(base_url: str, **item) -> None:
    req = Request(f"{base_url}/ask", json.dumps(item).encode())
    urlopen(req, timeout=3.0).read()


def _wait_ready(base_url: str, pred, timeout_s: float, label: str) -> dict:
    end = time.monotonic() + timeout_s
    last = {}
    while time.monotonic() < end:
        try:
            last = _http_state(base_url, timeout=3.0)
            if pred(last):
                return last
        except Exception:
            pass
        time.sleep(0.15)
    summary = {k: v for k, v in last.items() if k not in ("map", "trail", "plan", "seen")}
    raise TimeoutError(f"{label}: {json.dumps(summary)}")


def _run_scenario(base_url: str, name: str) -> dict:
    start, goal, people, limit = TRIALS[name]
    _wait_ready(base_url, lambda s: s.get("pose") and s.get("mode", [None, None])[1] in ("IDLE", "ACTIVE"), 90.0, "navigation not ready")
    _http_ask(base_url, do="stop")
    _wait_ready(base_url, lambda s: s.get("mode", [None, None])[1] == "IDLE" and abs(s.get("v", 0.0)) < 0.01, 15.0, "did not stop")
    _http_ask(base_url, do="clear")
    _http_ask(base_url, do="place", x=start[0], y=start[1], yaw=start[2])
    for i, (px, py) in enumerate(people):
        _http_ask(base_url, do="person", x=px, y=py, n=i)
    time.sleep(4.0)  # allow costmaps to update
    _http_ask(base_url, do="arm")
    _wait_ready(base_url, lambda s: s.get("mode", [None, None])[1] == "ACTIVE", 15.0, "not authorized")
    time.sleep(1.0)
    _http_ask(base_url, do="goal", x=goal[0], y=goal[1], yaw=math.atan2(goal[1] - start[1], goal[0] - start[0]))

    begin = time.monotonic()
    last = _http_state(base_url)
    before = 0.0
    reasons: dict[str, float] = {}
    driven = reverse = 0.0
    turned = resumed = left = None
    moved_at, anchor = 0.0, start
    stopped = held = yaw_fault_s = 0.0
    guard_stop_events = 0
    prev_guard_obs = False
    gear = 0
    changes = 0
    stepped = None
    top = [0.0, 0.0]
    bends: list[float] = []
    # Smoothness & jerk tracking
    prev_v = last.get("v", 0.0)
    prev_w = last.get("w", 0.0)
    prev_av = prev_aw = 0.0
    jv_sq: list[float] = []
    jw_sq: list[float] = []
    # Conformal/SysID diagnostics
    solve_ms_list: list[float] = []
    mod_count = 0
    conf_samples = 0
    pad_longs: list[float] = []
    pad_lats: list[float] = []
    last_conf: dict = {}
    trace: list[dict] = []
    next_trace_t = 0.0

    while time.monotonic() - begin < limit:
        time.sleep(0.1)
        s = _http_state(base_url)
        now = time.monotonic() - begin
        dt = max(1e-3, now - before)
        before = now

        v_now = float(s.get("v", 0.0))
        w_now = float(s.get("w", 0.0))
        pose = s["pose"]
        step = math.dist(pose[:2], last["pose"][:2])
        driven += step
        if v_now < -0.01:
            reverse += step
        if abs(v_now) > 0.02 and abs(w_now / v_now) > 0.5:
            bends.append(abs(v_now))
        if abs(v_now) < 0.02:
            stopped += dt

        g_reason = s.get("guard", [None, None])[1]
        in_obs_hold = g_reason in OBSTACLE_REASONS
        if in_obs_hold:
            held += dt
            if not prev_guard_obs:
                guard_stop_events += 1
        prev_guard_obs = in_obs_hold
        if g_reason in YAW_FAULT_REASONS:
            yaw_fault_s += dt

        top = [max(top[0], v_now), min(top[1], v_now)]
        if abs(v_now) > 0.03:
            new_gear = 1 if v_now > 0 else -1
            if gear != new_gear:
                gear = new_gear
                changes += 1

        # Acceleration / jerk RMS (filtered over dt ~ 0.1 s)
        av = (v_now - prev_v) / dt
        aw = (w_now - prev_w) / dt
        if now > 0.3:
            jv_sq.append(((av - prev_av) / dt) ** 2)
            jw_sq.append(((aw - prev_aw) / dt) ** 2)
        prev_v, prev_w, prev_av, prev_aw = v_now, w_now, av, aw

        # Dynamic people triggers matching trial.py exactly
        if stepped is None and name in STEPS and pose[0] > -7.8:
            stepped = now
            px = pose[0] + 1.1
            for i, py in enumerate(STEPS[name]):
                _http_ask(base_url, do="person", x=px, y=py, n=i)
        if name in ("gap", "closed") and stepped and now - stepped > 12.0:
            _http_ask(base_url, do="clear")
            stepped, left = math.inf, now
        if left and resumed is None and v_now > 0.05:
            resumed = round(now - left, 1)

        r_str = s.get("reason", "unknown")
        reasons[r_str] = round(reasons.get(r_str, 0.0) + dt, 1)
        if math.dist(anchor[:2], pose[:2]) > 0.03:
            anchor, moved_at = pose, now
        heading = math.atan2(math.sin(pose[2]), math.cos(pose[2]))
        if turned is None and name == "turnaround" and abs(heading) < 0.26 and v_now > 0.1:
            turned = round(now, 1)

        conf = s.get("conformal") or {}
        if conf:
            last_conf = conf
            conf_samples += 1
            if "solve_ms" in conf:
                solve_ms_list.append(float(conf["solve_ms"]))
            if conf.get("modified"):
                mod_count += 1
            if "pad_long_m" in conf:
                pad_longs.append(float(conf["pad_long_m"]))
            if "pad_lat_m" in conf:
                pad_lats.append(float(conf["pad_lat_m"]))

        if now >= next_trace_t:
            next_trace_t = now + 0.5
            item = {"t": round(now, 2), "x": round(pose[0], 3), "y": round(pose[1], 3), "v": round(v_now, 3), "w": round(w_now, 3)}
            if conf:
                item.update({
                    "alpha_left": conf.get("alpha_left"),
                    "alpha_right": conf.get("alpha_right"),
                    "a_brake": conf.get("a_brake"),
                    "pad_long_m": conf.get("pad_long_m"),
                    "pad_lat_m": conf.get("pad_lat_m"),
                    "conformal_cov": conf.get("conformal_cov"),
                })
            trace.append(item)

        last = s
        if (r_str == "goal_reached" and now > 1.0) or (now - moved_at > 30.0):
            break

    error_m = math.dist(goal, last["pose"][:2])
    solve_mean = float(np.mean(solve_ms_list)) if solve_ms_list else 0.0
    solve_p95 = float(np.percentile(solve_ms_list, 95)) if solve_ms_list else 0.0
    return {
        "trial": name,
        "reached": last.get("reason") == "goal_reached",
        "contacts": int(last.get("contacts", 0)),
        "seconds": round(now, 2),
        "error_m": round(error_m, 4),
        "driven_m": round(driven, 2),
        "reversed_m": round(reverse, 2),
        "gear_changes": max(changes - 1, 0),
        "stopped_s": round(stopped, 2),
        "guard_held_s": round(held, 2),
        "guard_stop_events": int(guard_stop_events),
        "yaw_fault_s": round(yaw_fault_s, 2),
        "mean_in_turns": round(sum(bends) / max(len(bends), 1), 3),
        "facing_goal_after": turned,
        "moving_after_clear_s": resumed,
        "top": [round(top[0], 3), round(top[1], 3)],
        "jerk_v_rms": round(math.sqrt(sum(jv_sq) / max(len(jv_sq), 1)), 3),
        "jerk_w_rms": round(math.sqrt(sum(jw_sq) / max(len(jw_sq), 1)), 3),
        "rate": last.get("rate", 0.0),
        "solve_ms_mean": round(solve_mean, 2),
        "solve_ms_p95": round(solve_p95, 2),
        "projected_ratio": round(mod_count / max(conf_samples, 1), 3) if conf_samples else 0.0,
        "final_alpha_left": last_conf.get("alpha_left"),
        "final_alpha_right": last_conf.get("alpha_right"),
        "final_a_brake": last_conf.get("a_brake"),
        "mean_pad_long_m": round(float(np.mean(pad_longs)), 4) if pad_longs else None,
        "mean_pad_lat_m": round(float(np.mean(pad_lats)), 4) if pad_lats else None,
        "final_conformal_cov": last_conf.get("conformal_cov"),
        "seconds_in": reasons,
        "trace": trace,
    }


def _run_method(
    method: str,
    scenarios: list[str],
    out_dir: Path,
    docker_exe: str,
    webots_exe: str,
    bridge_port: int,
    page_port: int,
    container_name: str,
) -> list[dict]:
    mode_env = METHOD_TO_ENV[method]
    field_out = ROOT / "artifacts/field-sim"
    runs_dir = field_out / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    run_id = f"{time.strftime('%Y%m%d-%H%M%S')}-bench-{method}"
    field_log = runs_dir / f"{run_id}.jsonl"
    nav_log = runs_dir / f"{run_id}-navigation.log"
    nav_err = runs_dir / f"{run_id}-navigation.log.err"
    world_file = field_out / "worlds/field.wbt"
    base_url = f"http://127.0.0.1:{page_port}"

    env = _env_with_docker(docker_exe, bridge_port, page_port, webots_exe, field_log)
    domain_id = (bridge_port % 90) + 10
    docker_cmd = [
        docker_exe, "run", "-d", "--rm", "--name", container_name,
        "-p", f"127.0.0.1:{bridge_port}:{bridge_port}",
        "-e", f"FIELD_BRIDGE_PORT={bridge_port}",
        "-e", f"ROS_DOMAIN_ID={domain_id}",
        "-e", f"FIELD_CONFORMAL_CBF={mode_env}",
        "-v", f"{ROOT}:/workspace:ro",
        "-v", f"{field_out}:/field:ro",
        "-v", f"{container_name}-build:/build",
        "roscar-navigation-test",
        "bash", "/workspace/scripts/field_sim/start.sh",
    ]

    # Ensure previous container with same name is gone
    subprocess.run([docker_exe, "rm", "--force", container_name], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    cid = None
    log_proc = None
    webots_proc = None
    log_f = err_f = w_log_f = None
    results: list[dict] = []
    try:
        print(f"\n=== [{method}] Starting container (FIELD_CONFORMAL_CBF={mode_env}) ===", flush=True)
        cp = subprocess.run(docker_cmd, env=env, capture_output=True, text=True, check=True)
        cid = cp.stdout.strip()
        log_f = nav_log.open("w", encoding="utf-8", errors="replace")
        err_f = nav_err.open("w", encoding="utf-8", errors="replace")
        log_proc = subprocess.Popen([docker_exe, "logs", "-f", cid], env=env, stdout=log_f, stderr=err_f)

        # Wait for bridge ready
        ready = False
        for _ in range(300):
            txt = ""
            if nav_log.exists():
                txt += nav_log.read_text(encoding="utf-8", errors="replace")
            if nav_err.exists():
                txt += nav_err.read_text(encoding="utf-8", errors="replace")
            if "Bridge waiting for Webots" in txt:
                ready = True
                break
            alive = subprocess.run([docker_exe, "container", "inspect", cid], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if alive.returncode != 0:
                tail = "\n".join(txt.splitlines()[-30:])
                raise RuntimeError(f"Container exited early for {method}:\n{tail}")
            time.sleep(1.0)
        if not ready:
            raise TimeoutError(f"Timed out waiting for bridge in {method}; check {nav_log}")

        # Start headless Webots R2025a
        print(f"=== [{method}] Starting headless Webots R2025a ===", flush=True)
        w_log = runs_dir / f"{run_id}-webots.log"
        w_log_f = w_log.open("w", encoding="utf-8", errors="replace")
        webots_cmd = [
            webots_exe, "--batch", "--mode=realtime", "--stdout", "--stderr",
            "--minimize", "--no-rendering", str(world_file),
        ]
        webots_proc = subprocess.Popen(webots_cmd, env=env, stdout=w_log_f, stderr=subprocess.STDOUT)

        _wait_ready(base_url, lambda s: s.get("pose") and s.get("mode", [None, None])[1] in ("IDLE", "ACTIVE"), 120.0, "webots+nav not ready")
        print(f"=== [{method}] Ready! Running {len(scenarios)} scenarios ===", flush=True)

        for sc in scenarios:
            t0 = time.monotonic()
            res = _run_scenario(base_url, sc)
            res["method"] = method
            results.append(res)
            print(
                f"  [{method}] {sc:10s} reached={str(res['reached']):5s} "
                f"contacts={res['contacts']} t={res['seconds']:5.1f}s "
                f"err={res['error_m']:.3f}m held={res['guard_held_s']:4.1f}s "
                f"stops={res['guard_stop_events']} yawF={res['yaw_fault_s']:4.1f}s "
                f"turnV={res['mean_in_turns']:.2f} gears={res['gear_changes']} "
                f"solve={res['solve_ms_mean']:.1f}/{res['solve_ms_p95']:.1f}ms "
                f"aR={res['final_alpha_right']} aL={res['final_alpha_left']} "
                f"(wall {time.monotonic()-t0:.1f}s)",
                flush=True,
            )
            # Save incremental checkpoint after every scenario
            (out_dir / f"{method}.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    finally:
        if webots_proc is not None and webots_proc.poll() is None:
            webots_proc.terminate()
            try:
                webots_proc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                webots_proc.kill()
        if log_proc is not None and log_proc.poll() is None:
            log_proc.terminate()
        for f in (w_log_f, log_f, err_f):
            if f is not None:
                try:
                    f.close()
                except Exception:
                    pass
        if cid:
            subprocess.run([docker_exe, "rm", "--force", cid], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        else:
            subprocess.run([docker_exe, "rm", "--force", container_name], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return results


def _write_summary_and_plots(all_results: dict[str, list[dict]], out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    # Strip heavy traces only in summary table, keep in results.json
    (out_dir / "results.json").write_text(json.dumps(all_results, indent=2), encoding="utf-8")

    methods = [m for m in ("baseline", "shield_only", "no_sysid", "full_cbf_mppi") if m in all_results]
    for m in all_results:
        if m not in methods:
            methods.append(m)
    scenarios = []
    for m in methods:
        for r in all_results[m]:
            if r["trial"] not in scenarios:
                scenarios.append(r["trial"])

    lines = [
        "# Real-Map Webots R2025a (`field_sim`) + Nav2 + `motion_guard` Benchmark",
        "",
        "> Simulation only (PR #49 real scanned point-cloud map + Webots physics + real ROS 2 Humble Nav2 & `motion_guard`). Not physical Jetson / real-car verification.",
        "",
        "## Per-Scenario Results",
        "",
        "| Scenario | Method | Reached | Contacts | Time (s) | Err (m) | Guard Held (s) | Guard Stops | Yaw Fault (s) | Turn Speed (m/s) | Gears | Jerk V | Solve ms (mean/p95) | aL / aR / aBrake |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for sc in scenarios:
        for m in methods:
            row = next((r for r in all_results[m] if r["trial"] == sc), None)
            if not row:
                continue
            al = f"{row['final_alpha_left']:.2f}" if row.get("final_alpha_left") is not None else "-"
            ar = f"{row['final_alpha_right']:.2f}" if row.get("final_alpha_right") is not None else "-"
            ab = f"{row['final_a_brake']:.2f}" if row.get("final_a_brake") is not None else "-"
            sol = f"{row['solve_ms_mean']:.1f}/{row['solve_ms_p95']:.1f}" if row.get("solve_ms_mean") else "-"
            lines.append(
                f"| `{sc}` | `{m}` | {'YES' if row['reached'] else 'NO'} | {row['contacts']} | "
                f"{row['seconds']:.1f} | {row['error_m']:.3f} | {row['guard_held_s']:.1f} | "
                f"{row['guard_stop_events']} | {row['yaw_fault_s']:.1f} | {row['mean_in_turns']:.2f} | "
                f"{row['gear_changes']} | {row['jerk_v_rms']:.2f} | {sol} | {al} / {ar} / {ab} |"
            )

    lines.extend([
        "",
        "## Aggregate Summary",
        "",
        "| Method | Reached | Total Contacts | Mean Time (s) | Sum Guard Held (s) | Sum Guard Stops | Sum Yaw Fault (s) | Mean Turn Speed (m/s) | Total Gears | Mean Jerk V | Mean/Max-P95 Solve (ms) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for m in methods:
        rs = all_results[m]
        if not rs:
            continue
        reached = sum(1 for r in rs if r["reached"])
        contacts = sum(r["contacts"] for r in rs)
        mean_t = sum(r["seconds"] for r in rs) / len(rs)
        sum_held = sum(r["guard_held_s"] for r in rs)
        sum_stops = sum(r["guard_stop_events"] for r in rs)
        sum_yf = sum(r["yaw_fault_s"] for r in rs)
        mean_tv = sum(r["mean_in_turns"] for r in rs) / len(rs)
        tot_g = sum(r["gear_changes"] for r in rs)
        mean_jv = sum(r["jerk_v_rms"] for r in rs) / len(rs)
        s_means = [r["solve_ms_mean"] for r in rs if r.get("solve_ms_mean")]
        s_p95s = [r["solve_ms_p95"] for r in rs if r.get("solve_ms_p95")]
        sol = f"{np.mean(s_means):.1f}/{max(s_p95s):.1f}" if s_means else "-"
        lines.append(
            f"| `{m}` | {reached}/{len(rs)} | {contacts} | {mean_t:.1f} | {sum_held:.1f} | "
            f"{sum_stops} | {sum_yf:.1f} | {mean_tv:.2f} | {tot_g} | {mean_jv:.2f} | {sol} |"
        )
    (out_dir / "summary_table.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    if not methods or not scenarios:
        return

    # Fig 1: Completion time & Guard held time
    x = np.arange(len(scenarios))
    w = 0.8 / max(len(methods), 1)
    fig, axes = plt.subplots(2, 1, figsize=(max(10, 1.3 * len(scenarios)), 7.2), sharex=True)
    for idx, m in enumerate(methods):
        by_sc = {r["trial"]: r for r in all_results[m]}
        times = [by_sc[s]["seconds"] if s in by_sc else 0.0 for s in scenarios]
        helds = [by_sc[s]["guard_held_s"] if s in by_sc else 0.0 for s in scenarios]
        offset = (idx - 0.5 * (len(methods) - 1)) * w
        bars = axes[0].bar(x + offset, times, w, label=METHOD_LABELS.get(m, m), color=METHOD_COLORS.get(m, None))
        for b, s in zip(bars, scenarios):
            if s in by_sc and not by_sc[s]["reached"]:
                b.set_hatch("//")
                b.set_edgecolor("#dc2626")
        axes[1].bar(x + offset, helds, w, label=METHOD_LABELS.get(m, m), color=METHOD_COLORS.get(m, None))
    axes[0].set_ylabel("Completion Time (s)")
    axes[0].set_title("Webots R2025a Real-Map Field Sim: Completion Time (hatched = not reached)")
    axes[0].legend(fontsize=8, ncol=min(len(methods), 4))
    axes[0].grid(axis="y", alpha=0.3)
    axes[1].set_ylabel("Guard Obstacle Hold (s)")
    axes[1].set_title("motion_guard Obstacle Hold Time")
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(scenarios, rotation=20)
    axes[1].grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_dir / "fig1_completion_and_guard.png", dpi=150)
    plt.close(fig)

    # Fig 2: Turn speed, gear switches, guard stop events
    fig, axes = plt.subplots(3, 1, figsize=(max(10, 1.3 * len(scenarios)), 8.4), sharex=True)
    for idx, m in enumerate(methods):
        by_sc = {r["trial"]: r for r in all_results[m]}
        tv = [by_sc[s]["mean_in_turns"] if s in by_sc else 0.0 for s in scenarios]
        gs = [by_sc[s]["gear_changes"] if s in by_sc else 0 for s in scenarios]
        st = [by_sc[s]["guard_stop_events"] if s in by_sc else 0 for s in scenarios]
        offset = (idx - 0.5 * (len(methods) - 1)) * w
        axes[0].bar(x + offset, tv, w, label=METHOD_LABELS.get(m, m), color=METHOD_COLORS.get(m, None))
        axes[1].bar(x + offset, gs, w, label=METHOD_LABELS.get(m, m), color=METHOD_COLORS.get(m, None))
        axes[2].bar(x + offset, st, w, label=METHOD_LABELS.get(m, m), color=METHOD_COLORS.get(m, None))
    axes[0].set_ylabel("Mean Turn Speed (m/s)")
    axes[0].set_title("Narrow-Space Ackermann Turning Efficiency & Smoothness")
    axes[0].legend(fontsize=8, ncol=min(len(methods), 4))
    axes[0].grid(axis="y", alpha=0.3)
    axes[1].set_ylabel("Gear Switches")
    axes[1].grid(axis="y", alpha=0.3)
    axes[2].set_ylabel("Guard Stop Events")
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(scenarios, rotation=20)
    axes[2].grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_dir / "fig2_turning_and_smoothness.png", dpi=150)
    plt.close(fig)

    # Fig 3: SysID & ACI convergence trace on the longest available full_cbf_mppi (or shield_only) run
    sysid_method = "full_cbf_mppi" if "full_cbf_mppi" in all_results else ("shield_only" if "shield_only" in all_results else None)
    if sysid_method:
        candidates = [r for r in all_results[sysid_method] if r.get("trace") and any(p.get("alpha_right") is not None for p in r["trace"])]
        if candidates:
            pick = max(candidates, key=lambda r: (r["trial"] in ("uturn", "side", "long"), len(r["trace"])))
            tr = [p for p in pick["trace"] if p.get("alpha_right") is not None]
            ts = [p["t"] for p in tr]
            fig, axes = plt.subplots(2, 1, figsize=(9.5, 6.2), sharex=True)
            axes[0].plot(ts, [p["alpha_right"] for p in tr], label="Identified alpha_right", color="#ef4444", lw=1.8)
            axes[0].plot(ts, [p["alpha_left"] for p in tr], label="Identified alpha_left", color="#3b82f6", lw=1.8)
            axes[0].axhline(1.19, color="#ef4444", ls="--", lw=1.0, alpha=0.7, label="True RIGHT (1.19)")
            axes[0].axhline(0.95, color="#3b82f6", ls="--", lw=1.0, alpha=0.7, label="True LEFT (0.95)")
            axes[0].set_ylabel("Steering Gain")
            axes[0].set_title(f"Online Asymmetric SysID & ACI Tube on Webots '{pick['trial']}' ({sysid_method})")
            axes[0].legend(fontsize=8, ncol=2)
            axes[0].grid(alpha=0.3)

            axes[1].plot(ts, [p["pad_long_m"] for p in tr], label="ACI pad_long (m)", color="#10b981", lw=1.6)
            axes[1].plot(ts, [p["pad_lat_m"] for p in tr], label="ACI pad_lat (m)", color="#f59e0b", lw=1.6)
            ax2 = axes[1].twinx()
            ax2.plot(ts, [p["conformal_cov"] for p in tr], label="Empirical Coverage", color="#6366f1", ls=":", lw=1.8)
            ax2.axhline(0.95, color="#6366f1", ls="--", lw=0.9, alpha=0.6)
            ax2.set_ylabel("Empirical Coverage")
            ax2.set_ylim(0.5, 1.03)
            axes[1].set_ylabel("Conformal Margin (m)")
            axes[1].set_xlabel("Trial Time (s)")
            h1, l1 = axes[1].get_legend_handles_labels()
            h2, l2 = ax2.get_legend_handles_labels()
            axes[1].legend(h1 + h2, l1 + l2, fontsize=8, ncol=3, loc="lower right")
            axes[1].grid(alpha=0.3)
            fig.tight_layout()
            fig.savefig(out_dir / "fig3_sysid_aci_webots.png", dpi=150)
            plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Webots field_sim + Nav2 comparative benchmark")
    parser.add_argument("--methods", nargs="+", default=["baseline", "full_cbf_mppi"], choices=list(METHOD_TO_ENV))
    parser.add_argument("--scenarios", nargs="+", default=DEFAULT_SCENARIOS, choices=list(TRIALS))
    parser.add_argument("--output-dir", default=str(ROOT / "artifacts/field_sim_benchmark"))
    parser.add_argument("--bridge-port", type=int, default=18773)
    parser.add_argument("--page-port", type=int, default=8790)
    parser.add_argument("--container-name", default="roscar-field-bench")
    parser.add_argument("--merge", action="store_true", help="Merge into existing results.json")
    parser.add_argument("--skip-scene", action="store_true", help="Reuse already generated artifacts/field-sim scene")
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    docker_exe = _find_docker()
    webots_exe = _find_webots()

    if not args.skip_scene or not (ROOT / "artifacts/field-sim/worlds/field.wbt").is_file():
        map_yaml = ROOT / "simulation/maps/field/indoor_outdoor_both_doors_edited.yaml"
        subprocess.run([sys.executable, "-B", str(ROOT / "scripts/field_sim/scene.py"), "--map", str(map_yaml)], check=True)

    all_results: dict[str, list[dict]] = {}
    results_file = out_dir / "results.json"
    if args.merge and results_file.is_file():
        all_results = json.loads(results_file.read_text(encoding="utf-8"))

    for method in args.methods:
        res = _run_method(
            method, args.scenarios, out_dir, docker_exe, webots_exe,
            args.bridge_port, args.page_port, args.container_name,
        )
        all_results[method] = res
        _write_summary_and_plots(all_results, out_dir)

    print(f"\nBenchmark complete! Summary: {out_dir / 'summary_table.md'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
