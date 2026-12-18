"""
MPE Control & Automation — Session 3: Repeatability (ISO 9283)
Test the repeatability (unidirectional, bidirectional) and path following
of a Mecademic Meca500 robot using the SVS-Vistek camera.

DO NOT EXECUTE THIS SCRIPT FROM BEGINNING TO END!
Run each #%% cell individually in VS Code Interactive Window,
observing carefully that the robot can move safely each time (hand on E-Stop).
"""

# %% 1. Imports & configuration
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
from matplotlib import pyplot as plt

# Ensure src/ is on sys.path whether run from workspace root or src/
_SRC_DIR = Path(__file__).resolve().parent
if str(_SRC_DIR) not in sys.path:
    sys.path.insert(0, str(_SRC_DIR))

from ForwardKinematics import build_trf_matrix, rot_to_mecademic_euler
from Meca500 import Meca500
from MPECamClient import Location, MpeCamClient, SVS
from PlotEllipse import plotEllipse

# --- Hardware & Session 2 calibrated laser TRF ---
ROBOT_IP = "192.168.0.101"
TRF_POS = [0.0, 0.0, 6.85]  # [mm] Session 2 (LaserTool.pdf: 13.7 / 2)
TRF_ORI = [-90.0, 0.0, -90.0]  # [deg] Verified in MecaPortal at Theta=0

# --- Session 3 geometry (camera sensor poses ^B X_F and ^B X_S) ---
# Working distance along +Z_T [mm]: 264 mm nominal for folded; 240 mm for stretched
# (confirmed with lab assistant) to stay well inside the Meca500 J2->J5 reach limit (260.87 mm).
LASER_WORKING_DIST_MM = {
    "folded": 264.0,
    "stretched": 240.0,
}
AWAY_OFFSET_MM = 20.0  # Displacement along +/- X_T [mm]
SETTLE_TIME_S = 1.2  # Wait >= 1.0 s for robot & camera latency

CAMERA_POSES = {
    "folded": [189.43, 180.00, 49.62, -112.20, 9.67, 93.91],
    "stretched": [158.10, -2.54, 52.89, 100.93, 12.94, -92.48],
}

DATA_ROOT = _SRC_DIR.parent / "data" / "session3"
GROUPS = {
    1: "group1_noe_florian",
    2: "group2_victor_simon",
}


def get_group_dir(group: int) -> Path:
    """Return (and create) the output folder for Group 1 or Group 2."""
    if group not in GROUPS:
        raise ValueError(f"GROUP must be 1 or 2, got {group!r}")
    out = DATA_ROOT / GROUPS[group]
    out.mkdir(parents=True, exist_ok=True)
    return out


# Pre-create both group folders
for _gid in GROUPS:
    get_group_dir(_gid)


def _trans(dx: float, dy: float, dz: float) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = [dx, dy, dz]
    return T


def _T_to_pos_ori(T: np.ndarray) -> tuple[list[float], list[float]]:
    pos = [round(float(T[0, 3]), 4), round(float(T[1, 3]), 4), round(float(T[2, 3]), 4)]
    alpha, beta, gamma = rot_to_mecademic_euler(T[:3, :3])
    ori = [round(float(alpha), 4), round(float(beta), 4), round(float(gamma), 4)]
    return pos, ori


def compute_test_poses(
    cam_pose: list[float],
    working_dist: float = 264.0,
    away_dx: float = AWAY_OFFSET_MM,
) -> dict[str, tuple[list[float], list[float]]]:
    """Compute central tool pose ^B T_T and away poses (+/- away_dx along X_T)."""
    T_B_cam = build_trf_matrix(*cam_pose)
    T_B_center = T_B_cam @ _trans(0.0, 0.0, -working_dist)
    T_B_away_neg = T_B_center @ _trans(-away_dx, 0.0, 0.0)
    T_B_away_pos = T_B_center @ _trans(+away_dx, 0.0, 0.0)
    return {
        "center": _T_to_pos_ori(T_B_center),
        "away_neg_x": _T_to_pos_ori(T_B_away_neg),
        "away_pos_x": _T_to_pos_ori(T_B_away_pos),
    }


def reconnect_camera(camera: SVS, robot_ip: str = ROBOT_IP, timeout: float = 5.0) -> bool:
    """Shut down and reopen the gRPC camera client in-place (keeps `camera` reference)."""
    print("  [info] Reconnecting SVS camera client...")
    try:
        camera.client.shutdown()
    except Exception as exc:
        print(f"  [warn] Camera shutdown during reconnect: {exc}")
    camera.client = MpeCamClient(robot_ip, robot_ip)
    sub = camera.client.cameraSubscribers.get("ObjectSubscriber")
    deadline = time.monotonic() + timeout
    while sub is not None and not sub.isConnected() and time.monotonic() < deadline:
        time.sleep(0.2)
    connected = bool(sub is not None and sub.isConnected())
    print(f"  [info] Camera reconnect {'OK' if connected else 'TIMED OUT'}")
    return connected


def query_laser_safe(
    camera: SVS,
    retries: int = 5,
    retry_delay: float = 0.5,
    max_reconnects: int = 2,
) -> Location:
    """Query the SVS camera with retries and automatic gRPC reconnect on stream stalls."""
    for round_idx in range(max_reconnects + 1):
        for attempt in range(1, retries + 1):
            try:
                loc = camera.getLaserLocation()
            except RuntimeWarning as warn:
                print(f"  [warn] Camera subscriber warning: {warn}")
                loc = None

            if loc is not None and not (np.isnan(loc.x) or np.isnan(loc.y)):
                return loc

            sub = camera.client.cameraSubscribers.get("ObjectSubscriber")
            connected = sub.isConnected() if sub is not None else False
            cached_objs = len(sub.getObjects().objects) if sub is not None else -1
            print(
                f"  [warn] Laser not detected (round {round_idx + 1}, attempt {attempt}/{retries}, "
                f"connected={connected}, cached_objs={cached_objs}), retrying..."
            )
            time.sleep(retry_delay)

        if round_idx < max_reconnects:
            reconnect_camera(camera)
            time.sleep(0.5)

    sub = camera.client.cameraSubscribers.get("ObjectSubscriber")
    connected = sub.isConnected() if sub is not None else False
    cached_objs = len(sub.getObjects().objects) if sub is not None else -1
    raise RuntimeError(
        f"Laser spot not detected by camera after {max_reconnects} reconnects "
        f"(connected={connected}, cached_objs={cached_objs}). "
        "Check camera server / laser power / alignment."
    )


def save_locations_csv(filepath: Path, rows: list[dict]) -> Path:
    """Save laser measurements to CSV for reproducible post-processing."""
    fieldnames = [
        "index",
        "phase",
        "direction",
        "u_px",
        "v_px",
        "x_mm",
        "y_mm",
        "timestamp",
        "sn",
    ]
    with filepath.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"Saved {len(rows)} rows -> {filepath}")
    return filepath


def loc_to_row(index: int, phase: str, direction: str, loc: Location) -> dict:
    return {
        "index": index,
        "phase": phase,
        "direction": direction,
        "u_px": loc.u,
        "v_px": loc.v,
        "x_mm": loc.x,
        "y_mm": loc.y,
        "timestamp": loc.timestamp,
        "sn": loc.SN,
    }


def quick_plot_repeatability(
    ref_loc: Location, locs: list[Location], title: str
) -> None:
    """Plot relative laser positions [mm] and 95% confidence error ellipse."""
    dx = np.array([p.x - ref_loc.x for p in locs], dtype=float)
    dy = np.array([p.y - ref_loc.y for p in locs], dtype=float)

    plt.figure(figsize=(6, 6))
    plt.plot(0.0, 0.0, "ro", markersize=7, label="Reference center (Task 2.1)")
    plt.plot(dx, dy, "b.", alpha=0.75, label=f"Measured points (N={len(locs)})")
    a, b, phi = plotEllipse(dx, dy)
    plt.plot(
        [], [], "-g", label=f"95% ellipse (a={a * 1e3:.1f} µm, b={b * 1e3:.1f} µm)"
    )
    plt.xlabel("X rel. to center [mm]")
    plt.ylabel("Y rel. to center [mm]")
    plt.title(title)
    plt.grid(True)
    plt.axis("equal")
    plt.legend()
    plt.tight_layout()
    plt.show()
    print(
        f"95% Ellipse -> major semi-axis a = {a * 1e3:.2f} µm, minor b = {b * 1e3:.2f} µm, angle = {np.degrees(phi):.1f}°"
    )


# %% 2. Connect & initialize robot and camera (Tasks 2 & 3)
print(f"Connecting to Meca500 ({ROBOT_IP}) and SVS camera...")
meca = Meca500(ipAddress=ROBOT_IP)
camera = SVS(robotIP=ROBOT_IP)

print("Activating & homing robot...")
meca.activate()
meca.home()

# Safe initial motion parameters + Session 2 calibrated laser TRF
meca.setJointVelocity(velocity=5)
meca.setCartesianLinearVelocity(velocity=20)
meca.setBlending(blendingPercentage=0)
meca.setToolOffset(position=TRF_POS, orientation=TRF_ORI)
print(f"TRF set to pos={TRF_POS} mm, ori={TRF_ORI} deg")


# %% 3. Select configuration ("folded" or "stretched") and inspect poses
CONFIG = "stretched"  # <-- Change to "stretched" when camera is at {S}
working_dist = LASER_WORKING_DIST_MM[CONFIG]
poses = compute_test_poses(CAMERA_POSES[CONFIG], working_dist=working_dist)

print(f"=== Configuration: {CONFIG.upper()} (d_work = {working_dist:.1f} mm) ===")
for name, (pos, ori) in poses.items():
    print(f"  {name:10s}: pos = {pos} mm | ori = {ori} deg")


# %% 4. Task 2.1: Move to central pose & measure reference laser position
center_pos, center_ori = poses["center"]
print(f"Moving to {CONFIG} center pose (joint space, low speed)...")
meca.moveJointsToPose(position=center_pos, orientation=center_ori)
meca.waitIdle()
time.sleep(SETTLE_TIME_S)

ref_loc = query_laser_safe(camera)
print("Reference central laser location:", ref_loc)


# %% 5. Task 2.3: Unidirectional repeatability (N >= 50, away = -20 mm in X_T)
GROUP = 2  # <-- 1: Noé & Florian | 2: Victor & Simon
N_UNI = 50  # Minimum 50 points required (remember to film >= 5 iterations!)
center_pos, center_ori = poses["center"]
away_neg_pos, away_neg_ori = poses["away_neg_x"]

# Set speed for linear in-plane cycles (adjust cautiously, e.g. 20-50 mm/s)
meca.setCartesianLinearVelocity(velocity=25)
meca.setBlending(blendingPercentage=0)

group_dir = get_group_dir(GROUP)
uni_locs: list[Location] = []
uni_rows: list[dict] = [loc_to_row(0, "reference", "center", ref_loc)]

print(
    f"Starting UNIDIRECTIONAL test [Group {GROUP}: {GROUPS[GROUP]}] ({CONFIG}, N={N_UNI})..."
)
try:
    for i in range(1, N_UNI + 1):
        meca.moveCartesian(position=away_neg_pos, orientation=away_neg_ori)
        meca.moveCartesian(position=center_pos, orientation=center_ori)
        meca.waitIdle()
        time.sleep(SETTLE_TIME_S)

        loc = query_laser_safe(camera)
        uni_locs.append(loc)
        uni_rows.append(loc_to_row(i, "unidirectional", "-X", loc))
        if i % 10 == 0 or i == 1:
            print(
                f"  [{i:02d}/{N_UNI}] x={loc.x:.4f} mm, y={loc.y:.4f} mm (u={loc.u:.1f}, v={loc.v:.1f})"
            )
finally:
    if uni_locs:
        tag = datetime.now().strftime("%Y%m%d_%H%M%S")
        suffix = "" if len(uni_locs) == N_UNI else "_partial"
        save_locations_csv(
            group_dir / f"unidirectional_{CONFIG}_N{len(uni_locs)}_{tag}{suffix}.csv",
            uni_rows,
        )

quick_plot_repeatability(
    ref_loc,
    uni_locs,
    f"Unidirectional — {CONFIG.capitalize()} | Group {GROUP} (N={len(uni_locs)})",
)


# %% 6. Task 3: Bidirectional repeatability (N >= 25 cycles = 50 pts, -X & +X)
GROUP = 2  # <-- 1: Noé & Florian | 2: Victor & Simon
N_BI_CYCLES = 25  # 25 cycles * 2 approaches = 50 points
center_pos, center_ori = poses["center"]
away_neg_pos, away_neg_ori = poses["away_neg_x"]
away_pos_pos, away_pos_ori = poses["away_pos_x"]

meca.setCartesianLinearVelocity(velocity=25)
meca.setBlending(blendingPercentage=0)

group_dir = get_group_dir(GROUP)
bi_locs: list[Location] = []
bi_rows: list[dict] = [loc_to_row(0, "reference", "center", ref_loc)]

print(
    f"Starting BIDIRECTIONAL test [Group {GROUP}: {GROUPS[GROUP]}] "
    f"({CONFIG}, {N_BI_CYCLES} cycles = {2 * N_BI_CYCLES} points)..."
)
idx = 0
try:
    for cycle in range(1, N_BI_CYCLES + 1):
        # Approach 1: from -20 mm along X_T
        meca.moveCartesian(position=away_neg_pos, orientation=away_neg_ori)
        meca.moveCartesian(position=center_pos, orientation=center_ori)
        meca.waitIdle()
        time.sleep(SETTLE_TIME_S)
        loc_neg = query_laser_safe(camera)
        idx += 1
        bi_locs.append(loc_neg)
        bi_rows.append(loc_to_row(idx, "bidirectional", "-X", loc_neg))

        # Approach 2: from +20 mm along X_T
        meca.moveCartesian(position=away_pos_pos, orientation=away_pos_ori)
        meca.moveCartesian(position=center_pos, orientation=center_ori)
        meca.waitIdle()
        time.sleep(SETTLE_TIME_S)
        loc_pos = query_laser_safe(camera)
        idx += 1
        bi_locs.append(loc_pos)
        bi_rows.append(loc_to_row(idx, "bidirectional", "+X", loc_pos))

        if cycle % 5 == 0 or cycle == 1:
            print(
                f"  [Cycle {cycle:02d}/{N_BI_CYCLES}] "
                f"-X: ({loc_neg.x:.4f}, {loc_neg.y:.4f}) | +X: ({loc_pos.x:.4f}, {loc_pos.y:.4f})"
            )
finally:
    if bi_locs:
        tag = datetime.now().strftime("%Y%m%d_%H%M%S")
        suffix = "" if len(bi_locs) == 2 * N_BI_CYCLES else "_partial"
        save_locations_csv(
            group_dir / f"bidirectional_{CONFIG}_N{len(bi_locs)}_{tag}{suffix}.csv",
            bi_rows,
        )

quick_plot_repeatability(
    ref_loc,
    bi_locs,
    f"Bidirectional — {CONFIG.capitalize()} | Group {GROUP} (N={len(bi_locs)})",
)


# %% 7. Disconnect robot ONLY (required before connecting MecaPortal for Task 4)
print("Deactivating & disconnecting Meca500...")
meca.deactivate()
meca.disconnect()
del meca
print("Robot disconnected. You can now connect with MecaPortal for Task 4.")


# %% 8. Task 4: Path Following — record laser trajectory (robot driven via MecaPortal!)
# Prerequisites:
#   1. Robot disconnected from Python (Cell 7) and connected in MecaPortal.
#   2. Prepare MecaPortal program with SetCartLinVel(VEL), SetBlending(BLEND), SetTrf(...),
#      and MoveLin(...) through the 4 corners found in Task 1.
#   3. Run this cell, then IMMEDIATELY start the MecaPortal program (max recording = 30 s).

if "camera" not in globals():
    camera = SVS(robotIP=ROBOT_IP)

GROUP = 1  # <-- 1: Noé & Florian | 2: Victor & Simon
TRAJ_CONFIG = "folded"  # "folded" or "stretched"
TRAJ_VEL_MM_S = 2  # Keep <= 20 mm/s (per Tizian's email, e.g., 2, 10, 20 mm/s)
TRAJ_BLENDING = 0  # 0 or 100
RECORD_TIME_S = 20.0  # <= 30 s (adjust to cover full 4-corner loop)

group_dir = get_group_dir(GROUP)
print(
    f"Recording trajectory [Group {GROUP}: {GROUPS[GROUP]}] "
    f"({TRAJ_CONFIG}, v={TRAJ_VEL_MM_S} mm/s, blending={TRAJ_BLENDING}) "
    f"for {RECORD_TIME_S} s — START MecaPortal NOW!"
)
camera.startTrajRecord()
time.sleep(RECORD_TIME_S)
path = camera.endTrajRecord()

traj_pts = path.trajectory if path is not None else []
print(f"Recorded {len(traj_pts)} trajectory points.")

if traj_pts:
    tag = datetime.now().strftime("%Y%m%d_%H%M%S")

    traj_rows = [
        loc_to_row(i, f"vel{TRAJ_VEL_MM_S}_blend{TRAJ_BLENDING}", "path", p)
        for i, p in enumerate(traj_pts, start=1)
    ]
    save_locations_csv(
        group_dir
        / f"trajectory_{TRAJ_CONFIG}_v{TRAJ_VEL_MM_S}_b{TRAJ_BLENDING}_{tag}.csv",
        traj_rows,
    )

    x_ref = (
        ref_loc.x
        if "ref_loc" in globals() and ref_loc is not None
        else np.mean([p.x for p in traj_pts])
    )
    y_ref = (
        ref_loc.y
        if "ref_loc" in globals() and ref_loc is not None
        else np.mean([p.y for p in traj_pts])
    )
    plt.figure(figsize=(6, 5))
    plt.plot(0.0, 0.0, "ro", label="Reference center")
    plt.plot(
        [p.x - x_ref for p in traj_pts],
        [p.y - y_ref for p in traj_pts],
        "b.",
        markersize=3,
        label=f"v={TRAJ_VEL_MM_S} mm/s, blend={TRAJ_BLENDING}%",
    )
    plt.xlabel("X rel. to center [mm]")
    plt.ylabel("Y rel. to center [mm]")
    plt.title(f"Laser Path — {TRAJ_CONFIG.capitalize()} | Group {GROUP}")
    plt.grid(True)
    plt.axis("equal")
    plt.legend()
    plt.tight_layout()
    plt.show()


# %% 9. TEST camera debug by hand 
print("TEST camera...")
RECORD_TIME_S = 2
camera.startTrajRecord()
time.sleep(RECORD_TIME_S)
path = camera.endTrajRecord()
print(len(path.trajectory))
for p in path.trajectory :
    timestamp = p.timestamp
    print(timestamp)


# %% 9. Shutdown camera client
print("Shutting down SVS camera client...")
camera.shutdown()
del camera
print("Done.")
