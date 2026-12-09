#!/usr/bin/env python3
"""Plot CFL740 flight telemetry CSV.

Reads both the older files (56 columns, no header row) and the newer ones
(header row, plus quaternion and sun vector columns); missing columns are NaN.

Usage:  python3 plot_flight.py flightData_2026-12-01.csv [out_dir]
Writes PNGs to out_dir (default: plots_<csv name>/ next to the CSV).
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.dates as mdates

COLS = (
    "unix_time,packet_count,num_resets,"
    "gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z,"
    "mag_x,mag_y,mag_z,tmp1,tmp2,bme_temp,bme_pressure,bme_humidity,"
    "used_memory,free_memory,used_disk,free_disk,cpu_load,cpu_temp,"
    "batt_v,batt_i,v_3v3,i_3v3,v_5v0,i_5v0,v_vbatt,i_vbatt,temp_3v3_reg,temp_5v0_reg,"
    "latitude,longitude,altitude,ground_speed,num_satellites,"
    "rm3100_x,rm3100_y,rm3100_z,"
    "pose_tag_id,pose_timestamp,pose_valid,"
    "pose_tx,pose_ty,pose_tz,"
    "pose_r11,pose_r12,pose_r13,"
    "pose_r21,pose_r22,pose_r23,"
    "pose_r31,pose_r32,pose_r33,"
    "quat_q0,quat_q1,quat_q2,quat_q3,sun_x,sun_y,sun_z"
).split(",")
QUAT = ["quat_q0", "quat_q1", "quat_q2", "quat_q3"]  # q0 = scalar part
SUN = ["sun_x", "sun_y", "sun_z"]
GPS = ["latitude", "longitude", "altitude", "ground_speed"]

# Assumed scale factors (raw values otherwise)
ACCEL_LSB_PER_G = 16384.0   # +/-2 g full scale; accel_z ~16900 at rest ~= 1 g
CPU_TEMP_SCALE = 0.1        # cpu_temp reported in tenths of a degree C
# GPS scaling, from PacketBuilder.cpp packField calls
GPS_DEG_SCALE = 1e7         # latitude / longitude: degrees * 1e7 (I32)
GPS_ALT_SCALE = 1e5         # altitude: metres above MSL * 1e5 (U32)
GPS_SPEED_SCALE = 1e3       # ground_speed: m/s * 1000 (U16)
GPS_MIN_SATS = 4            # NavigationManager MIN_SATELLITES_FOR_FIX
EARTH_R_M = 6371000.0
GAP_S = 5                   # break lines across time gaps longer than this

# Reference palette (validated categorical order) + neutral inks
C = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]
INK, INK2, MUTED, GRID, AXIS, SURF = "#0b0b0b", "#52514e", "#898781", "#e1e0d9", "#c3c2b7", "#fcfcfb"

plt.rcParams.update({
    "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF,
    "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "axes.titlecolor": INK,
    "axes.titlesize": 12, "axes.titleweight": "semibold", "axes.titlelocation": "left",
    "axes.labelsize": 10, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False,
    "xtick.color": MUTED, "ytick.color": MUTED, "xtick.labelsize": 9, "ytick.labelsize": 9,
    "legend.frameon": False, "legend.fontsize": 9, "lines.linewidth": 1.4,
    "font.family": "DejaVu Sans", "figure.dpi": 110,
})


def load(path):
    with open(path) as f:
        has_header = f.readline().startswith("unix_time")
    # names=COLS pads short (older) rows with NaN; rows with too many fields
    # (two packets run together on one line) are dropped and reported
    long_rows = []
    def too_long(fields):
        long_rows.append(fields)
        return None
    df = pd.read_csv(path, header=None, names=COLS, skiprows=1 if has_header else 0,
                     engine="python", on_bad_lines=too_long)
    if long_rows:
        print(f"dropping {len(long_rows)} row(s) with more than {len(COLS)} fields "
              f"(merged packets), unix_time {[r[0] for r in long_rows]}")
    bad = df.unix_time.isna()
    if bad.any():
        print(f"dropping {bad.sum()} blank/corrupt row(s) at CSV line(s) {(df.index[bad] + 1).tolist()}")
    df = df[~bad].reset_index(drop=True)
    df["t"] = pd.to_datetime(df.unix_time, unit="s", utc=True)
    # session = boot: packet_count drops back down
    df["session"] = (df.packet_count.diff() < 0).cumsum() + 1
    df["segment"] = ((df.unix_time.diff() > GAP_S) | (df.session.diff() != 0)).cumsum()
    # zeros during startup are "not yet valid", not real readings
    for c in ["accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z"]:
        df.loc[(df.accel_z == 0), c] = np.nan
    for c in ["tmp1", "tmp2", "batt_v", "batt_i", "v_3v3", "i_3v3",
              "v_5v0", "i_5v0", "v_vbatt", "i_vbatt"]:
        df.loc[df[c] == 0, c] = np.nan
    # ADCS: all zeros means no UDP packet from the EKF yet
    df.loc[(df[QUAT] == 0).all(axis=1), QUAT] = np.nan
    df.loc[(df[SUN] == 0).all(axis=1), SUN] = np.nan
    # GPS: lat = lon = 0 means no fix yet; fewer than GPS_MIN_SATS satellites
    # means the receiver lost the fix and the beacon repeats the last position
    nofix = ((df.latitude == 0) & (df.longitude == 0)) | (df.num_satellites < GPS_MIN_SATS)
    df["lat_deg"] = (df.latitude / GPS_DEG_SCALE).mask(nofix)
    df["lon_deg"] = (df.longitude / GPS_DEG_SCALE).mask(nofix)
    df["alt_m"] = (df.altitude / GPS_ALT_SCALE).mask(nofix | (df.altitude == 0))
    df["speed_mps"] = (df.ground_speed / GPS_SPEED_SCALE).mask(nofix)
    fix = df.lat_deg.notna()
    if fix.any():  # local east/north metres from the first fix (equirectangular)
        lat0, lon0 = df.lat_deg[fix].iloc[0], df.lon_deg[fix].iloc[0]
        df["east_m"] = np.radians(df.lon_deg - lon0) * EARTH_R_M * np.cos(np.radians(lat0))
        df["north_m"] = np.radians(df.lat_deg - lat0) * EARTH_R_M
    else:
        df["east_m"] = df["north_m"] = np.nan
    df["quat_norm"] = np.sqrt((df[QUAT] ** 2).sum(axis=1, min_count=4))
    df["sun_norm"] = np.sqrt((df[SUN] ** 2).sum(axis=1, min_count=3))
    w, x, y, z = (df[c] / df.quat_norm for c in QUAT)
    df["roll_deg"] = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    df["pitch_deg"] = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    df["yaw_deg"] = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    df["accel_x_g"] = df.accel_x / ACCEL_LSB_PER_G
    df["accel_y_g"] = df.accel_y / ACCEL_LSB_PER_G
    df["accel_z_g"] = df.accel_z / ACCEL_LSB_PER_G
    df["cpu_temp_c"] = df.cpu_temp * CPU_TEMP_SCALE
    df["used_memory_mb"] = df.used_memory / 1024
    df["disk_growth_mb"] = (df.used_disk - df.used_disk.iloc[0]) / 1024
    return df


def with_breaks(df):
    """Insert NaN rows at gaps and reboots so lines don't bridge them."""
    brk = df.segment.diff().fillna(0) != 0
    pieces, last = [], 0
    for i in np.flatnonzero(brk.values):
        pieces.append(df.iloc[last:i])
        nan_row = pd.DataFrame({c: [np.nan] for c in df.columns})
        nan_row["t"] = df.t.iloc[i] - pd.Timedelta(seconds=0.5)
        pieces.append(nan_row)
        last = i
    pieces.append(df.iloc[last:])
    return pd.concat(pieces, ignore_index=True)


def mark_sessions(ax, df, label=False):
    starts = df.groupby("session").t.min()
    for s, t0 in starts.items():
        if s == 1:
            continue
        ax.axvline(t0, color=MUTED, lw=0.8, ls=(0, (3, 3)), zorder=0)
        if label:
            ax.annotate(f"boot {int(s)}", (t0, 1), xycoords=("data", "axes fraction"),
                        xytext=(3, -2), textcoords="offset points", va="top",
                        fontsize=8, color=MUTED, annotation_clip=True)


def fmt_time(ax):
    ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M", tz="UTC"))
    ax.set_xlabel("Time (UTC)")


def direct_label(ax, x, y, text, color):
    s = pd.Series(y).dropna()
    if s.empty:
        return
    ax.annotate(text, (x.iloc[s.index[-1]], s.iloc[-1]), xytext=(6, 0),
                textcoords="offset points", va="center", fontsize=9, color=INK2)
    ax.plot([], [], color=color)  # keep color cycle untouched


def save(fig, out, name):
    p = out / name
    fig.savefig(p, bbox_inches="tight")
    plt.close(fig)
    print("wrote", p)


def stacked(df, out, name, title, cols, labels, ylabel, note=None):
    fig, axes = plt.subplots(len(cols), 1, figsize=(11, 2.2 * len(cols) + 0.8), sharex=True)
    fig.suptitle(title, x=0.01, ha="left", fontsize=14, fontweight="semibold", color=INK)
    for ax, c, lab, col in zip(axes, cols, labels, C):
        ax.plot(df.t, df[c], color=col, lw=0.9)
        roll = df.groupby("segment")[c].transform(
            lambda v: v.rolling(15, min_periods=5, center=True).mean())
        ax.plot(df.t, roll, color=INK, lw=1.2, alpha=0.55)
        ax.set_ylabel(f"{lab}\n{ylabel}")
        mark_sessions(ax, df, label=(ax is axes[0]))
    axes[0].plot([], [], color=INK, alpha=0.55, label="15 s rolling mean")
    axes[0].legend(loc="upper right")
    fmt_time(axes[-1])
    if note:
        fig.text(0.01, -0.01, note, fontsize=8, color=MUTED, ha="left")
    fig.tight_layout()
    save(fig, out, name)


def main():
    csv = Path(sys.argv[1])
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else csv.parent / f"plots_{csv.stem}"
    out.mkdir(parents=True, exist_ok=True)

    raw = load(csv)
    df = with_breaks(raw)

    # ---- 1. Overview: packets & sessions --------------------------------
    sess = raw.groupby("session").agg(start=("t", "min"), end=("t", "max"),
                                      packets=("packet_count", "max"), rows=("t", "size"))
    missing = [c for c in COLS if raw[c].isna().all()]  # not in this (older) CSV
    dead = [c for c in COLS if c not in ("num_resets",) and c not in missing
            and (raw[c].fillna(0) == 0).all()]
    fig, ax = plt.subplots(figsize=(11, 4))
    for (s, r), col in zip(sess.iterrows(), C * 3):
        d = raw[raw.session == s]
        for _, seg in d.groupby("segment"):
            ax.plot(seg.t, seg.packet_count, color=col, lw=2)
        dur = (r.end - r.start).total_seconds() / 60
        ax.annotate(f"S{s}: {dur:.0f} min\n{r.rows} rows",
                    (d.t.iloc[-1], d.packet_count.iloc[-1]),
                    xytext=(0, 10), textcoords="offset points", ha="right", va="bottom",
                    fontsize=9, color=INK2)
    gaps = raw.unix_time.diff()
    for i in raw.index[gaps > 60]:
        g0, g1 = raw.t[i - 1], raw.t[i]
        ax.axvspan(g0, g1, color=GRID, alpha=0.6, lw=0)
        ax.annotate(f"no data\n{gaps[i]/60:.0f} min", (g0 + (g1 - g0) / 2, 0.5),
                    xycoords=("data", "axes fraction"), ha="center", fontsize=8, color=MUTED)
    ax.set_title("Packet count by boot session")
    ax.set_ylabel("packet_count")
    ax.margins(y=0.2)
    fmt_time(ax)
    fig.text(0.01, -0.06, "Always-zero channels (not plotted): " + ", ".join(dead),
             fontsize=8, color=MUTED, ha="left", wrap=True)
    fig.tight_layout()
    save(fig, out, "01_overview_sessions.png")

    # ---- 2/3. IMU --------------------------------------------------------
    stacked(df, out, "02_accelerometer.png", "Accelerometer",
            ["accel_x_g", "accel_y_g", "accel_z_g"], ["X", "Y", "Z"], "(g)",
            note=f"Raw counts ÷ {ACCEL_LSB_PER_G:.0f} LSB/g (assumes ±2 g range). Dashed lines = reboots.")
    stacked(df, out, "03_gyroscope.png", "Gyroscope",
            ["gyro_x", "gyro_y", "gyro_z"], ["X", "Y", "Z"], "(raw counts)",
            note="Raw sensor counts (for ±250 °/s range divide by 131 for °/s). Dashed lines = reboots.")

    # ---- 4. Temperatures -------------------------------------------------
    fig, ax = plt.subplots(figsize=(11, 4.2))
    series = [("tmp1", "tmp1"), ("tmp2", "tmp2"), ("cpu_temp_c", "CPU")]
    for (c, lab), col in zip(series, C):
        ax.plot(df.t, df[c], color=col, label=lab)
        direct_label(ax, df.t, df[c], lab, col)
    mark_sessions(ax, df, label=True)
    ax.set_title("Temperatures")
    ax.set_ylabel("°C")
    ax.legend(loc="upper left", ncol=3, bbox_to_anchor=(0, -0.18))
    fmt_time(ax)
    fig.tight_layout()
    save(fig, out, "04_temperatures.png")

    # ---- 5. Power rails --------------------------------------------------
    fig, (av, ai) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    fig.suptitle("Power rails (raw ADC counts)", x=0.01, ha="left",
                 fontsize=14, fontweight="semibold", color=INK)
    rails = [("batt", "Battery"), ("3v3", "3V3"), ("5v0", "5V0"), ("vbatt", "VBATT")]
    for (k, lab), col in zip(rails, C):
        av.plot(df.t, df[f"{k}_v" if k == "batt" else f"v_{k}"], color=col, label=lab, lw=1.1)
        ai.plot(df.t, df[f"{k}_i" if k == "batt" else f"i_{k}"], color=col, label=lab, lw=1.1)
    av.set_title("Voltage"); av.set_ylabel("counts")
    ai.set_title("Current"); ai.set_ylabel("counts")
    for a in (av, ai):
        mark_sessions(a, df, label=(a is av))
    av.legend(loc="lower left", ncol=4, bbox_to_anchor=(0.12, 1.0))
    fmt_time(ai)
    fig.text(0.01, -0.01, "Regulator temperatures (temp_3v3_reg / temp_5v0_reg) sit at 4093 "
             "(ADC full scale) and are not plotted.", fontsize=8, color=MUTED, ha="left")
    fig.tight_layout()
    save(fig, out, "05_power.png")

    # ---- 6. Computer health ---------------------------------------------
    fig, (am, ad) = plt.subplots(2, 1, figsize=(11, 5.5), sharex=True)
    fig.suptitle("Flight computer", x=0.01, ha="left",
                 fontsize=14, fontweight="semibold", color=INK)
    am.plot(df.t, df.used_memory_mb, color=C[0])
    am.set_title("Used memory"); am.set_ylabel("MB")
    ad.plot(df.t, df.disk_growth_mb, color=C[1])
    ad.set_title("Disk usage growth since start"); ad.set_ylabel("MB")
    for a in (am, ad):
        mark_sessions(a, df, label=(a is am))
    fmt_time(ad)
    fig.tight_layout()
    save(fig, out, "06_computer.png")

    # ---- 7. Attitude (ADCS EKF) ------------------------------------------
    if raw.quat_q0.notna().any() or raw.sun_x.notna().any():
        fig, (aq, ae, asun) = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
        fig.suptitle("Attitude (ADCS EKF)", x=0.01, ha="left",
                     fontsize=14, fontweight="semibold", color=INK)
        for c, lab, col in zip(QUAT, ["q0 (scalar)", "q1", "q2", "q3"], C):
            aq.plot(df.t, df[c], color=col, label=lab, lw=1.1)
        aq.plot(df.t, df.quat_norm, color=INK, alpha=0.4, lw=1, ls="--", label="|q|")
        aq.set_title("Quaternion"); aq.set_ylabel("component")
        aq.legend(loc="upper right", ncol=5, bbox_to_anchor=(1, 1.22))
        for c, lab, col in zip(["roll_deg", "pitch_deg", "yaw_deg"], ["roll", "pitch", "yaw"], C):
            ang = df[c].copy()
            ang[ang.diff().abs() > 180] = np.nan  # don't draw the ±180° wraparound
            ae.plot(df.t, ang, color=col, label=lab, lw=1.1)
        ae.set_title("Euler angles (ZYX, from normalized quaternion)"); ae.set_ylabel("deg")
        ae.set_yticks([-180, -90, 0, 90, 180])
        ae.legend(loc="upper right", ncol=3, bbox_to_anchor=(1, 1.22))
        for c, lab, col in zip(SUN, ["X", "Y", "Z"], C):
            asun.plot(df.t, df[c], color=col, label=lab, lw=1.1)
        asun.plot(df.t, df.sun_norm, color=INK, alpha=0.4, lw=1, ls="--", label="|s|")
        asun.set_title("Sun vector"); asun.set_ylabel("component")
        asun.legend(loc="upper right", ncol=4, bbox_to_anchor=(1, 1.22))
        for a in (aq, ae, asun):
            mark_sessions(a, df, label=(a is aq))
        fmt_time(asun)
        fig.text(0.01, -0.01, "Rows with all-zero quaternion / sun vector (no EKF data yet) are "
                 "left out. Assumes q0 is the scalar part (AdcsManager quatScalar).",
                 fontsize=8, color=MUTED, ha="left")
        fig.tight_layout()
        save(fig, out, "07_attitude.png")
    else:
        print("no ADCS quaternion / sun vector data in this file, skipping 07_attitude.png")

    # ---- 8. GPS ----------------------------------------------------------
    fix = raw.lat_deg.notna()
    if fix.any():
        fig = plt.figure(figsize=(11, 8.5))
        fig.suptitle("GPS", x=0.01, ha="left", fontsize=14, fontweight="semibold", color=INK)
        gs = fig.add_gridspec(3, 2, width_ratios=[1, 1.6])
        amap = fig.add_subplot(gs[:, 0])
        aalt = fig.add_subplot(gs[0, 1])
        aspd = fig.add_subplot(gs[1, 1], sharex=aalt)
        asat = fig.add_subplot(gs[2, 1], sharex=aalt)
        g = raw[fix]
        mins = (g.t - g.t.iloc[0]).dt.total_seconds() / 60
        sc = amap.scatter(g.east_m, g.north_m, c=mins, cmap="viridis", s=6, lw=0)
        amap.plot(g.east_m.iloc[0], g.north_m.iloc[0], "o", mfc="none", mec=INK, ms=9)
        amap.annotate("first fix", (g.east_m.iloc[0], g.north_m.iloc[0]), xytext=(8, 4),
                      textcoords="offset points", fontsize=8, color=INK2)
        amap.set_aspect("equal", adjustable="datalim")
        amap.set_title("Ground track")
        amap.set_xlabel("East (m)"); amap.set_ylabel("North (m)")
        cb = fig.colorbar(sc, ax=amap, orientation="horizontal", pad=0.1, shrink=0.9)
        cb.set_label("minutes since first fix", color=INK2, fontsize=9)
        cb.outline.set_visible(False)
        aalt.plot(df.t, df.alt_m, color=C[0])
        aalt.set_title("Altitude (MSL)"); aalt.set_ylabel("m")
        aspd.plot(df.t, df.speed_mps, color=C[1])
        aspd.set_title("Ground speed"); aspd.set_ylabel("m/s")
        asat.step(df.t, df.num_satellites, color=C[2], where="post")
        asat.set_title("Satellites in use"); asat.set_ylabel("count")
        asat.set_ylim(bottom=0)
        pad = max((g.t.iloc[-1] - g.t.iloc[0]) * 0.03, pd.Timedelta(seconds=30))
        aalt.set_xlim(g.t.iloc[0] - pad, g.t.iloc[-1] + pad)  # zoom to the fix window
        for a in (aalt, aspd, asat):
            mark_sessions(a, df, label=(a is aalt))
        for a in (aalt, aspd):
            a.tick_params(labelbottom=False)
        fmt_time(asat)
        fig.text(0.01, -0.01,
                 f"{fix.sum()} of {len(raw)} rows have a fix "
                 f"(first {g.lat_deg.iloc[0]:.6f}, {g.lon_deg.iloc[0]:.6f}). "
                 f"Rows with no fix (lat = lon = 0, or < {GPS_MIN_SATS} satellites) are left out "
                 "of position, altitude and speed. Track is local east/north from the first fix.",
fontsize=8, color=MUTED, ha="left")
        fig.tight_layout()
        save(fig, out, "08_gps.png")
    else:
        print("no GPS fix in this file, skipping 08_gps.png")

    print(sess.to_string())
    print("always-zero:", dead)
    if missing:
        print("not in this CSV:", missing)


if __name__ == "__main__":
    main()
