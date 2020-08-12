#!/usr/bin/env python3
"""Offline optical dark-mode visualization generator for depth_clustering_ros.

Reads real C++ segmented point clouds, bounding boxes, and range images exported by:
    ./build/depth_clustering_bench --eval-real hdl64e <kitti_dir> --export <kitti_out>
    ./build/depth_clustering_bench --eval-real hdl32e <nusc_dir>  --export <nusc_out> --rotate-nuscenes

Produces publication-grade dark-mode assets in docs/media/:
  - overview.png             (KITTI HDL-64E vs nuScenes HDL-32E dual real-sensor comparison)
  - clustering_demo.gif/mp4  (Real KITTI HDL-64E 10 Hz continuous 3D + BEV clustering)
  - ground_removal_demo.gif  (Real KITTI HDL-64E 10 Hz raw vs ground/obstacle removal)
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import FancyBboxPatch, Polygon
import numpy as np
from PIL import Image

BG_CANVAS = "#0B0D11"
BG_PANEL = "#10141C"
BORDER_SUBTLE = "#1E2633"
TEXT_PRIMARY = "#E6EDF3"
TEXT_SECONDARY = "#8B949E"
ACCENT_CYAN = "#38BDF8"
ACCENT_EMERALD = "#2DD4BF"
ACCENT_CORAL = "#F97316"

GROUND_DIM = np.array([0.21, 0.27, 0.36], dtype=np.float32)
GROUND_HIGHLIGHT = np.array([0.14, 0.80, 0.69], dtype=np.float32)
OBSTACLE_HIGHLIGHT = np.array([0.99, 0.52, 0.16], dtype=np.float32)

CLUSTER_PALETTE = np.array(
    [
        [0.22, 0.74, 0.97], [0.98, 0.62, 0.14], [0.98, 0.44, 0.52], [0.20, 0.83, 0.60],
        [0.65, 0.55, 0.98], [0.98, 0.80, 0.18], [0.64, 0.90, 0.21], [0.96, 0.45, 0.71],
        [0.38, 0.65, 0.98], [0.99, 0.57, 0.24], [0.18, 0.83, 0.75], [0.75, 0.52, 0.99],
    ],
    dtype=np.float32,
)

BOX_EDGES = [
    (0, 1), (1, 2), (2, 3), (3, 0),
    (4, 5), (5, 6), (6, 7), (7, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
]


def style_panel(ax: plt.Axes) -> None:
    ax.set_facecolor(BG_PANEL)
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_edgecolor(BORDER_SUBTLE)
        spine.set_linewidth(1.0)


def add_badge(
    ax: plt.Axes, x: float, y: float, text: str, color: str,
    va: str = "top", fontsize: float = 8.4, mono: bool = False, bold: bool = False,
) -> None:
    ax.text(
        x, y, text, transform=ax.transAxes, color=color, fontsize=fontsize, va=va,
        family="monospace" if mono else "sans-serif",
        fontweight="bold" if bold else "normal",
        bbox=dict(boxstyle="round,pad=0.26", facecolor=BG_CANVAS, edgecolor=BORDER_SUBTLE, alpha=0.88),
    )


def load_frame(data_dir: Path, frame_idx: int) -> tuple[np.ndarray, np.ndarray]:
    raw = np.fromfile(data_dir / f"frame_{frame_idx:03d}.bin", dtype=np.float32).reshape(-1, 4)
    return raw[:, :3], raw[:, 3].astype(np.int32)


def project_perspective(
    pts: np.ndarray, cam_pos: np.ndarray, target: np.ndarray,
    fov_deg: float = 54.0, aspect: float = 16.0 / 9.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    forward = target - cam_pos
    forward = forward / np.linalg.norm(forward)
    right = np.cross(forward, np.array([0.0, 0.0, 1.0], dtype=np.float32))
    right = right / np.linalg.norm(right)
    up = np.cross(right, forward)

    rel = pts - cam_pos
    xc, yc, zc = rel @ right, rel @ up, rel @ forward
    valid = zc > 0.8
    f = 1.0 / math.tan(math.radians(fov_deg) * 0.5)
    u = np.where(valid, (xc * f) / (zc * aspect), 99.0)
    v = np.where(valid, (yc * f) / zc, 99.0)
    mask = valid & (u >= -1.15) & (u <= 1.15) & (v >= -1.15) & (v <= 1.15)
    return u, v, zc, mask


def box_corners(box: list[float]) -> np.ndarray:
    _, x0, y0, z0, x1, y1, z1, _ = box
    return np.array(
        [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
         [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
        dtype=np.float32,
    )


def is_object_bbox(box: list[float], min_pts: int = 35) -> bool:
    """Filter discrete vehicle/pedestrian/roadside object boxes (exclude long building walls)."""
    _, x0, y0, z0, x1, y1, z1, n_pts = box
    sx, sy, sz = x1 - x0, y1 - y0, z1 - z0
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    if n_pts < min_pts:
        return False
    if max(sx, sy) > 7.2 or sz < 0.45 or sz > 3.8:
        return False
    if math.hypot(cx, cy) > 36.0:
        return False
    return True


def build_stable_color_maps(frames_meta: list[dict]) -> list[dict[int, int]]:
    """Assign temporally stable palette slots across frames via nearest centroid."""
    prev_tracks: list[tuple[np.ndarray, int]] = []
    next_slot = 0
    color_maps: list[dict[int, int]] = []

    for fmeta in frames_meta:
        cur_map: dict[int, int] = {}
        new_tracks: list[tuple[np.ndarray, int]] = []
        used_prev: set[int] = set()
        for box in fmeta["boxes"]:
            cid = int(box[0])
            center = np.array([0.5 * (box[1] + box[4]), 0.5 * (box[2] + box[5])], dtype=np.float32)
            best_j, best_dist = -1, 1.8
            for j, (pc, _) in enumerate(prev_tracks):
                if j in used_prev:
                    continue
                d = float(np.linalg.norm(center - pc))
                if d < best_dist:
                    best_j, best_dist = j, d
            if best_j >= 0:
                used_prev.add(best_j)
                slot = prev_tracks[best_j][1]
            else:
                slot = next_slot % len(CLUSTER_PALETTE)
                next_slot += 1
            cur_map[cid] = slot
            new_tracks.append((center, slot))
        prev_tracks = new_tracks
        color_maps.append(cur_map)
    return color_maps


def draw_perspective_scene(
    ax: plt.Axes, xyz: np.ndarray, labels: np.ndarray, boxes: list[list[float]],
    color_map: dict[int, int], mode: str, cam_pos: np.ndarray, target: np.ndarray,
    aspect: float, point_scale: float = 1.0, bbox_min_pts: int = 35, max_radius: float = 48.0,
) -> None:
    style_panel(ax)
    r_xy = np.hypot(xyz[:, 0], xyz[:, 1])
    u, v, depth, mask = project_perspective(xyz, cam_pos, target, fov_deg=54.0, aspect=aspect)
    if mode == "raw":
        keep = mask & (r_xy >= 2.2) & (r_xy <= max_radius) & (xyz[:, 2] >= -3.5) & (xyz[:, 2] <= 5.5)
    else:
        keep = mask & (r_xy >= 2.2) & (r_xy <= max_radius) & (labels >= 0)

    u_k, v_k, d_k, z_k, l_k = u[keep], v[keep], depth[keep], xyz[keep, 2], labels[keep]
    order = np.argsort(-d_k)
    u_k, v_k, d_k, z_k, l_k = u_k[order], v_k[order], d_k[order], z_k[order], l_k[order]

    fade = np.clip(1.15 - d_k / (max_radius * 1.15), 0.26, 1.0)[:, None]
    sizes = np.clip((16.0 / np.maximum(d_k, 3.0)) ** 1.1, 0.5, 3.2) * point_scale

    if mode == "raw":
        t = np.clip((z_k + 2.1) / 4.2, 0.0, 1.0)
        c0 = np.array([0.16, 0.34, 0.64], dtype=np.float32)
        c1 = np.array([0.22, 0.78, 0.94], dtype=np.float32)
        c2 = np.array([0.94, 0.97, 1.00], dtype=np.float32)
        rgb = np.where(
            t[:, None] < 0.55,
            c0 + (c1 - c0) * (t[:, None] / 0.55),
            c1 + (c2 - c1) * ((t[:, None] - 0.55) / 0.45),
        )
        alphas = np.full(len(u_k), 0.85, dtype=np.float32)
    elif mode == "ground":
        rgb = np.where(l_k[:, None] == 0, GROUND_HIGHLIGHT, OBSTACLE_HIGHLIGHT)
        alphas = np.where(l_k == 0, 0.62, 0.94).astype(np.float32)
    else:
        rgb = np.repeat(GROUND_DIM[None, :], len(u_k), axis=0)
        alphas = np.full(len(u_k), 0.36, dtype=np.float32)
        for cid, slot in color_map.items():
            m = l_k == cid
            if np.any(m):
                rgb[m] = CLUSTER_PALETTE[slot]
                alphas[m] = 0.94

    rgba = np.concatenate([np.clip(rgb * fade, 0.0, 1.0), alphas[:, None]], axis=1)
    ax.scatter(u_k, v_k, s=sizes, c=rgba, linewidths=0, edgecolors="none", rasterized=True)

    ego = np.array(
        [[-1.9, -0.85, -1.65], [2.1, -0.85, -1.65], [2.1, 0.85, -1.65], [-1.9, 0.85, -1.65]],
        dtype=np.float32,
    )
    eu, ev, _, em = project_perspective(ego, cam_pos, target, fov_deg=54.0, aspect=aspect)
    if np.all(em):
        ax.add_patch(Polygon(
            np.column_stack([eu, ev]), closed=True, facecolor="#1E293B",
            edgecolor=ACCENT_CYAN, linewidth=1.2, alpha=0.88, zorder=5,
        ))

    if mode == "clustering":
        segments, seg_colors = [], []
        for box in boxes:
            if not is_object_bbox(box, min_pts=bbox_min_pts):
                continue
            slot = color_map.get(int(box[0]), 0)
            bu, bv, _, bm = project_perspective(box_corners(box), cam_pos, target, fov_deg=54.0, aspect=aspect)
            if np.sum(bm) < 4:
                continue
            col = CLUSTER_PALETTE[slot]
            for i0, i1 in BOX_EDGES:
                if bm[i0] and bm[i1]:
                    segments.append([(bu[i0], bv[i0]), (bu[i1], bv[i1])])
                    seg_colors.append((*col, 0.88))
        if segments:
            ax.add_collection(LineCollection(segments, colors=seg_colors, linewidths=1.15, zorder=6))

    ax.set_xlim(-1.0, 1.0)
    ax.set_ylim(-1.0, 1.0)


def draw_bev_panel(
    ax: plt.Axes, xyz: np.ndarray, labels: np.ndarray,
    boxes: list[list[float]], color_map: dict[int, int], bbox_min_pts: int = 35,
) -> None:
    style_panel(ax)
    theta = np.linspace(0.0, 2.0 * np.pi, 180)
    for radius in (10.0, 20.0, 30.0):
        ax.plot(radius * np.sin(theta), radius * np.cos(theta),
                color="#1B2332", linewidth=0.8, linestyle="--", zorder=1)
        ax.text(0.6, radius - 1.3, f"{int(radius)}m",
                color="#4B5563", fontsize=7.5, family="monospace", zorder=2)

    keep = (xyz[:, 0] >= -26.0) & (xyz[:, 0] <= 38.0) & (np.abs(xyz[:, 1]) <= 22.0) & (labels >= 0)
    bx, by, bl = -xyz[keep, 1], xyz[keep, 0], labels[keep]

    rgb = np.repeat(GROUND_DIM[None, :], len(bx), axis=0)
    alphas = np.full(len(bx), 0.34, dtype=np.float32)
    sizes = np.full(len(bx), 0.7, dtype=np.float32)
    for cid, slot in color_map.items():
        m = bl == cid
        if np.any(m):
            rgb[m] = CLUSTER_PALETTE[slot]
            alphas[m] = 0.94
            sizes[m] = 1.45

    rgba = np.concatenate([rgb, alphas[:, None]], axis=1)
    ax.scatter(bx, by, s=sizes, c=rgba, linewidths=0, edgecolors="none", rasterized=True, zorder=3)

    for box in boxes:
        if not is_object_bbox(box, min_pts=bbox_min_pts):
            continue
        slot = color_map.get(int(box[0]), 0)
        _, x0, y0, _, x1, y1, _, _ = box
        ax.add_patch(FancyBboxPatch(
            (-y1, x0), y1 - y0, x1 - x0, boxstyle="round,pad=0.05,rounding_size=0.14",
            facecolor="none", edgecolor=tuple(CLUSTER_PALETTE[slot]), linewidth=1.2, alpha=0.92, zorder=5,
        ))

    ax.add_patch(Polygon(
        [[-0.9, -1.8], [0.9, -1.8], [0.9, 1.4], [0.0, 2.3], [-0.9, 1.4]],
        closed=True, facecolor="#1E293B", edgecolor=ACCENT_CYAN, linewidth=1.3, zorder=6,
    ))
    ax.set_xlim(-21.0, 21.0)
    ax.set_ylim(-24.0, 36.0)
    ax.set_aspect("equal", adjustable="box")


def render_range_label_strip(
    ax: plt.Axes, label_img: np.ndarray, color_map: dict[int, int], caption: str
) -> None:
    l_disp = np.flipud(label_img)
    rows, cols = l_disp.shape
    l_rgb = np.full((rows, cols, 3), np.array([0.04, 0.05, 0.07], dtype=np.float32))
    l_rgb[l_disp == 0] = np.array([0.10, 0.48, 0.44], dtype=np.float32)
    for cid, slot in color_map.items():
        m = l_disp == cid
        if np.any(m):
            l_rgb[m] = CLUSTER_PALETTE[slot]
    ax.imshow(l_rgb, aspect="auto", interpolation="nearest")
    style_panel(ax)
    add_badge(ax, 0.008, 0.86, caption, TEXT_PRIMARY, va="top", fontsize=8.0, mono=True)


def render_dual_sensor_overview(
    kitti_dir: Path, nusc_dir: Path, out_dir: Path,
    kitti_meta: dict, nusc_meta: dict,
    kitti_cmaps: list[dict[int, int]], nusc_cmaps: list[dict[int, int]],
) -> None:
    fig = plt.figure(figsize=(16.0, 10.6), dpi=150, facecolor=BG_CANVAS)
    fig.text(
        0.024, 0.972,
        "depth_clustering_ros  ·  Real Multi-Sensor LiDAR Segmentation (Pure C++17 Core)",
        color=TEXT_PRIMARY, fontsize=14.6, fontweight="bold", va="top",
    )
    fig.text(
        0.024, 0.941,
        "Zero PCL / OpenCV / Eigen  ·  Precomputed LUT Projection  ·  Pitch-Angle + 5-pt Savitzky-Golay BFS  ·  Angle-Criterion 8-Conn Clustering",
        color=ACCENT_CYAN, fontsize=9.4, family="monospace", va="top",
    )

    sensors = [
        dict(
            label="SENSOR A · KITTI (2012)  ·  Velodyne HDL-64E (64×1800)",
            data_dir=kitti_dir, meta=kitti_meta, cmap=kitti_cmaps[0],
            y_row=0.565, y_strip=0.478, h_row=0.315, h_strip=0.074,
            cam=np.array([-16.5, -7.8, 12.8], dtype=np.float32),
            tgt=np.array([6.5, 0.5, -1.6], dtype=np.float32),
            bbox_min_pts=40, pt_scale=1.05,
        ),
        dict(
            label="SENSOR B · nuScenes (2019)  ·  Velodyne HDL-32E (32×1080)",
            data_dir=nusc_dir, meta=nusc_meta, cmap=nusc_cmaps[0],
            y_row=0.115, y_strip=0.028, h_row=0.315, h_strip=0.074,
            cam=np.array([-17.5, -6.5, 13.5], dtype=np.float32),
            tgt=np.array([8.0, 0.0, -1.5], dtype=np.float32),
            bbox_min_pts=20, pt_scale=1.35,
        ),
    ]

    for s in sensors:
        xyz, labels = load_frame(s["data_dir"], 0)
        fm = s["meta"]["frames"][0]
        rows, cols = int(s["meta"]["rows"]), int(s["meta"]["cols"])
        med_tot = float(s["meta"]["median_total_ms"])
        med_proj = float(s["meta"]["median_proj_ms"])
        med_gnd = float(s["meta"]["median_ground_ms"])
        med_cls = float(s["meta"]["median_clustering_ms"])
        ws_mb = float(s["meta"]["workspace_kb"]) / 1024.0
        fps = 1000.0 / max(med_tot, 1e-4)

        header_y = s["y_row"] + s["h_row"] + 0.024
        fig.text(0.024, header_y, s["label"], color=TEXT_PRIMARY, fontsize=10.5, fontweight="bold", va="top")
        fig.text(
            0.976, header_y,
            f"{fm['num_points']:,} pts  ·  Median {med_tot:.2f} ms ({fps:.0f} FPS)  ·  Workspace {ws_mb:.2f} MB",
            color=ACCENT_EMERALD, fontsize=9.0, family="monospace", va="top", ha="right",
        )

        panels = [
            ("raw", "01 / RAW REAL SCAN", f"Proj: {med_proj:.2f} ms", TEXT_PRIMARY),
            ("ground", "02 / GROUND REMOVAL", f"Ground: {fm['ground_points']:,} pts · {med_gnd:.2f} ms", ACCENT_EMERALD),
            ("clustering", "03 / 3D INSTANCE CLUSTERING", f"Clusters: {fm['num_clusters']} · {med_cls:.2f} ms", ACCENT_CORAL),
        ]
        pw = 0.308
        for idx, (mode, title, badge, bcol) in enumerate(panels):
            ax = fig.add_axes([0.024 + idx * 0.322, s["y_row"], pw, s["h_row"]])
            draw_perspective_scene(
                ax, xyz, labels, fm["boxes"], s["cmap"], mode, s["cam"], s["tgt"],
                aspect=(pw * 16.0) / (s["h_row"] * 10.6),
                point_scale=s["pt_scale"], bbox_min_pts=s["bbox_min_pts"],
            )
            add_badge(ax, 0.028, 0.955, title, TEXT_PRIMARY, va="top", fontsize=8.6, bold=True)
            add_badge(ax, 0.028, 0.045, badge, bcol, va="bottom", fontsize=8.1, mono=True)

        limg = np.fromfile(s["data_dir"] / "label_image_000.bin", dtype=np.int32).reshape(rows, cols)
        ax_strip = fig.add_axes([0.024, s["y_strip"], 0.952, s["h_strip"]])
        render_range_label_strip(
            ax_strip, limg, s["cmap"],
            f"O(R·C) SPHERICAL RANGE-IMAGE MASK  ({rows} × {cols}  ·  Teal = Ground  ·  Vivid = Clustered Objects)",
        )

    out_path = out_dir / "overview.png"
    fig.savefig(out_path, dpi=150, facecolor=BG_CANVAS)
    plt.close(fig)
    print(f"[OK] Saved {out_path} ({out_path.stat().st_size / 1024:.0f} KB)")


def save_gif_and_mp4(
    frame_paths: list[Path], gif_path: Path, fps_gif: int = 8,
    mp4_path: Path | None = None, fps_mp4: int = 10, gif_max_width: int = 860,
) -> None:
    pattern = str(frame_paths[0].parent / "f_%03d.png")
    if shutil.which("ffmpeg"):
        palette = frame_paths[0].parent / "palette.png"
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps_gif), "-i", pattern,
             "-vf", f"fps={fps_gif},scale={gif_max_width}:-1:flags=lanczos,palettegen=max_colors=128:stats_mode=diff",
             str(palette)],
            check=True,
        )
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps_gif), "-i", pattern,
             "-i", str(palette), "-lavfi",
             f"fps={fps_gif},scale={gif_max_width}:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=none:diff_mode=rectangle",
             str(gif_path)],
            check=True,
        )
    else:
        pil_frames = []
        for p in frame_paths:
            im = Image.open(p).convert("RGB")
            if im.width > gif_max_width:
                im = im.resize((gif_max_width, int(round(im.height * gif_max_width / im.width))), Image.Resampling.LANCZOS)
            pil_frames.append(im.quantize(colors=128, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE))
        pil_frames[0].save(gif_path, save_all=True, append_images=pil_frames[1:],
                           duration=int(round(1000 / fps_gif)), loop=0, optimize=True)
    print(f"[OK] Saved {gif_path} ({gif_path.stat().st_size / (1024 * 1024):.2f} MB)")

    if mp4_path is not None and shutil.which("ffmpeg"):
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps_mp4), "-i", pattern,
             "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", "-c:v", "libx264", "-pix_fmt", "yuv420p",
             "-crf", "19", "-movflags", "+faststart", str(mp4_path)],
            check=True,
        )
        print(f"[OK] Saved {mp4_path} ({mp4_path.stat().st_size / (1024 * 1024):.2f} MB)")


def render_clustering_demo(
    data_dir: Path, out_dir: Path, meta: dict, color_maps: list[dict[int, int]]
) -> None:
    num_frames = int(meta["num_frames"])
    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir, frame_paths = Path(tmp), []
        for f in range(num_frames):
            xyz, labels = load_frame(data_dir, f)
            fm, cmap = meta["frames"][f], color_maps[f]
            cam_pos = np.array([-16.8, -7.2, 12.6], dtype=np.float32)
            target = np.array([7.0, 0.4, -1.6], dtype=np.float32)

            fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor=BG_CANVAS)
            fig.text(0.025, 0.96, "depth_clustering_ros  ·  Real KITTI Velodyne HDL-64E 3D Clustering",
                     color=TEXT_PRIMARY, fontsize=12.2, fontweight="bold", va="top")
            fps = 1000.0 / max(fm["total_ms"], 1e-4)
            fig.text(
                0.025, 0.916,
                f"KITTI Frame {f + 1:02d}/{num_frames:02d} (10 Hz)  ·  {fm['num_points']:,} pts  ·  "
                f"Proj {fm['projection_ms']:.2f}ms | Ground {fm['ground_ms']:.2f}ms | "
                f"Clust {fm['clustering_ms']:.2f}ms  ·  Total {fm['total_ms']:.2f}ms ({fps:.0f} FPS)",
                color=ACCENT_CYAN, fontsize=8.6, family="monospace", va="top",
            )
            ax_3d = fig.add_axes([0.025, 0.045, 0.60, 0.83])
            draw_perspective_scene(
                ax_3d, xyz, labels, fm["boxes"], cmap, "clustering",
                cam_pos, target, aspect=(0.60 * 12.8) / (0.83 * 7.2), point_scale=1.05, bbox_min_pts=40,
            )
            add_badge(ax_3d, 0.025, 0.965, "3D PERSPECTIVE · REAL KITTI CLUSTERS + BBOXES", TEXT_PRIMARY, bold=True)

            ax_bev = fig.add_axes([0.645, 0.045, 0.33, 0.83])
            draw_bev_panel(ax_bev, xyz, labels, fm["boxes"], cmap, bbox_min_pts=40)
            add_badge(ax_bev, 0.04, 0.965, f"BEV RADAR · {fm['num_clusters']} CLUSTERS", ACCENT_CORAL, bold=True)

            fp = tmp_dir / f"f_{f:03d}.png"
            fig.savefig(fp, dpi=100, facecolor=BG_CANVAS)
            plt.close(fig)
            frame_paths.append(fp)

        save_gif_and_mp4(frame_paths, out_dir / "clustering_demo.gif", fps_gif=8,
                         mp4_path=out_dir / "clustering_demo.mp4", fps_mp4=10, gif_max_width=860)


def render_ground_demo(
    data_dir: Path, out_dir: Path, meta: dict, color_maps: list[dict[int, int]]
) -> None:
    num_frames = int(meta["num_frames"])
    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir, frame_paths = Path(tmp), []
        for f in range(num_frames):
            xyz, labels = load_frame(data_dir, f)
            fm, cmap = meta["frames"][f], color_maps[f]
            cam_pos = np.array([-16.8, -7.6, 12.8], dtype=np.float32)
            target = np.array([6.5, 0.4, -1.6], dtype=np.float32)

            fig = plt.figure(figsize=(12.4, 5.8), dpi=96, facecolor=BG_CANVAS)
            fig.text(0.025, 0.955, "depth_clustering_ros  ·  Real KITTI HDL-64E Ground Removal (Pitch-Angle + 5-pt SG BFS)",
                     color=TEXT_PRIMARY, fontsize=11.4, fontweight="bold", va="top")
            fig.text(
                0.025, 0.902,
                f"KITTI Frame {f + 1:02d}/{num_frames:02d} (10 Hz)  ·  "
                f"Ground {fm['ground_points']:,} pts / {fm['num_points']:,} raw pts  ·  Ground Stage {fm['ground_ms']:.2f} ms",
                color=ACCENT_EMERALD, fontsize=8.6, family="monospace", va="top",
            )
            for idx, (mode, title, col) in enumerate([
                ("raw", "RAW REAL KITTI HDL-64E SCAN", TEXT_PRIMARY),
                ("ground", "TEAL = GROUND  ·  ORANGE = OBSTACLES", ACCENT_EMERALD),
            ]):
                ax = fig.add_axes([0.025 + idx * 0.485, 0.05, 0.465, 0.80])
                draw_perspective_scene(
                    ax, xyz, labels, fm["boxes"], cmap, mode,
                    cam_pos, target, aspect=(0.465 * 12.4) / (0.80 * 5.8), point_scale=1.0,
                )
                add_badge(ax, 0.03, 0.955, title, col, bold=True)

            fp = tmp_dir / f"f_{f:03d}.png"
            fig.savefig(fp, dpi=96, facecolor=BG_CANVAS)
            plt.close(fig)
            frame_paths.append(fp)

        save_gif_and_mp4(frame_paths, out_dir / "ground_removal_demo.gif", fps_gif=8, gif_max_width=860)


def main() -> None:
    parser = argparse.ArgumentParser(description="Render optical dark-mode demos from real C++ outputs.")
    parser.add_argument("--kitti-dir", type=Path, required=True, help="Exported KITTI HDL-64E dir")
    parser.add_argument("--nuscenes-dir", type=Path, required=True, help="Exported nuScenes HDL-32E dir")
    parser.add_argument("--out-dir", type=Path, default=Path("docs/media"), help="Output media directory")
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    with open(args.kitti_dir / "sequence_meta.json", "r", encoding="utf-8") as fh:
        kitti_meta = json.load(fh)
    with open(args.nuscenes_dir / "sequence_meta.json", "r", encoding="utf-8") as fh:
        nusc_meta = json.load(fh)

    kitti_cmaps = build_stable_color_maps(kitti_meta["frames"])
    nusc_cmaps = build_stable_color_maps(nusc_meta["frames"])

    render_dual_sensor_overview(args.kitti_dir, args.nuscenes_dir, args.out_dir,
                                kitti_meta, nusc_meta, kitti_cmaps, nusc_cmaps)
    render_clustering_demo(args.kitti_dir, args.out_dir, kitti_meta, kitti_cmaps)
    render_ground_demo(args.kitti_dir, args.out_dir, kitti_meta, kitti_cmaps)


if __name__ == "__main__":
    main()
