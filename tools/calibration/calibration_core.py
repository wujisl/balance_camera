#!/usr/bin/env python3
"""OpenCV calibration primitives for the ESP32-S3 camera project."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import cv2
import numpy as np


@dataclass
class IntrinsicResult:
    camera_matrix: np.ndarray
    distortion: np.ndarray
    reprojection_error_px: float
    image_size: tuple[int, int]


def render_checkerboard(inner_cols: int, inner_rows: int, cell_px: int = 180) -> np.ndarray:
    """Render an (inner_cols x inner_rows) OpenCV chessboard as a PNG image."""
    cells_x, cells_y = inner_cols + 1, inner_rows + 1
    image = np.full((cells_y * cell_px, cells_x * cell_px), 255, np.uint8)
    for row in range(cells_y):
        for col in range(cells_x):
            if (row + col) % 2 == 0:
                image[row * cell_px:(row + 1) * cell_px,
                      col * cell_px:(col + 1) * cell_px] = 0
    return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)


def find_corners(image: np.ndarray, inner_cols: int, inner_rows: int) -> np.ndarray | None:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    size = (inner_cols, inner_rows)
    found, corners = cv2.findChessboardCornersSB(
        gray, size, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
    if not found:
        found, corners = cv2.findChessboardCorners(
            gray, size, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if found:
            corners = cv2.cornerSubPix(
                gray, corners, (7, 7), (-1, -1),
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001))
    return corners.reshape(-1, 2).astype(np.float32) if found else None


def object_grid(inner_cols: int, inner_rows: int, square_m: float) -> np.ndarray:
    points = np.zeros((inner_cols * inner_rows, 3), np.float32)
    grid = np.mgrid[0:inner_cols, 0:inner_rows].T.reshape(-1, 2)
    points[:, :2] = grid * square_m
    return points


def solve_intrinsics(samples: Iterable[np.ndarray], inner_cols: int, inner_rows: int,
                     square_mm: float) -> IntrinsicResult:
    samples = list(samples)
    if len(samples) < 20:
        raise ValueError("至少需要 20 张有效内参样本")
    if square_mm <= 0:
        raise ValueError("棋盘实际格宽必须大于零")
    image_size = (samples[0].shape[1], samples[0].shape[0])
    object_points, image_points = [], []
    grid = object_grid(inner_cols, inner_rows, square_mm / 1000.0)
    for image in samples:
        if (image.shape[1], image.shape[0]) != image_size:
            raise ValueError("内参样本分辨率必须完全一致")
        corners = find_corners(image, inner_cols, inner_rows)
        if corners is None:
            raise ValueError("有已接受的样本无法再次识别棋盘")
        object_points.append(grid)
        image_points.append(corners)
    _, camera_matrix, distortion, rotations, translations = cv2.calibrateCamera(
        object_points, image_points, image_size, None, None)
    total_sq, count = 0.0, 0
    for obj, observed, rotation, translation in zip(object_points, image_points, rotations, translations):
        projected, _ = cv2.projectPoints(obj, rotation, translation, camera_matrix, distortion)
        delta = observed - projected.reshape(-1, 2)
        total_sq += float(np.sum(delta * delta))
        count += len(observed)
    return IntrinsicResult(camera_matrix, distortion.reshape(-1),
                           float(np.sqrt(total_sq / max(count, 1))), image_size)


def ground_points(inner_cols: int, inner_rows: int, square_mm: float,
                  origin_x_m: float, origin_y_m: float, heading_deg: float) -> np.ndarray:
    local = object_grid(inner_cols, inner_rows, square_mm / 1000.0)[:, :2]
    angle = np.deg2rad(heading_deg)
    rotation = np.array([[np.cos(angle), -np.sin(angle)],
                         [np.sin(angle), np.cos(angle)]], np.float32)
    return local @ rotation.T + np.array([origin_x_m, origin_y_m], np.float32)


def solve_homography(samples: list[dict], intrinsic: IntrinsicResult) -> tuple[np.ndarray, float, float]:
    if len(samples) < 3:
        raise ValueError("至少需要在三个地面位置采集棋盘样本")
    pixels, grounds = [], []
    for item in samples:
        pixels.append(item["corners"])
        grounds.append(ground_points(item["inner_cols"], item["inner_rows"], item["square_mm"],
                                     item["origin_x_m"], item["origin_y_m"], item["heading_deg"]))
    pixels = np.vstack(pixels).reshape(-1, 1, 2)
    grounds = np.vstack(grounds).astype(np.float32)
    undistorted = cv2.undistortPoints(pixels, intrinsic.camera_matrix, intrinsic.distortion,
                                      P=intrinsic.camera_matrix).reshape(-1, 2)
    homography, inliers = cv2.findHomography(undistorted, grounds, cv2.RANSAC, 0.01)
    if homography is None or inliers is None or int(inliers.sum()) < 12:
        raise ValueError("单应矩阵求解失败：有效地面点不足")
    projected = cv2.perspectiveTransform(undistorted.reshape(-1, 1, 2), homography).reshape(-1, 2)
    errors = np.linalg.norm(projected - grounds, axis=1)
    return homography, float(np.mean(errors)), float(np.max(errors))


def save_result(path: Path, intrinsic: IntrinsicResult, homography: np.ndarray,
                homography_mean_m: float, homography_max_m: float,
                wheel_track_m: float = 0.2, max_delta_speed_mps: float = 0.08) -> dict:
    payload = {
        "format_version": 1,
        "image_width": intrinsic.image_size[0], "image_height": intrinsic.image_size[1],
        "camera_matrix": intrinsic.camera_matrix.tolist(), "distortion": intrinsic.distortion.tolist(),
        "reprojection_error_px": intrinsic.reprojection_error_px,
        "ground_homography": homography.tolist(),
        "homography_mean_error_m": homography_mean_m, "homography_max_error_m": homography_max_m,
        "wheel_track_m": wheel_track_m, "max_delta_speed_mps": max_delta_speed_mps,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return payload


def write_cpp_header(path: Path, payload: dict) -> None:
    k = np.asarray(payload["camera_matrix"], dtype=float).reshape(-1)
    d = np.asarray(payload["distortion"], dtype=float).reshape(-1)
    h = np.asarray(payload["ground_homography"], dtype=float).reshape(-1)
    def floats(values): return ", ".join(f"{value:.9g}F" for value in values)
    text = f'''/** Auto-generated by tools/calibration/calibration_core.py. */
#pragma once
#include <stdint.h>
typedef struct {{
    bool valid; uint16_t image_width; uint16_t image_height;
    float camera_matrix[9]; float distortion[5]; float ground_homography[9];
    float wheel_track_m; float max_delta_speed_mps;
}} VisionCalibration;
static constexpr VisionCalibration kVisionCalibration = {{
    true, {payload["image_width"]}, {payload["image_height"]},
    {{{floats(k)}}}, {{{floats(d)}}}, {{{floats(h)}}},
    {payload["wheel_track_m"]:.9g}F, {payload["max_delta_speed_mps"]:.9g}F,
}};
'''
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
