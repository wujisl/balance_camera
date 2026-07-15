#!/usr/bin/env python3
"""OpenCV and persistence helpers for camera calibration and line alignment."""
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


@dataclass
class TrackAlignment:
    image_size: tuple[int, int]
    roi_top: int
    roi_bottom: int
    lookahead_y: int
    x_zero: float
    theta_zero_deg: float
    gain_lateral: float = 1.80
    gain_heading: float = 2.00
    max_delta_speed_mps: float = 0.08


def _write_json(path: Path, payload: dict) -> dict:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    return payload


def save_intrinsic_result(path: Path, result: IntrinsicResult) -> dict:
    return _write_json(path, {
        "format_version": 2, "kind": "intrinsic_only",
        "image_width": result.image_size[0], "image_height": result.image_size[1],
        "camera_matrix": result.camera_matrix.tolist(), "distortion": result.distortion.tolist(),
        "reprojection_error_px": result.reprojection_error_px,
    })


def load_intrinsic_result(path: Path) -> IntrinsicResult:
    payload = json.loads(path.read_text(encoding="utf-8"))
    return IntrinsicResult(
        np.asarray(payload["camera_matrix"], dtype=np.float64),
        np.asarray(payload["distortion"], dtype=np.float64).reshape(-1),
        float(payload["reprojection_error_px"]),
        (int(payload["image_width"]), int(payload["image_height"])),
    )


def save_track_alignment(path: Path, result: TrackAlignment) -> dict:
    return _write_json(path, {
        "format_version": 2, "kind": "manual_track_alignment",
        "image_width": result.image_size[0], "image_height": result.image_size[1],
        "roi_top": result.roi_top, "roi_bottom": result.roi_bottom,
        "lookahead_y": result.lookahead_y, "x_zero": result.x_zero,
        "theta_zero_deg": result.theta_zero_deg,
        "gain_lateral": result.gain_lateral, "gain_heading": result.gain_heading,
        "max_delta_speed_mps": result.max_delta_speed_mps,
    })


def load_track_alignment(path: Path) -> TrackAlignment:
    payload = json.loads(path.read_text(encoding="utf-8"))
    return TrackAlignment(
        (int(payload["image_width"]), int(payload["image_height"])),
        int(payload["roi_top"]), int(payload["roi_bottom"]), int(payload["lookahead_y"]),
        float(payload["x_zero"]), float(payload["theta_zero_deg"]),
        float(payload.get("gain_lateral", 1.80)), float(payload.get("gain_heading", 2.00)),
        float(payload.get("max_delta_speed_mps", 0.08)),
    )


def render_checkerboard(inner_cols: int, inner_rows: int, cell_px: int = 180) -> np.ndarray:
    """Render a board with six unambiguous manual landmark labels."""
    cells_x, cells_y = inner_cols + 1, inner_rows + 1
    margin = max(64, cell_px // 2)
    board = np.full((cells_y * cell_px, cells_x * cell_px), 255, np.uint8)
    for row in range(cells_y):
        for col in range(cells_x):
            if (row + col) % 2 == 0:
                board[row * cell_px:(row + 1) * cell_px,
                      col * cell_px:(col + 1) * cell_px] = 0
    image = np.full((board.shape[0] + 2 * margin, board.shape[1] + 2 * margin, 3), 255, np.uint8)
    image[margin:margin + board.shape[0], margin:margin + board.shape[1]] = cv2.cvtColor(board, cv2.COLOR_GRAY2BGR)
    # Inner-corner image locations.  A/B/C/D fit H; E/F independently validate it.
    marks = {
        "A": (0, 0), "B": (inner_cols - 1, 0),
        "C": (inner_cols - 1, inner_rows - 1), "D": (0, inner_rows - 1),
        "E": (inner_cols // 2, 0), "F": (inner_cols // 2, inner_rows - 1),
    }
    for label, (col, row) in marks.items():
        x = margin + (col + 1) * cell_px
        y = margin + (row + 1) * cell_px
        cv2.circle(image, (x, y), max(8, cell_px // 16), (0, 0, 220), 3, cv2.LINE_AA)
        cv2.putText(image, label, (x + 10, y - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    max(0.8, cell_px / 130.0), (0, 0, 220), 3, cv2.LINE_AA)
    return image


def find_corners(image: np.ndarray, inner_cols: int, inner_rows: int) -> np.ndarray | None:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    size = (inner_cols, inner_rows)
    found, corners = cv2.findChessboardCornersSB(gray, size, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
    if not found:
        found, corners = cv2.findChessboardCorners(gray, size, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if found:
            corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001))
    if not found:
        return None
    grid = corners.reshape(inner_rows, inner_cols, 2)
    if float(np.mean(grid[0, :, 1])) > float(np.mean(grid[-1, :, 1])):
        grid = grid[::-1, :, :]
    if float(np.mean(grid[:, 0, 0])) > float(np.mean(grid[:, -1, 0])):
        grid = grid[:, ::-1, :]
    return grid.reshape(-1, 2).astype(np.float32)


def object_grid(inner_cols: int, inner_rows: int, square_m: float) -> np.ndarray:
    points = np.zeros((inner_cols * inner_rows, 3), np.float32)
    points[:, :2] = np.mgrid[0:inner_cols, 0:inner_rows].T.reshape(-1, 2) * square_m
    return points


def solve_intrinsics(samples: Iterable[np.ndarray], inner_cols: int, inner_rows: int, square_mm: float) -> IntrinsicResult:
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
            raise ValueError("有已接受样本无法再次识别棋盘")
        object_points.append(grid)
        image_points.append(corners)
    _, k, d, rotations, translations = cv2.calibrateCamera(object_points, image_points, image_size, None, None)
    total_sq, count = 0.0, 0
    for obj, observed, rotation, translation in zip(object_points, image_points, rotations, translations):
        projected, _ = cv2.projectPoints(obj, rotation, translation, k, d)
        delta = observed - projected.reshape(-1, 2)
        total_sq += float(np.sum(delta * delta)); count += len(observed)
    return IntrinsicResult(k, d.reshape(-1), float(np.sqrt(total_sq / max(count, 1))), image_size)


def flat_landmark_ground_points(inner_cols: int, inner_rows: int, square_mm: float,
                                 a_x_m: float, a_y_m: float) -> np.ndarray:
    """Known body-plane coordinates for A/B/C/D/E/F.

    The board's top edge faces vehicle +Y. Its image rows progress toward the
    vehicle, hence one grid row decreases the body Y coordinate.
    """
    step = square_mm / 1000.0
    marks = ((0, 0), (inner_cols - 1, 0), (inner_cols - 1, inner_rows - 1),
             (0, inner_rows - 1), (inner_cols // 2, 0), (inner_cols // 2, inner_rows - 1))
    return np.asarray([(a_x_m + col * step, a_y_m - row * step) for col, row in marks], np.float32)


def solve_manual_flat_plane(fit_pixels: np.ndarray, validation_pixels: np.ndarray,
                            intrinsic: IntrinsicResult, inner_cols: int, inner_rows: int,
                            square_mm: float, a_x_m: float, a_y_m: float) -> tuple[np.ndarray, np.ndarray]:
    if np.asarray(fit_pixels).shape != (4, 2) or np.asarray(validation_pixels).shape != (2, 2):
        raise ValueError("必须提供 A/B/C/D 四个拟合点和 E/F 两个验证点")
    ground = flat_landmark_ground_points(inner_cols, inner_rows, square_mm, a_x_m, a_y_m)
    all_pixels = np.vstack((fit_pixels, validation_pixels)).astype(np.float32).reshape(-1, 1, 2)
    undistorted = cv2.undistortPoints(all_pixels, intrinsic.camera_matrix, intrinsic.distortion,
                                      P=intrinsic.camera_matrix).reshape(-1, 2)
    h = cv2.getPerspectiveTransform(undistorted[:4].astype(np.float32), ground[:4].astype(np.float32))
    projected = cv2.perspectiveTransform(undistorted[4:].reshape(-1, 1, 2), h).reshape(-1, 2)
    return h, np.linalg.norm(projected - ground[4:], axis=1)


def save_flat_validation(path: Path, intrinsic: IntrinsicResult, homography: np.ndarray,
                         errors_m: np.ndarray, inner_cols: int, inner_rows: int,
                         square_mm: float, a_x_m: float, a_y_m: float) -> dict:
    return _write_json(path, {
        "format_version": 2, "kind": "manual_flat_plane_validation",
        "image_width": intrinsic.image_size[0], "image_height": intrinsic.image_size[1],
        "ground_homography": np.asarray(homography).tolist(),
        "validation_errors_m": np.asarray(errors_m).tolist(),
        "mean_error_m": float(np.mean(errors_m)), "max_error_m": float(np.max(errors_m)),
        "inner_cols": inner_cols, "inner_rows": inner_rows, "square_mm": square_mm,
        "a_x_m": a_x_m, "a_y_m": a_y_m,
    })


def write_cpp_header(path: Path, intrinsic: IntrinsicResult, alignment: TrackAlignment) -> None:
    if intrinsic.reprojection_error_px > 1.0:
        raise ValueError("内参重投影误差超过 1 px，拒绝生成固件配置")
    if intrinsic.image_size != alignment.image_size:
        raise ValueError("内参和黑线零点的图像分辨率不一致")
    k = np.asarray(intrinsic.camera_matrix, dtype=float).reshape(-1)
    d = np.asarray(intrinsic.distortion, dtype=float).reshape(-1)
    def float_literal(value: float) -> str:
        """Emit a valid C++ float literal, including integer-valued entries."""
        text = f"{float(value):.9g}"
        if "." not in text and "e" not in text.lower():
            text += ".0"
        return text + "F"

    def floats(values): return ", ".join(float_literal(value) for value in values)
    text = f'''/** Auto-generated by tools/calibration/calibration_core.py. */
#pragma once
#include <stdint.h>
typedef struct {{
    bool intrinsics_valid; bool alignment_valid;
    uint16_t image_width; uint16_t image_height;
    float camera_matrix[9]; float distortion[5];
    uint16_t roi_top; uint16_t roi_bottom; uint16_t lookahead_y;
    float x_zero; float theta_zero_deg;
    float gain_lateral; float gain_heading; float max_delta_speed_mps;
}} VisionCalibration;
static constexpr VisionCalibration kVisionCalibration = {{
    true, true, {intrinsic.image_size[0]}, {intrinsic.image_size[1]},
    {{{floats(k)}}}, {{{floats(d)}}},
    {alignment.roi_top}, {alignment.roi_bottom}, {alignment.lookahead_y},
    {float_literal(alignment.x_zero)}, {float_literal(alignment.theta_zero_deg)},
    {float_literal(alignment.gain_lateral)}, {float_literal(alignment.gain_heading)},
    {float_literal(alignment.max_delta_speed_mps)},
}};
'''
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
