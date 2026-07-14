#!/usr/bin/env python3
"""Generate the same display chessboard used by the host calibration wizard."""
import argparse

import cv2

from calibration_core import render_checkerboard


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate an OpenCV calibration checkerboard PNG")
    parser.add_argument("--cols", type=int, default=9, help="number of inner corners horizontally")
    parser.add_argument("--rows", type=int, default=6, help="number of inner corners vertically")
    parser.add_argument("--output", default="checkerboard.png")
    args = parser.parse_args()
    if args.cols < 3 or args.rows < 3:
        parser.error("cols and rows must each be at least 3")
    if not cv2.imwrite(args.output, render_checkerboard(args.cols, args.rows)):
        raise SystemExit("could not write output image")
    print(f"wrote {args.output}; measure the displayed physical cell width with a ruler")


if __name__ == "__main__":
    main()
