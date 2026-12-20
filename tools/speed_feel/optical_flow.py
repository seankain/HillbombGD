"""Optical flow of rendered frames, as a measure of how much visible motion a view shows.

Computes dense optical flow (Farneback) between consecutive burst_*.png frames
written by render_frames.gd and reports the mean flow magnitude in pixels per
frame over the whole frame and over two regions, excluding the debug HUD
(top-left) and the rider and board (centre column). Flow on a flat colour is
not observable, so untextured surfaces add zero; the last line reports the
share of the bottom third that has visible edges.

Requires opencv-python and numpy.
Usage: python optical_flow.py <render_dir> [<render_dir> ...]
"""
import glob
import os
import sys

import cv2
import numpy as np


def regions(height, width):
    """Masks of the measured regions."""
    measured = np.ones((height, width), bool)
    measured[0:260, 0:420] = False  # debug HUD
    measured[:, int(width * 0.44):int(width * 0.56)] = False  # rider and board
    bottom = np.zeros((height, width), bool)
    bottom[int(height * 2 / 3):, :] = True
    sides = np.zeros((height, width), bool)
    sides[:, :int(width * 0.25)] = True
    sides[:, int(width * 0.75):] = True
    return {
        "all": measured,
        "bottom_third": bottom & measured,
        "outer_quarters": sides & measured,
    }


def measure(directory):
    files = sorted(glob.glob(os.path.join(directory, "burst_*.png")))
    frames = [cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2GRAY) for f in files]
    height, width = frames[0].shape
    masks = regions(height, width)
    flow_by_region = {name: [] for name in masks}
    edge_share = []
    for first, second in zip(frames, frames[1:]):
        flow = cv2.calcOpticalFlowFarneback(first, second, None, 0.5, 4, 21, 5, 7, 1.5, 0)
        magnitude = np.linalg.norm(flow, axis=2)
        gradient = np.hypot(cv2.Sobel(first, cv2.CV_32F, 1, 0), cv2.Sobel(first, cv2.CV_32F, 0, 1))
        edges = gradient > 20
        for name, mask in masks.items():
            flow_by_region[name].append(float(magnitude[mask].mean()))
        edge_share.append(float(edges[masks["bottom_third"]].mean()))

    print(directory)
    for name, values in flow_by_region.items():
        print(f"  mean flow {name:15s}: {np.mean(values):6.2f} px/frame")
    print(f"  bottom third with visible edges: {np.mean(edge_share) * 100:5.1f} %")


if __name__ == "__main__":
    for path in sys.argv[1:]:
        measure(path)
