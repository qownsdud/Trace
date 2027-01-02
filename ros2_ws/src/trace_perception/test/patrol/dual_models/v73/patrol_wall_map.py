from pathlib import Path

import numpy as np
import yaml
from PIL import Image


class WallMap:
    def __init__(self, yaml_path):
        path = Path(yaml_path)
        cfg = yaml.safe_load(path.read_text())

        with Image.open(path.parent / cfg["image"]) as img:
            image = np.array(img.convert("L"))

        self.res = float(cfg["resolution"])
        self.ox, self.oy, yaw = cfg["origin"]
        self.c, self.s = np.cos(yaw), np.sin(yaw)

        p = image.astype(np.float32) / 255
        if not cfg.get("negate", 0):
            p = 1 - p

        self.wall = p > cfg["occupied_thresh"]

    def overlap(self, depth, mask, K, T):
        y, x = np.where(mask)
        d = depth[y, x]
        valid = np.isfinite(d) & (d >= 0.2) & (d <= 4.0)
        x, y, d = x[valid], y[valid], d[valid]

        if len(d) < 10:
            return 0.0

        i = np.linspace(
            0, len(d)-1, min(512, len(d)), dtype=int
        )
        d, x, y = d[i], x[i], y[i]

        xyz = np.vstack((
            (x-K[0, 2])*d/K[0, 0],
            (y-K[1, 2])*d/K[1, 1],
            d
        ))

        mx, my = T[:2, :3] @ xyz + T[:2, 3:4]
        dx, dy = mx-self.ox, my-self.oy

        col = np.floor(
            (self.c*dx + self.s*dy)/self.res
        ).astype(int)

        row = self.wall.shape[0]-1-np.floor(
            (-self.s*dx + self.c*dy)/self.res
        ).astype(int)

        h, w = self.wall.shape
        inside = (row >= 0) & (row < h) & (col >= 0) & (col < w)

        return np.count_nonzero(
            self.wall[row[inside], col[inside]]
        ) / len(d)
