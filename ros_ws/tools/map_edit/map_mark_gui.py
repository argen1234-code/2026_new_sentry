#!/usr/bin/env python3
"""Click 4+ corners on the 2D map; saves polygon in map coordinates."""
import argparse
import os
import tkinter as tk
from tkinter import messagebox

import numpy as np
import yaml
from PIL import Image, ImageTk


class Marker:
    def __init__(self, root, pgm, yaml_path, scale, out_path):
        self.root = root
        self.out_path = out_path
        self.meta = yaml.safe_load(open(yaml_path))
        self.res = float(self.meta['resolution'])
        self.ox = float(self.meta['origin'][0]); self.oy = float(self.meta['origin'][1])
        img = np.array(Image.open(pgm).convert('L'))
        self.H, self.W = img.shape
        rgb = np.full((self.H, self.W, 3), 128, dtype=np.uint8)
        rgb[img == 254] = 255; rgb[img == 0] = 0; rgb[img == 205] = 128
        self.scale = scale
        if self.scale <= 0:
            sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
            self.scale = max(1, min(int((sh - 170) / self.H), int((sw - 80) / self.W)))
        root.title('Tunnel Trigger Marker - click corners on 2D map')
        root.geometry(f'{self.W * self.scale + 20}x{self.H * self.scale + 80}')
        bar = tk.Frame(root); bar.pack(side=tk.TOP, fill=tk.X)
        tk.Button(bar, text='Undo point', command=self.undo).pack(side=tk.LEFT, padx=4)
        tk.Button(bar, text='Clear', command=self.clear).pack(side=tk.LEFT, padx=4)
        tk.Button(bar, text='Save polygon', command=self.save).pack(side=tk.LEFT, padx=4)
        tk.Button(bar, text='Zoom -', command=lambda: self.set_scale(self.scale - 1)).pack(side=tk.LEFT, padx=3)
        tk.Button(bar, text='Zoom +', command=lambda: self.set_scale(self.scale + 1)).pack(side=tk.LEFT, padx=3)
        tk.Label(bar, text=f'out={out_path}').pack(side=tk.LEFT, padx=8)
        self.canvas = tk.Canvas(root, width=self.W * self.scale, height=self.H * self.scale,
                                highlightthickness=1, highlightbackground='#444')
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.status = tk.Label(root, text='点击 2D 地图添加多边形角点（按顺序点击）', anchor='w')
        self.status.pack(side=tk.BOTTOM, fill=tk.X)
        self.points = []
        self.render()
        self.canvas.bind('<Button-1>', self.on_click)
        self.canvas.bind('<Motion>', self.on_move)
        root.bind('<Control-z>', lambda e: self.undo())
        root.bind('<Escape>', lambda e: root.destroy())

    def set_scale(self, s):
        self.scale = max(1, min(10, int(s)))
        self.canvas.config(width=self.W * self.scale, height=self.H * self.scale)
        self.root.geometry(f'{self.W * self.scale + 20}x{self.H * self.scale + 80}')
        self.render()

    def render(self):
        pil = Image.fromarray(self._rgb(), 'RGB').resize((self.W * self.scale, self.H * self.scale), Image.NEAREST)
        self.photo = ImageTk.PhotoImage(pil)
        self.canvas.delete('all')
        self.canvas.create_image(0, 0, anchor='nw', image=self.photo)
        pts = [(self.to_canvas(x, y)) for x, y in self.points]
        if len(pts) >= 2:
            self.canvas.create_line([c for p in pts for c in p], fill='#00ffff', width=2)
        if len(pts) >= 3:
            self.canvas.create_line(pts[-1][0], pts[-1][1], pts[0][0], pts[0][1], fill='#00ffff', width=2, dash=(4, 3))
        for i, (cx, cy) in enumerate(pts):
            self.canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, outline='#ff2020', width=2)
            self.canvas.create_text(cx + 8, cy - 8, text=str(i + 1), fill='#ffff00')

    def _rgb(self):
        img = np.array(Image.open(self.pgm_path).convert('L'))
        rgb = np.full((self.H, self.W, 3), 128, dtype=np.uint8)
        rgb[img == 254] = 255; rgb[img == 0] = 0; rgb[img == 205] = 128
        return rgb

    def to_canvas(self, x, y):
        c = (x - self.ox) / self.res * self.scale
        r = (self.oy + self.H * self.res - y) / self.res * self.scale
        return c, r

    def to_world(self, event):
        x = self.ox + (event.x / self.scale) * self.res
        y = self.oy + self.H * self.res - (event.y / self.scale) * self.res
        return x, y

    def on_click(self, event):
        x, y = self.to_world(event)
        self.points.append((round(x, 4), round(y, 4)))
        self.render()
        self.update_status(event)

    def on_move(self, event):
        self.update_status(event)

    def update_status(self, event):
        x, y = self.to_world(event)
        txt = f'cursor=({x:+.2f},{y:+.2f})  points={len(self.points)}  polygon={self.points}'
        self.status.config(text=txt)

    def undo(self):
        if self.points:
            self.points.pop(); self.render()

    def clear(self):
        self.points.clear(); self.render()

    def save(self):
        if len(self.points) < 3:
            messagebox.showwarning('Save', '至少需要 3 个点')
            return
        data = {'map_name': 'map_test_scene', 'polygon': self.points}
        with open(self.out_path, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False)
        messagebox.showinfo('Saved', f'{self.out_path}\n{self.points}')


class Marker2(Marker):
    def __init__(self, root, pgm, yaml_path, scale, out_path):
        self.pgm_path = pgm
        super().__init__(root, pgm, yaml_path, scale, out_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pgm', default='map_test_scene_edit.pgm')
    ap.add_argument('--yaml', default='map_test_scene_edit.yaml')
    ap.add_argument('--scale', type=int, default=0)
    ap.add_argument('--out', default='/tmp/map_test_scene_align_points.yaml')
    args = ap.parse_args()
    root = tk.Tk(); Marker2(root, args.pgm, args.yaml, args.scale, args.out); root.mainloop()


if __name__ == '__main__':
    main()
