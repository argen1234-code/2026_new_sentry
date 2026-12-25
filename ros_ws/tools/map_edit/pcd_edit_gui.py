#!/usr/bin/env python3
"""Simple manual ROI-delete editor for a prior PCD (binary_compressed or ASCII).

Shows top-down height-colored view; drag rectangle + z range -> Delete selected.
Save writes back to pcd path as binary_compressed.
"""
import argparse
import os
import subprocess
import tempfile
import tkinter as tk
from tkinter import messagebox

import numpy as np
import yaml
from matplotlib import cm
from PIL import Image, ImageTk

FIELDS = ['x', 'y', 'z', 'intensity', 'normal_x', 'normal_y', 'normal_z', 'curvature']


def pcl_env():
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = '/usr/lib/x86_64-linux-gnu:' + env.get('LD_LIBRARY_PATH', '')
    return env


class PcdEditor:
    def __init__(self, root, pcd_path, xmin, xmax, ymin, ymax, scale):
        self.root = root
        self.pcd_path = os.path.abspath(pcd_path)
        self.xmin, self.xmax = xmin, xmax
        self.ymin, self.ymax = ymin, ymax
        self.res = 0.05
        self.scale = scale
        self.W = int(round((xmax - xmin) / self.res))
        self.H = int(round((ymax - ymin) / self.res))
        self.undo = []
        self.data = None
        self.rect = None
        self.drag_start = None
        self.box_item = None
        self.photo = None
        self.tmp_ascii = os.path.join(tempfile.gettempdir(), f'pcd_edit_gui_{os.getpid()}.pcd')

        root.title('3D PCD Editor - ' + os.path.basename(pcd_path))
        root.geometry(f'{self.W * scale + 20}x{self.H * scale + 95}')
        bar = tk.Frame(root); bar.pack(side=tk.TOP, fill=tk.X)
        tk.Label(bar, text='Z min:').pack(side=tk.LEFT)
        self.zmin_var = tk.StringVar(value='-0.05')
        tk.Entry(bar, textvariable=self.zmin_var, width=7).pack(side=tk.LEFT)
        tk.Label(bar, text=' Z max:').pack(side=tk.LEFT)
        self.zmax_var = tk.StringVar(value='99')
        tk.Entry(bar, textvariable=self.zmax_var, width=7).pack(side=tk.LEFT)
        tk.Button(bar, text='Delete selected', command=self.delete_selected).pack(side=tk.LEFT, padx=5)
        tk.Button(bar, text='Clear rect', command=self.clear_rect).pack(side=tk.LEFT)
        tk.Button(bar, text='Undo', command=self.do_undo).pack(side=tk.LEFT, padx=4)
        tk.Button(bar, text='Save', command=self.save).pack(side=tk.LEFT, padx=4)
        tk.Button(bar, text='Reload', command=self.reload).pack(side=tk.LEFT, padx=4)
        tk.Button(bar, text='Zoom -', command=lambda: self.set_scale(self.scale - 1)).pack(side=tk.LEFT, padx=3)
        tk.Button(bar, text='Zoom +', command=lambda: self.set_scale(self.scale + 1)).pack(side=tk.LEFT, padx=3)

        body = tk.Frame(root); body.pack(fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(body, width=self.W * scale, height=self.H * scale,
                                highlightthickness=1, highlightbackground='#444')
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.status = tk.Label(root, text='', anchor='w')
        self.status.pack(side=tk.BOTTOM, fill=tk.X)

        self.load()
        self.canvas.bind('<ButtonPress-1>', self.on_press)
        self.canvas.bind('<B1-Motion>', self.on_drag)
        self.canvas.bind('<ButtonRelease-1>', self.on_release)
        self.canvas.bind('<Motion>', self.on_move)
        root.bind('<Control-z>', lambda e: self.do_undo())

    def _load_ascii(self):
        cmd = ['pcl_convert_pcd_ascii_binary', self.pcd_path, self.tmp_ascii, '0']
        r = subprocess.run(cmd, env=pcl_env(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if r.returncode != 0:
            raise RuntimeError(r.stdout.decode(errors='ignore'))
        with open(self.tmp_ascii) as f:
            lines = f.readlines()
        di = next(i for i, l in enumerate(lines) if l.startswith('DATA'))
        arr = np.loadtxt(lines[di + 1:])
        if arr.size == 0:
            arr = np.zeros((0, len(FIELDS)))
        if arr.ndim == 1:
            arr = arr.reshape(1, -1)
        return np.asarray(arr, dtype=np.float64)

    def load(self):
        self.data = self._load_ascii()
        self.undo.clear(); self.rect = None
        self.render()

    def reload(self):
        self.load()

    def set_scale(self, s):
        self.scale = max(1, min(8, int(s)))
        self.canvas.config(width=self.W * self.scale, height=self.H * self.scale)
        self.root.geometry(f'{self.W * self.scale + 20}x{self.H * self.scale + 95}')
        self.render()

    def render(self):
        xyz = self.data[:, :3]
        img = np.full((self.H, self.W, 3), 70, dtype=np.uint8)
        if len(xyz):
            m = ((xyz[:, 0] >= self.xmin) & (xyz[:, 0] < self.xmax) &
                 (xyz[:, 1] >= self.ymin) & (xyz[:, 1] < self.ymax))
            p = xyz[m]
            c = np.floor((p[:, 0] - self.xmin) / self.res).astype(int)
            r = np.floor((self.ymax - p[:, 1]) / self.res).astype(int)
            ok = (c >= 0) & (c < self.W) & (r >= 0) & (r < self.H)
            p = p[ok]; c = c[ok]; r = r[ok]
            z = np.clip((p[:, 2] + 0.3) / 3.8, 0.0, 1.0)
            cols = (cm.get_cmap('turbo')(z)[:, :3] * 255).astype(np.uint8)
            # keep highest z per cell so ceiling/obstacles visible
            for i in range(len(p)):
                img[r[i], c[i]] = cols[i]
        pil = Image.fromarray(img, 'RGB').resize((self.W * self.scale, self.H * self.scale), Image.NEAREST)
        self.photo = ImageTk.PhotoImage(pil)
        self.canvas.delete('all')
        self.canvas.create_image(0, 0, anchor='nw', image=self.photo)
        self.box_item = None
        if self.rect is not None:
            self.draw_rect()
        self.update_status_text()

    def world_from_event(self, event):
        x = self.xmin + (event.x / self.scale) * self.res
        y = self.ymax - (event.y / self.scale) * self.res
        return x, y

    def draw_rect(self):
        if self.box_item is not None:
            self.canvas.delete(self.box_item)
        if self.rect is None:
            return
        x0, y0, x1, y1 = self.rect
        c0 = (x0 - self.xmin) / self.res * self.scale
        r0 = (self.ymax - y1) / self.res * self.scale
        c1 = (x1 - self.xmin) / self.res * self.scale
        r1 = (self.ymax - y0) / self.res * self.scale
        self.box_item = self.canvas.create_rectangle(c0, r0, c1, r1, outline='#ff3030', width=2)

    def on_press(self, event):
        self.drag_start = self.world_from_event(event)
        self.rect = (self.drag_start[0], self.drag_start[1], self.drag_start[0], self.drag_start[1])
        self.draw_rect()

    def on_drag(self, event):
        if self.drag_start is None:
            return
        x, y = self.world_from_event(event)
        self.rect = (min(self.drag_start[0], x), min(self.drag_start[1], y),
                     max(self.drag_start[0], x), max(self.drag_start[1], y))
        self.draw_rect()
        self.update_status_text()

    def on_release(self, event):
        if self.drag_start is None:
            return
        self.on_drag(event)
        self.drag_start = None
        self.update_status_text()

    def on_move(self, event):
        self.update_status_text(event)

    def _zrange(self):
        try:
            z0 = float(self.zmin_var.get())
        except ValueError:
            z0 = -1e9
        try:
            z1 = float(self.zmax_var.get())
        except ValueError:
            z1 = 1e9
        return z0, z1

    def selected_mask(self):
        if self.rect is None or len(self.data) == 0:
            return np.zeros(len(self.data), dtype=bool)
        x0, y0, x1, y1 = self.rect
        z0, z1 = self._zrange()
        x = self.data[:, 0]; y = self.data[:, 1]; z = self.data[:, 2]
        return (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1) & (z >= z0) & (z <= z1)

    def update_status_text(self, event=None):
        extra = ''
        if event is not None:
            x, y = self.world_from_event(event)
            extra = f'  cursor=({x:+.2f},{y:+.2f})'
        sel = int(self.selected_mask().sum()) if self.rect is not None else 0
        z0, z1 = self._zrange()
        self.status.config(text=f'points={len(self.data)}  selected={sel}  z=[{z0:.2f},{z1:.2f}]'
                                f'  rect={None if self.rect is None else tuple(round(v,2) for v in self.rect)}{extra}')

    def delete_selected(self):
        mask = self.selected_mask()
        n = int(mask.sum())
        if n == 0:
            messagebox.showinfo('Delete', '没有选中点（检查矩形和 z 范围）')
            return
        self.undo.append(self.data.copy())
        if len(self.undo) > 10:
            self.undo.pop(0)
        self.data = self.data[~mask]
        self.render()
        self.root.update()
        print(f'deleted {n} points, remaining {len(self.data)}', flush=True)

    def do_undo(self):
        if self.undo:
            self.data = self.undo.pop(); self.render()

    def clear_rect(self):
        self.rect = None
        self.draw_rect(); self.update_status_text()

    def save(self):
        out = self.data
        with open(self.tmp_ascii, 'w') as f:
            f.write('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n')
            f.write('FIELDS ' + ' '.join(FIELDS) + '\n')
            f.write('SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n')
            f.write(f'WIDTH {len(out)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(out)}\nDATA ascii\n')
            np.savetxt(f, out, fmt='%.6f')
        tmp_bin = os.path.join(tempfile.gettempdir(), f'pcd_edit_gui_out_{os.getpid()}.pcd')
        if os.path.exists(tmp_bin):
            os.remove(tmp_bin)
        r = subprocess.run(['pcl_convert_pcd_ascii_binary', self.tmp_ascii, tmp_bin, '2'],
                           env=pcl_env(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if r.returncode != 0:
            messagebox.showerror('Save failed', r.stdout.decode(errors='ignore'))
            return
        os.replace(tmp_bin, self.pcd_path)
        messagebox.showinfo('Saved', f'{self.pcd_path}\npoints={len(out)}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pcd', required=True)
    ap.add_argument('--xmin', type=float, default=-5.64)
    ap.add_argument('--xmax', type=float, default=7.71)
    ap.add_argument('--ymin', type=float, default=-6.93)
    ap.add_argument('--ymax', type=float, default=14.12)
    ap.add_argument('--scale', type=int, default=2)
    args = ap.parse_args()
    root = tk.Tk()
    PcdEditor(root, args.pcd, args.xmin, args.xmax, args.ymin, args.ymax, args.scale)
    root.mainloop()


if __name__ == '__main__':
    main()
