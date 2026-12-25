#!/usr/bin/env python3
"""Simple 2D PGM map editor for map_test_scene_edit.pgm.

Left drag: paint with selected value. Rect tool: drag rectangle then release.
Status bar shows world coordinate (x, y) under cursor.
Values: 254=free(white), 0=occupied(black), 205=unknown(gray).
"""
import argparse
import os
import tkinter as tk
from tkinter import filedialog, messagebox

import numpy as np
import yaml
from PIL import Image, ImageTk


class MapEditor:
    def __init__(self, root, pgm_path, yaml_path, scale):
        self.root = root
        self.pgm_path = pgm_path
        self.yaml_path = yaml_path
        self.scale = scale
        self.meta = yaml.safe_load(open(yaml_path))
        self.res = float(self.meta['resolution'])
        self.ox = float(self.meta['origin'][0])
        self.oy = float(self.meta['origin'][1])
        self.img = np.array(Image.open(pgm_path).convert('L'))
        self.H, self.W = self.img.shape
        self.auto_scale = (scale <= 0)
        self.undo = []
        self.drag_btn = None
        self.drag_start = None
        self.last_cell = None

        root.title('2D Map Editor - ' + os.path.basename(pgm_path))
        if self.auto_scale:
            sw = root.winfo_screenwidth()
            sh = root.winfo_screenheight()
            self.scale = max(1, min(int((sh - 170) / self.H), int((sw - 80) / self.W)))
        root.geometry(f'{self.W * self.scale + 20}x{self.H * self.scale + 80}')
        top = tk.Frame(root); top.pack(side=tk.TOP, fill=tk.X)
        tk.Label(top, text='Value:').pack(side=tk.LEFT, padx=4)
        self.val_var = tk.IntVar(value=254)
        for label, val in [('Free 254', 254), ('Occupied 0', 0), ('Unknown 205', 205)]:
            tk.Radiobutton(top, text=label, variable=self.val_var, value=val).pack(side=tk.LEFT)
        tk.Label(top, text='  Tool:').pack(side=tk.LEFT)
        self.tool_var = tk.StringVar(value='brush')
        tk.Radiobutton(top, text='Brush', variable=self.tool_var, value='brush').pack(side=tk.LEFT)
        tk.Radiobutton(top, text='Rect', variable=self.tool_var, value='rect').pack(side=tk.LEFT)
        tk.Label(top, text=' Size:').pack(side=tk.LEFT)
        self.size_var = tk.IntVar(value=3)
        tk.Spinbox(top, from_=1, to=60, textvariable=self.size_var, width=4).pack(side=tk.LEFT)
        tk.Button(top, text='Undo', command=self.do_undo).pack(side=tk.LEFT, padx=6)
        tk.Button(top, text='Save', command=self.save).pack(side=tk.LEFT, padx=4)
        tk.Button(top, text='Reload', command=self.reload).pack(side=tk.LEFT, padx=4)
        tk.Button(top, text='Zoom -', command=lambda: self.set_scale(self.scale - 1)).pack(side=tk.LEFT, padx=4)
        tk.Button(top, text='Zoom +', command=lambda: self.set_scale(self.scale + 1)).pack(side=tk.LEFT, padx=4)

        body = tk.Frame(root); body.pack(fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(body, width=self.W * self.scale, height=self.H * self.scale,
                                highlightthickness=1, highlightbackground='#444')
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.status = tk.Label(root, text='', anchor='w')
        self.status.pack(side=tk.BOTTOM, fill=tk.X)
        self.photo = None
        self.render()
        self.canvas.bind('<ButtonPress-1>', self.on_press)
        self.canvas.bind('<B1-Motion>', self.on_motion)
        self.canvas.bind('<ButtonRelease-1>', self.on_release)
        self.canvas.bind('<Motion>', self.on_move)
        root.bind('<Control-z>', lambda e: self.do_undo())
        root.bind('<Escape>', lambda e: root.destroy())

    def set_scale(self, new_scale):
        self.scale = max(1, min(10, int(new_scale)))
        self.canvas.config(width=self.W * self.scale, height=self.H * self.scale)
        self.root.geometry(f'{self.W * self.scale + 20}x{self.H * self.scale + 80}')
        self.render()

    def render(self):
        rgb = np.full((self.H, self.W, 3), 128, dtype=np.uint8)
        rgb[self.img == 254] = 255
        rgb[self.img == 0] = 0
        rgb[self.img == 205] = 128
        pil = Image.fromarray(rgb, 'RGB').resize((self.W * self.scale, self.H * self.scale), Image.NEAREST)
        self.photo = ImageTk.PhotoImage(pil)
        self.canvas.delete('all')
        self.canvas.create_image(0, 0, anchor='nw', image=self.photo)
        vals, cnts = np.unique(self.img, return_counts=True)
        self.status.config(text=f'{os.path.basename(self.pgm_path)}  {self.W}x{self.H}  '
                                f'res={self.res}  vals={dict(zip(vals.tolist(), cnts.tolist()))}')

    def push_undo(self):
        self.undo.append(self.img.copy())
        if len(self.undo) > 20:
            self.undo.pop(0)

    def cell_from_event(self, event):
        c = int(event.x // self.scale); r = int(event.y // self.scale)
        if 0 <= r < self.H and 0 <= c < self.W:
            return r, c
        return None

    def world_xy(self, r, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (self.H - 1 - r + 0.5) * self.res

    def paint_disk(self, r0, c0, size):
        rad = max(0, size // 2)
        r1 = max(0, r0 - rad); r2 = min(self.H - 1, r0 + rad)
        c1 = max(0, c0 - rad); c2 = min(self.W - 1, c0 + rad)
        self.img[r1:r2 + 1, c1:c2 + 1] = np.uint8(self.val_var.get())

    def on_press(self, event):
        cell = self.cell_from_event(event)
        if cell is None:
            return
        self.push_undo()
        self.drag_btn = event.num
        self.drag_start = cell
        self.last_cell = cell
        if self.tool_var.get() == 'brush':
            self.paint_disk(cell[0], cell[1], self.size_var.get())
            self.render()
        else:
            self.update_status(event)

    def on_motion(self, event):
        cell = self.cell_from_event(event)
        if cell is None:
            return
        if self.tool_var.get() == 'brush' and self.drag_btn is not None:
            self.paint_disk(cell[0], cell[1], self.size_var.get())
            self.render()
        self.update_status(event)

    def on_release(self, event):
        if self.drag_btn is None:
            return
        cell = self.cell_from_event(event)
        self.drag_btn = None
        if self.tool_var.get() == 'rect' and cell is not None and self.drag_start is not None:
            r0, c0 = self.drag_start; r1, c1 = cell
            ra, rb = sorted((r0, r1)); ca, cb = sorted((c0, c1))
            self.img[ra:rb + 1, ca:cb + 1] = np.uint8(self.val_var.get())
            self.render()

    def on_move(self, event):
        self.update_status(event)

    def update_status(self, event):
        cell = self.cell_from_event(event)
        if cell is None:
            return
        x, y = self.world_xy(cell[0], cell[1]); v = int(self.img[cell[0], cell[1]])
        r, c = cell
        self.status.config(text=f'x={x:+.2f} y={y:+.2f}  cell(row={r},col={c}) val={v}  '
                                f'brush={self.size_var.get()} tool={self.tool_var.get()}')

    def do_undo(self):
        if self.undo:
            self.img = self.undo.pop(); self.render()

    def reload(self):
        self.img = np.array(Image.open(self.pgm_path).convert('L'))
        self.render()

    def save(self):
        Image.fromarray(self.img, 'L').save(self.pgm_path)
        vals, cnts = np.unique(self.img, return_counts=True)
        messagebox.showinfo('Saved', f'{self.pgm_path}\n{dict(zip(vals.tolist(), cnts.tolist()))}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pgm', default='map_test_scene_edit.pgm')
    ap.add_argument('--yaml', default='map_test_scene_edit.yaml')
    ap.add_argument('--scale', type=int, default=0, help='0=auto fit screen')
    args = ap.parse_args()
    root = tk.Tk()
    MapEditor(root, args.pgm, args.yaml, args.scale)
    root.mainloop()


if __name__ == '__main__':
    main()
