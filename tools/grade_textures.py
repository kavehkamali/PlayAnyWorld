"""Lighten scans to suit the pale palette. Writes *_diff_2k.jpg variants next to the originals."""
import numpy as np, os
from PIL import Image
T = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../assets-src/tex/')
def lin(a): return (a/255.)**2.2
def sav(a, n): Image.fromarray((np.clip(a, 0, 1)**(1/2.2)*255).astype('uint8')).save(T + n, quality=93)
def grade(src, out, target, contrast, sat):
    a = lin(np.asarray(Image.open(T + src).convert('RGB')).astype(float)); m = a.reshape(-1, 3).mean(0); l = a.mean(2, keepdims=True)/m.mean()
    chroma = a/(a.mean(2, keepdims=True)+1e-6)/(m/m.mean()); sav(np.array(target)*l**contrast*(1+(chroma-1)*sat), out)
grade('herringbone_parquet_diff_2k.jpg', 'floor_diff_2k.jpg', (.52, .39, .265), .62, .8)
grade('oak_veneer_01_diff_2k.jpg', 'oak_diff_2k.jpg', (.50, .355, .22), .8, 1)
grade('long_white_tiles_diff_2k.jpg', 'tile_diff_2k.jpg', (.74, .72, .68), .42, .5)
