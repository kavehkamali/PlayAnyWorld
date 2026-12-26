"""Graded scans and generated surfaces (marble, soapstone, glazed tile, checker floor, limewash) for the four rooms.
Writes <name>_diff|nor_gl|rough_2k.jpg into assets-src/tex/. Generated maps tile seamlessly."""
import numpy as np, os, shutil
from PIL import Image
from scipy.ndimage import gaussian_filter, map_coordinates
T = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../assets-src/tex/'); N = 2048
lin = lambda a: (a/255.)**2.2
def sav(a, n): Image.fromarray((np.clip(a, 0, 1)*255).astype('uint8')).save(T + n, quality=93)
def col(a, n): sav(np.clip(a, 0, 1)**(1/2.2), n + '_diff_2k.jpg')
def grade(src, out, target, contrast, sat):
    a = lin(np.asarray(Image.open(T + src + '_diff_2k.jpg').convert('RGB')).astype(float)); m = a.reshape(-1, 3).mean(0); g = a.mean(2, keepdims=True); l = g/m.mean(); c = a/(g+1e-6)/(m/m.mean())
    col(np.array(target)*l**contrast*(1+(c-1)*sat), out)
    for k in ('nor_gl', 'rough'): shutil.copyfile(f'{T}{src}_{k}_2k.jpg', f'{T}{out}_{k}_2k.jpg')
grade('herringbone_parquet', 'floor_garden', (.40, .26, .155), .80, .9)
grade('wood_floor', 'floor_loft', (.235, .125, .068), .95, 1.)
grade('terracotta_floor_tiles', 'floor_laundry', (.46, .225, .135), .62, .7)
grade('oak_veneer_01', 'oak', (.47, .305, .17), .95, 1)
grade('smoked_walnut_veneer', 'walnut', (.175, .088, .046), 1.0, .9)
grade('red_brick_plaster_patch_02', 'brick', (.42, .235, .165), .7, .75)
grade('rough_linen', 'linen', (.72, .66, .56), .8, .2); grade('terry_cloth', 'terry', (.8, .8, .8), .6, 0); grade('waffle_pique_cotton', 'waffle', (.8, .8, .8), .8, 0)

R = np.random.default_rng(5); Y, X = np.mgrid[0:N, 0:N]/N
def fbm(beta, seed, lo=1, hi=700):
    r = np.random.default_rng(seed); k = np.hypot(np.fft.fftfreq(N)[:, None], np.fft.rfftfreq(N)[None])*N; a = np.where((k >= lo) & (k < hi), np.maximum(k, 1)**-beta, 0)
    v = np.fft.irfft2(a*np.exp(2j*np.pi*r.random(k.shape)), s=(N, N)); return v/v.std()
def normal(h, s, n):  # h in texels
    gx = (np.roll(h, -1, 1)-np.roll(h, 1, 1))/2*s; gy = (np.roll(h, -1, 0)-np.roll(h, 1, 0))/2*s; z = np.ones_like(h); l = np.sqrt(gx*gx+gy*gy+1); sav(np.stack([-gx/l, gy/l, z/l], 2)/2+.5, n + '_nor_gl_2k.jpg')
def rough(a, n): sav(a if a.ndim == 3 else np.repeat(a[..., None], 3, 2), n + '_rough_2k.jpg')
def veins(seed, w, freq, k=.16):  # thin lines where a warped smooth field crosses zero
    f = np.sin(2*np.pi*(freq[0]*X+freq[1]*Y) + 1.0*fbm(2.3, seed+1, 1, 9) + k*fbm(1.7, seed+2, 6, 120)); g = np.hypot(np.roll(f, -1, 0)-f, np.roll(f, -1, 1)-f)+1e-5; return np.exp(-(np.abs(f)/g/(w*np.clip(.75+.5*fbm(1.6, seed+3, 2, 40), .12, 2.2)))**1.1)
def slab(n, base, soft, line, line2, r0, wide=1., k=.16):
    cloud = np.clip(fbm(1.7, 11)*.5+.5, 0, 1)[..., None]; big = np.maximum(veins(21, 8*wide, (1, 1), k), .55*veins(25, 3.5*wide, (2, 1), k)); mask = np.clip(fbm(1.8, 31, 1, 12)*.6+.45, 0, 1); fine = veins(41, 2.2, (3, 1), k)*np.clip(fbm(1.8, 51, 1, 16)*.7+.1, 0, 1); halo = gaussian_filter(big*mask, 26, mode='wrap')*2.2
    a = np.array(base)*(1-.0*cloud)+(np.array(soft)-np.array(base))*np.clip(cloud*.45+halo[..., None]*.8, 0, 1); v = (big*mask)[..., None]*.85; a = a*(1-v)+np.array(line)*v; q = fine[..., None]*.6; a = a*(1-q)+np.array(line2)*q
    col(a*(1+.02*fbm(.6, 61, 60, 900)[..., None]), n); normal(fbm(1.2, 71, 30)*.3, .05, n); rough(np.clip(r0+.05*cloud[..., 0]+.02*fbm(.8, 81, 30), 0, 1), n)
slab('marble_warm', (.80, .775, .73), (.62, .585, .53), (.33, .27, .20), (.50, .40, .27), .16)
slab('marble_cool', (.80, .81, .81), (.60, .625, .64), (.21, .235, .26), (.45, .46, .47), .14)
slab('soapstone', (.040, .048, .046), (.075, .090, .084), (.42, .42, .38), (.20, .22, .20), .24, .42, .045)
def glaze(n, nx, ny, base, spread, grout, r0=.10, wob=1.):
    """Handmade glazed tiles: every tile has its own shade, tilt and soft edge."""
    r = np.random.default_rng(len(n)); u, v = X*nx, Y*ny; off = (np.floor(v) % 2)*.5; u = u+off; i, j = np.floor(u).astype(int) % nx, np.floor(v).astype(int) % ny; fu, fv = u % 1, v % 1; px = N/nx, N/ny
    d = np.minimum(np.minimum(fu, 1-fu)*px[0], np.minimum(fv, 1-fv)*px[1])+1.2*fbm(1.4, 91, 8, 200); e = np.clip((d-3)/5, 0, 1); shade = r.normal(0, 1, (ny, nx))[j, i]; hue = r.normal(0, 1, (ny, nx, 3))[j, i]; pool = np.clip(d/40, 0, 1)
    c = np.array(base)*np.exp(spread*(.8*shade[..., None]+.07*hue))*(.80+.2*pool[..., None])*(1+.05*fbm(1.3, 95, 4, 200)[..., None]); col(c*e[..., None]+np.array(grout)*(1-e[..., None]), n)
    tilt = r.normal(0, .035, (ny, nx, 2))[j, i]; h = (fu-.5)*px[0]*tilt[..., 0]+(fv-.5)*px[1]*tilt[..., 1]+5*np.clip(d/12, 0, 1)**.5+wob*gaussian_filter(fbm(1.7, 97, 6, 90), 2, mode='wrap')*.9; normal(h, .5, n); rough(np.where(e > .5, r0+.05*np.abs(shade), .8), n)
glaze('zellige_green', 16, 16, (.20, .33, .255), .30, (.55, .53, .48)); glaze('zellige_cream', 10, 20, (.70, .60, .47), .16, (.50, .43, .34)); glaze('zellige_white', 10, 20, (.76, .77, .76), .08, (.55, .56, .56)); glaze('zellige_ochre', 16, 16, (.62, .36, .17), .22, (.60, .53, .43))
# checker floor: two polished marbles
a = np.asarray(Image.open(T + 'marble_cool_diff_2k.jpg')).astype(float); b = np.asarray(Image.open(T + 'soapstone_diff_2k.jpg')).astype(float); K = 4; q = ((np.floor(X*K)+np.floor(Y*K)) % 2)[..., None]; tone = np.random.default_rng(3).normal(1, .06, (K, K))[(Y*K).astype(int), (X*K).astype(int)][..., None]
g = np.minimum(np.minimum(X*K % 1, 1-X*K % 1), np.minimum(Y*K % 1, 1-Y*K % 1))*N/K; m = np.clip((g-1.5)/2, 0, 1)[..., None]; c = lin(np.roll(a, 300, 0))*q*.86+(1-q)*(lin(b)*1.5+np.array([.035, .06, .075])); col(c*tone*m+.22*(1-m), 'checker'); normal(4*np.clip(g/5, 0, 1), .35, 'checker'); rough(np.where(m[..., 0] > .5, .17+.03*fbm(1.3, 7, 4, 300), .7), 'checker')
# limewash: cloudy brushed walls
for n, c in (('wall_garden', (.79, .745, .66)), ('wall_loft', (.58, .43, .33)), ('wall_galley', (.70, .735, .74)), ('wall_laundry', (.80, .70, .56))):
    f = fbm(1.55, 101, 2, 300); br = gaussian_filter(np.random.default_rng(2).normal(size=(N, N)), (3, 26), mode='wrap')+gaussian_filter(np.random.default_rng(4).normal(size=(N, N)), (26, 3), mode='wrap'); br /= br.std(); col(np.array(c)*(1+.065*f+.012*br)[..., None], n); normal(br*.45+f*2.2, .2, n); rough(np.clip(.86+.04*f, 0, 1), n)
print('done')
