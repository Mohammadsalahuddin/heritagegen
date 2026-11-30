"""Procedural, seamless (tileable) base-colour textures for the Ahsan Manzil model, coloured from the photo palette.
Every map tiles because all noise is generated in the frequency domain on a periodic grid."""
import numpy as np, json
import os; os.makedirs("tex", exist_ok=True)
from PIL import Image
N = 512
rng = np.random.default_rng(7)
def fnoise(n=N, lo=1.0, hi=8.0, aniso=(1.0, 1.0), seed=None):
    r = np.random.default_rng(seed) if seed is not None else rng
    w = r.standard_normal((n, n)); F = np.fft.fft2(w)
    fy = np.fft.fftfreq(n)[:, None] * n * aniso[1]; fx = np.fft.fftfreq(n)[None, :] * n * aniso[0]
    f = np.sqrt(fx ** 2 + fy ** 2) + 1e-9
    band = np.exp(-((np.log(f) - np.log((lo * hi) ** 0.5)) ** 2) / (2 * (np.log(hi / lo) / 2.5) ** 2))
    out = np.real(np.fft.ifft2(F * band)); out = (out - out.mean()) / (out.std() + 1e-9); return out
def to_img(rgb): return Image.fromarray(np.clip(rgb * 255, 0, 255).astype(np.uint8))
def srgb(c): return np.array(c, float)
yy, xx = np.mgrid[0:N, 0:N] / N
def plaster(base, streak=0.02, mottle=0.022, grain=0.025, seed=1):
    b = srgb(base)[None, None, :]
    m = 1 + mottle * fnoise(lo=1, hi=3, seed=seed) + 0.012 * fnoise(lo=8, hi=30, seed=seed + 1) + grain * fnoise(lo=80, hi=240, seed=seed + 2)
    st = streak * np.clip(fnoise(lo=2, hi=10, aniso=(0.08, 1.0), seed=seed + 3), -3, 0.5)          # vertical weathering streaks
    return b * (m + st)[..., None]
TEX = {}
def save(name, rgb, tile, rough=0.85, note=""):
    to_img(rgb).save(f"tex/{name}.png"); TEX[name] = dict(file=f"tex/{name}.png", tile_m=tile, roughness=rough, note=note)
pink, pink_lt, dome_c = (0.80, 0.49, 0.55), (0.86, 0.58, 0.63), (0.88, 0.66, 0.72)
save("plaster_pink", plaster(pink), 2.0, note="lime plaster, photo hue ~348 deg; mottling and rain streaks")
r = plaster(pink, seed=11); g = (yy * 6) % 1.0                                                            # 6 bands per 1.8 m tile = 0.30 m courses
groove = np.exp(-((g - 0.02) / 0.012) ** 2) ; hi = np.exp(-((g - 0.06) / 0.02) ** 2)
save("plaster_rustic", r * (1 - 0.45 * groove - 0.0 * hi)[..., None] + 0.04 * hi[..., None], 1.8, note="banded rustication of the ground storey (photos), 0.30 m courses")
save("plaster_trim", plaster(pink_lt, streak=0.02, seed=21), 1.5, note="lighter mouldings, pilasters, cornices")
save("interior_plaster", plaster(np.array([0.93, 0.89, 0.84]), streak=0.01, mottle=0.015, seed=27), 2.0, 0.9, note="limewashed interior walls")
save("dome_plaster", plaster(dome_c, streak=0.015, mottle=0.015, seed=31), 2.0, 0.7, note="dome shell")
save("plinth", plaster((0.47, 0.27, 0.26), streak=0.05, seed=41), 2.0, note="dark maroon plinth band (2019 aerial)")
# roof: weathered cement screed with lighter patches and cracks
c = 0.34 + 0.035 * fnoise(lo=1, hi=5, seed=51) + 0.02 * fnoise(lo=40, hi=160, seed=52)
patch = np.clip(fnoise(lo=1, hi=4, seed=53) - 0.8, 0, 1) * 0.04; crack = np.exp(-(fnoise(lo=6, hi=14, seed=54) / 0.05) ** 2) * 0.07
v = c + patch - crack; save("roof_concrete", np.stack([v, v * 1.0, v * 1.02], -1), 4.0, 0.95, note="dark grey roof screed with patches (Google Earth, aerial)")
# marble floor: white slabs with grey veins and joints, 0.6 m slabs (tile 1.2 m)
turb = fnoise(lo=1, hi=6, seed=61) + 0.25 * fnoise(lo=8, hi=24, seed=63); vein = np.exp(-np.abs(np.sin((xx * 1 + yy * 1) * np.pi * 2 + 1.3 * turb)) * 16) * 0.16
mv = 0.9 + 0.03 * fnoise(lo=1, hi=6, seed=62) - vein
jx = np.minimum((xx * 2) % 1, 1 - (xx * 2) % 1); jy = np.minimum((yy * 2) % 1, 1 - (yy * 2) % 1); joint = np.exp(-(np.minimum(jx, jy) / 0.004) ** 2) * 0.2
mv = mv - joint; save("marble", np.stack([mv, mv * 0.99, mv * 0.97], -1), 1.2, 0.35, note="white marble floors (Banglapedia), 0.6 m slabs")
# ceramic tiles (dining hall): white / green / yellow (Wikipedia), 0.2 m tiles in a 1.2 m repeat
ti = (np.floor(xx * 6).astype(int) + 2 * np.floor(yy * 6).astype(int)) % 3
cols = np.array([[0.92, 0.91, 0.86], [0.42, 0.62, 0.45], [0.90, 0.78, 0.38]])
t = cols[ti] * (1 + 0.03 * fnoise(lo=30, hi=120, seed=71))[..., None]
gx = np.minimum((xx * 6) % 1, 1 - (xx * 6) % 1); gy = np.minimum((yy * 6) % 1, 1 - (yy * 6) % 1)
t = t * (1 - 0.35 * np.exp(-(np.minimum(gx, gy) / 0.02) ** 2))[..., None]; save("tiles", t, 1.2, 0.4, note="ceramic floor tiles, dining hall")
# ceiling: off-white plaster with dark timber joists every 0.45 m (tile 1.8 m -> 4 joists)
cv = 0.92 + 0.02 * fnoise(lo=2, hi=10, seed=81); j = (xx * 4) % 1.0; jo = (j < 0.14)
cr = np.stack([cv, cv * 0.98, cv * 0.95], -1); wood_c = np.array([0.30, 0.20, 0.13]) * (1 + 0.15 * fnoise(lo=3, hi=40, aniso=(0.05, 1), seed=82))[..., None]
save("ceiling", np.where(jo[..., None], wood_c, cr), 1.8, 0.8, note="plastered ceiling between exposed dark timber joists (museum photos)")
# stone steps / landings: buff-grey sandstone
sv = 0.78 + 0.04 * fnoise(lo=1, hi=6, seed=91) + 0.03 * fnoise(lo=40, hi=200, seed=92)
save("stone", np.stack([sv, sv * 0.96, sv * 0.9], -1), 2.0, 0.8, note="stair and landing stone")
# wood: dark varnished boards with grain (doors, louvred shutters, rails)
grain = 0.08 * fnoise(lo=2, hi=30, aniso=(0.04, 1.0), seed=101) + 0.05 * fnoise(lo=40, hi=200, aniso=(0.05, 1), seed=102)
plank = ((xx * 8) % 1 < 0.03) * 0.25
wv = (1 + grain - plank)[..., None] * np.array([0.42, 0.26, 0.14]); save("wood", wv, 1.0, 0.6, note="varnished timber")
# wooden coffered vault: dark frame grid with lighter carved panels
fr = (np.minimum((xx * 4) % 1, (yy * 4) % 1) < 0.12)
pv = np.array([0.55, 0.37, 0.22]) * (1 + 0.06 * fnoise(lo=3, hi=30, seed=111))[..., None]
save("vault_wood", np.where(fr[..., None], np.array([0.28, 0.18, 0.10]), pv), 1.4, 0.6, note="coffered wooden false vault (Banglapedia)")
# brick paving (terracotta, running bond 0.23 x 0.11 m; tile 0.92 m)
row = np.floor(yy * 8); off = (row % 2) * 0.5; bx = (xx * 4 + off * 1) % 1; by = (yy * 8) % 1
mort = (np.minimum(bx, 1 - bx) < 0.035) | (np.minimum(by, 1 - by) < 0.06)
bid = (np.floor(xx * 4 + off) + 17 * row) % 13
bc = np.array([0.62, 0.34, 0.27])[None, None, :] * (0.9 + 0.08 * np.sin(bid * 2.3))[..., None] * (1 + 0.05 * fnoise(lo=20, hi=100, seed=121))[..., None]
save("brick_path", np.where(mort[..., None], np.array([0.70, 0.62, 0.55]), bc), 0.92, 0.9, note="red-brick garden paths (photos)")
# grass
gv = fnoise(lo=20, hi=200, aniso=(1.0, 0.3), seed=131)
save("grass", np.array([0.33, 0.52, 0.22])[None, None, :] * (1 + 0.14 * gv + 0.03 * fnoise(lo=1, hi=4, seed=132))[..., None], 1.5, 0.95, note="lawn")
# asphalt, soil, water
av = 0.24 + 0.03 * fnoise(lo=60, hi=250, seed=141) + 0.02 * fnoise(lo=1, hi=6, seed=142)
save("asphalt", np.stack([av, av, av * 1.03], -1), 3.0, 0.9)
so = 0.55 + 0.04 * fnoise(lo=1, hi=8, seed=151) + 0.04 * fnoise(lo=50, hi=200, seed=152)
save("soil", np.stack([so, so * 0.94, so * 0.82], -1), 4.0, 0.95, note="unpaved urban ground")
wa = 0.4 + 0.05 * fnoise(lo=4, hi=30, aniso=(1.0, 0.2), seed=161)
save("water", np.stack([wa * 0.78, wa * 1.0, wa * 1.0], -1), 6.0, 0.2, note="Buriganga")
fw = 0.6 + 0.03 * fnoise(lo=20, hi=120, seed=171) - 0.12 * ((np.minimum((xx * 3) % 1, (yy * 3) % 1)) < 0.02)
save("paving", np.stack([fw, fw * 0.97, fw * 0.92], -1), 1.2, 0.9, note="footway slabs")
json.dump(TEX, open("tex/textures.json", "w"), indent=1)
# contact sheet
names = list(TEX); cols_ = 6; rows_ = (len(names) + cols_ - 1) // cols_
from PIL import ImageDraw, ImageFont
sheet = Image.new("RGB", (cols_ * 260, rows_ * 290), "white"); d = ImageDraw.Draw(sheet)
f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 15)
for i, n in enumerate(names):
    im = Image.open(TEX[n]["file"]).resize((240, 240)); x, y = (i % cols_) * 260 + 10, (i // cols_) * 290 + 10
    sheet.paste(im, (x, y)); d.text((x, y + 245), f"{n}", fill="black", font=f); d.text((x, y + 263), f"tile {TEX[n]['tile_m']} m", fill="#555", font=f)
sheet.save("v6_texture_swatches.png"); print(len(names), "textures")
