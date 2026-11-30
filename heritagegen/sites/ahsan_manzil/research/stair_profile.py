import numpy as np, json, sys
p = np.array(json.loads(open(sys.argv[1]).read()), float)
y0 = 1300
# segment: landings = bright plateaus (>175 smoothed), flights = oscillating ~150
sm = np.convolve(p, np.ones(9) / 9, mode="same")
lab = np.where(sm > 175, "L", "F")
segs = []; s = 0
for i in range(1, len(p) + 1):
    if i == len(p) or lab[i] != lab[s]:
        segs.append((lab[s], s, i)); s = i
segs = [g for g in segs if g[2] - g[1] > 12]
for g in segs: print(g[0], g[1] + y0, g[2] + y0, g[2] - g[1])
# count steps in each flight: local minima of detrended profile
for g in segs:
    if g[0] != "F": continue
    seg = p[g[1]:g[2]]; d = seg - np.convolve(seg, np.ones(15) / 15, mode="same")
    f = np.abs(np.fft.rfft(d - d.mean())); fr = np.fft.rfftfreq(len(d))
    k = np.argmax(f[3:]) + 3
    mins = [i for i in range(2, len(d) - 2) if d[i] == min(d[i - 2:i + 3]) and d[i] < -1.0]
    print("flight", g[1] + y0, g[2] + y0, "period(px)=%.2f" % (1 / fr[k]), "-> steps ~%.1f" % (len(d) * fr[k]), "minima:", len(mins))
