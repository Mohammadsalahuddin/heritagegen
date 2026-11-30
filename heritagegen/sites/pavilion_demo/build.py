"""Synthetic demonstration site for heritagegen: a square pavilion on a plinth with an arcaded veranda, a front
stair, a closed hall, a roof terrace with a parapet, a stair to the roof and a small lathe-turned dome.
It uses only the public primitives of heritagegen.core and shows the smallest complete site script."""
import os
from heritagegen.core import *
from heritagegen import core, exporters
from heritagegen.params import load_params

P = load_params(os.path.join(os.path.dirname(os.path.abspath(__file__)), "params.yaml"))
SIDE, PL, H, NB, VER, DR = P["SIDE"], P["PLINTH"], P["STOREY"], P["BAYS"], P["VERANDA"], P["DOME_R"]
RF = PL + H; SUFFIX = "" if S.stairs == "steps" else "_ramp"
PALETTE.update(ground=(.52, .63, .46, 1), plinth=(.55, .35, .30, 1), slab=(.80, .78, .74, 1), wall=(.86, .78, .66, 1),
               pier=(.90, .83, .72, 1), stair=(.85, .83, .79, 1), iron=(.1, .1, .11, 1), dome=(.93, .90, .84, 1))

# ground and plinth (the plinth top is the floor)
box("SITE", "slab", -20, SIDE + 20, -25, SIDE + 20, -0.2, 0.0, "ground", ground=True)
box("SITE", "slab", 0, SIDE, 0, SIDE, 0, PL, "plinth")
# front stair on the south side, rising north onto the plinth
stairs("SITE", SIDE / 2 - 2, SIDE / 2 + 2, -PL * 6.2 * 0.32, 0, 0, PL, "+y")
# arcade on all four sides: NB bays, piers as obstacles, an iron railing between piers except the south entrance bay
bay = SIDE / NB
for k in range(NB + 1):
    for (x, y) in [(k * bay, 0.0), (k * bay, SIDE), (0.0, k * bay), (SIDE, k * bay)]:
        box("GF", "obst", x - 0.3, x + 0.3, y - 0.3, y + 0.3, PL, RF, "pier")
for side_y in (0.0, SIDE):
    box("GF", "obst", 0, SIDE, side_y - 0.3, side_y + 0.3, RF - 1.0, RF, "wall")      # beam over the arches
    for k in range(NB):
        if side_y == 0.0 and k == NB // 2: continue                                   # entrance bay stays open
        box("GF", "coll", k * bay + 0.3, (k + 1) * bay - 0.3, side_y - 0.05, side_y + 0.05, PL, PL + 0.95, "iron")
for side_x in (0.0, SIDE):
    box("GF", "obst", side_x - 0.3, side_x + 0.3, 0, SIDE, RF - 1.0, RF, "wall")
    for k in range(NB):
        box("GF", "coll", side_x - 0.05, side_x + 0.05, k * bay + 0.3, (k + 1) * bay - 0.3, PL, PL + 0.95, "iron")
# closed hall inside the veranda, one door per side
a, b = VER, SIDE - VER
for fixed, axis in [(a, "x"), (b, "x"), (a, "y"), (b, "y")]:
    wall("GF", a, b, fixed, axis, PL, H, doors=[SIDE / 2], t=0.5)
# roof slab with a stair well in the north-west veranda corner, stair from the veranda floor to the roof
box("ROOF", "slab", 0, SIDE, 0, SIDE - VER, RF - 0.3, RF, "slab")
box("ROOF", "slab", VER, SIDE, SIDE - VER, SIDE, RF - 0.3, RF, "slab")
stairs("GF", 0.35, VER - 0.1, SIDE - VER - 0.5 - H * 6.2 * 0.3, SIDE - VER - 0.5, PL, RF, "+y")
box("ROOF", "slab", 0.35, VER - 0.1, SIDE - VER - 0.5, SIDE - 0.35, RF - 0.3, RF, "slab")   # landing at roof level
# parapet around the roof terrace and a railing round the stair well
for (x0, x1, y0, y1) in [(0, SIDE, -0.15, 0.15), (0, SIDE, SIDE - 0.15, SIDE + 0.15), (-0.15, 0.15, 0, SIDE), (SIDE - 0.15, SIDE + 0.15, 0, SIDE)]:
    box("ROOF", "obst", x0, x1, y0, y1, RF, RF + 1.0, "wall")
# drum and dome over the hall: collision as a cylinder, visual as a lathe-turned shell
add("ROOF", "obst", "cyl", (SIDE / 2, SIDE / 2, RF + 1.0), (DR + 0.3, 2.0), "wall")
lathe("dome", SIDE / 2, SIDE / 2, RF + 2.0, [(0, DR), (0.35 * DR, 0.97 * DR), (0.7 * DR, 0.8 * DR), (DR, 0.45 * DR), (1.2 * DR, 0.1 * DR), (1.3 * DR, 0.02)], 32)
# rooms and named places (navigation goals)
room("GF", "Hall", a + 0.3, b - 0.3, a + 0.3, b - 0.3, PL)
room("GF", "South veranda", VER, SIDE - VER, 0.4, VER - 0.3, PL)
room("ROOF", "Roof terrace", SIDE - VER - 2, SIDE - 1, 1, 4, RF)
room("SITE", "Forecourt", SIDE / 2 - 3, SIDE / 2 + 3, -12, -6, 0.0)
LEVELS = dict(GROUND=0.0, FLOOR=PL, ROOF=RF)

from heritagegen import texturing
texturing.export_decor("demo", SUFFIX, {}, {})        # flat colours: the demo has no texture set
exporters.write_all(dict(name="pavilion", tag="demo", suffix=SUFFIX, stairs=S.stairs, levels=LEVELS,
                         mj_center=f"{SIDE / 2} {SIDE / 2} 3", mj_extent=40, mj_light="10 -20 30", test_body=f"{SIDE / 2} -14 0.3",
                         world_info="heritagegen pavilion demo (synthetic)", wb_viewpoint="30 -25 15", wb_lookat="7 7 3", wb_prefix="pavilion",
                         floors=[("FLOOR", PL), ("ROOF", RF)], floor_res=0.05, floor_extent=(-5, SIDE + 5, -10, SIDE + 5),
                         floor_free_steps=lambda b, y: False, site_extent=(-20, SIDE + 20, -25, SIDE + 20), site_res=0.1,
                         model_label="Pavilion demo", frame=P.frame,
                         provenance=dict(all="synthetic, illustrative values")), {})
