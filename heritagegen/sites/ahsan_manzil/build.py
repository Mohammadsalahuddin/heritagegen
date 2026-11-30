#!/usr/bin/env python3
"""Ahsan Manzil (Rangmahal), Dhaka - full-scale model v5 (v4 + photo-based dome, rooftop, compound).

v5 CHANGES (30 Nov 2026):
  Dome ......... proportions from two independent photos (2022 drone photo, Wikimedia
                 "DJI 0760 (Ahsan Manzil)", CC BY-SA 4.0, and the author's daylight photo),
                 peak kept at 27.13 m: stepped octagonal plinth 12.6-15.4 m, drum with
                 clustered triple Corinthian columns 15.4-18.9 m, entablature with dentils
                 18.9-20.3 m, scroll consoles at the rib bases 20.3-21.0 m, dome 21.0-25.5 m
                 (base radius 3.75 m, widest at the base, 8 raised ribs), stepped collar, knob, dark metal spike.
                 Drum faces: doors with fanlights on the four axes (steps from the roof to the
                 north door), blind arched niches on the diagonals. Replaces the drawing-based
                 stack of v3/v4 (cornice 19.1 m, dome 19.1-25.5 m).
  Rooftop ...... dark grey deck; raised central deck 0.8 m over the central block with steps;
                 roof stair housing near the north-east corner (Google Earth); vase-baluster
                 attic with a scrolled crest over the triple portal; urns on the attic corners.
  Surroundings . OpenStreetMap (ODbL), transformed into the model frame: compound wall
                 624391885 (2.5 m high, assumed) with the east gate and the north-west gate,
                 lawns 624025801/798/785, service paths 624025794-800 (drive passage under
                 the portico), Ahsanullah Road 235119029 (2 lanes, asphalt), east road
                 28952190, lanes, Buriganga bank 460708306 (water 1.5 m, bed 3.0 m below the
                 garden, assumed), piers 509586310 and 1207413210 (decks at garden level,
                 assumed). Palms, hedges, flagpole, lamp posts placed from photos (approximate).
  All new objects collide (solid) except ground cover, road paint and foliage crowns.

v4 ADDS (from the Wikimedia Commons front view, CC BY-SA, and published descriptions):
  true semicircular arcades, 5 bays per side on both floors and both long faces, with
  keystones, wooden fanlights and iron railings; triple-arched portal on the central
  block; projecting floor and roof cornices; parapet pierced with round openings;
  pavilion louvred shutters, canopies, blind-arcade parapet, curved gables and corner
  pinnacles; pilasters on every pier; lamp posts and iron railings on the river stair.
  Decoration is visual-only mesh; collision stays as simple boxes.

SOURCES
  Footprint ...... OpenStreetMap way 624025793 (ODbL), rectified: 54.2 m long axis.
  Levels ......... Banglapedia: 1 m plinth, ground storey 5.0 m, first storey 5.8 m,
                   walls ~0.78 m, dome peak 27.13 m.
  Measured ....... published plans / north elevation reproduced in The Daily Star
                   ("A Palace on the River", 2018), scaled to 54.2 m and 27.13 m:
                   central block 9.3 m, round room ~6 m dia in a 9.3 x 8.6 m chamfered
                   square, double-flight grand stair north of it, drive way under the
                   south portico, river stair ~12 m wide / ~17 m long, north porch
                   ~9.3 m wide / ~7.9 m deep, parapet 13.9 m, end parapets 13.1 m,
                   turrets 14.7 m, drum r ~3.8 m to a cornice at 19.1 m, dome profile.
  Colours ........ sampled from a recent daylight photo (hue ~348 deg).
  Room layout .... Banglapedia room descriptions.
  West block ..... OpenStreetMap way 624025792, massing only.
  ASSUMED ........ room sizes, door positions, veranda depth, stair landing layout,
                   column details, ornament.
Frame: metres, z up, origin = SW corner of the rectified outline, x along the long
axis (bearing ~104 deg), y toward the north face, z = 0 garden.
Usage: heritagegen build ahsan_manzil [--stairs steps|ramp] [--flat] --out DIR"""
import math, json, os, collections
import numpy as np
import trimesh
from shapely.geometry import LineString
from heritagegen.core import *                 # S, B, ROOMS, DECOR, PALETTE and the primitives (box, wall, stairs_n, panel, lathe ...)
from heritagegen import core, texturing, exporters
from heritagegen.params import load_params

STAIRS = core.S.stairs
SUFFIX = "" if STAIRS == "steps" else "_ramp"
TAG = "v6"
P = load_params(os.path.join(os.path.dirname(os.path.abspath(__file__)), "params.yaml"))

# ---------------- parameters ----------------
L = P["L"]
PAV_W = 8.4
PAV_Y = (0.5, 28.8)
BODY_Y = (1.5, 26.8)
CX = L / 2
VER = 3.5
WALL, PART = 0.78, 0.40
PLINTH, GF, FF, RF = P["PLINTH"], P["GF"], P["FF"], P["RF"]           # v6: photogrammetry (Ahsan Manzil 01.jpg) + Daily Star 17 ft / 19 ft clear heights
SLAB = 0.40
PARAPET_TOP, PAV_PARAPET_TOP, TURRET_TOP = P["PARAPET_TOP"], P["PAV_PARAPET_TOP"], P["TURRET_TOP"]  # v6: measured; pavilion parapet is the higher one
DOME_TOP = P["DOME_TOP"]                               # v6: tip of the metal spike; 27.13 m (Banglapedia) = top of the masonry finial (measured 27.0-27.2)
FINIAL_TOP = P["FINIAL_TOP"]
CB = (CX - 4.65, CX + 4.65)                     # central block 9.3 m (drawing)
SQ_Y = (6.9, 15.5)                              # round-room square 8.6 m deep (drawing)
RR_C, RR_R = (CX, 11.2), 3.0                    # round room: centre 10.7 m from the south face, ~6 m dia (drawing)
SPORT_W, SPORT_D = 13.8, 9.8                    # south portico over the drive way (drawing: stair starts ~8.8 m out from the face)
SSTAIR_W, SSTAIR_L = P["SSTAIR_W"], P["SSTAIR_L"]                # v6: river stair from the portico edge (-9.3) to the apron front (-29.5), photogrammetry
NPORCH_W, NPORCH_TO = 9.3, PAV_Y[1] + P["NPORCH_DEPTH"]      # north porch (drawing; OSM shows less)
FLIGHT_W, FLIGHT_GAP = 1.8, 2.0                 # grand stair flights (drawing ~1.6-1.8 m, ~2 m apart)
ST_Y0, ST_LAND, ST_C0 = 17.0, 21.9, 16.4         # v6: return flights 21.9 -> 17.0 (gallery edge), central flight 16.4 -> 21.9, half landing to the north wall
DRUM_R, DRUM_TOP, CORNICE_R = 3.8, P["DRUM_TOP"], 4.6    # v6: column tops (photogrammetry)
CDECK = RF                                      # v6: no raised central deck (2019 aerial); drum plinth stands on the main roof
HALL_BOX_TOP = P["HALL_BOX_TOP"]                            # v6: raised roofs over the Jalsaghar and the Drawing room (photogrammetry)
PLINTH_TOP, ENT_TOP, DOME_BASE, DOME_SHOULDER_TOP = P["PLINTH_TOP"], P["ENT_TOP"], P["DOME_BASE"], P["DOME_SHOULDER_TOP"]  # v6: photogrammetry
DOME_R = P["DOME_R"]                                  # dome base narrower than the cornice, widest at the base (drone photo)
WATER_Z, BED_Z = P["WATER_Z"], P["BED_Z"]                    # Buriganga water surface / river bed (assumed, dry-season)
EXT = (-120.0, 200.0, None, 135.0)              # site extent (x0, x1, -, y1); south limit = river
SITE_RES = 0.10
WEST_BLOCK = (-48.6, -5.7, -0.3, 18.1, 12.3)    # x0, x1, y0, y1, parapet top (OSM way 624025792; height assumed)
DOOR = 1.8
RISER = 1 / 6.2
MARGIN, RES = 10.0, 0.05

yS, yN = BODY_Y[0] + VER, BODY_Y[1] - VER       # 5.0 .. 23.3
sp_y0 = PAV_Y[0] - SPORT_D                      # south edge of the portico (-9.3)
HALLS = [(PAV_W + 0.3, CB[0] - 0.15, yS, 15.0), (CB[1] + 0.15, L - PAV_W - 0.3, yS, 15.0)]   # v6: Jalsaghar / Drawing room raised roofs
C = dict(ground=(.52, .63, .46, 1), drive=(.62, .6, .56, 1), plinth=(.47, .27, .26, 1), slab=(.74, .72, .7, 1),
         wall=(.81, .49, .55, 1), part=(.94, .9, .87, 1), pier=(.84, .55, .61, 1), stair=(.86, .84, .8, 1),
         para=(.82, .52, .58, 1), turret=(.80, .47, .53, 1), drum=(.81, .49, .55, 1), cornice=(.86, .62, .67, 1),
         dome=(.87, .65, .71, 1), column=(.90, .72, .76, 1), finial=(.55, .45, .4, 1), west=(.79, .5, .55, 1),
         trim=(.87, .58, .63, 1), wood=(.42, .26, .14, 1), iron=(.10, .10, .11, 1), glass=(.12, .10, .10, 1),
         roof=(.33, .33, .34, 1), niche=(.70, .40, .46, 1), rib=(.93, .76, .80, 1), cwall=(.80, .56, .57, 1),
         lawn=(.40, .56, .27, 1), path=(.64, .38, .31, 1), asphalt=(.24, .24, .25, 1), footway=(.62, .60, .57, 1),
         paint=(.92, .92, .88, 1), water=(.33, .42, .42, 1), bank=(.55, .50, .44, 1), soil=(.58, .55, .49, 1),
         trunk=(.45, .38, .30, 1), leaf=(.20, .38, .16, 1), shrub=(.18, .33, .15, 1), pole=(.92, .92, .92, 1),
         flag_g=(0.0, .42, .31, 1), flag_r=(.85, .13, .20, 1), deck=(.50, .46, .42, 1), shaft=(.82, .52, .58, 1), cap=(.25, .45, .35, 1), tiles=(.86, .86, .80, 1), ceiling=(.93, .92, .90, 1), beam=(.30, .20, .13, 1), vault=(.45, .29, .17, 1))

PALETTE.update(C)
S.riser, S.door, S.wall_t = RISER, DOOR, WALL




# v6: museum gallery numbers (Bangladesh National Museum gallery plan, as listed in public guides; bedroom and treasury placement assumed)
GALLERY = {("GF", "Dining hall"): 3, ("GF", "Round room"): 4, ("GF", "Grand staircase hall"): 5, ("GF", "Billiard room"): 8,
           ("GF", "Strong room"): 9, ("FF", "Hindustani room"): 13, ("FF", "Grand staircase landing"): 14, ("FF", "Library"): 15,
           ("FF", "Drawing room"): 19, ("FF", "Jalsaghar"): 20}
S.gallery.update(GALLERY)



# ---------------- visual-only facade detail (trimesh, exported as one OBJ per material) ----------------

ARCH = dict(GF=dict(w=1.65, spring=2.30), FF=dict(w=1.70, spring=2.85))   # v6: springs scaled with the taller storeys   # opening width / spring height above floor (photo proportions)
def arcade(F, z, wh, x0, x1, n, face, inward, railing_skip=(), portal=False, open_bottom=False):
    """arched colonnade at the veranda edge: visual mesh with true semicircular openings,
    collision as piers + a beam above the spring line + iron railings."""
    bay = (x1 - x0) / n; spec = ARCH[F]
    centres = [x0 + bay * (i + 0.5) for i in range(n)]
    widths = [spec["w"]] * n; springs = [spec["spring"]] * n
    if portal:                                            # triple-arched portal: wider, taller middle arch
        widths = [1.9, 2.5, 1.9]; springs = [spec["spring"] + 0.2, spec["spring"] + 0.6, spec["spring"] + 0.2]
    holes = [arch_hole(c, w, z, z + sp) for c, w, sp in zip(centres, widths, springs)]
    panel("wall", x0, x1, z, z + wh, holes, face, inward=inward, t=0.6)
    sgn = 1 if inward else -1; yo = face + sgn * 0.6
    ya, yb = min(face, yo), max(face, yo)
    # collision: piers between openings, beam over the openings
    edges = [x0] + [c + w / 2 for c, w in zip(centres, widths)]
    starts = [c - w / 2 for c, w in zip(centres, widths)] + [x1]
    for a, b_ in zip(edges, starts): box(F, "coll", a, b_, ya, yb, z, z + wh, "pier")
    box(F, "coll", x0, x1, ya, yb, z + min(springs), z + wh, "pier")
    for i, (c, w, sp) in enumerate(zip(centres, widths, springs)):
        r = w / 2
        # keystone, hood moulding, fanlight, pilaster on the pier to the left
        ky0, ky1 = (face - 0.1, face) if inward else (face, face + 0.1)
        dbox("trim", c - 0.15, c + 0.15, ky0, ky1, z + sp + r - 0.1, z + sp + r + 0.3)                    # keystone
        half_disc("wood", c, z + sp, r, face + sgn * 0.45, inward)                                        # sunburst fanlight
        dbox("wood", c - r, c + r, (face + sgn * 0.45) - 0.03, (face + sgn * 0.45) + 0.03, z + sp - 0.08, z + sp)  # transom
        if i not in railing_skip and not (portal and F == "FF" and i == 1):
            box(F, "coll", c - r, c + r, (face + sgn * 0.3) - 0.05, (face + sgn * 0.3) + 0.05, z, z + 0.95, "iron")
            dbox("iron", c - r, c + r, (face + sgn * 0.3) - 0.04, (face + sgn * 0.3) + 0.04, z + 0.88, z + 0.95)
            for xb in np.arange(c - r + 0.06, c + r - 0.03, 0.12):
                dbox("iron", xb - 0.012, xb + 0.012, (face + sgn * 0.3) - 0.012, (face + sgn * 0.3) + 0.012, z, z + 0.9)
    for xp in [(a + b_) / 2 for a, b_ in zip(edges, starts)]:                                            # pilasters on every pier
        ky0, ky1 = (face - 0.12, face) if inward else (face, face + 0.12)
        pw = 0.42
        dbox("trim", xp - pw / 2, xp + pw / 2, ky0, ky1, z + 0.15, z + wh - 0.55)
        dbox("trim", xp - pw / 2 - 0.08, xp + pw / 2 + 0.08, ky0 - (0.04 if inward else 0), ky1 + (0 if inward else 0.04), z + wh - 0.75, z + wh - 0.5)   # capital
        dbox("trim", xp - pw / 2 - 0.06, xp + pw / 2 + 0.06, ky0, ky1, z, z + 0.18)                                                                     # base

# ---------------- v5 helpers: lathe-turned parts and parts placed on a radial plane ----------------

# ---------------- site: garden, drive way, plinth ----------------
# v5: ground, river, roads, paths and lawns are built from OpenStreetMap further below (SURROUNDINGS)
box("SITE", "slab", -1, L + 1, PAV_Y[0] - 1.0, PAV_Y[1] + 1.0, 0, PLINTH, "plinth")
box("SITE", "slab", CX - NPORCH_W / 2 - 0.5, CX + NPORCH_W / 2 + 0.5, PAV_Y[1] + 1.0, NPORCH_TO, 0, PLINTH, "plinth")
# v6 west block (Andarmahal), from photos ("The Inner palace of the Nawab women", "2nd building"): two storeys, GF arcade
# and FF colonnade verandas facing the south lawn, wooden louvred screens, balustraded flat roof, a taller pedimented
# pavilion at the east end. Interior not modelled (solid core). Heights assumed slightly lower than the palace (Banglapedia).
wx0, wx1, wy0, wy1, wtop = WEST_BLOCK
W_FF, W_RF = 6.1, 11.3
WP0 = wx1 - 6.6                                                     # east-end pavilion x range [WP0, wx1]
box("WEST", "slab", wx0 - 0.3, wx1 + 0.4, wy0 - 1.3, wy1 + 0.4, 0, PLINTH, "plinth")
box("WEST", "obst", wx0, WP0, wy0 + 3.3, wy1, PLINTH, W_RF - 0.35, "west")                             # core behind the verandas
box("WEST", "obst", WP0, wx1, wy0 - 0.7, wy1, PLINTH, W_RF - 0.35, "west")                             # east pavilion (projects 0.7 m)
box("WEST", "slab", wx0, WP0, wy0, wy0 + 3.3, W_FF - 0.35, W_FF, "slab")                       # first-floor veranda floor
box("WEST", "slab", wx0, wx1, wy0 - 0.7, wy1, W_RF - 0.35, W_RF, "roof")
nb = 13; bw = (WP0 - wx0) / nb
gf_holes = [arch_hole(wx0 + bw * (i + 0.5), bw * 0.62, PLINTH, PLINTH + 2.6) for i in range(nb)]
panel("west", wx0, WP0, PLINTH, W_FF - 0.35, gf_holes, wy0, inward=True, t=0.6)
for i in range(nb + 1):
    xp = wx0 + bw * i; box("WEST", "coll", xp - bw * 0.19, xp + bw * 0.19, wy0, wy0 + 0.6, PLINTH, W_FF - 0.35, "west")
for i in range(nb + 1):                                                                         # FF colonnade
    xp = wx0 + bw * i
    lathe("column", xp, wy0 + 0.3, W_FF, [(0, .28), (.15, .28), (.2, .22), (.3, .2), (4.0, .17), (4.05, .2), (4.2, .26), (4.35, .3)], 12)
    box("WEST", "coll", xp - 0.22, xp + 0.22, wy0 + 0.08, wy0 + 0.52, W_FF, W_RF - 0.35, "column")
    if i < nb:
        box("WEST", "coll", xp + 0.25, xp + bw - 0.25, wy0 + 0.25, wy0 + 0.35, W_FF, W_FF + 0.95, "iron")
        for xb in np.arange(xp + 0.35, xp + bw - 0.3, 0.12): dcyl("iron", xb, wy0 + 0.3, W_FF, W_FF + 0.9, 0.015, 6)
        dbox("wood", xp + 0.3, xp + bw - 0.3, wy0 + 3.25, wy0 + 3.3, W_FF + 0.2, W_RF - 0.8)                  # louvred screens on the back wall
dbox("trim", wx0, WP0, wy0 - 0.15, wy0 + 0.45, W_FF - 0.55, W_FF - 0.35); dbox("trim", wx0 - 0.15, wx1 + 0.15, wy0 - 0.85, wy0 + 0.45, W_RF - 0.55, W_RF - 0.2)
for (xa, xb_, ya) in [(wx0, WP0, wy0), (WP0, wx1, wy0 - 0.7)]:                                  # balustraded parapet with urn pedestals
    panel("west", xa, xb_, W_RF, wtop, [sbox(x - 0.55, W_RF + 0.15, x + 0.55, wtop - 0.15) for x in np.arange(xa + 1.0, xb_ - 0.6, 1.45)], ya, inward=True, t=0.25)
    for x in np.arange(xa + 0.15, xb_, 2.9): urn("trim", x, ya + 0.12, wtop, 0.65)
box("WEST", "coll", wx0, wx1, wy0 - 0.7, wy0 - 0.45, W_RF, wtop, "west")
gb_ = Polygon([(WP0 - 0.1, wtop + 0.3), (wx1 + 0.1, wtop + 0.3), ((WP0 + wx1) / 2, wtop + 1.7)])          # east pavilion pediment
DECOR["west"].append(_to_world_xz(trimesh.creation.extrude_polygon(gb_, 0.3), wy0 - 0.7, True))
dbox("west", WP0, wx1, wy0 - 0.7, wy0 - 0.4, wtop - 0.2, wtop + 0.3); urn("trim", (WP0 + wx1) / 2, wy0 - 0.55, wtop + 1.65, 0.7)
for k, zw in enumerate((PLINTH + 0.6, W_FF + 0.7)):                                             # pavilion windows
    for xw in (WP0 + 1.9, wx1 - 1.9):
        mm = trimesh.creation.extrude_polygon(arch_hole(xw, 1.3, zw, zw + (2.0 if k == 0 else 2.3)), 0.06); DECOR["wood"].append(_to_world_xz(mm, wy0 - 0.7, False))
# ---------------- south portico over the drive way + river stair ----------------
px0, px1 = CX - SPORT_W / 2, CX + SPORT_W / 2
for x in (px0 + 0.45, CX - 2.3, CX + 2.3, px1 - 0.45):                                        # piers along the outer edge
    box("GF", "obst", x - 0.45, x + 0.45, sp_y0, sp_y0 + 0.9, 0, FF - SLAB, "pier")
for x in (px0 + 0.45, px1 - 0.45):                                                            # side piers
    box("GF", "obst", x - 0.45, x + 0.45, (sp_y0 + PAV_Y[0]) / 2 - 0.45, (sp_y0 + PAV_Y[0]) / 2 + 0.45, 0, FF - SLAB, "pier")
box("FF", "slab", px0, px1, sp_y0, BODY_Y[0], FF - SLAB, FF, "slab")
# v6: river stair in two flights with a half-way landing, a bottom landing and a paved apron (2019 aerial: step counts and
# photogrammetric positions). Upper flight 22 risers, landing 2.7 m, lower flight 19 risers, bottom landing, apron 1 riser.
RS_N_UP, RS_N_LO = P["RS_N_UP"], P["RS_N_LO"]
RS_R = FF / (RS_N_UP + RS_N_LO + 2)                     # ~0.153 m risers
RS_T_UP, RS_T_LO = P["RS_T_UP"], P["RS_T_LO"]                       # treads (photogrammetry)
rs_y = {}                                              # key stations along the stair (south is negative y)
rs_y["top"] = sp_y0                                    # portico edge (-9.3)
rs_y["mid0"] = rs_y["top"] - (RS_N_UP - 1) * RS_T_UP   # upper flight lands on the half-way landing
rs_y["mid1"] = rs_y["mid0"] - 2.7
rs_y["bot0"] = rs_y["mid1"] - (RS_N_LO - 1) * RS_T_LO
rs_y["bot1"] = rs_y["bot0"] - 1.0                      # bottom landing (2 risers above the garden)
rs_y["apron"] = rs_y["bot1"] - 2.6                     # apron front, 1 riser above the garden (OSM lawn notch -28.8)
z_mid = FF - RS_N_UP * RS_R
xs0, xs1 = CX - SSTAIR_W / 2, CX + SSTAIR_W / 2
covered = rs_y["top"] - 3.0                                                  # 2nd arch of the covered drive runs under the upper flight
# upper flight: the part over the drive is a sloping slab, the rest solid
n_cov = int(round(3.0 / RS_T_UP))
stairs_n("SITE", xs0, xs1, rs_y["top"] - n_cov * RS_T_UP, rs_y["top"], FF - n_cov * RS_R, FF, n_cov, soffit=0.6) if STAIRS == "steps" else None
stairs_n("SITE", xs0, xs1, rs_y["mid0"], rs_y["top"] - n_cov * RS_T_UP, z_mid, FF - n_cov * RS_R, RS_N_UP - n_cov) if STAIRS == "steps" else \
    stairs_n("SITE", xs0, xs1, rs_y["mid0"], rs_y["top"], z_mid, FF, RS_N_UP)
box("SITE", "slab", xs0, xs1, rs_y["mid1"], rs_y["mid0"], 0, z_mid, "stair")                                  # half-way landing
box("SITE", "obst", xs0, xs1, rs_y["mid0"], covered, 0, z_mid - 0.05, "para")                              # solid masonry under the upper flight; its north face closes the drive arch
stairs_n("SITE", xs0, xs1, rs_y["bot0"], rs_y["mid1"], 2 * RS_R, z_mid, RS_N_LO)
if STAIRS == "steps":
    box("SITE", "slab", xs0, xs1, rs_y["bot1"], rs_y["bot0"], 0, 2 * RS_R, "stair")                          # bottom landing
    box("SITE", "slab", xs0 - 1.2, xs1 + 1.2, rs_y["apron"], rs_y["bot1"], 0, RS_R, "stair")                 # paved apron (wider, lamp posts at its corners)
else:
    stairs_n("SITE", xs0, xs1, rs_y["apron"], rs_y["bot0"], 0.0, 2 * RS_R, 2)                                 # ramp variant: apron + bottom landing as one ramp
    for (ea, eb) in ((xs0 - 1.2, xs0), (xs1, xs1 + 1.2)): box("SITE", "slab", ea, eb, rs_y["apron"], rs_y["bot1"], 0, RS_R, "stair")
# cheek walls: stepped, solid except the arch over the covered drive under the upper flight
for xs in (xs0 - 0.45, xs1):
    segs = [(rs_y["mid0"], rs_y["top"] - 3.0), (rs_y["mid1"], rs_y["mid0"]), (rs_y["bot0"], rs_y["mid1"]), (rs_y["bot1"], rs_y["bot0"])]
    for (ya, yb) in segs:
        for k in range(4):
            y_a = ya + k * (yb - ya) / 4; y_b = ya + (k + 1) * (yb - ya) / 4; ym = (y_a + y_b) / 2
            zt = (FF - (rs_y["top"] - y_b) / RS_T_UP * RS_R if y_b > rs_y["mid0"] else z_mid if y_b > rs_y["mid1"] else
                  max(2 * RS_R, z_mid - (rs_y["mid1"] - y_b) / RS_T_LO * RS_R)) + 0.95
            box("SITE", "coll", xs, xs + 0.45, y_a, y_b, 0, zt, "para")
    box("SITE", "coll", xs, xs + 0.45, rs_y["top"] - 3.0, rs_y["top"], FF - 3.0 / RS_T_UP * RS_R - 0.7, FF + 0.95, "para")   # spandrel over the arch
    def _rt(y):
        if y >= rs_y["mid0"]: return FF - (rs_y["top"] - y) / RS_T_UP * RS_R
        if y >= rs_y["mid1"]: return z_mid
        return max(2 * RS_R, z_mid - (rs_y["mid1"] - y) / RS_T_LO * RS_R)
    yy_ = np.r_[np.linspace(rs_y["bot1"], rs_y["mid1"], 20), np.linspace(rs_y["mid1"], rs_y["mid0"], 4)[1:], np.linspace(rs_y["mid0"], rs_y["top"], 24)[1:]]
    cheek = Polygon([(rs_y["bot1"], 0.0)] + [(y, _rt(y) + 0.95) for y in yy_] + [(rs_y["top"], 0.0)])
    cheek = cheek.difference(arch_hole(rs_y["top"] - 1.5, 2.6, -0.1, FF - 3.0 / RS_T_UP * RS_R - 2.0))
    DECOR["para"].append(_to_world_yz(trimesh.creation.extrude_polygon(cheek.buffer(0), 0.45), xs, True))
# v6 north porch (rear photo): porte-cochere with three arches on the north face (wider centre) and two on each side,
# rusticated piers, first-floor terrace with a cast-iron balustrade between pedestals carrying small finials
NP = (CX - NPORCH_W / 2, CX + NPORCH_W / 2, PAV_Y[1], NPORCH_TO)
z_spring = GF + 2.9
for (f, plane, inward, u0, u1, cs, ws) in [
        (NP[3], "xz", False, NP[0], NP[1], [CX - 2.95, CX, CX + 2.95], [1.9, 3.0, 1.9]),
        (NP[0], "yz", True, NP[2], NP[3], [NP[2] + 2.3, NP[2] + 5.6], [2.4, 2.4]),
        (NP[1], "yz", False, NP[2], NP[3], [NP[2] + 2.3, NP[2] + 5.6], [2.4, 2.4])]:
    holes = [arch_hole(c, w, GF, z_spring + (0.35 if w > 2.5 else 0.0)) for c, w in zip(cs, ws)]
    panel("wall", u0, u1, GF, FF - SLAB, holes, f, plane=plane, inward=inward, t=0.7)
    edges = [u0] + [c + w / 2 for c, w in zip(cs, ws)]; starts = [c - w / 2 for c, w in zip(cs, ws)] + [u1]
    for ea, eb in zip(edges, starts):
        lo, hi = sorted([f, f + (0.7 if inward else -0.7)])
        if plane == "xz": box("GF", "obst", ea, eb, lo, hi, GF, FF - SLAB, "pier")
        else: box("GF", "obst", lo, hi, ea, eb, GF, FF - SLAB, "pier")
    lo, hi = sorted([f, f + (0.7 if inward else -0.7)])
    if plane == "xz": box("GF", "coll", u0, u1, lo, hi, z_spring + 0.35 + 1.5, FF - SLAB, "pier")
    else: box("GF", "coll", lo, hi, u0, u1, z_spring + 1.2, FF - SLAB, "pier")
box("FF", "slab", NP[0], NP[1], BODY_Y[1], NP[3], FF - SLAB, FF, "slab")
for (x0_, x1_, y0_, y1_) in [(NP[0], NP[1], NP[3] - 0.12, NP[3]), (NP[0], NP[0] + 0.12, PAV_Y[1], NP[3]), (NP[1] - 0.12, NP[1], PAV_Y[1], NP[3])]:
    box("FF", "coll", x0_, x1_, y0_, y1_, FF, FF + 1.0, "iron")                                   # cast-iron balustrade (collision; balusters below)
for (x_, y_) in [(NP[0] + 0.3, NP[3] - 0.3), (NP[1] - 0.3, NP[3] - 0.3), (CX - 1.5, NP[3] - 0.3), (CX + 1.5, NP[3] - 0.3),
                 (NP[0] + 0.3, NP[2] + 4.0), (NP[1] - 0.3, NP[2] + 4.0), (NP[0] + 0.3, NP[2] + 0.4), (NP[1] - 0.3, NP[2] + 0.4)]:
    box("FF", "obst", x_ - 0.3, x_ + 0.3, y_ - 0.3, y_ + 0.3, FF, FF + 1.15, "para"); bud("trim", x_, y_, FF + 1.15, 0.45, 0.15)
for xx in np.arange(NP[0] + 0.7, NP[1] - 0.6, 0.13): dcyl("iron", xx, NP[3] - 0.06, FF, FF + 0.95, 0.018, 6)
for yy in np.arange(NP[2] + 0.7, NP[3] - 0.6, 0.13):
    for xx in (NP[0] + 0.06, NP[1] - 0.06): dcyl("iron", xx, yy, FF, FF + 0.95, 0.018, 6)
dbox("wood", NP[0], NP[1], NP[3] - 0.1, NP[3] - 0.02, FF + 0.95, FF + 1.02); dbox("trim", NP[0] - 0.1, NP[1] + 0.1, NP[2], NP[3] + 0.1, FF - SLAB - 0.35, FF - SLAB)
stairs("SITE", CX - 3.0, CX + 3.0, NPORCH_TO, NPORCH_TO + 5.0, 0, PLINTH, "-y")              # north entry ramp

# ---------------- storeys ----------------
def storey(F, z, wh, layout):
    lint = 3.0 if F == "GF" else 3.4
    for outer in (WALL / 2, L - WALL / 2):
        wall(F, PAV_Y[0], PAV_Y[1], outer, "y", z, wh, lintel=lint)
    for (px0_, px1_) in [(0, PAV_W), (L - PAV_W, L)]:
        wall(F, px0_, px1_, PAV_Y[0] + WALL / 2, "x", z, wh, lintel=lint)                       # v4: solid, as in the front photo
        wall(F, px0_, px1_, PAV_Y[1] - WALL / 2, "x", z, wh, lintel=lint)
    bays_w = np.linspace(PAV_W, CB[0], 4); bays_e = np.linspace(CB[1], L - PAV_W, 4)
    doors = [(a + b) / 2 for a, b in zip(bays_w[:-1], bays_w[1:])] + [CX] + [(a + b) / 2 for a, b in zip(bays_e[:-1], bays_e[1:])]
    wall(F, PAV_W, L - PAV_W, yS, "x", z, wh, doors=doors, lintel=lint)
    wall(F, PAV_W, L - PAV_W, yN, "x", z, wh, doors=doors, lintel=lint)
    gf_open = (2,) if F == "GF" else ()                                                      # GF: middle bay open to the plinth
    for (a, b_) in [(PAV_W, CB[0]), (CB[1], L - PAV_W)]:                                      # 5 arched bays per side (front photo)
        arcade(F, z, wh, a, b_, 5, BODY_Y[0], True, railing_skip=gf_open)
        arcade(F, z, wh, a, b_, 5, BODY_Y[1], False, railing_skip=gf_open)
    arcade(F, z, wh, CB[0], CB[1], 3, BODY_Y[0], True, railing_skip=(0, 1, 2), portal=True)   # triple-arched portal (south)
    arcade(F, z, wh, CB[0], CB[1], 3, BODY_Y[1], False, railing_skip=(0, 1, 2), portal=True)  # and north
    # central block: side walls, chamfered square around the round room, stair-hall wall
    for xc in CB:
        wall(F, yS, yN, xc, "y", z, wh, doors=[RR_C[1], 16.25], t=PART, col="part", lintel=lint)
    wall(F, CB[0], CB[1], SQ_Y[0], "x", z, wh, doors=[CX], col="wall", lintel=lint)
    wall(F, CB[0], CB[1], SQ_Y[1], "x", z, wh, doors=[CX], col="wall", lintel=lint)
    for (xa, xb) in [(CB[0], CX - 2.6), (CX + 2.6, CB[1])]:                                   # solid corner fills ("brickwork in the corners")
        for (ya, yb) in [(SQ_Y[0], RR_C[1] - 2.4), (RR_C[1] + 2.4, SQ_Y[1])]:
            box(F, "obst", xa, xb, ya, yb, z, z + wh, "wall")
    ring(F, RR_C[0], RR_C[1], RR_R, WALL, z, z + wh, doors_deg=(0, 90, 180, 270), lintel=lint)
    layout(F, z, wh, lint)

def junctions(F, z, wh, lint, west_rooms, east_rooms):
    for xj, n in ((PAV_W, west_rooms), (L - PAV_W, east_rooms)):
        ys = np.linspace(PAV_Y[0], PAV_Y[1], n + 1)
        ds = sorted(set([round((BODY_Y[0] + yS) / 2, 2), round((yN + BODY_Y[1]) / 2, 2)] +
                        [round((a + b) / 2, 2) for a, b in zip(ys[:-1], ys[1:]) if yS + 1 < (a + b) / 2 < yN - 1]))
        wall(F, PAV_Y[0], PAV_Y[1], xj, "y", z, wh, doors=ds, t=PART, col="part", lintel=lint)

def common_rooms(F, z):
    room(F, "Round room" if F == "GF" else "Rotunda", RR_C[0] - RR_R, RR_C[0] + RR_R, RR_C[1] - RR_R, RR_C[1] + RR_R, z)
    room(F, "Vestibule", CB[0], CB[1], yS, SQ_Y[0], z)
    room(F, "South veranda", PAV_W, L - PAV_W, BODY_Y[0], yS, z); room(F, "North veranda", PAV_W, L - PAV_W, yN, BODY_Y[1], z)

def gf_rooms(F, z, wh, lint):
    junctions(F, z, wh, lint, 5, 3)
    wall(F, PAV_W, CB[0], 15.0, "x", z, wh, doors=[(PAV_W + CB[0]) / 2], t=PART, col="part", lintel=lint)
    room(F, "Darbar hall", PAV_W, CB[0], yS, 15.0, z); room(F, "Billiard room", PAV_W, CB[0], 15.0, yN, z)
    ys = np.linspace(PAV_Y[0], PAV_Y[1], 6)
    for yy in ys[1:-1]: wall(F, 0, PAV_W, yy, "x", z, wh, t=PART, col="part", lintel=lint)
    for i, nm in enumerate(["West room 1", "West room 2", "Strong room", "West room 4", "West room 5"]): room(F, nm, 0, PAV_W, ys[i], ys[i + 1], z)
    wall(F, CB[1], L - PAV_W, 15.0, "x", z, wh, doors=[(CB[1] + L - PAV_W) / 2], t=PART, col="part", lintel=lint)
    room(F, "Dining hall", CB[1], L - PAV_W, yS, 15.0, z)
    xs = np.linspace(CB[1], L - PAV_W, 4)
    for xx in xs[1:-1]: wall(F, 15.0, yN, xx, "y", z, wh, t=PART, col="part", lintel=lint)
    for i in range(3): room(F, f"East square room {i + 1}", xs[i], xs[i + 1], 15.0, yN, z)
    ye = np.linspace(PAV_Y[0], PAV_Y[1], 4)
    for yy in ye[1:-1]: wall(F, L - PAV_W, L, yy, "x", z, wh, t=PART, col="part", lintel=lint)
    for i in range(3): room(F, f"East square room {i + 4}", L - PAV_W, L, ye[i], ye[i + 1], z)
    room(F, "Grand staircase hall", CB[0], CB[1], SQ_Y[1], yN - PART / 2, z)        # v6: whole hall incl. the imperial stair
    common_rooms(F, z)

def ff_rooms(F, z, wh, lint):
    junctions(F, z, wh, lint, 4, 4)
    wall(F, PAV_W, CB[0], 15.0, "x", z, wh, doors=[(PAV_W + CB[0]) / 2], t=PART, col="part", lintel=lint)
    room(F, "Jalsaghar", PAV_W, CB[0], yS, 15.0, z); room(F, "Hindustani room", PAV_W, CB[0], 15.0, yN, z)
    ys = np.linspace(PAV_Y[0], PAV_Y[1], 5)
    for yy in ys[1:-1]: wall(F, 0, PAV_W, yy, "x", z, wh, t=PART, col="part", lintel=lint)
    for i in range(4): room(F, f"West square room {i + 1}", 0, PAV_W, ys[i], ys[i + 1], z)
    wall(F, CB[1], L - PAV_W, 15.0, "x", z, wh, doors=[(CB[1] + L - PAV_W) / 2], t=PART, col="part", lintel=lint)
    room(F, "Drawing room", CB[1], L - PAV_W, yS, 15.0, z)
    xm = (CB[1] + L - PAV_W) / 2
    wall(F, 15.0, yN, xm, "y", z, wh, doors=[19.2], t=PART, col="part", lintel=lint)
    room(F, "Library", CB[1], xm, 15.0, yN, z); room(F, "Card room", xm, L - PAV_W, 15.0, yN, z)
    for yy in ys[1:-1]: wall(F, L - PAV_W, L, yy, "x", z, wh, t=PART, col="part", lintel=lint)
    for i in range(4): room(F, f"East square room {i + 1}", L - PAV_W, L, ys[i], ys[i + 1], z)
    room(F, "Grand staircase landing", CB[0], CB[1], SQ_Y[1], ST_Y0, z)
    room(F, "River stair landing", px0, px1, sp_y0, BODY_Y[0], z)
    room(F, "North porch terrace", CX - NPORCH_W / 2, CX + NPORCH_W / 2, BODY_Y[1], NPORCH_TO, z)
    common_rooms(F, z)

storey("GF", GF, FF - SLAB - GF, gf_rooms)
storey("FF", FF, RF - SLAB - FF, ff_rooms)

# v6 grand staircase: imperial plan (museum photos, galleries 5 and 15): one wide central flight up to a half landing
# against the north wall, then two narrower return flights to the first-floor gallery; cast-iron balustrades.
ST_C_W, ST_GAP = 3.4, 0.3
ST_IN = (CB[0] + PART / 2, CB[1] - PART / 2)                                                 # inner faces of the stair-hall side walls
fA = (CX - ST_C_W / 2, CX + ST_C_W / 2)                                                      # central flight
fW = (ST_IN[0], fA[0] - ST_GAP); fE = (fA[1] + ST_GAP, ST_IN[1])                              # return flights run against the side walls
fB = fE
z_half = (GF + FF) / 2
n_half = int(round((z_half - GF) / 0.162))
stairs_n("GF", fA[0], fA[1], ST_C0, ST_LAND, GF, z_half, n_half)
box("GF", "slab", fW[0], fE[1], ST_LAND, yN - PART / 2, z_half - 0.3, z_half, "stair")      # half landing across the hall
for (q0, q1) in (fW, fE):
    stairs_n("GF", q0, q1, ST_LAND, ST_Y0, z_half, FF, n_half, soffit=0.5)                   # return flights rise southwards over the GF
for (q0, q1) in ((fA[0] - ST_GAP, fA[0]), (fA[1], fA[1] + ST_GAP)):                           # strings/balustrades between the flights
    box("GF", "coll", q0 + 0.05, q1 - 0.05, ST_C0, ST_LAND, GF, FF + 1.0, "iron")
# first-floor slab with the stairwell opening (over all three flights and the landing)
hole = (ST_IN[0], ST_IN[1], ST_Y0, yN - PART / 2)
def slab_parts():
    parts = [(0, PAV_W, PAV_Y[0], PAV_Y[1]), (L - PAV_W, L, PAV_Y[0], PAV_Y[1]), (PAV_W, L - PAV_W, BODY_Y[0], BODY_Y[1])]
    hx0, hx1, hy0, hy1 = hole
    for (x0, x1, y0, y1) in parts:
        if x0 <= hx0 and hx1 <= x1 and y0 <= hy0 and hy1 <= y1:
            box("FF", "slab", x0, x1, y0, hy0, FF - SLAB, FF, "slab"); box("FF", "slab", x0, x1, hy1, y1, FF - SLAB, FF, "slab")
            box("FF", "slab", x0, hx0, hy0, hy1, FF - SLAB, FF, "slab"); box("FF", "slab", hx1, x1, hy0, hy1, FF - SLAB, FF, "slab")
        else: box("FF", "slab", x0, x1, y0, y1, FF - SLAB, FF, "slab")
slab_parts()
box("FF", "coll", fW[1], fE[0], ST_Y0 - 0.15, ST_Y0, FF, FF + 1.0, "iron")                   # gallery balustrade over the central flight
def rail_line(x0, y0, z0, x1, y1, z1, h=0.95, step=0.13):
    """visible cast-iron balusters + mahogany handrail along a (possibly sloping) line"""
    ln = math.hypot(x1 - x0, y1 - y0)
    for f in np.arange(0.5 * step / ln, 1.0, step / ln):
        zz = z0 + f * (z1 - z0); dcyl("iron", x0 + f * (x1 - x0), y0 + f * (y1 - y0), zz, zz + h, 0.018, 6)
    m = trimesh.creation.box(extents=(math.hypot(ln, z1 - z0), 0.08, 0.07))
    m.apply_transform(trimesh.transformations.rotation_matrix(-math.atan2(z1 - z0, ln), (0, 1, 0)))
    m.apply_transform(trimesh.transformations.rotation_matrix(math.atan2(y1 - y0, x1 - x0), (0, 0, 1)))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2 + h + 0.03)); DECOR["wood"].append(m)
# return flights: inner balustrades (they rise southwards from the half landing), landing edge, stair-hole sides
for xq in (fW[1] - 0.05, fE[0] + 0.05): rail_line(xq, ST_LAND, z_half, xq, ST_Y0, FF)
rail_line(fW[1], ST_Y0 - 0.075, FF, fE[0], ST_Y0 - 0.075, FF)
# cast-iron balusters with vine-leaf panels (visual), mahogany handrails
for (q0, q1, za, zb) in [(fA[0] - ST_GAP / 2, None, GF, z_half), (fA[1] + ST_GAP / 2, None, GF, z_half)]:
    for yy in np.arange(ST_C0 + 0.1, ST_LAND, 0.13):
        zz = za + (zb - za) * (yy - ST_C0) / (ST_LAND - ST_C0); dcyl("iron", q0, yy, zz, zz + 0.95, 0.02, 6)
    m = trimesh.creation.box(extents=(0.08, math.hypot(ST_LAND - ST_C0, zb - za), 0.07)); m.apply_transform(trimesh.transformations.rotation_matrix(math.atan2(zb - za, ST_LAND - ST_C0), (1, 0, 0)))
    m.apply_translation((q0, (ST_C0 + ST_LAND) / 2, (za + zb) / 2 + 1.0)); DECOR["wood"].append(m)
# wall-side handrails on the return flights (mahogany on brackets)
for xq in (ST_IN[0] + 0.06, ST_IN[1] - 0.06):
    m = trimesh.creation.box(extents=(0.07, math.hypot(ST_LAND - ST_Y0, FF - z_half), 0.06)); m.apply_transform(trimesh.transformations.rotation_matrix(-math.atan2(FF - z_half, ST_LAND - ST_Y0), (1, 0, 0)))
    m.apply_translation((xq, (ST_Y0 + ST_LAND) / 2, (z_half + FF) / 2 + 0.9)); DECOR["wood"].append(m)
# first-floor veranda balustrades
for xx in (px0, px1 - 0.15): box("FF", "obst", xx, xx + 0.15, sp_y0, PAV_Y[0], FF, FF + 1.0, "para")
for (a, b) in [(px0, CX - SSTAIR_W / 2), (CX + SSTAIR_W / 2, px1)]: box("FF", "obst", a, b, sp_y0, sp_y0 + 0.15, FF, FF + 1.0, "para")

# ---------------- v6 interiors (museum photos; Banglapedia; Daily Star) ----------------
# exposed dark timber joists under the slabs of both verandas on both floors (corridor photos)
for (zc, yv0, yv1) in [(FF - SLAB, BODY_Y[0] + 0.6, yS - PART / 2), (FF - SLAB, yN + PART / 2, BODY_Y[1] - 0.6),
                       (RF - SLAB, BODY_Y[0] + 0.6, yS - PART / 2), (RF - SLAB, yN + PART / 2, BODY_Y[1] - 0.6)]:
    for xj in np.arange(PAV_W + 0.5, L - PAV_W - 0.3, 0.5):
        if CB[0] - 0.1 < xj < CB[1] + 0.1: continue
        dbox("beam", xj - 0.06, xj + 0.06, yv0, yv1, zc - 0.2, zc)
    for yb_ in (yv0 + 0.1, yv1 - 0.1): dbox("beam", PAV_W, L - PAV_W, yb_ - 0.12, yb_ + 0.12, zc - 0.32, zc)
# wooden vaulted false ceilings in the Jalsaghar and the Drawing room, rising into the raised roofs (Banglapedia:
# "vaulted artificial ceilings, made of wood"); segmental barrel vault spanning north-south, coffered panels (visual)
for (hx0, hx1, hy0, hy1) in HALLS:
    span = (hy1 - hy0) - 0.6; rise = HALL_BOX_TOP - 0.45 - (RF - SLAB); Rv = (span ** 2 / 4 + rise ** 2) / (2 * rise)
    yc_ = (hy0 + hy1) / 2; zc_ = RF - SLAB + rise - Rv
    ang = math.asin(span / 2 / Rv); arc = np.linspace(-ang, ang, 26)
    outer_ = [(yc_ + Rv * math.sin(t), zc_ + Rv * math.cos(t)) for t in arc]
    inner_ = [(yc_ + (Rv - 0.12) * math.sin(t), zc_ + (Rv - 0.12) * math.cos(t)) for t in arc[::-1]]
    vault = Polygon(outer_ + inner_)
    m = trimesh.creation.extrude_polygon(vault, hx1 - hx0 - 0.6); DECOR["vault"].append(_to_world_yz(m, hx0 + 0.3, True))
    for xr in np.arange(hx0 + 0.3, hx1 - 0.2, 1.4):                                                       # transverse ribs
        rib_ = Polygon([(yc_ + (Rv - 0.12) * math.sin(t), zc_ + (Rv - 0.12) * math.cos(t)) for t in arc] +
                       [(yc_ + (Rv - 0.3) * math.sin(t), zc_ + (Rv - 0.3) * math.cos(t)) for t in arc[::-1]])
        DECOR["beam"].append(_to_world_yz(trimesh.creation.extrude_polygon(rib_, 0.12), xr, True))
    for yy in (hy0 + 0.3, hy1 - 0.3): dbox("trim", hx0 + 0.3, hx1 - 0.3, yy - 0.15, yy + 0.15, RF - SLAB - 0.35, RF - SLAB)   # cornice
# Dining hall floor of white, green and yellow ceramic tiles (Wikipedia / museum gallery 3)
flat("tiles", sbox(CB[1] + 0.25, yS + 0.25, L - PAV_W - 0.25, 15.0 - 0.25), GF + 0.002, GF + 0.012)
# round room: octagonal ceiling cornice from the squinches (Banglapedia) on both floors (visual)
for zz in (FF - SLAB, RF - SLAB):
    m = trimesh.creation.extrude_polygon(Point(RR_C).buffer(RR_R + 0.05, 8).difference(Point(RR_C).buffer(RR_R - 0.35, 8)), 0.35)
    m.apply_translation((0, 0, zz - 0.35)); DECOR["trim"].append(m)

# ---------------- roof, parapets, turrets ----------------
# v6 roof (2019 aerial, Google Earth 2/2026, photogrammetry): dark grey deck; two raised roofs (top ~15.0 m) over the
# first-floor Jalsaghar and Drawing room, which hold their wooden vaulted ceilings; the drum stands on the main deck.
box("ROOF", "slab", 0, PAV_W, PAV_Y[0], PAV_Y[1], RF - SLAB, RF, "roof"); box("ROOF", "slab", L - PAV_W, L, PAV_Y[0], PAV_Y[1], RF - SLAB, RF, "roof")
_bx = [PAV_W, HALLS[0][0], HALLS[0][1], HALLS[1][0], HALLS[1][1], L - PAV_W]
box("ROOF", "slab", PAV_W, L - PAV_W, BODY_Y[0], yS, RF - SLAB, RF, "roof"); box("ROOF", "slab", PAV_W, L - PAV_W, 15.0, BODY_Y[1], RF - SLAB, RF, "roof")
for (xa, xb) in [(_bx[0], _bx[1]), (_bx[2], _bx[3]), (_bx[4], _bx[5])]: box("ROOF", "slab", xa, xb, yS, 15.0, RF - SLAB, RF, "roof")
for (hx0, hx1, hy0, hy1) in HALLS:
    for (wx0, wx1, wy0, wy1) in [(hx0, hx1, hy0, hy0 + 0.3), (hx0, hx1, hy1 - 0.3, hy1), (hx0, hx0 + 0.3, hy0, hy1), (hx1 - 0.3, hx1, hy0, hy1)]:
        box("ROOF", "obst", wx0, wx1, wy0, wy1, RF - SLAB, HALL_BOX_TOP, "roof")
    for (wx0, wx1, wy0, wy1) in [(hx0 + 0.3, hx1 - 0.3, hy0 + 0.3, hy0 + 0.32), (hx0 + 0.3, hx1 - 0.3, hy1 - 0.32, hy1 - 0.3),
                                 (hx0 + 0.3, hx0 + 0.32, hy0 + 0.3, hy1 - 0.3), (hx1 - 0.32, hx1 - 0.3, hy0 + 0.3, hy1 - 0.3)]:
        dbox("part", wx0, wx1, wy0, wy1, RF - SLAB, HALL_BOX_TOP - 0.3)                                  # limewashed inner face
    box("ROOF", "slab", hx0, hx1, hy0, hy1, HALL_BOX_TOP - 0.3, HALL_BOX_TOP, "roof")
    for (cx0, cx1, cy0, cy1) in [(hx0 - 0.08, hx1 + 0.08, hy0 - 0.08, hy0 + 0.3), (hx0 - 0.08, hx1 + 0.08, hy1 - 0.3, hy1 + 0.08),
                                 (hx0 - 0.08, hx0 + 0.3, hy0, hy1), (hx1 - 0.3, hx1 + 0.08, hy0, hy1)]:
        dbox("trim", cx0, cx1, cy0, cy1, HALL_BOX_TOP - 0.05, HALL_BOX_TOP + 0.12)                        # coping only
CD = (CX - 0.8, CX + 0.8, 0, 0)
# v6: two roof stair housings with two doors each, NW and NE (2019 aerial; size assumed)
RHS = [(L - PAV_W - 4.2, L - PAV_W - 0.8, BODY_Y[1] - 4.2, BODY_Y[1] - 0.8, RF + 2.7), (PAV_W + 0.8, PAV_W + 4.2, BODY_Y[1] - 4.2, BODY_Y[1] - 0.8, RF + 2.7)]
RH = RHS[0]
for rh in RHS: box("ROOF", "obst", rh[0], rh[1], rh[2], rh[3], RF, rh[4], "wall")
# v6: lift shaft against the north front, west of the porch (rear photo, 2019 aerial); modern addition, size assumed
SHAFT = (CB[0] - 2.65, CB[0] - 0.15, BODY_Y[1] + 0.05, BODY_Y[1] + 2.45, 17.2)
box("SITE", "obst", SHAFT[0], SHAFT[1], SHAFT[2], SHAFT[3], PLINTH, SHAFT[4], "shaft")
dbox("cap", SHAFT[0] - 0.15, SHAFT[1] + 0.15, SHAFT[2] - 0.15, SHAFT[3] + 0.15, SHAFT[4], SHAFT[4] + 0.3)
def parapet(x0, x1, y0, y1, top):
    box("ROOF", "coll", x0, x1, y0, y1, RF, top, "para")
for y in (PAV_Y[0], PAV_Y[1] - 0.25):                                                          # pavilions: lower parapet
    parapet(0, PAV_W, y, y + 0.25, PAV_PARAPET_TOP); parapet(L - PAV_W, L, y, y + 0.25, PAV_PARAPET_TOP)
parapet(0, 0.25, PAV_Y[0], PAV_Y[1], PAV_PARAPET_TOP); parapet(L - 0.25, L, PAV_Y[0], PAV_Y[1], PAV_PARAPET_TOP)
parapet(PAV_W, L - PAV_W, BODY_Y[0], BODY_Y[0] + 0.3, PARAPET_TOP); parapet(PAV_W, L - PAV_W, BODY_Y[1] - 0.3, BODY_Y[1], PARAPET_TOP)
for xj in (PAV_W, L - PAV_W):                                                                  # body side returns
    parapet(xj - 0.15, xj + 0.15, PAV_Y[0], BODY_Y[0] + 0.3, PARAPET_TOP); parapet(xj - 0.15, xj + 0.15, BODY_Y[1] - 0.3, PAV_Y[1], PARAPET_TOP)
def turret(xc, yc, size, big, out_x, out_y):
    """square corner turret rising through the pavilion parapet: arched niche on the outer faces, moulded cap,
    small square base and onion-bud finial; outer-corner turrets carry two extra small buds (2019 aerial)."""
    h0, h1 = RF, PAV_PARAPET_TOP + 0.35
    box("ROOF", "obst", xc - size / 2, xc + size / 2, yc - size / 2, yc + size / 2, h0, h1, "turret")
    for (face, plane, inward, u) in [(yc + out_y * size / 2, "xz", out_y < 0, xc), (xc + out_x * size / 2, "yz", out_x < 0, yc)]:
        niche = arch_hole(u, size * 0.45, h1 - 1.45, h1 - 0.75)
        m = trimesh.creation.extrude_polygon(niche, 0.03)
        DECOR["niche"].append(_to_world_xz(m, face + (0.0 if inward else 0.0), not inward) if plane == "xz" else _to_world_yz(m, face, not inward))
    dbox("trim", xc - size / 2 - 0.12, xc + size / 2 + 0.12, yc - size / 2 - 0.12, yc + size / 2 + 0.12, h1, h1 + 0.18)
    dbox("trim", xc - size * 0.32, xc + size * 0.32, yc - size * 0.32, yc + size * 0.32, h1 + 0.18, h1 + 0.45)
    bud("trim", xc, yc, h1 + 0.45, 1.0 if big else 0.85, 0.36 if big else 0.3)
    if big:
        for (dx, dy) in [(out_x * size * 0.42, -out_y * size * 0.0 + out_y * size * 0.42), (out_x * size * 0.42, -out_y * size * 0.42)]:
            bud("trim", xc + dx, yc + dy, h1 + 0.18, 0.5, 0.16)
for (px_out, px_in, sx_) in [(0.0, PAV_W, 1), (L, L - PAV_W, -1)]:
    for (py, sy_) in [(PAV_Y[0], 1), (PAV_Y[1], -1)]:
        turret(px_out + sx_ * 0.7, py + sy_ * 0.7, 1.4, True, -sx_, -sy_)          # outer corner
        turret(px_in - sx_ * 0.55, py + sy_ * 0.55, 1.1, False, sx_, -sy_)        # junction corner
for sx in (CB[0], CB[1]):                                                                      # pinnacles flanking the central bay (both fronts)
    for sy in (BODY_Y[0] + 0.3, BODY_Y[1] - 0.3):
        box("ROOF", "obst", sx - 0.45, sx + 0.45, sy - 0.45, sy + 0.45, RF, PARAPET_TOP + 0.6, "turret")
        dbox("trim", sx - 0.55, sx + 0.55, sy - 0.55, sy + 0.55, PARAPET_TOP + 0.6, PARAPET_TOP + 0.75)
        urn("trim", sx, sy, PARAPET_TOP + 0.75, 1.0)                                              # v5: urn on the attic corner pedestal
for RH in RHS:                                                                         # cornice, parapet, two doors on the south face
    dbox("trim", RH[0] - 0.12, RH[1] + 0.12, RH[2] - 0.12, RH[3] + 0.12, RH[4] - 0.3, RH[4] - 0.08)
    dbox("trim", RH[0], RH[1], RH[2], RH[2] + 0.15, RH[4], RH[4] + 0.5); dbox("trim", RH[0], RH[1], RH[3] - 0.15, RH[3], RH[4], RH[4] + 0.5)
    dbox("trim", RH[0], RH[0] + 0.15, RH[2], RH[3], RH[4], RH[4] + 0.5); dbox("trim", RH[1] - 0.15, RH[1], RH[2], RH[3], RH[4], RH[4] + 0.5)
    for xd in (RH[0] + (RH[1] - RH[0]) * 0.28, RH[0] + (RH[1] - RH[0]) * 0.72):
        mm = trimesh.creation.extrude_polygon(sbox(xd - 0.45, RF, xd + 0.45, RF + 2.0), 0.05); DECOR["wood"].append(_to_world_xz(mm, RH[2], False))
LEVELS = dict(GARDEN=0.0, PLINTH=PLINTH, GF=GF, HALF_LANDING=z_half, FF=FF, ROOF=RF, DRUM_DOOR_SILL=PLINTH_TOP,
              PARAPET=PARAPET_TOP, PAVILION_PARAPET=PAV_PARAPET_TOP, HALL_ROOFS=HALL_BOX_TOP, ENTABLATURE_TOP=ENT_TOP, DOME_BASE=DOME_BASE,
              FINIAL_TOP=FINIAL_TOP, SPIKE_TIP=DOME_TOP, RIVER_STAIR_LANDING=round(z_mid, 3), RIVER_WATER=WATER_Z)

# ---------------- v4: cornices, pierced parapets, pavilion detail, stair furniture ----------------
def faces_x(y_out, y_in):          # helper: outward-projecting box range for a long face at y_out
    return (y_out - 0.35, y_out) if y_in > y_out else (y_out, y_out + 0.35)
for (fy, fin) in [(BODY_Y[0], True), (BODY_Y[1], False)]:
    yo0, yo1 = faces_x(fy, fy + (1 if fin else -1))
    for zc in (FF - 0.45, RF - 0.35):                                              # floor cornice and roof cornice
        dbox("trim", PAV_W, L - PAV_W, yo0, yo1, zc, zc + 0.35 if zc < RF - 1 else zc + 0.5)
    # parapet: solid band pierced by a row of small round openings (front photo)
    holes = [Point(x, RF + 1.15).buffer(0.17, 12) for x in np.arange(PAV_W + 0.6, L - PAV_W - 0.4, 0.82)
             if not (CB[0] - 0.3 < x < CB[1] + 0.3)]
    panel("wall", PAV_W, L - PAV_W, RF + 0.15, PARAPET_TOP - 0.25, holes, fy, inward=fin, t=0.3)
    dbox("trim", PAV_W, L - PAV_W, *(sorted([fy, fy + (0.45 if fin else -0.45)])), PARAPET_TOP - 0.25, PARAPET_TOP)
    for x in np.linspace(PAV_W, CB[0], 6)[1:-1].tolist() + np.linspace(CB[1], L - PAV_W, 6)[1:-1].tolist():   # parapet pedestals with urns
        yy = fy + (0.15 if fin else -0.15)
        dbox("trim", x - 0.25, x + 0.25, yy - 0.25, yy + 0.25, RF + 0.15, PARAPET_TOP + 0.25)
        bud("trim", x, yy, PARAPET_TOP + 0.25, 0.6, 0.2)
# central block above the roof: raised attic with balustrade panels under the drum (front photo)
ATT_TOP = PARAPET_TOP + 0.9
for (fy, fin) in [(BODY_Y[0], True), (BODY_Y[1], False)]:
    sgn = 1 if fin else -1
    if fin:
        # v5: one long opening filled with vase balusters (front photo), top rail and plinth part of the panel
        panel("wall", CB[0], CB[1], RF, ATT_TOP, [sbox(CB[0] + 0.9, RF + 1.25, CB[1] - 0.9, ATT_TOP - 0.45)], fy, inward=fin, t=0.4)
        box("ROOF", "coll", CB[0] + 0.9, CB[1] - 0.9, *sorted([fy, fy + sgn * 0.4]), RF + 1.25, ATT_TOP - 0.45, "para")
        for xb in np.arange(CB[0] + 1.05, CB[1] - 0.95, 0.27):
            baluster("trim", xb, fy + sgn * 0.2, RF + 1.25, ATT_TOP - 0.45 - (RF + 1.25))
        dbox("trim", CB[0], CB[1], *sorted([fy - sgn * 0.08, fy + sgn * 0.45]), ATT_TOP - 0.12, ATT_TOP)          # coping
        # v5: scrolled crest over the triple portal (front photo): ogee gable with volutes, oculus and urn
        yy = fy - sgn * 0.02
        crest = unary_union([Polygon([(CX - 1.9, ATT_TOP), (CX - 1.45, ATT_TOP + 0.35), (CX - 0.9, ATT_TOP + 0.55), (CX - 0.55, ATT_TOP + 0.95),
                                      (CX - 0.3, ATT_TOP + 1.25), (CX, ATT_TOP + 1.35), (CX + 0.3, ATT_TOP + 1.25), (CX + 0.55, ATT_TOP + 0.95),
                                      (CX + 0.9, ATT_TOP + 0.55), (CX + 1.45, ATT_TOP + 0.35), (CX + 1.9, ATT_TOP)]),
                             Point(CX - 1.55, ATT_TOP + 0.3).buffer(0.26, 16), Point(CX + 1.55, ATT_TOP + 0.3).buffer(0.26, 16)])
        crest = crest.difference(Point(CX, ATT_TOP + 0.62).buffer(0.26, 20))
        mm = trimesh.creation.extrude_polygon(crest, 0.3); DECOR["wall"].append(_to_world_xz(mm, yy, fin))
        mm = trimesh.creation.extrude_polygon(Point(CX, ATT_TOP + 0.62).buffer(0.34, 20).difference(Point(CX, ATT_TOP + 0.62).buffer(0.26, 20)), 0.36)
        DECOR["trim"].append(_to_world_xz(mm, yy - sgn * 0.03, fin))
        for xv in (CX - 1.55, CX + 1.55):
            mm = trimesh.creation.extrude_polygon(Point(xv, ATT_TOP + 0.3).buffer(0.14, 12), 0.36); DECOR["trim"].append(_to_world_xz(mm, yy - sgn * 0.03, fin))
        urn("trim", CX, yy + sgn * 0.15, ATT_TOP + 1.3, 0.75)
    else:
        # v6 north front: triangular pediment over the central block, raking cornices and a round medallion (rear photo)
        panel("wall", CB[0], CB[1], RF, PARAPET_TOP - 0.1, [], fy, inward=fin, t=0.4)
        box("ROOF", "coll", CB[0], CB[1], fy - 0.4, fy, RF, PARAPET_TOP - 0.1, "para")
        apex = PARAPET_TOP + 2.0
        tri = Polygon([(CB[0] - 0.2, PARAPET_TOP - 0.1), (CB[1] + 0.2, PARAPET_TOP - 0.1), (CX, apex)])
        DECOR["wall"].append(_to_world_xz(trimesh.creation.extrude_polygon(tri, 0.4), fy, fin))
        for (p0, p1) in [((CB[0] - 0.35, PARAPET_TOP - 0.2), (CX, apex + 0.2)), ((CX, apex + 0.2), (CB[1] + 0.35, PARAPET_TOP - 0.2))]:
            rk = LineString([p0, p1]).buffer(0.13, cap_style=2)
            DECOR["trim"].append(_to_world_xz(trimesh.creation.extrude_polygon(rk, 0.55), fy + 0.12, fin))
        dbox("trim", CB[0] - 0.35, CB[1] + 0.35, fy - 0.12, fy + 0.45, PARAPET_TOP - 0.25, PARAPET_TOP - 0.05)
        med = Point(CX, (PARAPET_TOP + apex) / 2 - 0.1).buffer(0.55, 24).difference(Point(CX, (PARAPET_TOP + apex) / 2 - 0.1).buffer(0.4, 24))
        DECOR["trim"].append(_to_world_xz(trimesh.creation.extrude_polygon(med, 0.5), fy + 0.08, fin))
        urn("trim", CX, fy - 0.2, apex + 0.15, 0.6)
    for xx in (CB[0], CB[1]):                                                       # paired giant pilasters at the central block corners
        for dx in (-0.35, 0.35):
            yy0, yy1 = sorted([fy, fy - (0.18 if fin else -0.18)])
            dbox("trim", xx + dx - 0.2, xx + dx + 0.2, yy0, yy1, GF, PARAPET_TOP + 0.6)
# pavilions: shutters, canopies, blind-arcade parapet, curved gable, corner pinnacles
for (pv0, pv1) in [(0, PAV_W), (L - PAV_W, L)]:
    pc = (pv0 + pv1) / 2
    for (fy, fin) in [(PAV_Y[0], True), (PAV_Y[1], False)]:
        sgn = 1 if fin else -1
        sh0, sh1 = sorted([fy, fy - sgn * 0.05])
        for wx in (pv0 + 2.1, pv1 - 2.1):
            # first floor: rectangular louvred shutters + sloping canopy
            dbox("wood", wx - 0.7, wx + 0.7, sh0, sh1, FF + 0.7, FF + 3.4)
            for zz in np.arange(FF + 0.8, FF + 3.35, 0.14): dbox("glass", wx - 0.65, wx + 0.65, *(sorted([fy - sgn * 0.05, fy - sgn * 0.07])), zz, zz + 0.03)
            c0, c1 = sorted([fy, fy - sgn * 0.8])
            m = trimesh.creation.box(extents=(1.8, 0.8, 0.08)); m.apply_transform(trimesh.transformations.rotation_matrix(sgn * 0.35, (1, 0, 0)))
            m.apply_translation((wx, (c0 + c1) / 2, FF + 3.75)); DECOR["wood"].append(m)
            # ground floor: arched shutters
            poly = arch_hole(wx, 1.4, GF + 0.3, GF + 2.5)
            mm = trimesh.creation.extrude_polygon(poly, 0.05); DECOR["wood"].append(_to_world_xz(mm, fy, not fin))
            dbox("trim", wx - 0.15, wx + 0.15, *(sorted([fy, fy - sgn * 0.1])), GF + 3.1, GF + 3.5)
        yo0, yo1 = sorted([fy, fy - sgn * 0.35])
        for zc in (FF - 0.45, RF - 0.35): dbox("trim", pv0, pv1, yo0, yo1, zc, zc + 0.4)
        holes = [arch_hole(x, 0.5, RF + 0.45, RF + 1.1) for x in np.arange(pv0 + 0.7, pv1 - 0.5, 0.75)]
        panel("wall", pv0, pv1, RF + 0.05, PAV_PARAPET_TOP, holes, fy, inward=fin, t=0.25)               # blind arcade
        dbox("niche", pv0 + 0.3, pv1 - 0.3, *sorted([fy + sgn * 0.25, fy + sgn * 0.3]), RF + 0.4, RF + 1.4)                # back of the blind niches
        gb = PAV_PARAPET_TOP; Rg = 2.2                                                   # segmental gable rising ~0.95 m over 3.6 m
        g = Point(pc, gb - math.sqrt(Rg ** 2 - 1.8 ** 2)).buffer(Rg, 48).intersection(sbox(pc - 1.8, gb, pc + 1.8, gb + 1.2))
        g = unary_union([g, sbox(pc - 1.9, gb - 0.3, pc + 1.9, gb + 0.05)])
        mm = trimesh.creation.extrude_polygon(g, 0.3); DECOR["wall"].append(_to_world_xz(mm, fy, fin))  # curved gable
        dsph("trim", pc, fy + sgn * 0.15, PAV_PARAPET_TOP + 1.15, 0.18)
    for xface, xin in ((pv0, True), (pv1, False)) if pv0 == 0 else ((pv1, False),):                  # end faces: 3 windows per floor
        if (pv0 == 0 and xface != 0): continue
        for wy in np.linspace(PAV_Y[0] + 5, PAV_Y[1] - 5, 3):
            x0_, x1_ = sorted([xface, xface + (-0.05 if xin else 0.05)])
            dbox("wood", x0_, x1_, wy - 0.7, wy + 0.7, FF + 0.7, FF + 3.4)
            poly = arch_hole(wy, 1.4, GF + 0.3, GF + 2.5)
            mm = trimesh.creation.extrude_polygon(poly, 0.05); DECOR["wood"].append(_to_world_yz(mm, xface, not xin))
# v6 river stair furniture: coping + cast-iron railing following the two flights; lamp posts at the top landing, on
# pedestals at the half-way landing and at the apron corners (2019 aerial, SE drone photo)
def rs_top(y):
    if y >= rs_y["mid0"]: return FF - (rs_y["top"] - y) / RS_T_UP * RS_R
    if y >= rs_y["mid1"]: return z_mid
    return max(2 * RS_R, z_mid - (rs_y["mid1"] - y) / RS_T_LO * RS_R)
def lamp_post(x, y, z):
    dcyl("iron", x, y, z, z + 3.2, 0.07, 8); dcyl("iron", x, y, z, z + 0.5, 0.16, 8)
    dsph("glass", x, y, z + 3.4, 0.2); dcyl("iron", x, y, z + 3.55, z + 3.75, 0.05, 6)
for xs in (xs0 - 0.225, xs1 + 0.225):
    prof_y = np.linspace(rs_y["bot1"], rs_y["top"], 160)
    for ya, yb in zip(prof_y[:-1], prof_y[1:]):
        za, zb = rs_top(ya) + 0.95, rs_top(yb) + 0.95
        m = trimesh.creation.box(extents=(0.55, math.hypot(yb - ya, zb - za) + 0.01, 0.1)); m.apply_transform(trimesh.transformations.rotation_matrix(math.atan2(zb - za, yb - ya), (1, 0, 0)))
        m.apply_translation((xs, (ya + yb) / 2, (za + zb) / 2 + 0.05)); DECOR["trim"].append(m)                            # pink coping
        m = trimesh.creation.box(extents=(0.06, math.hypot(yb - ya, zb - za) + 0.01, 0.06)); m.apply_transform(trimesh.transformations.rotation_matrix(math.atan2(zb - za, yb - ya), (1, 0, 0)))
        m.apply_translation((xs, (ya + yb) / 2, (za + zb) / 2 + 0.95)); DECOR["wood"].append(m)                             # varnished top rail (orange-brown)
    for yy in np.arange(rs_y["bot1"] + 0.1, rs_y["top"], 0.14):
        zz = rs_top(yy) + 1.0; dcyl("iron", xs, yy, zz, zz + 0.85, 0.018, 6)
    for (yy, zz) in [(rs_y["top"] + 0.4, FF), (rs_y["mid0"] - 1.35, z_mid + 0.95)]:
        if zz > FF - 0.1: lamp_post(xs, yy, zz)
        else: dbox("trim", xs - 0.4, xs + 0.4, yy - 0.4, yy + 0.4, zz, zz + 0.6); lamp_post(xs, yy, zz + 0.6)
for (xx, yy) in [(xs0 - 1.0, rs_y["apron"] + 0.4), (xs1 + 1.0, rs_y["apron"] + 0.4)]:
    box("SITE", "coll", xx - 0.2, xx + 0.2, yy - 0.2, yy + 0.2, RS_R, RS_R + 3.2, "iron"); lamp_post(xx, yy, RS_R)
for x in (px0 + 0.45, CX - 2.3, CX + 2.3, px1 - 0.45):                       # pilasters on the portico piers
    dbox("trim", x - 0.55, x + 0.55, sp_y0 - 0.1, sp_y0, 0, FF - SLAB)

# ---------------- v5 dome: photo-based stack (2022 drone photo + author's photo), peak 27.13 m ----------------
DC = RR_C
CL_ANG = [math.pi / 8 + k * math.pi / 4 for k in range(8)]     # column clusters and ribs
FACE_ANG = [k * math.pi / 4 for k in range(8)]                   # drum faces: axes = doors, diagonals = blind niches
AP = DRUM_R * math.cos(math.pi / 8)                              # drum face apothem
OCTC = math.cos(math.pi / 8)
# stepped octagonal plinth on the raised deck (faces on the axes)
for (z0, z1, R, mat) in [(RF, 13.9, 5.0, "roof"), (13.9, 14.6, 4.6, "roof"), (14.6, PLINTH_TOP, 4.35, "wall")]:   # v6: grey cement tiers, pink pedestal band (2019 aerial)
    oct_prism(mat, DC[0], DC[1], z0, z1, R)
    oct_prism("trim", DC[0], DC[1], z1 - 0.12, z1 + 0.012, R + 0.08)
    add("DOME", "coll", "cyl", (DC[0], DC[1], (z0 + z1) / 2), (R * OCTC, z1 - z0), "wall")
# drum wall: 8 solid panels between the column clusters
for a in FACE_ANG:
    ap = AP - 0.25
    add("DOME", "obst", "box", (DC[0] + ap * math.cos(a), DC[1] + ap * math.sin(a), (PLINTH_TOP + DRUM_TOP) / 2),
        (2 * DRUM_R * math.sin(math.pi / 8) + 0.05, 0.5, DRUM_TOP - PLINTH_TOP), "drum", yaw=a + math.pi / 2)
# doors with fanlights on the axes, blind arched niches on the diagonals
SP = PLINTH_TOP + 2.35                                # v6: door opening top 18.4 m (photogrammetry)
for k, a in enumerate(FACE_ANG):
    frame = arch_hole(0, 1.75, PLINTH_TOP, SP).difference(arch_hole(0, 1.3, PLINTH_TOP, SP))
    radial("trim", frame, 0.10, a, AP, DC[0], DC[1])
    radial("trim", sbox(-0.95, SP + 0.8, 0.95, SP + 1.0), 0.12, a, AP, DC[0], DC[1])                             # hood over the arch
    if k % 2 == 0:
        radial("wood", sbox(-0.65, PLINTH_TOP, 0.65, SP - 0.06), 0.04, a, AP, DC[0], DC[1])                    # door leaves
        radial("trim", sbox(-0.02, PLINTH_TOP, 0.02, SP - 0.06), 0.06, a, AP, DC[0], DC[1])                    # meeting stile
        radial("wood", sbox(-0.65, SP - 0.06, 0.65, SP), 0.06, a, AP, DC[0], DC[1])                             # transom
        fan = Point(0, SP).buffer(0.65, 24).intersection(sbox(-0.65, SP, 0.65, SP + 0.65))
        radial("glass", fan, 0.03, a, AP, DC[0], DC[1])
        for th in np.linspace(0.25, math.pi - 0.25, 5):                                                       # sunburst glazing bars
            bar = Polygon([(0, SP), (0.62 * math.cos(th) - 0.02, SP + 0.62 * math.sin(th)), (0.62 * math.cos(th) + 0.02, SP + 0.62 * math.sin(th))]).buffer(0.015)
            radial("wood", bar, 0.05, a, AP, DC[0], DC[1])
    else:
        radial("niche", arch_hole(0, 1.3, PLINTH_TOP + 0.35, SP), 0.03, a, AP, DC[0], DC[1])
        radial("trim", sbox(-0.75, PLINTH_TOP + 0.25, 0.75, PLINTH_TOP + 0.4), 0.12, a, AP, DC[0], DC[1])       # niche sill
# clustered triple Corinthian columns on pedestals at every angle of the drum
for a in CL_ANG:
    c, s = math.cos(a), math.sin(a)
    obox("DOME", "vis", DC[0] + 4.15 * c, DC[1] + 4.15 * s, 14.6, PLINTH_TOP + 0.05, 0.8, 1.5, a, "trim")     # pedestal block
    obox("DOME", "coll", DC[0] + 4.12 * c, DC[1] + 4.12 * s, PLINTH_TOP, DRUM_TOP, 0.55, 1.25, a, "column")
    for (dt, dr) in ((-0.42, 0.0), (0.0, 0.12), (0.42, 0.0)):
        x = DC[0] + (4.05 + dr) * c - dt * s; y = DC[1] + (4.05 + dr) * s + dt * c
        corinthian("column", x, y, PLINTH_TOP + 0.05, DRUM_TOP - PLINTH_TOP - 0.05, 0.16)
# entablature: architrave, frieze, dentils, projecting cornice; breaks forward over each cluster
E_ARC, E_FRZ, E_DEN, E_COR = DRUM_TOP + 0.4, DRUM_TOP + 1.15, DRUM_TOP + 1.3, ENT_TOP - 0.45   # v6: entablature 19.6-21.6 m (photogrammetry)
oct_prism("trim", DC[0], DC[1], DRUM_TOP, E_ARC, 4.55)
oct_prism("wall", DC[0], DC[1], E_ARC, E_FRZ, 4.45)
oct_prism("trim", DC[0], DC[1], E_DEN, E_COR, 4.75)
oct_prism("trim", DC[0], DC[1], E_COR, ENT_TOP, 4.9)
for a in CL_ANG:
    obox("DOME", "vis", DC[0] + 4.35 * math.cos(a), DC[1] + 4.35 * math.sin(a), DRUM_TOP, E_DEN, 0.6, 1.5, a, "trim")
RD = 4.62
for k in range(8):                                                       # dentils along each side of the octagon
    p = np.array([DC[0] + RD * math.cos(CL_ANG[k]), DC[1] + RD * math.sin(CL_ANG[k])])
    q = np.array([DC[0] + RD * math.cos(CL_ANG[(k + 1) % 8]), DC[1] + RD * math.sin(CL_ANG[(k + 1) % 8])])
    ln = np.linalg.norm(q - p); yaw = math.atan2(*(q - p)[::-1])
    for f in np.arange(0.1, 1.0, 0.22 / ln):
        m = trimesh.creation.box(extents=(0.11, 0.14, 0.15)); m.apply_transform(trimesh.transformations.rotation_matrix(yaw, (0, 0, 1)))
        pp = p + f * (q - p); m.apply_translation((pp[0], pp[1], (E_FRZ + E_DEN) / 2)); DECOR["trim"].append(m)
oct_prism("trim", DC[0], DC[1], E_FRZ, E_DEN, 4.35)
add("DOME", "coll", "cyl", (DC[0], DC[1], (DRUM_TOP + ENT_TOP) / 2), (4.55 * OCTC, ENT_TOP - DRUM_TOP), "cornice")
# scroll band: low attic over the cornice with S-shaped consoles at the rib bases
oct_prism("wall", DC[0], DC[1], ENT_TOP, ENT_TOP + 0.25, 4.15)
oct_prism("trim", DC[0], DC[1], ENT_TOP + 0.25, DOME_BASE + 0.1, 4.3)
tt = np.linspace(0, 1, 14)
outer = [(4.6 - 0.95 * (3 * t ** 2 - 2 * t ** 3), ENT_TOP + 1.6 * t) for t in tt]
console = unary_union([Polygon([(3.55, ENT_TOP)] + outer + [(3.55, ENT_TOP + 1.6)]),
                       Point(4.45, ENT_TOP + 0.2).buffer(0.2, 14), Point(3.78, ENT_TOP + 1.42).buffer(0.15, 12)])
for a in CL_ANG:
    meridian("trim", console, 0.28, a, DC[0], DC[1])
add("DOME", "coll", "cyl", (DC[0], DC[1], (ENT_TOP + DOME_BASE) / 2), (4.15 * OCTC, DOME_BASE - ENT_TOP), "wall")
# dome: lower, fuller profile (height/width ~0.54), 8 raised ribs
_H5 = [0, .08, .18, .28, .38, .48, .58, .68, .78, .87, .94, 1.0]
_R5 = [1.0, .99, .96, .915, .855, .78, .69, .585, .47, .35, .23, .11]   # v6: slightly more pointed (r = 0.7 R at mid-height, photogrammetry)
PROFILE = [(DOME_BASE + h * (DOME_SHOULDER_TOP - DOME_BASE), DOME_R * r) for h, r in zip(_H5, _R5)]
def dome_obj(path, cx, cy, n_levels=44):
    zs, rs = np.array([p[0] for p in PROFILE]), np.array([p[1] for p in PROFILE])
    zz = np.linspace(zs[0], zs[-1], n_levels); rr = np.interp(zz, zs, rs)
    rr = np.convolve(np.pad(rr, 1, mode="edge"), [0.25, 0.5, 0.25], mode="valid")
    V, Fc = [], []
    for z, r in zip(zz, rr):                                    # 16 points per ring: crests on the rib angles, faces slightly sunk
        for k in range(16):
            a = math.pi / 8 * k + math.pi / 8
            rad = r * (1.0 if k % 2 == 0 else 0.985 * math.cos(math.pi / 8))
            V.append((cx + rad * math.cos(a), cy + rad * math.sin(a), z))
    for i in range(n_levels - 1):
        for k in range(16):
            a, b = i * 16 + k, i * 16 + (k + 1) % 16
            c, d = a + 16, b + 16
            Fc += [(a, b, d), (a, d, c)]
    V.append((cx, cy, zz[0])); base = len(V) - 1
    for k in range(16): Fc.append((base, (k + 1) % 16, k))
    V.append((cx, cy, zz[-1])); top = len(V) - 1
    o = (n_levels - 1) * 16
    for k in range(16): Fc.append((top, o + k, o + (k + 1) % 16))
    with open(path, "w") as f:
        f.write("# Ahsan Manzil dome v6: photogrammetric profile (base 21.95 m, r 3.75 m, top of shell 25.4 m), 8 rib crests\n")
        for v in V: f.write("v %.4f %.4f %.4f\n" % v)
        for t in Fc: f.write("f %d %d %d\n" % (t[0] + 1, t[1] + 1, t[2] + 1))
    return zz, rr
dz_, dr_ = dome_obj(f"dome_{TAG}.obj", 0.0, 0.0)
add("DOME", "vis", "mesh", (RR_C[0], RR_C[1], 0.0), (f"dome_{TAG}.obj",), "dome", mesh="dome")
add("DOME", "coll", "cyl", (DC[0], DC[1], (DOME_BASE + DOME_SHOULDER_TOP) / 2), (DOME_R * 0.85, DOME_SHOULDER_TOP - DOME_BASE), "dome")
sel = dz_ <= DOME_BASE + 0.94 * (DOME_SHOULDER_TOP - DOME_BASE)
rib = Polygon([(r - 0.2, z) for z, r in zip(dz_[sel], dr_[sel])] + [(r + 0.07, z) for z, r in zip(dz_[sel][::-1], dr_[sel][::-1])])
for a in CL_ANG:
    meridian("rib", rib.buffer(0), 0.16, a, DC[0], DC[1])
# v6 finial (photogrammetry): stepped collar 25.4-25.8, large bulb, neck ring, small top bulb to 27.13 m (Banglapedia 89 ft),
# dark metal spike to ~27.65 m
lathe("trim", DC[0], DC[1], DOME_SHOULDER_TOP, [(0, .62), (.12, .62), (.12, .5), (.26, .5), (.26, .4), (.38, .34)], 16)
lathe("dome", DC[0], DC[1], 25.78, [(0, .30), (.15, .44), (.4, .50), (.62, .44), (.82, .26), (.94, .12)], 16)
lathe("trim", DC[0], DC[1], 26.70, [(0, .13), (.04, .17), (.08, .17), (.1, .13)], 12)
lathe("dome", DC[0], DC[1], 26.80, [(0, .13), (.1, .2), (.2, .21), (.28, .15), (.33, .05)], 14)
lathe("iron", DC[0], DC[1], 27.10, [(0, .05), (.05, .08), (.1, .05), (.35, .035), (.4, .06), (.45, .035), (.55, 0.0)], 10)
# v6 steps from the main roof up to the SOUTH door of the drum, with a landing at the sill (2019 aerial)
yl1, yl0 = DC[1] - AP + 0.02, DC[1] - 4.3                       # landing between the door (y 7.7) and y 6.9
n_dr = int(round((PLINTH_TOP - RF) / 0.16)); run_dr = n_dr * 0.28
box("ROOF", "slab", CX - 0.8, CX + 0.8, yl0, yl1, RF, PLINTH_TOP, "stair")
stairs_n("ROOF", CX - 0.8, CX + 0.8, yl0 - run_dr, yl0, RF, PLINTH_TOP, n_dr)
for xs in (CX - 0.95, CX + 0.95):                                       # iron handrails
    m = trimesh.creation.box(extents=(0.05, math.hypot(run_dr, PLINTH_TOP - RF), 0.05))
    m.apply_transform(trimesh.transformations.rotation_matrix(math.atan2(PLINTH_TOP - RF, run_dr), (1, 0, 0)))
    m.apply_translation((xs, yl0 - run_dr / 2, (RF + PLINTH_TOP) / 2 + 0.9)); DECOR["iron"].append(m)
    for f in np.linspace(0.05, 0.95, 7):
        yy = yl0 - run_dr + f * run_dr; zz = RF + f * (PLINTH_TOP - RF)
        dcyl("iron", xs, yy, zz, zz + 0.9, 0.02, 6)

# ---------------- v5 SURROUNDINGS (OpenStreetMap, ODbL; see osm_surroundings_v5.json) ----------------
from shapely.geometry import LineString
from shapely.ops import substring
OSM = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "osm_surroundings_v5.json")))
X_0, X_1, _, Y_1 = EXT
BANK = OSM["buriganga_bank_460708306_local_segment"]
def bank_y(x): return float(np.interp(x, [p[0] for p in BANK], [p[1] for p in BANK]))
inside = [p for p in BANK if X_0 < p[0] < X_1]
land = Polygon([(X_0, Y_1), (X_1, Y_1), (X_1, bank_y(X_1))] + [tuple(p) for p in inside[::-1]] + [(X_0, bank_y(X_0))])
river = Polygon([(X_0, bank_y(X_0))] + [tuple(p) for p in inside] + [(X_1, bank_y(X_1)), (X_1, -260.0), (X_0, -260.0)])
flat("soil", land, BED_Z, 0.0)
flat("water", river, WATER_Z - 0.02, WATER_Z)
for x in np.arange(X_0, X_1, 2.0):                                         # ground collision in 2 m strips, cut at the bank
    yb = max(bank_y(xx) for xx in np.linspace(x, x + 2.0, 6))
    box("SITE", "coll", x, x + 2.0, yb, Y_1, BED_Z, 0.0, "soil"); B[-1]["ground"] = True
box("SITE", "coll", X_0, X_1, -260.0, max(p[1] for p in inside), BED_Z - 0.3, BED_Z, "water"); B[-1]["riverbed"] = True
# lawns and garden paths
for k in ("south_lawn_624025801", "north_lawn_624025798", "east_grass_624025785"):
    flat("lawn", Polygon(OSM[k]).buffer(0), 0.005, 0.025)
SP_ = OSM["service_paths"]
north = SP_["624025796_north"]
SP_["624025796_north"] = [north[0], (20.4, 33.8), (20.4, 42.6), (33.8, 42.6), (33.8, 34.0), north[1]]   # detour round the north porch and its ramp (OSM path runs through the drawn porch)
PW = {"624025794_gate_to_portico": 4.0, "624025797_building_passage": 4.0}
paths = unary_union([LineString(p).buffer(PW.get(k, 2.5) / 2, cap_style=1, join_style=1) for k, p in SP_.items()])
flat("path", paths, 0.012, 0.04)
# roads (Ahsanullah Road: 2 lanes 7.5 m + 1.5 m footways; others assumed widths)
clipbox = sbox(X_0, -200, X_1, Y_1)
def road(pts, half, footway=0.0, centre_line=False):
    ln = LineString(pts).intersection(clipbox)
    if ln.is_empty: return
    lines = getattr(ln, "geoms", [ln])
    for g in lines:
        flat("asphalt", g.buffer(half, cap_style=2, join_style=2), 0.004, 0.035)
        if footway: flat("footway", g.buffer(half + footway, cap_style=2, join_style=2).difference(g.buffer(half, cap_style=2, join_style=2)), 0.004, 0.045)
        if centre_line:
            for d0 in np.arange(0, g.length - 3, 6.0):
                flat("paint", substring(g, d0, d0 + 3.0).buffer(0.06, cap_style=2), 0.035, 0.038)
road(OSM["ahsanullah_road_235119029"]["p"], 3.75, 1.5, True)
road(OSM["east_road_28952190"]["p"], 3.0, 1.0, True)
road(OSM["east_road_33800007"], 3.0)
road(OSM["north_lane_1221493125"], 2.0)
road(OSM["west_lane_34317234"][:-1], 2.0)
# compound wall (2.5 m, assumed) with the east main gate and the north-west gate left open
WALLP = [tuple(p) for p in OSM["compound_wall_624391885"]]
WALLP[1], WALLP[2] = (-4.6, 23.68), (-4.6, 34.89)            # OSM corner sits 0.9 m from the pavilion and cuts the west path: moved 3.6 m west
WALLP[0] = WALLP[-1] = (-49.2, 22.48); WALLP[-2] = (-49.2, -5.09)   # OSM west run passes 0.7 m inside the west block: moved to its outer face
GATES = {"East main gate": (OSM["entrance_gate_5896220132"], 3.0), "North-west gate": ((7.45, 35.19), 1.75)}
wall_line = LineString(WALLP).difference(unary_union([Point(p).buffer(r) for p, r in GATES.values()]))
for g in getattr(wall_line, "geoms", [wall_line]):
    cs = list(g.coords)
    for p, q in zip(cs[:-1], cs[1:]):
        (x0, y0), (x1, y1) = p, q; ln = math.hypot(x1 - x0, y1 - y0)
        if ln < 0.05: continue
        ang = math.atan2(y1 - y0, x1 - x0)
        if abs(p[0] - 96.59) < 0.1 and abs(p[1] + 82.31) < 0.1:
            # v6: river-side boundary on Ahsanullah Road = low wall + cast-iron railing between pink piers (2019 aerial)
            seg_box("SITE", "obst", p, q, 0.0, 0.6, 0.45, "cwall"); seg_box("SITE", "coll", p, q, 0.6, 2.1, 0.1, "iron")
            m = trimesh.creation.box(extents=(ln, 0.55, 0.08)); m.apply_transform(trimesh.transformations.rotation_matrix(ang, (0, 0, 1)))
            m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, 0.64)); DECOR["trim"].append(m)
            npier = int(ln / 4.5)
            for k in range(npier + 1):
                xp, yp = x0 + (x1 - x0) * k / npier, y0 + (y1 - y0) * k / npier
                obox("SITE", "obst", xp, yp, 0.0, 2.4, 0.6, 0.6, ang, "cwall")
                m = trimesh.creation.box(extents=(0.75, 0.75, 0.12)); m.apply_transform(trimesh.transformations.rotation_matrix(ang, (0, 0, 1)))
                m.apply_translation((xp, yp, 2.46)); DECOR["trim"].append(m); bud("trim", xp, yp, 2.52, 0.5, 0.17)
            for f in np.arange(0.0, 1.0, 0.13 / ln): dcyl("iron", x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, 0.68, 2.05, 0.015, 6)
            for zr in (0.75, 1.95):
                m = trimesh.creation.box(extents=(ln, 0.04, 0.04)); m.apply_transform(trimesh.transformations.rotation_matrix(ang, (0, 0, 1)))
                m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, zr)); DECOR["iron"].append(m)
            continue
        seg_box("SITE", "obst", p, q, 0.0, 2.5, 0.35, "cwall")
        m = trimesh.creation.box(extents=(ln + 0.1, 0.5, 0.12)); m.apply_transform(trimesh.transformations.rotation_matrix(ang, (0, 0, 1)))
        m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, 2.56)); DECOR["trim"].append(m)
for name, (gp, r) in GATES.items():                         # gate piers with urns at both ends of each opening
    for g in getattr(wall_line, "geoms", [wall_line]):
        for e in (g.coords[0], g.coords[-1]):
            if abs(math.hypot(e[0] - gp[0], e[1] - gp[1]) - r) < 0.05:
                box("SITE", "obst", e[0] - 0.55, e[0] + 0.55, e[1] - 0.55, e[1] + 0.55, 0, 3.4, "cwall")
                dbox("trim", e[0] - 0.65, e[0] + 0.65, e[1] - 0.65, e[1] + 0.65, 3.4, 3.6); urn("trim", e[0], e[1], 3.6, 0.9)
# ticket counter kiosk at the east gate (OSM node 13063708826; size assumed)
box("SITE", "obst", 99.85, 102.85, -6.4, -4.0, 0, 2.8, "cwall"); dbox("trim", 99.7, 103.0, -6.55, -3.85, 2.8, 3.0)
# river: floating pier 509586310 and pier 1207413210 (decks at garden level, assumed) with railings over the water
def rail(p, q):
    seg_box("SITE", "coll", p, q, 0.0, 1.0, 0.08, "iron")
    (x0, y0), (x1, y1) = p, q; ln = math.hypot(x1 - x0, y1 - y0)
    m = trimesh.creation.box(extents=(ln, 0.06, 0.06)); m.apply_transform(trimesh.transformations.rotation_matrix(math.atan2(y1 - y0, x1 - x0), (0, 0, 1)))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, 0.97)); DECOR["iron"].append(m)
    for f in np.linspace(0, 1, max(2, int(ln / 1.5) + 1)): dcyl("iron", x0 + f * (x1 - x0), y0 + f * (y1 - y0), 0.0, 1.0, 0.025, 6)
PIER = OSM["floating_pier_509586310"]
flat("deck", Polygon(PIER).buffer(0), -0.6, 0.03)
gw = [PIER[0], PIER[2], PIER[8], PIER[10]]                   # gangway corners
g_c = np.mean(gw, axis=0); g_dir = np.subtract(PIER[2], PIER[0]); g_len = np.linalg.norm(g_dir) + 1.0
obox("SITE", "slab", g_c[0], g_c[1], -0.6, 0.0, g_len, 5.0, math.atan2(g_dir[1], g_dir[0]), "deck")
pt = [PIER[4], PIER[5], PIER[6], PIER[7]]                    # pontoon corners
p_c = np.mean(pt, axis=0); p_dir = np.subtract(PIER[6], PIER[5])
obox("SITE", "slab", p_c[0], p_c[1], -0.6, 0.0, np.linalg.norm(p_dir), np.linalg.norm(np.subtract(PIER[4], PIER[5])), math.atan2(p_dir[1], p_dir[0]), "deck")
for (p, q) in [(PIER[1], PIER[2]), (PIER[9], PIER[8]), (PIER[5], PIER[6]), (PIER[6], PIER[7]), (PIER[4], PIER[5]), (PIER[3], PIER[4]), (PIER[7], PIER[8])]:
    rail(p, q)
JET = OSM["pier_1207413210"]
j_dir = np.subtract(JET[1], JET[0]); j_c = np.mean(JET, axis=0)
obox("SITE", "slab", j_c[0], j_c[1], -0.6, 0.0, np.linalg.norm(j_dir), 4.0, math.atan2(j_dir[1], j_dir[0]), "deck")
flat("deck", LineString(JET).buffer(2.0, cap_style=2), -0.6, 0.03)
nrm = np.array([-j_dir[1], j_dir[0]]) / np.linalg.norm(j_dir)
y_land = next(f for f in np.linspace(0, 1, 200) if (JET[1][1] - f * j_dir[1]) < bank_y(JET[1][0] - f * j_dir[0]))
for sd in (-1.95, 1.95):
    rail(np.array(JET[0]) + sd * nrm, np.array(JET[1]) - y_land * j_dir + sd * nrm)
# palms, hedges, flagpole and garden lamps (positions read from photos; approximate)
def palm(x, y, h, lean=(0.0, 0.0)):
    n = 10
    for i in range(n):                                                     # gently curved, tapering trunk
        f0, f1 = i / n, (i + 1) / n
        dx0, dy0 = lean[0] * f0 ** 2, lean[1] * f0 ** 2; dx1, dy1 = lean[0] * f1 ** 2, lean[1] * f1 ** 2
        seg = trimesh.creation.cylinder(radius=0.22 - 0.07 * f0, segment=[(x + dx0, y + dy0, h * f0), (x + dx1, y + dy1, h * f1)], sections=8)
        DECOR["trunk"].append(seg)
    tx, ty = x + lean[0], y + lean[1]
    for k in range(14):                                                    # drooping fronds
        a = 2 * math.pi * k / 14 + (0.2 if k % 2 else 0)
        L_ = 3.4 if k % 2 == 0 else 2.8; droop = 0.55 if k % 2 == 0 else 0.25
        pts = [(0, 0), (L_ * 0.35, 0.45), (L_ * 0.7, 0.35), (L_, -0.05), (L_ * 0.7, -0.35), (L_ * 0.35, -0.45)]
        m = trimesh.creation.extrude_polygon(Polygon(pts), 0.04)
        m.apply_transform(trimesh.transformations.rotation_matrix(droop, (0, 1, 0)))
        m.apply_transform(trimesh.transformations.rotation_matrix(a, (0, 0, 1)))
        m.apply_translation((tx, ty, h)); DECOR["leaf"].append(m)
    dsph("trunk", tx, ty, h, 0.32)
    box("SITE", "coll", x - 0.25, x + 0.25, y - 0.25, y + 0.25, 0, min(h, 3.0), "trunk")
PALMS = [(CX - 8.6, -12.8, 11.0, (0.3, 0.2)), (CX + 8.3, -12.0, 10.5, (-0.2, 0.3)), (CX + 10.6, -14.8, 9.0, (0.4, -0.2)),
         (CX + 12.7, -11.4, 11.5, (0.0, 0.4)), (58.5, -8.3, 10.0, (0.5, 0.0)), (60.8, -12.8, 8.5, (0.3, -0.3)),
         (76.0, -11.6, 9.5, (0.0, 0.3)), (88.0, -13.3, 10.0, (0.2, 0.2)), (-8.5, -8.0, 10.0, (0.2, 0.3)), (-20.0, -8.5, 9.0, (0.0, 0.3))]
for (x, y, h, ln_) in PALMS: palm(x, y, h, ln_)
def hedge(p, q, h=0.9, w=0.8):
    seg_box("SITE", "coll", p, q, 0.0, h, w, "shrub")
    (x0, y0), (x1, y1) = p, q; n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.4))
    for f in np.linspace(0, 1, n):
        m = trimesh.creation.icosphere(subdivisions=1, radius=0.5); m.apply_scale((1.0, w / 1.0, h / 1.0 * 1.05))
        m.apply_translation((x0 + f * (x1 - x0), y0 + f * (y1 - y0), h / 2)); DECOR["shrub"].append(m)
HEDGES = [((1.0, -6.4), (8.0, -6.4)), ((10.0, -6.4), (CX - 8.0, -6.4)), ((CX + 8.0, -6.4), (44.0, -6.4)), ((46.0, -6.4), (L - 1.0, -6.4))]
_gd = LineString(SP_["624025794_gate_to_portico"][2:4])
_gd = substring(_gd, 3.0, _gd.length - 3.0)
gate_drive = min((_gd.offset_curve(d) for d in (-2.9, 2.9)), key=lambda g: g.centroid.y)   # south side of the gate drive
gcs = list(gate_drive.coords)
for p, q in zip(gcs[:-1], gcs[1:]):
    HEDGES.append((p, q))
for p, q in HEDGES: hedge(p, q)
for k, (x, y) in enumerate([(CX - 15.0, -15.0), (40.5, -16.0), (12.0, -18.0), (45.0, 40.0)]):     # specimen shrubs on the lawns
    for (dx, dy, r) in ((0, 0, 0.9), (0.5, 0.3, 0.7), (-0.4, 0.35, 0.65)):
        m = trimesh.creation.icosphere(subdivisions=2, radius=r); m.apply_scale((1, 1, 1.3)); m.apply_translation((x + dx, y + dy, r * 1.3)); DECOR["shrub"].append(m)
    box("SITE", "coll", x - 0.9, x + 0.9, y - 0.9, y + 0.9, 0, 2.2, "shrub")
FLAG = (CX - 12.0, -8.2)                                     # national flag west of the stair (front photo)
box("SITE", "obst", FLAG[0] - 0.6, FLAG[0] + 0.6, FLAG[1] - 0.6, FLAG[1] + 0.6, 0, 0.4, "plinth")
box("SITE", "obst", FLAG[0] - 0.12, FLAG[0] + 0.12, FLAG[1] - 0.12, FLAG[1] + 0.12, 0.4, 12.0, "pole")
dsph("trim", FLAG[0], FLAG[1], 12.1, 0.12)
dbox("flag_g", FLAG[0] + 0.1, FLAG[0] + 2.5, FLAG[1] - 0.02, FLAG[1] + 0.02, 10.5, 11.94)
for sy in (-1, 1):
    m = trimesh.creation.cylinder(radius=0.29, height=0.01, sections=24); m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0)))
    m.apply_translation((FLAG[0] + 0.1 + 0.45 * 2.4, FLAG[1] + sy * 0.025, 11.22)); DECOR["flag_r"].append(m)
def lamp(x, y):
    box("SITE", "obst", x - 0.15, x + 0.15, y - 0.15, y + 0.15, 0, 3.3, "iron")
    dcyl("iron", x, y, 0, 0.5, 0.16, 8); dsph("glass", x, y, 3.5, 0.2); dcyl("iron", x, y, 3.65, 3.85, 0.05, 6)
LAMPS = [(4.0, -5.4), (13.0, -5.4), (41.0, -5.4), (50.0, -5.4), (70.0, -3.7), (82.0, -5.4), (94.0, -7.1),
         (6.0, 31.6), (15.0, 31.6), (40.0, 36.0), (52.0, 36.0), (-5.0, 6.0), (-5.0, 16.0)]
for (x, y) in LAMPS: lamp(x, y)
for nm, (x, y), z in [("South lawn", (45.0, -32.0), 0.0), ("North lawn", (30.0, 52.0), 0.0), ("East main gate", (107.6, -11.5), 0.0),
                      ("North-west gate", (7.45, 35.4), 0.0), ("Ahsanullah Road", (21.0, -62.6), 0.0), ("River pier pontoon", tuple(p_c), 0.0),
                      ("Main roof deck", (24.5, 21.0), RF), ("Drum south door landing", (CX, (yl0 + yl1) / 2), PLINTH_TOP)]:
    ROOMS.append(dict(floor="SITE" if z == 0 else "ROOF", name=nm, x=[round(x - 1, 2), round(x + 1, 2)], y=[round(y - 1, 2), round(y + 1, 2)], z=z,
                      centre=[round(x, 2), round(y, 2)]))

# ---------------- v6 textures: every visible surface becomes a textured mesh with world-space (tri-planar) UVs ----------------
TEXTURED = core.S.textured
TEXINFO = json.load(open("tex/textures.json")) if TEXTURED else {}
MAT_TEX = dict(wall="plaster_pink", para="plaster_pink", pier="plaster_pink", turret="plaster_pink", drum="plaster_pink", west="plaster_pink",
               shaft="plaster_pink", cwall="plaster_pink", trim="plaster_trim", cornice="plaster_trim", column="plaster_trim", rib="plaster_trim",
               dome="dome_plaster", plinth="plinth", roof="roof_concrete", slab="marble", stair="stone", wood="wood", beam="wood", vault="vault_wood",
               tiles="tiles", path="brick_path", part="interior_plaster", ground="grass", drive="paving", bank="soil", niche="plaster_pink", lawn="grass", asphalt="asphalt", footway="paving", soil="soil", water="water", deck="wood")
RUSTIC = {"wall", "pier", "west"}                                   # ground-storey faces of these get the banded rustication
def face_rules(mat, tex, tri, nrm, cz):
    """split a material over several textures by face: slabs (marble floor / joist ceiling / light edges);
    walls (outside of the ground storey rusticated, room-side faces limewashed)"""
    if mat == "slab":                                                       # floors marble on top, joist ceilings underneath, light sides
        down = nrm[:, 2] < -0.5; side = np.abs(nrm[:, 2]) <= 0.5
        return {"marble": ~down & ~side, "ceiling": down, "plaster_trim": side}
    if mat in RUSTIC | {"para"}:
        cxy = tri.mean(1); probe = cxy + 0.3 * nrm                       # a point just in front of each face
        inside = np.zeros(len(tri), bool)
        for r_ in ROOMS:
            if r_["floor"] not in ("GF", "FF") or any(k in r_["name"] for k in ("veranda", "porch", "Rotunda", "River", "landing")): continue
            zt = (FF if r_["floor"] == "GF" else RF) + 0.05
            inside |= ((probe[:, 0] > r_["x"][0]) & (probe[:, 0] < r_["x"][1]) & (probe[:, 1] > r_["y"][0]) & (probe[:, 1] < r_["y"][1])
                       & (probe[:, 2] > r_["z"] - 0.05) & (probe[:, 2] < zt) & (np.abs(nrm[:, 2]) < 0.5))
        gfz = (np.abs(nrm[:, 2]) < 0.5) & (cz < FF - 0.6) & (cz > PLINTH) & ~inside & (mat != "para")
        return {tex: ~gfz & ~inside, "plaster_rustic": gfz, "interior_plaster": inside}
    return None
if TEXTURED: texturing.absorb_primitives(("dome",))
texturing.export_decor(TAG, SUFFIX, TEXINFO, MAT_TEX, face_rules, header="# Ahsan Manzil v6, tri-planar UVs, tile %.2f m\n")

# ---------------- export: one element list -> MJCF, SDF, Webots, Nav2 maps, rooms JSON ----------------
SPEC = dict(name="ahsan_manzil", tag=TAG, suffix=SUFFIX, stairs=STAIRS, levels=LEVELS,
            mj_center="30 0 5", mj_extent=160, mj_light="40 -60 80", test_body=f"{CX} {NPORCH_TO + 8} 0.3",
            world_info=f"Ahsan Manzil (Rangmahal) full-scale {TAG}: OSM footprint, Banglapedia levels, measured from published plans and elevation; room sizes partly assumed",
            wb_viewpoint="95 -95 55", wb_lookat="27 12 6", wb_prefix="ahsan",
            floors=[("GF", GF), ("FF", FF)], floor_res=RES,
            floor_extent=(-MARGIN, L + MARGIN, sp_y0 - SSTAIR_L - MARGIN, NPORCH_TO + 5 + MARGIN),
            floor_free_steps=lambda b, y: b["grp"] == "SITE" and y > L / 2,        # north entry steps are part of the GF approach
            site_extent=(-60.0, 120.0, -100.0, 125.0), site_res=SITE_RES,
            model_label=f"Ahsan Manzil (Rangmahal) {TAG}", frame=P.frame,
            provenance=dict(footprint="OpenStreetMap way 624025793 (ODbL), rectified", levels="Banglapedia",
                            measured="published plans and north elevation reproduced in The Daily Star (2018), scaled to 54.2 m and 27.13 m",
                            colours="sampled from a recent daylight photo", layout="Banglapedia room descriptions",
                            surroundings="OpenStreetMap ways 624391885 (wall), 624025801/798/785 (lawns), 624025794-800 (paths), 235119029 (Ahsanullah Road), 28952190, 460708306 (river bank), 509586310 and 1207413210 (piers)",
                            dome="photo-based: 2022 drone photo (Wikimedia, CC BY-SA 4.0) and a daylight photo; peak 27.13 m (Banglapedia)",
                            assumed="room sizes, doors, veranda depth, stair landing, ornament, wall height 2.5 m, river levels, pier decks, tree/lamp positions, roof stair housing size"))

if True:
    maps = exporters.write_all(SPEC, TEXINFO); ext, sext = SPEC["floor_extent"], SPEC["site_extent"]
    if STAIRS == "steps":
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        X0, X1, Y0, Y1 = ext
        fig, ax = plt.subplots(2, 1, figsize=(13, 17))
        for a, lv, title in zip(ax, ["GF", "FF"], ["Ground floor", "First floor"]):
            a.imshow(maps[lv][::2, ::2], cmap="gray", origin="lower", extent=[X0, X1, Y0, Y1], vmin=0, vmax=254)
            for r in ROOMS:
                if r["floor"] == lv and "veranda" not in r["name"]:
                    a.text(r["centre"][0], r["centre"][1], r["name"].replace("square room", "sq.").replace("Grand staircase", "Stair").replace(" ", "\n", 1),
                           ha="center", va="center", fontsize=7, color="#1f4e8c")
            a.set_title(f"Ahsan Manzil {TAG} - {title} (metres; OSM footprint, measured central block and stairs, rooms after Banglapedia)")
            a.set_xlabel("x along long axis (m)"); a.set_ylabel("y toward north face (m)"); a.set_xlim(-6, L + 6)
        plt.tight_layout(); plt.savefig(f"{TAG}_plans.png", dpi=105)
        SX0, SX1, SY0, SY1 = sext
        fig, a = plt.subplots(figsize=(12, 14))
        a.imshow(maps["SITE"][::3, ::3], cmap="gray", origin="lower", extent=[SX0, SX1, SY0, SY1], vmin=0, vmax=254)
        for r in ROOMS:
            if r["floor"] == "SITE": a.text(r["centre"][0], r["centre"][1], r["name"], ha="center", va="center", fontsize=8, color="#1f4e8c")
        a.set_title(f"Ahsan Manzil {TAG} - garden-level map (0.1 m; black = obstacle or water, white = free)")
        a.set_xlabel("x (m)"); a.set_ylabel("y (m)")
        plt.tight_layout(); plt.savefig(f"{TAG}_site_map.png", dpi=100)
    print(len(B), "elements;", len(ROOMS), "rooms/places; stairs =", STAIRS)
