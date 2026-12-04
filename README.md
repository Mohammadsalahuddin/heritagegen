# heritagegen

Parametric, multi-simulator digital twins of heritage buildings.

A building is described **once**, as a Python script that places typed primitives (walls, floors, stair treads,
ramps, invisible railings, visual ornament). `heritagegen` turns that single description into:

| Target | Output |
|---|---|
| MuJoCo | `NAME_TAG.xml` (MJCF) with textured materials; collision-only geoms in group 3 |
| Gazebo / ROS 2 | `NAME_TAG.sdf` (SDF 1.8, one static model, PBR albedo maps) |
| Webots | `NAME_TAG.wbt` (R2025a, ENU), one Solid per element group |
| Nav2 | `map_TAG_<FLOOR>.pgm/.yaml` per floor + `map_TAG_SITE` for the grounds |
| Planners | `rooms_TAG.json`: levels, rooms and named places with floor heights (navigation goals) |

Every build comes in two variants: **steps** (individual treads, for legged robots) and **ramp**
(`*_ramp.*`, one inclined plane per flight, for wheeled robots).

Bundled sites:
- `ahsan_manzil`: Ahsan Manzil (Rangmahal), Dhaka, at 1:1 scale, with its compound, road and river bank.
- `pavilion_demo`: a small synthetic pavilion, the smallest complete example (64 lines).

**Video:** a cinematic tour of the Ahsan Manzil model: <https://youtu.be/_nHq6f_V3gU>

[![Ahsan Manzil model video](https://img.youtube.com/vi/_nHq6f_V3gU/hqdefault.jpg)](https://youtu.be/_nHq6f_V3gU)

---

## 1. Install

Python 3.10 or newer. Use a virtual environment:

```bash
git clone https://github.com/Mohammadsalahuddin/heritagegen.git
cd heritagegen
python3 -m venv .venv
source .venv/bin/activate            # Windows: .venv\Scripts\activate
pip install -e ".[test]"             # includes mujoco and pytest
```

Check it works:
```bash
heritagegen --version
heritagegen sites                    # -> ahsan_manzil, pavilion_demo
```

## 2. Build a site

```bash
heritagegen build ahsan_manzil --out build/ahsan               # both variants, textured (about 20 s)
heritagegen build ahsan_manzil --out build/ahsan_flat --flat   # flat colours, faster
heritagegen build pavilion_demo --out build/demo               # the small example (under 1 s)
```

What you get in `build/ahsan/`:
```
ahsan_manzil_v6.xml   ahsan_manzil_v6_ramp.xml     MuJoCo
ahsan_manzil_v6.sdf   ahsan_manzil_v6_ramp.sdf     Gazebo / ROS 2
ahsan_manzil_v6.wbt   ahsan_manzil_v6_ramp.wbt     Webots
map_v6_GF.*  map_v6_FF.*  map_v6_SITE.*           Nav2 maps
rooms_v6.json                                      levels, rooms, named places
dome_v6.obj  decor_*.obj  tex/*.png                meshes and textures (keep them next to the worlds)
v6_plans.png  v6_site_map.png                      quick-look plots of the maps
```

## 3. Look at it

**MuJoCo** (interactive viewer):
```bash
python -m mujoco.viewer --mjcf build/ahsan/ahsan_manzil_v6.xml
```
Press `3` in the viewer (or use the *Group enable* panel) to toggle geom group 3 and see the invisible
collision geometry. A free blue test box named `test_robot` starts in front of the north porch.

**Webots**: open `build/ahsan/ahsan_manzil_v6.wbt` in Webots R2025a (File > Open World). The world uses only base nodes (`Solid`, `Pose`, `Shape`,
`PBRAppearance`, `ImageTexture`, `Mesh`), so it needs no `EXTERNPROTO` lines. For another Webots version, pass
`webots_version` in the site's export spec (e.g. `webots_version="R2023b"`).
Keep the `.obj` files and `tex/` in the same folder as the world.

**Gazebo (Harmonic) / ROS 2**: the SDF is a static model. Put it in a world, for example
```xml
<sdf version="1.8"><world name="ahsan">
  <include><uri>file://ABSOLUTE/PATH/TO/build/ahsan/ahsan_manzil_v6.sdf</uri></include>
</world></sdf>
```
and run `gz sim that_world.sdf`. Mesh and texture paths in the SDF are relative to the SDF file; if your
setup needs it, add the build folder to `GZ_SIM_RESOURCE_PATH`.

**Nav2**: point the map server at a map YAML, e.g.
```bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=build/ahsan/map_v6_GF.yaml
```
Map values: 254 free, 0 occupied, 205 unknown. Floor maps are 0.05 m per cell, the site map 0.10 m.

> Tested so far: MuJoCo (151 checks) and Webots R2025a on Windows 11 (the world loads without warnings and all
> 63 drop tests pass, see below). The SDF files are checked for structure (well-formed XML, every referenced mesh
> and texture exists) but have not yet been run in Gazebo. Please open an issue if a world does not load.

## 4. Check it in a physics engine

```bash
heritagegen check ahsan_manzil --out build/ahsan          # 151 checks, prints OK / FAIL per check
heritagegen check pavilion_demo --out build/demo          # 22 checks
```
The checks are listed in `heritagegen/sites/<site>/checks.yaml`:
- **rooms**: a 0.5 x 0.4 x 0.2 m, 10 kg box dropped on every room and named place must rest on the floor;
- **flights**: the box dropped on each stair or ramp must settle on the flight;
- **pushes**: a 200 N push into walls, railings and stairwell edges must be stopped; through gates and doors it must not;
- **map_cells**: expected occupancy at named points of the maps.

### Webots load test
The same drop tests can be run inside Webots (needs Python set up for Webots controllers):
```bash
python tools/webots_loadtest.py ahsan_manzil build/ahsan            # steps variant
python tools/webots_loadtest.py ahsan_manzil build/ahsan --variant _ramp
```
Open `build/ahsan/loadtest/worlds/ahsan_manzil_v6_loadtest.wbt` in Webots R2025a and press Run. After 8 s of
simulated time the console prints OK/FAIL for every test box (63 for Ahsan Manzil) and writes
`build/ahsan/loadtest/results.txt`. In our run on Webots R2025a (Windows 11) all 63 passed. Webots may print
"The current physics step could not be computed correctly" during the first steps, while the 63 boxes land at
once; it did not affect the results.

### Gazebo load test (Ubuntu, Gazebo Harmonic / Garden / Fortress, with or without ROS 2)
One command builds the model, runs the Gazebo server headless with 63 test boxes for each variant, checks where
they come to rest (same rules as above) and collects everything in `gazebo_test_report.txt`:
```bash
git clone https://github.com/Mohammadsalahuddin/heritagegen.git && cd heritagegen
source /opt/ros/$ROS_DISTRO/setup.bash      # optional, only if you use ROS 2
bash tools/run_gazebo_test.sh
```
Or step by step:
```bash
python3 tools/gazebo_loadtest.py ahsan_manzil build/ahsan                 # steps variant
python3 tools/gazebo_loadtest.py ahsan_manzil build/ahsan --variant _ramp
gz sim build/ahsan/gazebo_loadtest/ahsan_manzil_v6_loadtest.sdf           # look at it in the GUI
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:=$PWD/build/ahsan/gazebo_loadtest/ahsan_manzil_v6_loadtest.sdf   # same, through ROS 2
```
Results: `build/ahsan/gazebo_loadtest/results.txt`; server output: `gazebo_server.log`. Gazebo Classic
(gazebo 11) is not supported.

## 5. Play with the parameters

All measured values of a site are in `params.yaml`, each with a status (`measured`, `sourced`, `osm`,
`assumed`), an uncertainty (`sd`) and a source:
```bash
heritagegen params ahsan_manzil
```

Try a **what-if build** without editing any file. Example: the depth of the north porch is uncertain
(7.9 m in the old drawing, 4.5 m or less in OpenStreetMap):
```bash
heritagegen build ahsan_manzil --out build/porch45 --set NPORCH_DEPTH=4.5
heritagegen check ahsan_manzil --out build/porch45
```
The north entry steps move, so their check fails. That is expected: the checks describe the measured
building. Other ideas:
```bash
heritagegen build ahsan_manzil --out build/tall --set FF=7.0 --set RF=13.5    # taller storeys
heritagegen build ahsan_manzil --out build/steps_only --stairs steps          # one variant only
heritagegen build pavilion_demo --out build/demo7 --set BAYS=7 --set DOME_R=3.0
```
Overrides apply to that one build; `params.yaml` is not changed. Keep each what-if build in its own folder.

## 6. Write your own site

Copy the demo and start editing:
```bash
cp -r heritagegen/sites/pavilion_demo heritagegen/sites/my_site
# edit my_site/params.yaml, build.py, checks.yaml; set name/tag in my_site/site.yaml
heritagegen build my_site --out build/my_site && heritagegen check my_site --out build/my_site
```
The building blocks (from `heritagegen.core`):

| Call | Makes |
|---|---|
| `box(grp, kind, x0, x1, y0, y1, z0, z1, colour)` | an axis-aligned box |
| `wall(grp, a, b, fixed, axis, z0, h, doors=[...], t=...)` | a wall with door openings |
| `stairs(grp, x0, x1, y0, y1, z0, z1, "+y")` | a flight (treads or a ramp, by variant) |
| `stairs_n(grp, x0, x1, ya, yb, za, zb, n, soffit=...)` | a flight with exactly n risers |
| `ring(grp, cx, cy, r_in, t, z0, z1, doors_deg=[...])` | a round wall |
| `panel`, `arch_hole`, `flat`, `lathe`, `dbox`, `dcyl` | visual-only ornament (meshes) |
| `room(floor, name, x0, x1, y0, y1, z)` | a room / navigation goal |

Element kinds decide how every simulator treats an element:

| kind | meaning |
|---|---|
| `obst` | visible and solid |
| `slab` | visible and solid, walkable floor (free on the floor map) |
| `step` / `ramp` | stair tread (steps variant) / inclined plane (ramp variant) |
| `coll` | solid but invisible (railings, simplified masses behind ornament) |
| `vis` | visible only (ornament) |

Group names (`"SITE"`, `"GF"`, `"FF"`, `"ROOF"`, ...) become Webots Solids and element-name prefixes.

## 7. Tests

```bash
pytest -q
```
Builds every bundled site, compares the SHA-256 of every output file with the stored manifest in
`tests/manifests/`, and runs all checks. The manifests were made with Python 3.13, numpy 2.5, trimesh 5.2,
shapely 2.2 and MuJoCo 4.0; other library versions may round some coordinates differently and fail the
hash test while the model is still fine. To regenerate a manifest after an intended change:
```bash
python -c "from heritagegen.cli import build, manifest; import json; build('pavilion_demo','/tmp/d',quiet=True); json.dump(manifest('/tmp/d'), open('tests/manifests/pavilion_demo.json','w'), indent=1)"
```

## Repository layout
```
heritagegen/
  core.py         scene: element list, rooms, primitives
  texturing.py    primitives -> meshes with tri-planar UVs (metres per tile)
  exporters.py    MJCF, SDF, Webots, Nav2 maps, rooms JSON
  params.py       parameter files with status / sd / source, overrides
  validate.py     acceptance checks in MuJoCo
  cli.py          the `heritagegen` command
  sites/
    ahsan_manzil/ build.py, params.yaml, checks.yaml, site.yaml, textures.py,
                  osm_surroundings_v5.json, research/ (height measurement scripts)
    pavilion_demo/
tests/            reproducibility and check tests, manifests
```

## Data sources and licence
Code: MIT (see `LICENSE`). The Ahsan Manzil site data use OpenStreetMap (ODbL, (c) OpenStreetMap contributors),
Banglapedia, measured drawings published in The Daily Star (2018), and heights measured on the aerial photograph
"Ahsan Manzil 01.jpg" by Azim Khan Ronnie (Wikimedia Commons, CC BY-SA 4.0). Derived site data are shared
under CC BY-SA 4.0 / ODbL.

Contact: Mohammad Salah Uddin, Department of CSE, East West University, Dhaka (uddin@ewubd.edu).
