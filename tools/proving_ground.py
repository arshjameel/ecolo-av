#!/usr/bin/env python3
"""
The proving ground: Ravensim's world for the test ladder (Ben, 29 Nov).

    pixi run python3 tools/proving_ground.py           write the world (in git)
    pixi run python3 tools/proving_ground.py --check   is the world in git what this makes?

Ben, watching the ladder on the road world: "the white ground with fog and only one thing
in the distance makes it hard to see anything. We need to decorate the testing environemnt
with the actual things its reacting too. and we need stuff aroudn to see if things are
moving." So: one long road east along y = 0, a station for each rung on it, and things
beside it that show the car moving.

    x (m)  -180     -175 ... 0            40              66..95        95..165
           STANDS   the straight          the crosswalk   the lot       the painted road
           rung 1   rungs 2, 3: a post    rung 7: its     rung 4: its   rung 5: two parked
                    every 5 m, a number   walkers cross   route, a      cars, red kerbs,
                    board every 10 m      here            left turn     an S round them

| Part | Where | Solid? |
|---|---|---|
| the road | 6 m of tarmac on y = 0, x = -215 to 235; white edge lines 0.25 m in | no: paint |
| kerbs, sidewalks | 0.06 m kerbs at 3.0 m, 2 m sidewalks | no: under the kerb finder's 0.10 m |
| grass | everywhere else (grass blades and Christmas's snow grow on it) | no |
| distance posts | every 5 m, pad to x = 0, 6 m out; red tops, a number every 10 m | yes |
| station boards | a big board at each station, 7 m north, facing the car | yes |
| trees, buildings, parked cars, cones | beside the road, round the lot, far off | yes |
| rung 5's cars, red kerbs | where painted.yaml paints them | no: for the eye only |

Nothing solid stands within 5 m of the lane or of rung 7's walkers' paths, so no test
meets a thing it was not given: the things the stack reacts to (rung 7's box and walkers)
are placed by the rung itself. Rung 5's cars and kerbs are painted into the costmap by the
rung (tools/rung_painted.py); the world draws them where they are painted, so Ben sees
them, but with `<visibility_flags>2</visibility_flags>`: the cameras draw them, the lidar,
the radar and the wheels never meet them (painted, not sensed: rung 6 is the lidar's).
Every station's start is tools/ladder/rungs.yaml's
`start: proving_ground:` and rung 4's route tools/rung_measures.ROUTES['proving_ground'];
tools/tests/test_proving_ground.py checks they agree with STATIONS here.

It writes ros/sim/aav_sim_models/worlds/proving_ground.sdf and, beside it,
worlds/proving_ground/ (the trees' and boards' meshes, the boards' pictures). The same
code makes the same files, so the world is kept in git and --check compares. It pairs
with the empty map (aav_navigation maps/empty.yaml, 200 m square round the origin: the
lot and the crosswalk are inside it). No ROS.
"""

import argparse
import math
from pathlib import Path
import random
import sys

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))

from campus_world import BALL, Mesh  # noqa: E402, I100
import painted  # noqa: E402

WORLDS = ROOT / 'ros' / 'sim' / 'aav_sim_models' / 'worlds'
SDF = WORLDS / 'proving_ground.sdf'
FILES = WORLDS / 'proving_ground'

# Where each rung's station is: the car's start there (x, y m, yaw rad, on stands?).
# Rung 7's start puts the crossing walker (sim_check PEOPLE: 20 m ahead of the bumper) on
# the crosswalk; rung 4's route is test_lot's left turn, 15 m on and 15 m left, in the lot.
STATIONS = {
    'stands': {'start': (-180.0, 0.0, 0.0), 'jacks': 'up'},
    'speed': {'start': (-180.0, 0.0, 0.0), 'jacks': 'down'},
    'straight': {'start': (-180.0, 0.0, 0.0), 'jacks': 'down'},
    'navigate': {'start': (66.0, 14.0, 0.0), 'jacks': 'down', 'goal': (81.0, 29.0, math.pi / 2)},
    'things': {'start': (18.0, 0.0, 0.0), 'jacks': 'down'},
}
PAINTING = painted.load()     # rung 5's road (tools/ladder/painted.yaml)
STATIONS['painted'] = {'start': PAINTING.start, 'jacks': 'down', 'goal': PAINTING.goal}
PAD_X = -180.0          # the stands pad: rungs 1 to 3 start here
STRAIGHT_END = 0.0      # m: the last distance post (180 m from the pad)
CROSSWALK_X = 40.0      # the crosswalk's middle
CROSSWALK_WIDTH = 4.0   # m along the road
LOT = (56.0, 98.0, 8.0, 40.0)    # x0, x1, y0, y1: the lot's tarmac
PAINTED_END = PAINTING.stretch[1]    # the far end of rung 5's painted road
EYES_ONLY = 2           # <visibility_flags>: the cameras' bit, not the rays' (sim-core RAY_FLAG)

ROAD_X = (-215.0, 235.0)
ROAD_HALF = 3.0         # m: the tarmac each side of the centre line
LINE_IN = 0.25          # m in from the tarmac's edge: the edge line's centre
LINE_WIDTH = 0.15
# Its inner edge, outer edge, height (m). Under the kerb finder's 0.10 m step (ours runs it,
# kerbs:=true, docs/kerbs.md): seen, never an obstacle in a rung's way.
KERB = (3.0, 3.3, 0.06)
SIDEWALK = (3.3, 5.3)          # m from the centre line
POST_Y = 6.0                   # m each side: the distance posts
POST_EVERY = 5.0               # m
BOARD_EVERY = 10.0             # m: a number board
GROUND = (-225.0, 245.0, -150.0, 150.0)   # the grass: x0, x1, y0, y1
CLEAR = 5.0             # m: nothing solid this near the lane, the lot's route or a walker

DATUM = (45.3860, -75.6960)    # navsat.yaml's datum: world = map

WHITE = (0.92, 0.92, 0.92)
TARMAC = (0.33, 0.33, 0.35)
CONCRETE = (0.62, 0.61, 0.58)
GRASS = (0.31, 0.51, 0.27)
RED = (0.80, 0.12, 0.10)
ORANGE = (0.95, 0.45, 0.05)
YELLOW = (0.95, 0.80, 0.10)
CAR_COLOURS = [(0.70, 0.10, 0.10), (0.15, 0.25, 0.60), (0.85, 0.85, 0.85),
               (0.15, 0.15, 0.17), (0.20, 0.45, 0.25), (0.75, 0.65, 0.20)]


def colour(rgb, alpha=1.0):
    r, g, b = rgb
    return (f'<material><ambient>{r:g} {g:g} {b:g} {alpha:g}</ambient>'
            f'<diffuse>{r:g} {g:g} {b:g} {alpha:g}</diffuse></material>')


class World:
    """The world's models, as SDF text, and its meshes and pictures by file name."""

    def __init__(self):
        self.models = []
        self.meshes = {'bark': Mesh(), 'leaves': Mesh()}
        self.pictures = {}
        self.solids = []     # (name, x, y, half size x, half size y): for the checks

    def box(self, model, name, at, size, rgb, solid=False, yaw=0.0, rays=True):
        """
        Add one box, its centre at `at` (x, y, z), size (x, y, z) m.

        rays: False draws it for the cameras only (EYES_ONLY): no ray hits it.
        """
        x, y, z = at
        sx, sy, sz = size
        geometry = f'<geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry>'
        collision = (f'<collision name="{name}_collision">{geometry}</collision>'
                     if solid else '')
        flags = '' if rays else f'<visibility_flags>{EYES_ONLY}</visibility_flags>'
        self.models.append(
            f'    <model name="{model}">\n      <static>true</static>\n'
            f'      <pose>{x:g} {y:g} {z:g} 0 0 {yaw:g}</pose>\n      <link name="link">\n'
            f'        <visual name="{name}">{flags}{geometry}{colour(rgb)}</visual>{collision}\n'
            '      </link>\n    </model>\n')
        if solid:
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            self.solids.append((model, x, y, (sx * c + sy * s) / 2, (sx * s + sy * c) / 2))

    def board(self, model, at, size, words, facing=math.pi, pole=True):
        """
        Add a sign: a picture of `words` on a board, facing `facing` (rad), on a pole.

        at: the board's foot (x, y); size: (width, height) m; its bottom edge 1.4 m up.
        """
        x, y = at
        width, height = size
        bottom = 1.4
        file = f'{model}.png'
        self.pictures[file] = picture(words, width, height)
        mesh = Mesh()
        ux, uy = -math.sin(facing) * width / 2, math.cos(facing) * width / 2
        # The face turned towards `facing`: corners anticlockwise seen from there.
        a = (x - ux, y - uy, bottom)
        b = (x + ux, y + uy, bottom)
        c = (x + ux, y + uy, bottom + height)
        d = (x - ux, y - uy, bottom + height)
        mesh.triangle(a, b, c, (0.0, 0.0), (1.0, 0.0), (1.0, 1.0))
        mesh.triangle(a, c, d, (0.0, 0.0), (1.0, 1.0), (0.0, 1.0))
        self.meshes[f'board_{model}'] = mesh
        self.models.append(
            f'    <model name="{model}">\n      <static>true</static>\n'
            '      <link name="link">\n'
            f'        <visual name="sign"><geometry><mesh><uri>proving_ground/meshes/'
            f'board_{model}.obj</uri></mesh></geometry>\n'
            '          <material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient>'
            '<pbr><metal>\n'
            f'            <albedo_map>proving_ground/textures/{file}</albedo_map>'
            '<metalness>0.0</metalness><roughness>0.9</roughness>\n'
            '          </metal></pbr></material>\n        </visual>\n'
            '      </link>\n    </model>\n')
        # Its back, a dark plate a little behind the face, so the board is solid.
        back = 0.04
        bx, by = x - math.cos(facing) * back, y - math.sin(facing) * back
        self.box(f'{model}_back', 'back', (bx, by, bottom + height / 2),
                 (0.05, width, height), (0.2, 0.2, 0.22), solid=True, yaw=facing)
        if pole:
            self.box(f'{model}_pole', 'pole', (bx, by, bottom / 2), (0.1, 0.1, bottom),
                     (0.5, 0.5, 0.52), solid=True)

    def tree(self, at, rng):
        """Add one tree: campus_world's trunk and crown (Christmas lights find crowns)."""
        height = rng.uniform(5.0, 9.0)
        top = height * 0.45
        radius = 0.08 + height * 0.02
        ring = [(at[0] + radius * math.cos(i * math.pi / 3.0),
                 at[1] + radius * math.sin(i * math.pi / 3.0)) for i in range(6)]
        self.meshes['bark'].prism_walls(ring + ring[:1], 0.0, top, (1.0, 2.0))
        crown = height * rng.uniform(0.28, 0.36)
        middle = (at[0], at[1], top + crown * 0.8)
        for tri in BALL:
            corners = [tuple(m + p * crown for m, p in zip(middle, corner)) for corner in tri]
            self.meshes['leaves'].triangle(*corners, (0.0, 0.0), (1.0, 0.0), (0.5, 1.0))
        self.solids.append(('tree', at[0], at[1], radius, radius))

    def building(self, model, at, size, rgb, yaw=0.0):
        """Add a building: brick walls and a roof (Christmas puts snow on the roof)."""
        x, y = at
        sx, sy, sz = size
        self.box(model, 'brick', (x, y, sz / 2), size, rgb, solid=True, yaw=yaw)
        self.box(f'{model}_roof', 'roof', (x, y, sz + 0.1), (sx + 0.4, sy + 0.4, 0.2),
                 (0.30, 0.30, 0.32), yaw=yaw)

    def parked_car(self, model, at, yaw, rgb, size=(4.4, 1.8), painted=False):
        """
        Add a parked car: a body and a cabin, 4.4 x 1.8 m, solid.

        painted: rung 5's, for the eye only (EYES_ONLY, no collision): the costmap has it
        because the rung paints it, not because a sensor saw it.
        """
        x, y = at
        length, width = size
        self.box(model, 'body', (x, y, 0.55), (length, width, 0.8), rgb, solid=not painted,
                 yaw=yaw, rays=not painted)
        self.box(f'{model}_cabin', 'cabin', (x - 0.3 * math.cos(yaw), y - 0.3 * math.sin(yaw),
                                             1.2), (length / 2, width - 0.2, 0.55),
                 (0.15, 0.18, 0.22), yaw=yaw, rays=not painted)

    def cone(self, model, at):
        """Add a traffic cone: 0.7 m tall, orange with a white band."""
        x, y = at
        self.box(model, 'cone', (x, y, 0.35), (0.3, 0.3, 0.7), ORANGE, solid=True)
        self.box(f'{model}_band', 'band', (x, y, 0.45), (0.32, 0.32, 0.1), WHITE)


def picture(words, width, height):
    """Return a sign's picture: black words on white, a red rim, as PNG-ready RGB."""
    scale = 160                        # pixels a metre
    w, h = int(width * scale), int(height * scale)
    image = Image.new('RGB', (w, h), (245, 245, 240))
    draw = ImageDraw.Draw(image)
    rim = max(4, h // 14)
    draw.rectangle([0, 0, w - 1, h - 1], outline=(200, 30, 25), width=rim)
    lines = words.split('\n')
    size = int(min((h - 2 * rim) / (len(lines) * 1.25),
                   (w - 3 * rim) / max(len(t) for t in lines) * 1.7))
    font = ImageFont.load_default(size=size)
    total = len(lines) * size * 1.2
    for i, text in enumerate(lines):
        left, _, right, _ = draw.textbbox((0, 0), text, font=font)
        draw.text(((w - (right - left)) / 2, (h - total) / 2 + i * size * 1.2), text,
                  font=font, fill=(20, 20, 20))
    return image


def road(world):
    x0, x1 = ROAD_X
    length, middle = x1 - x0, (x0 + x1) / 2
    world.box('road', 'tarmac', (middle, 0.0, 0.002), (length, 2 * ROAD_HALF, 0.004), TARMAC)
    for side, y in (('left', 1.0), ('right', -1.0)):
        world.box(f'{side}_line', 'line', (middle, y * (ROAD_HALF - LINE_IN), 0.006),
                  (length, LINE_WIDTH, 0.004), WHITE)
        inner, outer, height = KERB
        world.box(f'{side}_kerb', 'kerb', (middle, y * (inner + outer) / 2, height / 2),
                  (length, outer - inner, height), CONCRETE)
        near, far = SIDEWALK
        world.box(f'{side}_sidewalk', 'pavement', (middle, y * (near + far) / 2, 0.004),
                  (length, far - near, 0.008), (0.70, 0.69, 0.66))


def stands_pad(world):
    """Rung 1: a concrete pad under the car, yellow stands, cones round it, a garage."""
    world.box('stands_pad', 'concrete', (PAD_X + 0.8, 0.0, 0.007), (6.0, 2.6, 0.006),
              (0.78, 0.77, 0.74))
    for i, (dx, dy) in enumerate((ax, s) for ax in (0.0, 1.6) for s in (-0.55, 0.55)):
        world.box(f'stand_{i}', 'stand', (PAD_X + dx, dy, 0.12), (0.25, 0.25, 0.24), YELLOW)
    for i, (dx, y) in enumerate((dx, y) for dx in (-3.0, 4.6) for y in (-4.0, 4.0)):
        world.cone(f'pad_cone_{i}', (PAD_X + dx, y))
    world.building('garage', (PAD_X - 6.0, 16.0), (12.0, 8.0, 4.0), (0.62, 0.34, 0.24))
    world.parked_car('pad_car', (PAD_X + 8.0, -10.0), 0.0, CAR_COLOURS[1])
    world.board('board_stands', (PAD_X + 6.0, 7.0), (3.0, 1.4), 'RUNG 1\nSTANDS')


def straight(world):
    """Rungs 2 and 3: a post every 5 m, a red top and a number every 10 m."""
    world.board('board_straight', (PAD_X + 12.0, -7.5), (3.0, 1.4), 'RUNGS 2-3\nSTRAIGHT')
    steps = int(round((STRAIGHT_END - PAD_X) / POST_EVERY))
    for k in range(1, steps + 1):
        x = PAD_X + k * POST_EVERY
        metres = k * POST_EVERY
        tall = metres % BOARD_EVERY == 0
        for side, y in (('n', POST_Y), ('s', -POST_Y)):
            world.box(f'post_{side}_{k}', 'post', (x, y, 0.5), (0.12, 0.12, 1.0), WHITE,
                      solid=True)
            if tall:
                world.box(f'post_{side}_{k}_top', 'top', (x, y, 1.1), (0.14, 0.14, 0.2), RED)
        if tall:
            world.board(f'metres_{int(metres)}', (x, POST_Y + 0.6), (1.0, 0.5),
                        f'{int(metres)} m')


def crosswalk(world):
    """Rung 7: zebra stripes across the road, stop lines, signs well back from the walkers."""
    for i in range(6):
        y = -2.5 + i * 1.0
        world.box(f'zebra_{i}', 'stripe', (CROSSWALK_X, y, 0.007), (CROSSWALK_WIDTH, 0.5, 0.004),
                  WHITE)
    for side, x in (('west', CROSSWALK_X - CROSSWALK_WIDTH / 2 - 1.0),
                    ('east', CROSSWALK_X + CROSSWALK_WIDTH / 2 + 1.0)):
        size = (0.3, 2 * ROAD_HALF - 0.6, 0.004)
        world.box(f'stop_line_{side}', 'line', (x, 0.0, 0.007), size, WHITE)
    world.board('board_crosswalk', (CROSSWALK_X - 12.0, 7.0), (3.0, 1.4), 'RUNG 7\nCROSSWALK')
    for i, (x, y) in enumerate(((CROSSWALK_X - 6.0, 6.5), (CROSSWALK_X + 6.0, -6.5))):
        world.box(f'beacon_{i}', 'pole', (x, y, 1.2), (0.12, 0.12, 2.4), (0.15, 0.15, 0.15),
                  solid=True)
        world.box(f'beacon_{i}_lamp', 'lamp', (x, y, 2.55), (0.35, 0.35, 0.35), ORANGE)


def lot(world):
    """Rung 4: a small lot north of the road, its way in, parked cars at its far sides."""
    x0, x1, y0, y1 = LOT
    world.box('lot', 'lot', ((x0 + x1) / 2, (y0 + y1) / 2, 0.003), (x1 - x0, y1 - y0, 0.006),
              (0.38, 0.38, 0.40))
    world.box('lot_way_in', 'lot', (62.0, (ROAD_HALF + y0) / 2, 0.003),
              (8.0, y0 - ROAD_HALF, 0.006), (0.38, 0.38, 0.40))
    rng = random.Random(4)
    for i, x in enumerate(range(int(x0) + 4, int(x1) - 3, 3)):
        world.box(f'bay_line_n_{i}', 'line', (x - 1.5, y1 - 2.7, 0.007), (0.12, 5.0, 0.004),
                  WHITE)
        if rng.random() < 0.7:
            world.parked_car(f'lot_car_n_{i}', (x, y1 - 2.7), math.pi / 2,
                             rng.choice(CAR_COLOURS))
    for i, y in enumerate(range(int(y0) + 8, int(y1) - 6, 3)):
        world.box(f'bay_line_e_{i}', 'line', (x1 - 2.7, y - 1.5, 0.007), (5.0, 0.12, 0.004),
                  WHITE)
        if rng.random() < 0.7:
            world.parked_car(f'lot_car_e_{i}', (x1 - 2.7, y), 0.0, rng.choice(CAR_COLOURS))
    gx, gy, _ = STATIONS['navigate']['goal']
    world.box('goal_mark', 'paint', (gx, gy, 0.008), (1.2, 1.2, 0.004), YELLOW)
    world.board('board_lot', (x0 - 4.0, 7.0), (3.0, 1.4), 'RUNG 4\nLOT')
    world.building('lot_shop', ((x0 + x1) / 2, y1 + 12.0), (30.0, 10.0, 6.0),
                   (0.55, 0.52, 0.48))


def painted_station(world):
    """
    Rung 5: what tools/ladder/painted.yaml paints, drawn where it is painted, for the eye only.

    The two parked cars; red and white kerb blocks, a metre each, over the painted kerbs
    (inner edge to outer, a little above the world's own kerb); the centre line dashed in
    yellow; the goal's mark; the board. Nothing here is solid or seen by a ray.
    """
    p = PAINTING
    x0, x1 = p.stretch
    inner, outer = p.kerb
    for side, sign in (('n', 1.0), ('s', -1.0)):
        for i in range(int(x1 - x0)):
            world.box(f'paint_kerb_{side}_{i}', 'kerb', (x0 + i + 0.5, sign * (inner + outer) / 2,
                                                         0.06), (1.0, outer - inner, 0.12),
                      RED if i % 2 == 0 else WHITE, rays=False)
    for i in range(int((x1 - x0) / 4)):
        world.box(f'paint_centre_{i}', 'line', (x0 + 4 * i + 1.0, 0.0, 0.007), (2.0, 0.12, 0.004),
                  YELLOW, rays=False)
    for car, rgb in zip(p.cars, (CAR_COLOURS[0], CAR_COLOURS[1])):
        world.parked_car(f'painted_{car.name}', (car.x, car.y), 0.0, rgb,
                         size=(car.length, car.width), painted=True)
    gx, gy, _ = p.goal
    world.box('painted_goal_mark', 'paint', (gx, gy, 0.008), (1.2, 1.2, 0.004), YELLOW,
              rays=False)
    world.board('board_painted', (x0 + 2.0, 7.0), (3.0, 1.4), 'RUNG 5\nPAINTED')


def scenery(world):
    """Trees beside the road, buildings far off: never within CLEAR of a station."""
    rng = random.Random(29)
    x0, x1, y0, y1 = LOT
    for x in range(int(ROAD_X[0]) + 5, int(ROAD_X[1]) - 5, 14):
        for y in (13.0, -13.0, 22.0, -22.0):
            at = (x + rng.uniform(-3.0, 3.0), y + rng.uniform(-2.0, 2.0))
            if x0 - CLEAR < at[0] < x1 + CLEAR and at[1] > 0:
                continue        # the lot and its shop
            if abs(at[0] - (PAD_X - 6.0)) < 10.0 and at[1] > 0:
                continue        # the garage
            if abs(at[0] - CROSSWALK_X) < 2 * CLEAR:
                continue        # rung 7's walkers walk on, past the road
            world.tree(at, rng)
    for i, (x, y, sx, sy, sz) in enumerate((
            (-140.0, 55.0, 30.0, 14.0, 9.0), (-60.0, -60.0, 24.0, 18.0, 12.0),
            (10.0, 70.0, 40.0, 16.0, 18.0), (150.0, -55.0, 28.0, 20.0, 8.0),
            (170.0, 60.0, 20.0, 20.0, 24.0), (228.0, 0.0, 10.0, 60.0, 14.0))):
        world.building(f'building_{i}', (x, y), (sx, sy, sz),
                       [(0.62, 0.34, 0.24), (0.70, 0.66, 0.58), (0.45, 0.48, 0.52)][i % 3])
    for i, x in enumerate((-120.0, -95.0, -30.0, 140.0, 190.0)):
        world.parked_car(f'verge_car_{i}', (x, -9.5), 0.0, CAR_COLOURS[i % len(CAR_COLOURS)])


def build():
    """Return the world: (SDF text, {file: OBJ text or PIL picture})."""
    world = World()
    road(world)
    stands_pad(world)
    straight(world)
    crosswalk(world)
    lot(world)
    painted_station(world)
    scenery(world)
    meshes = []
    for name in ('bark', 'leaves'):
        meshes.append(
            f'        <visual name="{name}"><geometry><mesh><uri>proving_ground/meshes/'
            f'{name}.obj</uri></mesh></geometry>\n          '
            + colour((0.33, 0.24, 0.17) if name == 'bark' else (0.25, 0.48, 0.20)) +
            '\n        </visual>\n')
    trees = ('    <model name="trees">\n      <static>true</static>\n      <link name="link">\n'
             + ''.join(meshes) + '      </link>\n    </model>\n')
    files = {f'meshes/{name}.obj': obj_text(mesh) for name, mesh in world.meshes.items()}
    files.update({f'textures/{name}': pic for name, pic in world.pictures.items()})
    return world_sdf(''.join(world.models) + trees), files, world.solids


def obj_text(mesh):
    out = [f'v {x:.3f} {y:.3f} {z:.3f}\n' for x, y, z in mesh.vertices]
    out += [f'vt {u:.4f} {v:.4f}\n' for u, v in mesh.uvs]
    out += [f'vn {x:.3f} {y:.3f} {z:.3f}\n' for x, y, z in mesh.normals]
    out += [f'f {i}/{i}/{i} {i + 1}/{i + 1}/{i + 1} {i + 2}/{i + 2}/{i + 2}\n'
            for i in range(1, len(mesh.vertices), 3)]
    return ''.join(out)


def world_sdf(models):
    x0, x1, y0, y1 = GROUND
    sx, sy, cx, cy = x1 - x0, y1 - y0, (x0 + x1) / 2, (y0 + y1) / 2
    return f"""<?xml version="1.0"?>
<!--
  The proving ground: the test ladder's world (Ben, 29 Nov). MADE by tools/proving_ground.py:
  change that and run it again, never this file (tools/test.sh checks they agree).

  One road east along y = 0; a station per rung on it: the stands pad (x = -180, rung 1),
  the straight with a post every 5 m (rungs 2, 3), the crosswalk (x = 40, rung 7), the lot
  (x = 56 to 98, north, rung 4), rung 5's painted road (x = 90 to 170: two parked cars,
  red kerbs, drawn for the eye only). Trees, buildings, parked
  cars and cones beside it, so a moving car is seen to move.

  The ravensim::sensors plugin draws the car's cameras and casts the lidar and radar here.
  spherical_coordinates puts the world origin on navsat.yaml's datum: world = map.
-->
<sdf version="1.9">
  <world name="aav">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ravensim" name="ravensim::sensors"/>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{DATUM[0]}</latitude_deg>
      <longitude_deg>{DATUM[1]}</longitude_deg>
      <elevation>70.0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <scene>
      <ambient>0.55 0.55 0.58 1</ambient>
      <background>0.55 0.72 0.88 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.3 -0.8</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <pose>{cx:g} {cy:g} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{sx:g} {sy:g}</size></plane></geometry>
        </collision>
        <visual name="grass">
          <geometry><plane><normal>0 0 1</normal><size>{sx:g} {sy:g}</size></plane></geometry>
          {colour(GRASS)}
        </visual>
      </link>
    </model>

{models}  </world>
</sdf>
"""


def png_bytes(image):
    import io
    out = io.BytesIO()
    image.save(out, format='PNG', optimize=True)
    return out.getvalue()


def as_bytes(content):
    return content.encode() if isinstance(content, str) else png_bytes(content)


def differences(sdf, files):
    """Return the files in git that differ from what build() makes (names), or []."""
    wrong = [] if SDF.is_file() and SDF.read_text() == sdf else [str(SDF.relative_to(ROOT))]
    for name, content in files.items():
        path = FILES / name
        if not path.is_file() or path.read_bytes() != as_bytes(content):
            wrong.append(str(path.relative_to(ROOT)))
    kept = {str(p.relative_to(FILES)) for p in FILES.rglob('*') if p.is_file()}
    wrong += [str((FILES / k).relative_to(ROOT)) for k in sorted(kept - set(files))]
    return wrong


def write(sdf, files):
    SDF.write_text(sdf)
    for name, content in files.items():
        path = FILES / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(as_bytes(content))
    for path in FILES.rglob('*'):
        if path.is_file() and str(path.relative_to(FILES)) not in files:
            path.unlink()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--check', action='store_true',
                   help='exit 1 if the world in git is not what this makes')
    args = p.parse_args(argv)
    sdf, files, _ = build()
    if args.check:
        wrong = differences(sdf, files)
        if wrong:
            print('The proving ground is not what tools/proving_ground.py makes: '
                  + ', '.join(wrong) + '. Run: pixi run python3 tools/proving_ground.py',
                  file=sys.stderr)
            return 1
        print('The proving ground is current.')
        return 0
    write(sdf, files)
    print(f'Wrote {SDF.relative_to(ROOT)} and {len(files)} files in '
          f'{FILES.relative_to(ROOT)}/')
    return 0


if __name__ == '__main__':
    sys.exit(main())
