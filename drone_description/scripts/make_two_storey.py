#!/usr/bin/env python3
"""
Write worlds/two_storey.sdf: a house with two floors, stairs, ceilings and glass.

Change the numbers or lists here and run this again. Everything is made of boxes, given by their
lowest and highest corner in metres. The drone starts at 0, 0, facing the hall (x).

The glass is only there to crash into. It has a white frame, but the pane itself cannot be seen:
real glass is nearly invisible to a lidar and a depth camera, and Gazebo's depth camera would see
even a transparent pane as a solid wall.

              north, y = 6                              north, y = 6
     +-----------+----------+                  +-----------+----------+
     |  kitchen         hall |                  | bedroom 2    landing |
     |           |          |                  |           |          |
     +---  ------+       | ^|                  +-----------+       | ^| stairs come up here
     |  living          s||                   | bedroom 1        g||
     |  room     |      s||                   |           |      g|| (g: glass balustrade)
     +--glass----+----------+                  +-----------+----------+
              garden              downstairs                              upstairs
"""
from pathlib import Path

WEST, EAST, SOUTH, NORTH = -2.5, 7.5, -2.0, 6.0     # middles of the outside walls
MIDDLE_X, MIDDLE_Y = 3.0, 2.0                       # and of the inside ones
HALF = 0.05                 # half the thickness of a wall
CEILING = 2.5               # above the floor
SLAB = 0.2                  # thickness of the floor between the storeys
UPSTAIRS = CEILING + SLAB
DOOR, DOOR_TOP = 1.05, 2.0  # wide enough for the x500, see house.sdf

STEPS = 14                  # each 19 cm high, the last one is the upstairs floor
TREAD = 0.25
STAIRS_WIDTH = 1.0          # between the outside wall and the glass balustrade
STAIRS_X = EAST - HALF - STAIRS_WIDTH
STAIRS_Y = -0.5             # where the first step starts. They go up towards the north
STAIRS_END = STAIRS_Y + (STEPS - 1) * TREAD

WALL = '0.85 0.83 0.78 1'
WHITE = '0.93 0.93 0.93 1'
WOOD = '0.55 0.38 0.24 1'
CLOTH = '0.35 0.42 0.55 1'
FENCE = '0.45 0.35 0.25 1'
GLASS = None                # nothing to see
FRAME = 0.04                # m, round the glass
FLOOR_PICTURE = 'model://house_floor/materials/floor.jpg'

boxes = []                  # name, low corner, high corner, colour


def box(name, low, high, colour):
    boxes.append((f'{name}_{len(boxes)}', low, high, colour))


def wall(name, along, at, start, end, floor, holes=()):
    """
    Add a wall along 'x' or 'y', at a fixed place on the other axis.

    Each hole is (middle, width, bottom, top, glass), with heights above the floor.
    """
    def part(a, b, low, high, colour=WALL, half=HALF, kind='wall'):
        if b - a < 0.001 or high - low < 0.001:
            return
        corners = [(a, at - half, floor + low), (b, at + half, floor + high)]
        if along == 'y':
            corners = [(y, x, z) for x, y, z in corners]
        box(f'{kind}_{name}', *corners, colour)

    for middle, width, bottom, top, glass in sorted(holes):
        a, b = middle - width / 2, middle + width / 2
        part(start, a, 0, CEILING)
        part(a, b, 0, bottom)
        part(a, b, top, CEILING)
        if glass:
            part(a + FRAME, b - FRAME, bottom + FRAME, top - FRAME, GLASS, 0.005, 'glass')
            for ends in [(a, a + FRAME, bottom, top), (b - FRAME, b, bottom, top),
                         (a + FRAME, b - FRAME, bottom, bottom + FRAME),
                         (a + FRAME, b - FRAME, top - FRAME, top)]:
                part(*ends, WHITE, HALF, 'frame')
        start = b
    part(start, end, 0, CEILING)


def door(middle):
    return middle, DOOR, 0, DOOR_TOP, False


def window(middle, width=1.5):
    return middle, width, 0.9, 2.1, True


def build():
    for level, floor in (('down', 0.0), ('up', UPSTAIRS)):
        up = level == 'up'
        patio = (0.5, 2.4, 0.0, 2.1, True)
        wall(f'south_{level}', 'x', SOUTH, WEST, EAST, floor, [window(0.5) if up else patio])
        wall(f'north_{level}', 'x', NORTH, WEST, EAST, floor, [window(0.0), window(5.0)])
        wall(f'west_{level}', 'y', WEST, SOUTH, NORTH, floor, [window(0.0), window(4.0)])
        wall(f'east_{level}', 'y', EAST, SOUTH, NORTH, floor)
        wall(f'hall_{level}', 'y', MIDDLE_X, SOUTH, NORTH, floor, [door(0.0), door(4.0)])
        wall(f'rooms_{level}', 'x', MIDDLE_Y, WEST, MIDDLE_X, floor, [] if up else [door(0.0)])

    # The floor upstairs has a hole over the stairs. The roof has none.
    for low, high in [((WEST, SOUTH), (STAIRS_X, NORTH)),
                      ((STAIRS_X, SOUTH), (EAST, STAIRS_Y)),
                      ((STAIRS_X, STAIRS_END), (EAST, NORTH))]:
        box('ceiling', (*low, CEILING), (*high, UPSTAIRS - 0.02), WHITE)
        box('floor', (*low, UPSTAIRS - 0.02), (*high, UPSTAIRS), 'floor')
    roof = UPSTAIRS + CEILING
    box('roof', (WEST, SOUTH, roof), (EAST, NORTH, roof + SLAB), WHITE)

    rise = UPSTAIRS / STEPS
    for i in range(STEPS - 1):
        y = STAIRS_Y + i * TREAD
        box('step', (STAIRS_X, y, 0), (EAST - HALF, y + TREAD, (i + 1) * rise), WOOD)
    box('glass_balustrade', (STAIRS_X - 0.01, STAIRS_Y, UPSTAIRS),
        (STAIRS_X, STAIRS_END, UPSTAIRS + 1.0), GLASS)
    box('glass_balustrade', (STAIRS_X, STAIRS_Y - 0.01, UPSTAIRS),
        (EAST - HALF, STAIRS_Y, UPSTAIRS + 1.0), GLASS)
    # Its handrail, on two thin posts.
    top = UPSTAIRS + 1.0
    box('rail', (STAIRS_X - 0.03, STAIRS_Y - 0.03, top), (STAIRS_X + 0.01, STAIRS_END, top + 0.04),
        WOOD)
    box('rail', (STAIRS_X, STAIRS_Y - 0.03, top), (EAST - HALF, STAIRS_Y + 0.01, top + 0.04), WOOD)
    for y in (STAIRS_Y - 0.03, STAIRS_END - 0.04):
        box('post', (STAIRS_X - 0.03, y, UPSTAIRS), (STAIRS_X + 0.01, y + 0.04, top), WOOD)

    for name, low, high in [('west', (-4.5, -6), (-4.4, -2)), ('east', (5.4, -6), (5.5, -2)),
                            ('south', (-4.5, -6.1), (5.5, -6))]:
        box(f'fence_{name}', (*low, 0), (*high, 1.8), FENCE)

    # Furniture: name, x, y, sizes, colour and storey.
    for name, x, y, size, colour, floor in [
            ('sofa', -1.95, -0.2, (0.9, 1.8, 0.8), CLOTH, 0),
            ('shelf', 1.6, 1.75, (1.0, 0.35, 1.9), WOOD, 0),
            ('counter', -2.1, 4.6, (0.6, 2.4, 0.9), WHITE, 0),
            ('fridge', -2.1, 2.55, (0.7, 0.7, 1.8), WHITE, 0),
            ('table', 1.2, 4.4, (1.4, 0.8, 0.75), WOOD, 0),
            ('cupboard', 3.3, 1.9, (0.4, 1.4, 1.2), WOOD, 0),
            ('bed', -1.4, -0.9, (2.0, 1.5, 0.5), CLOTH, UPSTAIRS),
            ('wardrobe', 0.6, 1.6, (1.5, 0.6, 2.0), WOOD, UPSTAIRS),
            ('bed', -1.4, 5.1, (2.0, 1.5, 0.5), CLOTH, UPSTAIRS),
            ('desk', 1.5, 2.45, (1.3, 0.7, 0.75), WOOD, UPSTAIRS),
            ('drawers', 3.35, 2.0, (0.5, 1.2, 0.9), WOOD, UPSTAIRS)]:
        box(name, (x - size[0] / 2, y - size[1] / 2, floor),
            (x + size[0] / 2, y + size[1] / 2, floor + size[2]), colour)


def material(colour):
    if colour == 'floor':
        return ('<material><diffuse>1 1 1 1</diffuse><pbr><metal>'
                f'<albedo_map>{FLOOR_PICTURE}</albedo_map><metalness>0</metalness>'
                '<roughness>1</roughness></metal></pbr></material>')
    return f'<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>'


def sdf_of(name, low, high, colour):
    middle = ' '.join(f'{(a + b) / 2:.4f}' for a, b in zip(low, high))
    size = ' '.join(f'{b - a:.4f}' for a, b in zip(low, high))
    shape = f'<pose>{middle} 0 0 0</pose><geometry><box><size>{size}</size></box></geometry>'
    text = f'        <collision name="{name}">{shape}</collision>\n'
    if colour != GLASS:
        text += f'        <visual name="{name}_visual">{shape}{material(colour)}</visual>\n'
    return text


def main():
    worlds = Path(__file__).resolve().parent.parent / 'worlds'
    start = (worlds / 'house.sdf').read_text()
    # The same light, ground and physics as the first house.
    start = start[start.index('<sdf'):start.index('    <model name="walls">')]
    start = start.replace('<world name="house">', '<world name="two_storey">')
    build()
    house = ''.join(sdf_of(*b) for b in boxes)
    (worlds / 'two_storey.sdf').write_text(
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<!-- Written by scripts/make_two_storey.py. Change that, not this file. -->\n'
        f'{start}    <model name="house">\n      <static>true</static>\n'
        f'      <link name="link">\n{house}      </link>\n    </model>\n  </world>\n</sdf>\n')
    print(f'{len(boxes)} boxes, {sum(b[0].startswith("glass") for b in boxes)} of them glass')


if __name__ == '__main__':
    main()
