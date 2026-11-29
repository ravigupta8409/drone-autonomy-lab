#!/usr/bin/env python3
"""
make_mapping_yard.py - generate a Gazebo world that visual SLAM can track.

PX4's own worlds are mostly flat grey: no texture, so camera-based odometry has
nothing to lock on to. This script draws random-pattern textures (pure Python,
no extra packages) and writes a world with:
  - a 32 m x 32 m tiled, textured floor
  - 16 textured crates in a ring 8.5-13 m from the centre (the flight area
    inside 7 m stays clear)
  - 4 tall pillars and a wall further out, for loop closures
  (Gazebo world axes: +x = east, +y = north)
  - the x500_rgbd drone at the origin, named x500_rgbd_0

    python3 ~/drone/sim/make_mapping_yard.py          # writes into ~/drone/sim
    python3 ~/drone/sim/make_mapping_yard.py --seed 7 # a different layout

Output: textures/*.png and worlds/mapping_yard.sdf next to this script.
Physics, sensors etc. come from PX4's server.config (start_yard.sh sets that up).
"""
import argparse
import math
import os
import random
import struct
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = 'mapping_yard'


# ---------- tiny PNG writer and drawing helpers ----------
def write_png(path, size, pixels):
    """pixels: bytearray of size*size RGB triplets, row by row."""
    raw = b''.join(b'\x00' + bytes(pixels[y * size * 3:(y + 1) * size * 3]) for y in range(size))

    def chunk(kind, data):
        return (struct.pack('>I', len(data)) + kind + data
                + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff))

    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n')
        f.write(chunk(b'IHDR', struct.pack('>IIBBBBB', size, size, 8, 2, 0, 0, 0)))
        f.write(chunk(b'IDAT', zlib.compress(raw, 6)))
        f.write(chunk(b'IEND', b''))


def fill_rect(px, size, x0, y0, w, h, rgb):
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(size, x0 + w), min(size, y0 + h)
    if x1 <= x0:
        return
    row = bytes(rgb) * (x1 - x0)
    for y in range(y0, y1):
        o = (y * size + x0) * 3
        px[o:o + len(row)] = row


def fill_circle(px, size, cx, cy, r, rgb):
    for y in range(max(0, cy - r), min(size, cy + r + 1)):
        half = int(math.sqrt(max(0, r * r - (y - cy) ** 2)))
        fill_rect(px, size, cx - half, y, 2 * half + 1, 1, rgb)


def random_color(rng, lo=20, hi=235):
    return [rng.randint(lo, hi) for _ in range(3)]


def make_texture(path, rng, size, shapes, earthy=False):
    """Blotchy background plus many hard-edged shapes = lots of trackable corners."""
    px = bytearray(size * size * 3)
    base = [rng.randint(90, 150), rng.randint(80, 130), rng.randint(50, 100)] if earthy \
        else random_color(rng, 60, 200)
    block = 16
    for by in range(0, size, block):
        for bx in range(0, size, block):
            shade = [max(0, min(255, c + rng.randint(-25, 25))) for c in base]
            fill_rect(px, size, bx, by, block, block, shade)
    # floor: smaller "gravel" so the ground still has detail right under the drone
    smallest, largest = (size // 128, size // 20) if earthy else (size // 64, size // 8)
    for _ in range(shapes):
        rgb = ([max(0, min(255, c + rng.randint(-70, 70))) for c in base] if earthy
               else random_color(rng))
        x, y = rng.randrange(size), rng.randrange(size)
        s = rng.randint(smallest, largest)
        if rng.random() < 0.5:
            fill_rect(px, size, x, y, s, rng.randint(smallest, largest), rgb)
        else:
            fill_circle(px, size, x, y, s // 2, rgb)
    write_png(path, size, px)


# ---------- SDF snippets ----------
def material(texture):
    return f"""<material>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
          <pbr><metal>
            <albedo_map>{texture}</albedo_map>
            <roughness>0.9</roughness>
            <metalness>0</metalness>
          </metal></pbr>
        </material>"""


def static_box(name, x, y, yaw, sx, sy, sz, texture):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {sz / 2:.2f} 0 0 {yaw:.3f}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>
          {material(texture)}
        </visual>
      </link>
    </model>"""


def floor_tiles(textures, tiles=8, tile=4.0):
    visuals = []
    half = tiles * tile / 2
    for i in range(tiles):
        for j in range(tiles):
            x, y = -half + tile * (i + 0.5), -half + tile * (j + 0.5)
            tex = textures[(i * 3 + j * 5) % len(textures)]
            visuals.append(f"""
        <visual name="tile_{i}_{j}">
          <pose>{x:.1f} {y:.1f} -0.01 0 0 0</pose>
          <geometry><box><size>{tile} {tile} 0.02</size></box></geometry>
          {material(tex)}
        </visual>""")
    return f"""
    <model name="yard_floor">
      <static>true</static>
      <link name="link">{''.join(visuals)}
      </link>
    </model>"""


WORLD_HEADER = """<?xml version="1.0" encoding="UTF-8"?>
<!-- Generated by make_mapping_yard.py - edit the script, not this file. -->
<sdf version="1.9">
  <world name="{world}">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.7 0.75 0.8 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 100 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>0.3 0.4 -0.85</direction>
    </light>
    <!-- Same location as PX4's default world, so GPS works when it is enabled -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>488</elevation>
    </spherical_coordinates>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry>
        </collision>
        <visual name="visual">
          <pose>0 0 -0.03 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry>
          <material><diffuse>0.55 0.6 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

WORLD_FOOTER = """
    <include>
      <uri>model://x500_rgbd</uri>
      <name>x500_rgbd_0</name>
      <pose>0 0 0 0 0 0</pose>
    </include>
  </world>
</sdf>
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--seed', type=int, default=42, help='layout/texture seed (default: %(default)s)')
    args = parser.parse_args()
    rng = random.Random(args.seed)

    tex_dir = os.path.join(HERE, 'textures')
    world_dir = os.path.join(HERE, 'worlds')
    os.makedirs(tex_dir, exist_ok=True)
    os.makedirs(world_dir, exist_ok=True)

    print('Drawing textures ...')
    crate_tex, floor_tex = [], []
    for i in range(12):
        path = os.path.join(tex_dir, f'crate_{i:02d}.png')
        make_texture(path, rng, 256, shapes=140)
        crate_tex.append(path)
    for i in range(6):
        path = os.path.join(tex_dir, f'floor_{i:02d}.png')
        make_texture(path, rng, 512, shapes=2500, earthy=True)
        floor_tex.append(path)

    parts = [WORLD_HEADER.format(world=WORLD), floor_tiles(floor_tex)]
    # Crates: a ring 8.5-13 m out, so a 5 m circle at 2-3 m height stays well clear.
    n = 16
    for k in range(n):
        a = 2 * math.pi * k / n + rng.uniform(-0.12, 0.12)
        r = rng.uniform(8.5, 13.0)
        sx, sy, sz = rng.uniform(1.0, 2.5), rng.uniform(1.0, 2.5), rng.uniform(0.8, 2.5)
        parts.append(static_box(f'crate_{k:02d}', r * math.cos(a), r * math.sin(a),
                                rng.uniform(0, math.pi), sx, sy, sz, rng.choice(crate_tex)))
    # Tall landmarks further out.
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2
        parts.append(static_box(f'pillar_{k}', 15 * math.cos(a), 15 * math.sin(a), 0,
                                0.8, 0.8, 4.0, rng.choice(crate_tex)))
    parts.append(static_box('wall_east', 16.0, 0.0, 0, 0.3, 8.0, 3.0, rng.choice(crate_tex)))
    parts.append(WORLD_FOOTER)

    world_path = os.path.join(world_dir, f'{WORLD}.sdf')
    with open(world_path, 'w') as f:
        f.write(''.join(parts))
    print(f'Wrote {world_path}')
    print(f'      {len(crate_tex) + len(floor_tex)} textures in {tex_dir}')


if __name__ == '__main__':
    main()
