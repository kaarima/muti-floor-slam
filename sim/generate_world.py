#!/usr/bin/env python3
"""Generates the Gazebo (Harmonic, SDF 1.9) multi-floor office building.

The floor plan comes from sim/layouts/office_floor.txt, exported from the core
simulator (mfslam_export_layout), so Gazebo and the unit tests share one
layout. Every floor gets the same walls plus a little furniture of its own
(so floors can be told apart by appearance, as in the core tests).

Floors are 3 m apart. A lift platform at the west end of the corridor moves
between floors (prismatic joint, gz-sim JointPositionController in velocity
mode, commanded on the gz topic /lift/cmd_pos in metres). The floor slabs have
an opening above the platform.

Usage: sim/generate_world.py [--floors 3] [--layout FILE] [--out FILE]
"""

import argparse
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_LAYOUT = os.path.join(HERE, 'layouts', 'office_floor.txt')
DEFAULT_OUT = os.path.join(HERE, '..', 'ros2', 'mfslam_gazebo', 'worlds', 'office_building.sdf')

FLOOR_HEIGHT = 3.0
WALL_HEIGHT = 2.6
WALL_THICKNESS = 0.1
SLAB_THICKNESS = 0.2
BUILDING = (0.0, 0.0, 30.0, 14.0)      # x0, y0, x1, y1 of the footprint
SHAFT = (0.25, 6.25, 1.75, 7.75)       # lift opening in the slabs
PLATFORM_THICKNESS = 0.02

# Furniture that differs between floors (x0, y0, x1, y1), same as the core
# tests and mfslam_sim_node.
FLOOR_EXTRAS = {
    0: [(5.0, 6.0, 5.6, 6.3), (14.0, 10.0, 15.0, 11.0)],
    1: [(17.0, 7.7, 17.8, 8.0), (26.0, 6.0, 26.5, 6.4)],
    2: [(9.0, 7.7, 9.4, 8.0), (20.0, 2.0, 21.0, 3.0)],
}


def read_layout(path):
    segments = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            x0, y0, x1, y1 = (float(v) for v in line.split())
            segments.append((x0, y0, x1, y1))
    return segments


def rectangle(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def box_link(name, cx, cy, cz, sx, sy, sz, yaw=0.0, color='0.8 0.8 0.8 1'):
    return f"""      <link name="{name}">
        <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.6f}</pose>
        <collision name="collision"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>
      </link>
"""


def floor_model(index, segments):
    z0 = index * FLOOR_HEIGHT
    links = []
    for i, (x0, y0, x1, y1) in enumerate(segments + [s for r in FLOOR_EXTRAS.get(index, []) for s in rectangle(*r)]):
        length = math.hypot(x1 - x0, y1 - y0)
        if length < 1e-6:
            continue
        # Extend each wall by half its thickness so corners close.
        links.append(box_link(f'wall_{i}', (x0 + x1) / 2, (y0 + y1) / 2, z0 + WALL_HEIGHT / 2,
                              length + WALL_THICKNESS, WALL_THICKNESS, WALL_HEIGHT,
                              math.atan2(y1 - y0, x1 - x0)))
    if index > 0:
        # Slab around the shaft opening: four pieces.
        bx0, by0, bx1, by1 = BUILDING
        sx0, sy0, sx1, sy1 = SHAFT
        zc = z0 - SLAB_THICKNESS / 2
        pieces = [
            (sx1, by0, bx1, by1),   # east of the shaft
            (bx0, by0, sx1, sy0),   # south-west
            (bx0, sy1, sx1, by1),   # north-west
            (bx0, sy0, sx0, sy1),   # west strip
        ]
        for j, (px0, py0, px1, py1) in enumerate(pieces):
            if px1 - px0 > 1e-6 and py1 - py0 > 1e-6:
                links.append(box_link(f'slab_{j}', (px0 + px1) / 2, (py0 + py1) / 2, zc, px1 - px0, py1 - py0,
                                      SLAB_THICKNESS, color='0.6 0.6 0.55 1'))
    return f"""    <model name="floor_{index}">
      <static>true</static>
{''.join(links)}    </model>
"""


def lift_model(floors):
    sx0, sy0, sx1, sy1 = SHAFT
    cx, cy = (sx0 + sx1) / 2, (sy0 + sy1) / 2
    size_x, size_y = sx1 - sx0 - 0.1, sy1 - sy0 - 0.1
    top = (floors - 1) * FLOOR_HEIGHT + 0.5
    return f"""    <model name="lift">
      <pose>{cx:.3f} {cy:.3f} 0 0 0 0</pose>
      <link name="anchor">
        <inertial><mass>1.0</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
      </link>
      <joint name="anchor_to_world" type="fixed">
        <parent>world</parent>
        <child>anchor</child>
      </joint>
      <link name="platform">
        <pose>0 0 {PLATFORM_THICKNESS / 2:.3f} 0 0 0</pose>
        <inertial><mass>50.0</mass><inertia><ixx>10</ixx><iyy>10</iyy><izz>20</izz></inertia></inertial>
        <collision name="collision"><geometry><box><size>{size_x:.3f} {size_y:.3f} {PLATFORM_THICKNESS}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{size_x:.3f} {size_y:.3f} {PLATFORM_THICKNESS}</size></box></geometry>
          <material><ambient>0.2 0.4 0.8 1</ambient><diffuse>0.2 0.4 0.8 1</diffuse></material></visual>
      </link>
      <joint name="lift_joint" type="prismatic">
        <parent>anchor</parent>
        <child>platform</child>
        <axis>
          <xyz>0 0 1</xyz>
          <limit><lower>0</lower><upper>{top:.2f}</upper><effort>100000</effort><velocity>1.0</velocity></limit>
        </axis>
      </joint>
      <!-- Target height in metres on /lift/cmd_pos (gz.msgs.Double); floor k is k * {FLOOR_HEIGHT}. -->
      <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
        <joint_name>lift_joint</joint_name>
        <topic>/lift/cmd_pos</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <p_gain>1.0</p_gain>
        <i_gain>0.0</i_gain>
        <d_gain>0.0</d_gain>
        <cmd_max>0.6</cmd_max>
        <cmd_min>-0.6</cmd_min>
      </plugin>
    </model>
"""


def world(floors, segments):
    models = ''.join(floor_model(k, segments) for k in range(floors))
    return f"""<?xml version="1.0"?>
<!-- Generated by sim/generate_world.py from sim/layouts/office_floor.txt. Do not edit by hand. -->
<sdf version="1.9">
  <world name="office_building">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>

    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.8 0.85 0.9 1</background>
    </scene>
    <light type="directional" name="sun">
      <pose>15 7 30 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material></visual>
      </link>
    </model>

{models}{lift_model(floors)}  </world>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--floors', type=int, default=3)
    ap.add_argument('--layout', default=DEFAULT_LAYOUT)
    ap.add_argument('--out', default=DEFAULT_OUT)
    args = ap.parse_args()
    sdf = world(args.floors, read_layout(args.layout))
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        f.write(sdf)
    print(f'wrote {os.path.normpath(args.out)} ({args.floors} floors)')


if __name__ == '__main__':
    main()
