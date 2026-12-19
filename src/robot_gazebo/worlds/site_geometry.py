"""Build a static SDF in metres. The road runs along +X, grass is flush with it."""
from pathlib import Path
import sys

parts = ['''<sdf version="1.6"><world name="basic">
  <physics type="ode"><ode><solver><type>quick</type><iters>100</iters></solver></ode><max_step_size>0.001</max_step_size>
    <real_time_update_rate>1000</real_time_update_rate></physics>
  <gravity>0 0 -9.81</gravity>
  <scene><ambient>0.52 0.52 0.52 1</ambient><shadows>true</shadows></scene>
  <light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><cast_shadows>true</cast_shadows><diffuse>0.8 0.8 0.8 1</diffuse><specular>0.15 0.15 0.15 1</specular><direction>0.4 0.35 -1</direction></light>
  <gui><camera name="overview"><pose>-12 -12 17 0 0.79 0.785398</pose></camera></gui>
  <plugin name="state" filename="libgazebo_ros_state.so">
    <ros><namespace>/gazebo</namespace></ros><update_rate>10</update_rate>
  </plugin>
  <model name="range"><static>true</static><link name="site">''']


def add(name, xyz, size, material, solid=True):
    def fmt(values):
        return ' '.join(f'{v:.6f}' for v in values)
    if len(size) == 3:
        geom = f'<box><size>{fmt(size)}</size></box>'
    elif len(size) == 2:
        geom = f'<cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder>'
    else:
        geom = f'<sphere><radius>{size[0]}</radius></sphere>'
    body = f'<pose>{fmt(xyz)} 0 0 0</pose><geometry>{geom}</geometry>'
    if solid:
        parts.append(f'<collision name="{name}">{body}</collision>')
    if material:
        parts.append(f'<visual name="{name}">{body}<material><script>'
                     '<uri>file://media/materials/scripts/gazebo.material</uri>'
                     f'<name>Gazebo/{material}</name></script></material></visual>')


