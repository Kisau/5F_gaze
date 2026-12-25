#!/usr/bin/env python3
"""Extrude occupied cells from the upstream ROS map into a Gazebo Fortress world."""
from pathlib import Path
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parent
MAP = ROOT / 'map_edited.yaml'
OUT = ROOT / 'gazebo_map.sdf'


def main():
    cfg = yaml.safe_load(MAP.read_text())
    image = Image.open(MAP.parent / cfg['image']).convert('L')
    width, height = image.size
    res = cfg['resolution']
    ox, oy, _ = cfg['origin']
    pix = image.load()
    # ROS trinary occupied threshold: black is occupied; gray is unknown.
    rows = []
    for row in range(height):
        spans = []
        col = 0
        while col < width:
            if pix[col, height - 1 - row] > 89:
                col += 1
                continue
            start = col
            while col < width and pix[col, height - 1 - row] <= 89:
                col += 1
            spans.append((start, col))
        rows.append(spans)
    # Merge equal horizontal spans vertically, reducing the number of collision boxes.
    active = {}
    rects = []
    for row, spans in enumerate(rows + [[]]):
        current = set(spans)
        for span, start_row in list(active.items()):
            if span not in current:
                rects.append((span[0], span[1], start_row, row))
                del active[span]
        for span in spans:
            active.setdefault(span, row)

    parts = [f'''<sdf version="1.8"><world name="map_world">
  <plugin filename="libignition-gazebo-physics-system.so" name="ignition::gazebo::systems::Physics"/>
  <plugin filename="libignition-gazebo-user-commands-system.so" name="ignition::gazebo::systems::UserCommands"/>
  <plugin filename="libignition-gazebo-scene-broadcaster-system.so" name="ignition::gazebo::systems::SceneBroadcaster"/>
  <plugin filename="libignition-gazebo-sensors-system.so" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <gravity>0 0 -9.8</gravity>
  <scene><ambient>0.85 0.85 0.85 1</ambient><background>0.91 0.94 0.96 1</background></scene>
  <light name="sun" type="directional"><pose>0 0 30 0 0 0</pose><diffuse>0.8 0.8 0.78 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 -0.4 -0.85</direction><cast_shadows>false</cast_shadows></light>
  <model name="floor"><static>true</static><link name="floor"><collision name="collision"><geometry><box><size>{width*res:.3f} {height*res:.3f} 0.1</size></box></geometry></collision><visual name="visual"><geometry><box><size>{width*res:.3f} {height*res:.3f} 0.1</size></box></geometry><material><ambient>0.94 0.93 0.89 1</ambient><diffuse>0.94 0.93 0.89 1</diffuse></material></visual></link><pose>{ox+width*res/2:.3f} {oy+height*res/2:.3f} -0.05 0 0 0</pose></model>
  <model name="walls"><static>true</static><link name="walls">''']
    for n, (x0, x1, y0, y1) in enumerate(rects):
        x = ox + (x0+x1)*res/2
        y = oy + (y0+y1)*res/2
        size = f'{(x1-x0)*res:.3f} {(y1-y0)*res:.3f} 3'
        pose = f'{x:.3f} {y:.3f} 1.5 0 0 0'
        parts.append(f'<collision name="c{n}"><pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry></collision><visual name="v{n}"><pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry><material><ambient>0.35 0.49 0.57 1</ambient><diffuse>0.35 0.49 0.57 1</diffuse></material></visual>')
    parts.append('</link></model>')
    parts.append('''<model name="robot"><pose>6.108 0.1 0.16 0 0 0</pose>
      <link name="base_link"><inertial><mass>12</mass><inertia><ixx>0.2</ixx><iyy>0.3</iyy><izz>0.4</izz></inertia></inertial>
        <collision name="body_col"><geometry><box><size>0.46 0.39 0.18</size></box></geometry></collision>
        <visual name="body_vis"><geometry><box><size>0.46 0.39 0.18</size></box></geometry><material><diffuse>0.1 0.3 0.8 1</diffuse></material></visual>
        <sensor name="lidar" type="gpu_lidar"><pose>0 0 0.22 0 0 0</pose><topic>/gazebo/scan</topic><update_rate>10</update_rate><always_on>true</always_on><lidar><scan><horizontal><samples>720</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan><range><min>0.08</min><max>20</max><resolution>0.01</resolution></range></lidar></sensor>
      </link>''')
    for side, sign in [('left', 1), ('right', -1)]:
        for end, x in [('front', 0.155), ('rear', -0.155)]:
            name = f'{end}_{side}_wheel'
            y = sign * 0.175
            parts.append(f'''<link name="{name}"><pose>{x} {y} -0.088 -1.5707963 0 0</pose><inertial><mass>0.4</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial><collision name="col"><geometry><cylinder><radius>0.072</radius><length>0.045</length></cylinder></geometry><surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface></collision><visual name="vis"><geometry><cylinder><radius>0.072</radius><length>0.045</length></cylinder></geometry></visual></link><joint name="{name}_joint" type="revolute"><parent>base_link</parent><child>{name}</child><axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>''')
    parts.append('''<plugin filename="libignition-gazebo-diff-drive-system.so" name="ignition::gazebo::systems::DiffDrive">
      <left_joint>front_left_wheel_joint</left_joint><left_joint>rear_left_wheel_joint</left_joint>
      <right_joint>front_right_wheel_joint</right_joint><right_joint>rear_right_wheel_joint</right_joint>
      <!-- Four-wheel skid steering needs a wider effective separation to
           match physical yaw to the plugin's wheel odometry. -->
      <wheel_separation>0.50</wheel_separation><wheel_radius>0.072</wheel_radius>
      <topic>/cmd_vel</topic><odom_topic>/odom</odom_topic><frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id>
    </plugin></model></world></sdf>''')
    OUT.write_text('\n'.join(parts))
    print(f'{OUT}: {len(rects)} merged wall boxes, height 3 m, map {width*res:.2f} x {height*res:.2f} m')


if __name__ == '__main__':
    main()
