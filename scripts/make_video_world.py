#!/usr/bin/env python3
"""Video world for the comparison videos (scripts/record_videos.sh): blf_world.sdf (same physics, BlfWrenchSystem wind
model) plus the BlfVideoSystem plugin and its models: follow camera (topic blf_cam, 960x1080, 30 Hz of simulation time),
reference sphere (green), reference helix (green dots, drawn when an S1 helix starts), vehicle trail (orange dots) and a 1 m floor grid.

usage: make_video_world.py [v1|v2]     -> PX4-Autopilot/Tools/simulation/gz/worlds/blf_world_video.sdf
  v1: videos of results/videos/ (camera 4.4 m south-east, trail of the last 6 s)
  v2 (default): videos of results/videos/v2/ (same view direction as v1, closer: 2.6 m; dense, thinner, darker orange
      trail restarted at the scenario start (no takeoff in it), 700 spheres every 20 ms = 14 s, i.e. the whole scenario)
"""
import os
import sys

from paths import PX4

WORLDS = os.path.join(PX4, 'Tools', 'simulation', 'gz', 'worlds')
N_PATH = 150
# CAM_OFFSET: ENU from the (low-passed) vehicle position; trail: sphere count, period [s], radius [m]
VERSIONS = {'v1': dict(CAM_OFFSET='3.2 -2.6 1.4', N_TRAIL=120, TRAIL_PERIOD=0.05, TRAIL_R=0.012, TRAIL_EMI='1 0.45 0', TRAIL_RESET='false'),
            'v2': dict(CAM_OFFSET='1.92 -1.56 0.84', N_TRAIL=700, TRAIL_PERIOD=0.02, TRAIL_R=0.008, TRAIL_EMI='0.55 0.16 0', TRAIL_RESET='true')}
VERSIONS['v3'] = VERSIONS['v2']     # v3: v2 world, BLF panel with the xi-barrier law (airframe 4063)
V = VERSIONS[sys.argv[1] if len(sys.argv) > 1 else 'v2']
CAM_OFFSET, N_TRAIL = V['CAM_OFFSET'], V['N_TRAIL']


def dot(name, rgb, r, alpha=0.0, emissive=None):
    return (f'    <model name="{name}"><static>true</static><pose>0 0 -20 0 0 0</pose><link name="link">'
            f'<visual name="v"><geometry><sphere><radius>{r}</radius></sphere></geometry><transparency>{alpha}</transparency>'
            f'<cast_shadows>false</cast_shadows><material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
            f'<emissive>{emissive or rgb} 1</emissive></material></visual></link></model>')


def main():
    src = open(os.path.join(WORLDS, 'blf_world.sdf')).read()
    src = src.replace('<world name="blf_world">', '<world name="blf_world_video">', 1)
    src = src.replace('    <!-- blf_control experiments:', '    <!-- video version of blf_world.sdf (scripts/make_video_world.py): same physics, plus camera and markers.\n'
                      '         blf_control experiments:', 1)
    plugin = f"""    <plugin filename="libBlfVideoSystem.so" name="custom::BlfVideoSystem">
      <model_prefix>x500</model_prefix>
      <link_name>base_link</link_name>
      <camera_model>blf_cam</camera_model>
      <camera_offset>{CAM_OFFSET}</camera_offset>
      <follow_tc>0.6</follow_tc>
      <reference_model>blf_ref</reference_model>
      <path_prefix>blf_path_</path_prefix>
      <path_count>{N_PATH}</path_count>
      <path_T>6.0</path_T>
      <trail_prefix>blf_trail_</trail_prefix>
      <trail_count>{N_TRAIL}</trail_count>
      <trail_period>{V['TRAIL_PERIOD']}</trail_period>
      <trail_reset_on_start>{V['TRAIL_RESET']}</trail_reset_on_start>
    </plugin>
"""
    anchor = '    <physics type="ode">'
    src = src.replace(anchor, plugin + anchor, 1)
    models = ['    <!-- ===== video only (BlfVideoSystem) ===== -->',
              '    <model name="blf_cam"><static>true</static><pose>3 -3 2 0 0 0</pose><link name="link">'
              '<sensor name="cam" type="camera"><always_on>1</always_on><update_rate>30</update_rate><visualize>false</visualize>'
              '<topic>blf_cam</topic><camera><horizontal_fov>0.95</horizontal_fov>'
              '<image><width>960</width><height>1080</height><format>R8G8B8</format></image>'
              '<clip><near>0.05</near><far>200</far></clip></camera></sensor></link></model>',
              '    <model name="blf_ref"><static>true</static><pose>0 0 -20 0 0 0</pose><link name="link">'
              '<visual name="sphere"><geometry><sphere><radius>0.07</radius></sphere></geometry><transparency>0.35</transparency>'
              '<cast_shadows>false</cast_shadows><material><ambient>0 0.8 0 1</ambient><diffuse>0 0.9 0 1</diffuse>'
              '<emissive>0 0.4 0 1</emissive></material></visual></link></model>']
    models += [dot(f'blf_path_{i}', '0 0.75 0', 0.012) for i in range(N_PATH)]
    models += [dot(f'blf_trail_{i}', '1 0.45 0', V['TRAIL_R'], emissive=V['TRAIL_EMI']) for i in range(N_TRAIL)]
    grid = ['    <model name="blf_grid"><static>true</static><link name="link">']
    for k in range(-10, 11):
        grid.append(f'<visual name="gx{k + 10}"><pose>{k} 0 0.003 0 0 0</pose><geometry><box><size>0.02 20 0.004</size></box></geometry>'
                    '<material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material></visual>')
        grid.append(f'<visual name="gy{k + 10}"><pose>0 {k} 0.003 0 0 0</pose><geometry><box><size>20 0.02 0.004</size></box></geometry>'
                    '<material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material></visual>')
    grid.append('</link></model>')
    models.append(''.join(grid))
    src = src.replace('  </world>', '\n'.join(models) + '\n  </world>', 1)
    out = os.path.join(WORLDS, 'blf_world_video.sdf')
    open(out, 'w').write(src)
    print('written', out)


if __name__ == '__main__':
    main()
