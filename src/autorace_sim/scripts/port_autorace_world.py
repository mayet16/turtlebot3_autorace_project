#!/usr/bin/env python3
"""Port the ROBOTIS AutoRace 2020 track from Gazebo Classic to Gazebo Harmonic.

ROBOTIS ships the track models only in the humble branch of
turtlebot3_simulations (Gazebo Classic); the jazzy branch has the world file
but not the models. This script converts them once into this package:

  models/turtlebot3_autorace_2020/<model>/   textures + model.sdf (Harmonic materials)
  worlds/autorace_2020.sdf                   world with the Harmonic system plugins

Conversions:
  - <material><script> (OGRE material scripts, Classic only) -> PBR albedo_map texture
  - Gazebo/Grey, Gazebo/FlatBlack script colours             -> ambient/diffuse colours
  - Classic C++ plugins (traffic light / bar animation)      -> removed (static models)
  - <state> block (Classic initial poses)                     -> copied to the model poses
  - <gui> block (Classic)                                      -> removed
  - invalid inertia (nan / zero mass) of static walls         -> removed
  - Harmonic systems added: physics, user commands, scene broadcaster, sensors (cameras)

Usage (sources: humble models folder, jazzy world file):
  python3 port_autorace_world.py <humble .../models/turtlebot3_autorace_2020> \
      <jazzy .../worlds/turtlebot3_autorace_2020.world> <package folder>
"""
import os
import re
import shutil
import sys

SYSTEMS = """
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
"""

COLOURS = {'Gazebo/Grey': '0.5 0.5 0.5 1', 'Gazebo/FlatBlack': '0.1 0.1 0.1 1'}

SCRIPT = re.compile(r'<material>\s*<script>(.*?)</script>\s*</material>', re.S)


def texture_material(uri):
    return ('<material>\n'
            '          <diffuse>1 1 1 1</diffuse>\n'
            '          <ambient>1 1 1 1</ambient>\n'
            '          <pbr><metal>\n'
            f'            <albedo_map>{uri}</albedo_map>\n'
            '            <metalness>0</metalness><roughness>1</roughness>\n'
            '          </metal></pbr>\n'
            '        </material>')


def colour_material(rgba):
    return f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>'


def port_models(src, dst):
    for name in sorted(os.listdir(src)):
        model_src = os.path.join(src, name)
        if not os.path.isdir(model_src):
            continue
        model_dst = os.path.join(dst, name)
        shutil.copytree(model_src, model_dst, dirs_exist_ok=True)
        shutil.rmtree(os.path.join(model_dst, 'materials', 'scripts'), ignore_errors=True)

        textures = sorted(os.listdir(os.path.join(model_src, 'materials', 'textures')))
        # the traffic light has red/yellow/green variants switched by its Classic
        # plugin: keep the plain one
        texture = name + '.png' if name + '.png' in textures else textures[0]
        uri = f'model://turtlebot3_autorace_2020/{name}/materials/textures/{texture}'

        sdf_path = os.path.join(model_dst, 'model.sdf')
        sdf = open(sdf_path).read()
        sdf, n = SCRIPT.subn(lambda m: texture_material(uri), sdf)
        sdf = re.sub(r'<plugin .*?</plugin>', '', sdf, flags=re.S)
        open(sdf_path, 'w').write(sdf)
        print(f'{name:22s} {n} material(s) -> {texture}')


def port_world(src, dst):
    world = open(src).read()
    # Classic applies the poses of the <state> block at load time; Harmonic ignores it.
    # Copy them to the models' own <pose> (e.g. the construction blocks' slalom layout),
    # then drop the block.
    state = re.search(r'<state .*?</state>', world, re.S).group(0)
    state_poses = dict(re.findall(r"<model name='([^']+)'>\s*<pose[^>]*>([^<]*)</pose>", state))
    world = world.replace(state, '')

    def apply_state_pose(m):
        name, body = m.group(1), m.group(2)
        if name not in state_poses:
            return m.group(0)
        head, sep, tail = body.partition('<link')
        new_pose = f'<pose>{state_poses[name].strip()}</pose>'
        if re.search(r'<pose[^>]*>[^<]*</pose>', head):
            head = re.sub(r'<pose[^>]*>[^<]*</pose>', new_pose, head, count=1)
        else:
            head = head + new_pose + '\n      '
        return f"<model name='{name}'>{head}{sep}{tail}</model>"

    world = re.sub(r"<model name='([^']+)'>(.*?)</model>", apply_state_pose, world, flags=re.S)
    applied = len([k for k in state_poses if k in world])
    print(f'world: <state> poses applied to {applied} model(s)')
    world = re.sub(r'<gui .*?</gui>', '', world, flags=re.S)

    def colour(m):
        name = re.search(r'<name>(.*?)</name>', m.group(1)).group(1)
        return colour_material(COLOURS.get(name, '0.5 0.5 0.5 1'))

    world, n = SCRIPT.subn(colour, world)
    # materials that also define colours: just drop their Classic script
    world, n2 = re.subn(r'<script>\s*(?:<(?:uri|name)>[^<]*</(?:uri|name)>\s*)+</script>',
                        '', world)
    n += n2
    # invalid inertia (nan / zero mass, e.g. the tunnel walls) is tolerated by Classic but
    # rejected by Harmonic; those links belong to static models, which need no inertia
    world, n3 = re.subn(r'<inertial>(?:(?!</inertial>).)*?(?:nan|<mass>0</mass>).*?</inertial>',
                        '', world, flags=re.S)
    print(f'world: {n3} invalid inertia block(s) removed')
    world = world.replace("<world name='default'>", "<world name='default'>" + SYSTEMS, 1)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    open(dst, 'w').write(world)
    print(f'world: {n} colour script(s) converted -> {dst}')


if __name__ == '__main__':
    models_src, world_src, package = sys.argv[1:4]
    port_models(models_src, os.path.join(package, 'models', 'turtlebot3_autorace_2020'))
    port_world(world_src, os.path.join(package, 'worlds', 'autorace_2020.sdf'))
