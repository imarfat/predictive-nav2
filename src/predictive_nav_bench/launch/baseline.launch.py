"""Generate one auditable experiment and launch the installed Jazzy stack."""
import json
import math
from pathlib import Path
import random
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
TB3 = Path(get_package_share_directory('nav2_minimal_tb3_sim'))
NAV = Path(get_package_share_directory('nav2_bringup'))
ARGS = dict(scenario='static', seed='42', start='', goal='', timeout='90',
            headless='true', rviz='false', slam='false', benchmark='true',
            output='runs', layout=str(CONFIG / 'development.yaml'))


def clear(x, y, radius, walls):
    return abs(x) < 6 and abs(y) < 4 and all(
        math.hypot(max(0, abs(x-cx)-w/2), max(0, abs(y-cy)-h/2)) > radius
        for cx, cy, w, h in walls)


def scenario(args):
    data = yaml.safe_load(Path(args['layout']).read_text())
    name, seed = args['scenario'], int(args['seed'])
    if not name.replace('_', '').isalnum():
        raise ValueError('Scenario must have an alphanumeric name with optional underscores')
    settings = data['scenarios'][name]
    walls = data['walls']
    timeout = float(args['timeout'])
    if not (0 <= seed < 2**31 and 0 < timeout < math.inf):
        raise ValueError('Invalid seed or timeout')
    for x, y, w, h in walls:
        if not (w > 0 and h > 0 and abs(x)+w/2 <= 6 and abs(y)+h/2 <= 4):
            raise ValueError('Invalid wall dimensions')
    spec = dict(scenario=name, seed=seed, walls=walls, movers=[], timeout=timeout)
    for key in ('start', 'goal'):
        values = args[key].split(',') if args[key] else settings.get(key, data[key])
        x, y, yaw = map(float, values)
        if not clear(x, y, 0.27, walls) or not math.isfinite(yaw):
            raise ValueError(f'Invalid {key} pose')
        spec[key] = [x, y, yaw]
    rng = random.Random(seed)
    jitter = data['delay_jitter_s']
    occupied = [(*spec['start'][:2], 0.24)]
    for row in settings['movers']:
        x, y, u, v, r, speed, delay = map(float, row)
        length = math.hypot(u-x, v-y)
        if not (all(map(math.isfinite, row)) and min(length, r, speed) > 0
                and delay >= 0 and jitter >= 0):
            raise ValueError('Invalid mover')
        steps = math.ceil(length/0.02)
        if any(not clear(x+(u-x)*i/steps, y+(v-y)*i/steps, r+0.01, walls)
               for i in range(steps+1)):
            raise ValueError('Mover path intersects static geometry')
        if any(math.hypot(x-a, y-b) <= r+c for a, b, c in occupied):
            raise ValueError('Initial overlap')
        occupied.append((x, y, r))
        spec['movers'].append(dict(x=x, y=y, end_x=u, end_y=v, radius=r,
                                   speed=speed, delay=max(0, delay+rng.uniform(-jitter, jitter))))
    return spec


def write_map(folder, walls):
    # Rasterize the static floor plan only. PGM rows run north to south.
    pixels = bytes(254 if clear((i+0.5)*0.05-6, 4-(j+0.5)*0.05, 0, walls) else 0
                   for j in range(160) for i in range(240))
    (folder / 'floor.pgm').write_bytes(b'P5\n240 160\n255\n' + pixels)
    meta = dict(image='floor.pgm', resolution=0.05, origin=[-6.0, -4.0, 0.0],
                negate=0, occupied_thresh=0.65, free_thresh=0.25, mode='trinary')
    (folder / 'floor.yaml').write_text(yaml.safe_dump(meta))


def body(world, name, x, y, shape, moving=False):
    model = ET.SubElement(world, 'model', name=name)
    # Leave a centimetre under gravity-free movers to avoid floor friction.
    z = 0.51 if moving else 0.5
    ET.SubElement(model, 'pose').text = f'{x} {y} {z} 0 0 0'
    ET.SubElement(model, 'static').text = 'false' if moving else 'true'
    link = ET.SubElement(model, 'link', name='body')
    if moving:
        ET.SubElement(link, 'gravity').text = 'false'
        ET.SubElement(model, 'plugin', filename='gz-sim-velocity-control-system',
                      name='gz::sim::systems::VelocityControl')
    color = '0.95 0.35 0.07 1' if moving else '0.25 0.38 0.48 1'
    for tag in ('collision', 'visual'):
        element = ET.SubElement(link, tag, name=tag)
        element.append(ET.fromstring(f'<geometry>{shape}</geometry>'))
        if tag == 'visual':
            material = ET.SubElement(element, 'material')
            for channel in ('ambient', 'diffuse'):
                ET.SubElement(material, channel).text = color


def write_world(folder, spec):
    def expand(path, **args):
        return ET.fromstring(xacro.process_file(str(TB3 / path), mappings=args).toxml())

    root = expand('worlds/tb3_sandbox.sdf.xacro', headless='false')
    world = root.find('world')
    world.remove(world.find("model[@name='turtlebot3_world']"))
    robot = expand('urdf/gz_waffle.sdf.xacro', namespace='').find('model')
    x, y, yaw = spec['start']
    robot.find('pose').text = f'{x} {y} 0.015 0 0 {yaw}'
    # Match the URDF sensor origins relative to base_footprint.
    robot.find(".//sensor[@type='gpu_lidar']/pose").text = '-0.064 0 0.132 0 0 0'
    # The Jazzy Waffle SDF leaves imu_link free in physics. Mount its sensor
    # on the rigid root at the URDF offset, retaining imu_link as the ROS frame.
    imu_link = robot.find("link[@name='imu_link']")
    if imu_link is not None and not any(
            j.findtext('child') == 'imu_link' for j in robot.findall('joint')):
        imu = imu_link.find("sensor[@type='imu']")
        ET.SubElement(imu, 'pose').text = '0 0 0.078 0 0 0'
        robot.remove(imu_link)
        robot.find("link[@name='base_footprint']").append(imu)
    camera = robot.find("link[@name='camera_link']")
    camera.remove(camera.find('sensor'))
    world.append(robot)
    for i, (x, y, w, h) in enumerate(spec['walls']):
        body(world, f'wall_{i}', x, y, f'<box><size>{w} {h} 1</size></box>')
    for i, m in enumerate(spec['movers']):
        shape = f"<cylinder><radius>{m['radius']}</radius><length>1</length></cylinder>"
        body(world, f"mover_{i}", m['x'], m['y'], shape, True)
    ET.indent(root)
    (folder / 'world.sdf').write_text(ET.tostring(root, encoding='unicode'))


def parameters(spec, measured):
    params = yaml.safe_load((NAV / 'params/nav2_params.yaml').read_text())
    x, y, yaw = spec['start']
    params['amcl']['ros__parameters'].update(
        set_initial_pose=True, initial_pose=dict(x=x, y=y, z=0.0, yaw=yaw),
        laser_max_range=20.0, update_min_d=0.10, update_min_a=0.10)
    controller = params['controller_server']['ros__parameters']
    mppi = controller['FollowPath']
    if measured:
        mppi['plugin'] = 'bench::TimedController'
    # Stage 1 cruise limit. Keep the 0.46 m/s drive and smoother limits.
    mppi.update(visualize=False, vx_max=0.40, ax_max=1.0, ax_min=-1.0, az_max=2.0)
    controller['general_goal_checker'].update(xy_goal_tolerance=0.18)
    for key in ('local_costmap', 'global_costmap'):
        grid = params[key][key]['ros__parameters']
        grid['robot_radius'] = 0.24
        if key == 'local_costmap':
            grid.update(width=4, height=4, update_frequency=10.0)
            grid['voxel_layer']['publish_voxel_map'] = False
    params['velocity_smoother']['ros__parameters'].update(
        max_velocity=[0.46, 0.0, 1.9], min_velocity=[-0.46, 0.0, -1.9],
        max_accel=[1.0, 0.0, 2.0], max_decel=[-1.0, 0.0, -2.0])
    monitor = params['collision_monitor']['ros__parameters']
    monitor['scan'].update(min_height=0.0, max_height=1.0)
    monitor['polygons'] = ['Stop', 'FootprintApproach']
    # Envelope + 0.46 m/s braking + one scan and one command period = 0.461 m.
    monitor['Stop'] = dict(type='circle', radius=0.48, action_type='stop',
                           min_points=2, enabled=True, visualize=False)
    return params


def generate_files(requested, args, measured):
    spec = scenario(args)
    spec['use_composition'] = not measured
    if not measured and spec['movers']:
        raise ValueError('Moving scenarios require benchmark:=true')
    folder = requested
    attempt = 1
    while True:
        try:
            folder.mkdir(parents=True, exist_ok=False)
            break
        except FileExistsError:
            if measured:
                raise FileExistsError(
                    f'Benchmark output already exists at {folder}. Choose a new output:= directory.'
                ) from None
            attempt += 1
            folder = requested.with_name(f'{requested.name}-{attempt}')
    write_world(folder, spec)
    write_map(folder, spec['walls'])
    (folder / 'nav2.yaml').write_text(yaml.safe_dump(parameters(spec, measured)))
    for pkg in ('nav2_bringup', 'nav2_mppi_controller', 'nav2_collision_monitor',
                'nav2_velocity_smoother', 'nav2_minimal_tb3_sim',
                'robot_localization', 'ros_gz_bridge', 'gz_sim_vendor'):
        path = Path(get_package_share_directory(pkg)) / 'package.xml'
        spec.setdefault('versions', {})[pkg] = ET.parse(path).findtext('version')
    (folder / 'trial.json').write_text(json.dumps(spec, indent=2))
    return folder, spec


def exit_handler(folder, trial, gazebo):
    # ProcessExited events can be queued before launch processes the first
    # Shutdown event. Latch here as well as respecting an external Ctrl+C.
    requested = False

    def on_exit(event, context):
        nonlocal requested
        first = not requested and not context.is_shutdown
        if trial is None and event.action is not gazebo:
            return None
        if trial is not None:
            record = dict(process=event.process_name, code=event.returncode,
                          trial=event.action is trial, first=first)
            with (folder / 'processes.jsonl').open('a') as log:
                log.write(json.dumps(record) + '\n')
        if first:
            requested = True
            return [Shutdown(reason=f'{event.process_name} exited with {event.returncode}')]
        return None

    return on_exit


def setup(context):
    args = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    for flag in ('headless', 'rviz', 'slam', 'benchmark'):
        if args[flag].lower() not in ('true', 'false'):
            raise ValueError(f'{flag} must be true or false')
    slam = args['slam'].lower() == 'true'
    measured = args['benchmark'].lower() == 'true'
    if slam and measured:
        raise ValueError('Mapping uses a relative map origin. Set benchmark:=false')
    folder = Path(args['output']).expanduser().resolve() / (
        f"{args['scenario']}-{int(args['seed'])}")
    folder, spec = generate_files(folder, args, measured)
    gz = ['gz', 'sim', '-r', '--seed', str(spec['seed'])]
    if args['headless'].lower() == 'true':
        gz += ['-s', '--headless-rendering']
    gazebo = ExecuteProcess(cmd=gz + [str(folder / 'world.sdf')], output='screen')
    trial = None
    sim = dict(use_sim_time=True)
    description = (TB3 / 'urdf/turtlebot3_waffle.urdf').read_text()
    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(TB3.parent)),
        gazebo,
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[dict(config_file=str(CONFIG / 'bridge.yaml'))]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim, dict(robot_description=ParameterValue(description, value_type=str))]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(CONFIG / 'ekf.yaml')], remappings=[('odometry/filtered', 'odom')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(NAV / 'launch/bringup_launch.py')),
            launch_arguments=dict(map=str(folder / 'floor.yaml'), slam=str(slam),
                                  use_sim_time='True', autostart=str(not measured),
                                  use_composition=str(spec['use_composition']),
                                  params_file=str(folder / 'nav2.yaml')).items()),
    ]
    if args['rviz'].lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', parameters=[sim],
                            arguments=['-d', str(NAV / 'rviz/nav2_default_view.rviz')]))
    if measured:
        trial = Node(package='predictive_nav_bench', executable='trial',
                     parameters=[sim, dict(directory=str(folder))], output='screen')
        actions.append(trial)
    handler = OnProcessExit(on_exit=exit_handler(folder, trial, gazebo))
    return [RegisterEventHandler(handler), *actions]


def generate_launch_description():
    help_text = dict(
        scenario='Key in the layout, e.g. static, crossing, head_on, multiple or occluded',
        seed='Integer seed for obstacle delay jitter and Gazebo',
        start='Override initial x,y,yaw in metres and radians',
        goal='Override goal x,y,yaw in metres and radians',
        timeout='Simulated seconds from goal dispatch',
        headless='Run Gazebo without its GUI using EGL',
        rviz='Open the Nav2 visualization',
        slam='Use SLAM Toolbox for interactive mapping instead of AMCL',
        benchmark='Dispatch one goal and log results. Disable for interactive static navigation',
        output='Parent for a new scenario-seed directory',
        layout='Path to a scenario YAML file',
    )
    arguments = [DeclareLaunchArgument(k, default_value=v, description=help_text[k])
                 for k, v in ARGS.items()]
    return LaunchDescription(arguments + [OpaqueFunction(function=setup)])
