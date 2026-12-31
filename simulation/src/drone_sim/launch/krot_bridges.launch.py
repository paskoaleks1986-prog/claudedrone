"""krot_bridges.launch.py — v5-krot Этап-1 мосты поверх живого стека.

Запускать ПОВЕРХ launch.sh (gz+SITL+mavros+gz_bridge уже подняты). Поднимает:
    tof_ring_node     — /drone/vl53l0x/ch0..5 → /krot/tof_ring (obs-фид RL)
                        + /krot/tof_ring_raw (физ. 2.0м, картограф/GUI — TASK-097)
    wall_gt_node      — поза(gz-истина | odom)+arena → /krot/wall_gt (privileged GT критик+reward)
    yaw_slave_node    — wall_gt t̂ → /krot/yaw_cmd (нос слейв)
    vel_setpoint_mux  — /krot/cmd_vel_world(RL)+yaw → /mavros/setpoint_raw/local
    contacts_bridge   — gz /drone/crash_contacts → ROS (crash-ring, TASK-099)
    collision_node    — contacts → /krot/collision Bool (краш-детект обучения)

WORM1 B1-6:
    use_sim_time:=true (default) — ВСЕ узлы krot считают время по /clock (таймаут команды
        mux 0.2с, таймеры reset_node, устаревание ToF) → верно при RTF ≠ 1.
        false = прежние настенные часы (только отладка).
    gt_source:=gz (default) — wall_gt считает по ИСТИННОЙ позе Gazebo (ground truth для
        записи/reward); gt_source:=odom — прежний источник (EKF-одометрия, НЕ GT).
    tof_seed:=N — seed шума ToF (≥0 воспроизводимо; −1 энтропия ОС).
    Новые топики с метками времени: /krot/tof_ring_stamped, /krot/tof_ring_stale,
        /krot/wall_gt_stamped (старые /krot/* без изменений).

Arena-дескриптор резолвится по DEFAULT_WORLD (или аргумент arena:=<path>).
⚠ GZ_PARTITION обязан совпадать со стеком (launch.sh ставит его из .env_simulation,
обычно 'sim') — иначе contacts-мост и reset_node (gz service set_pose) НЕ видят
gz-транспорт: reset падает «gz set_pose не прошёл» (грабля e2e 2026-10-17).
Пример:
    GZ_PARTITION=sim DEFAULT_WORLD=v5_p0_straight ros2 launch drone_sim krot_bridges.launch.py
    ros2 launch drone_sim krot_bridges.launch.py follow_dir:=1
"""
import os
import glob
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def _resolve_arena(pkg, world):
    direct = os.path.join(pkg, 'worlds', 'v5_krot', world, f'{world}.arena.yaml')
    if os.path.exists(direct):
        return direct
    hits = glob.glob(os.path.join(pkg, 'worlds', '**', f'{world}.arena.yaml'), recursive=True)
    return hits[0] if hits else ''


def generate_launch_description():
    pkg = get_package_share_directory('drone_sim')
    world = os.environ.get('DEFAULT_WORLD', 'v5_p0_straight')

    arena_arg = DeclareLaunchArgument(
        'arena', default_value=_resolve_arena(pkg, world),
        description='Путь к <world>.arena.yaml (GT-дескриптор для wall_gt_node)')
    follow_dir_arg = DeclareLaunchArgument(
        'follow_dir', default_value='1', description='нос-слейв направление вдоль стены (+1/-1)')
    hold_alt_arg = DeclareLaunchArgument(
        'hold_alt', default_value='1.0',
        description='высота hold (м): mux + reset_node (NAV_TAKEOFF). Default 1.0 — '
                    'кап обучения >1.5м = краш (правило Aleks, приёмка rl-lab B6); '
                    'reset_node перечитывает свой hold_alt_m на каждом цикле (param set работает).')
    latch_alt_arg = DeclareLaunchArgument(
        'latch_alt', default_value='true',
        description='true=mux латчит alt из odom (был на земле→держит землю). '
                    'false=держит hold_alt → mux САМ взлетает на hold_alt в GUIDED+armed '
                    '(airborne closed-loop, БЕЗ takeoff_node — не запускать оба, конфликт setpoint).')
    record_arg = DeclareLaunchArgument(
        'record', default_value='true',
        description='true=flight_recorder пишет gt/odom/cmd/tof/events per эпизод '
                    '(TASK-104; выключение НЕ рекомендуется — трекинг = дефолт каждого '
                    'рана, директива Aleks 2026-06-09)')
    run_id_arg = DeclareLaunchArgument(
        'run_id', default_value='',
        description='каталог рана рекордера (<sprint>/<model>/<ep> по формату rl-lab); '
                    '""=временная метка')
    tof_noise_arg = DeclareLaunchArgument(
        'tof_noise_frac', default_value='0.0',
        description='ToF-DR: σ доля (research 0.03). 0=off')
    tof_pdrop_arg = DeclareLaunchArgument(
        'tof_p_dropout', default_value='0.0',
        description='ToF-DR: p дропаута→sentinel (research 0.03, DR→0.3). 0=off')
    model_arg = DeclareLaunchArgument(
        'model', default_value='', description='id модели/политики → run_meta + index.jsonl')
    train_log_arg = DeclareLaunchArgument(
        'train_log', default_value='',
        description='путь к логам обучения rl-lab этого рана → index.jsonl (связка с интерфейсом)')
    sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='true=все узлы krot на времени симуляции (/clock) — таймауты и таймеры '
                    'верны при RTF≠1 (B1-6 п.2). false=настенные часы (прежнее, отладка).')
    gt_source_arg = DeclareLaunchArgument(
        'gt_source', default_value='gz',
        description='источник позы wall_gt: gz=истинная поза Gazebo (ground truth, основной '
                    'для записи/reward); odom=EKF-одометрия MAVROS (НЕ ground truth).')
    tof_seed_arg = DeclareLaunchArgument(
        'tof_seed', default_value='-1',
        description='seed шума ToF: ≥0 воспроизводимо, -1 энтропия ОС')
    worm_arg = DeclareLaunchArgument(
        'worm', default_value='false',
        description='true=профиль claude-drone-worm: второй экземпляр tof_ring_node публикует '
                    '/worm/tof — конус лучей (минимум по лучам), шум и частота из '
                    'config/tof_model.yaml; запускаются worm_cmd_node, worm_reset_node, '
                    'worm_recorder_node; узлы команд СКОРОСТИ V5 (vel_setpoint_mux, '
                    'yaw_slave_node, reset_node, flight_recorder, wall_gt_node) НЕ запускаются. '
                    'false (по умолчанию) — профиль V5 без изменений.')
    worm = LaunchConfiguration('worm')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}
    gt_source = LaunchConfiguration('gt_source')
    tof_seed = LaunchConfiguration('tof_seed')
    record = LaunchConfiguration('record')
    run_id = LaunchConfiguration('run_id')
    model = LaunchConfiguration('model')
    train_log = LaunchConfiguration('train_log')
    arena = LaunchConfiguration('arena')
    follow_dir = LaunchConfiguration('follow_dir')
    hold_alt = LaunchConfiguration('hold_alt')
    latch_alt = LaunchConfiguration('latch_alt')
    tof_noise = LaunchConfiguration('tof_noise_frac')
    tof_pdrop = LaunchConfiguration('tof_p_dropout')

    return LaunchDescription([
        arena_arg, follow_dir_arg, hold_alt_arg, latch_alt_arg, tof_noise_arg, tof_pdrop_arg,
        record_arg, run_id_arg, model_arg, train_log_arg,
        sim_time_arg, gt_source_arg, tof_seed_arg, worm_arg,
        Node(package='drone_sim', executable='tof_ring_node',
             name='tof_worm_node', output='screen', condition=IfCondition(worm),
             parameters=[sim_time,
                         # ray_reduce cone — модель конуса из tof_model.yaml (cone_model, TASK-205)
                         {'use_tof_model': True, 'ray_reduce': 'cone',
                          'out_topic': '/worm/tof_array', 'raw_topic': '/worm/tof_array_raw',
                          'stamped_topic': '/worm/tof', 'stale_topic': '/worm/tof_stale',
                          'seed': ParameterValue(tof_seed, value_type=int)}]),
        Node(package='drone_sim', executable='height_worm_node',
             name='height_worm_node', output='screen', condition=IfCondition(worm),
             parameters=[sim_time, {'seed': ParameterValue(tof_seed, value_type=int)}]),
        # высота в трубах (TASK-223): дальномер вверх есть в модели только при WORM_ALT=1
        *([Node(package='ros_gz_bridge', executable='parameter_bridge', name='tf_up_bridge',
                condition=IfCondition(worm), parameters=[sim_time],
                arguments=['/drone/tf_luna_up@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']),
           Node(package='drone_sim', executable='worm_alt_node', name='worm_alt_node',
                output='screen', condition=IfCondition(worm), parameters=[sim_time])]
          if os.environ.get('WORM_ALT') == '1' else []),
        # лидар 360° на серве (TASK-206): модель с ним — только при WORM_LIDAR=1
        *([Node(package='drone_sim', executable='worm_lidar_node', name='worm_lidar_node',
                output='screen', condition=IfCondition(worm), parameters=[sim_time])]
          if os.environ.get('WORM_LIDAR') == '1' else []),
        # кольцо V5 (/krot/tof_ring*, шесть лучей через 60°) в профиле worm НЕ запускается: у модели
        # worm восемь датчиков через 45°, каналы ch0…5 были бы подписаны чужими углами
        Node(package='drone_sim', executable='tof_ring_node',
             name='tof_ring_node', output='screen', condition=UnlessCondition(worm),
             parameters=[sim_time,
                         {'noise_sigma_frac': ParameterValue(tof_noise, value_type=float),
                          'p_dropout': ParameterValue(tof_pdrop, value_type=float),
                          'seed': ParameterValue(tof_seed, value_type=int)}]),
        # ── профиль worm (B2-1): единственный путь команд — worm_cmd_node (наклон и тяга);
        #    узлы скорости V5, их сброс и рекордер в этом профиле НЕ запускаются ──
        Node(package='drone_sim', executable='worm_cmd_node',
             name='worm_cmd_node', output='screen', condition=IfCondition(worm),
             parameters=[sim_time]),
        Node(package='drone_sim', executable='worm_reset_node',
             name='worm_reset_node', output='screen', condition=IfCondition(worm),
             respawn=True, respawn_delay=2.0,
             parameters=[sim_time,
                         {'world': os.environ.get('DEFAULT_WORLD', ''),
                          'hold_alt_m': ParameterValue(hold_alt, value_type=float)}]),
        # цель посадки (серия P): заменитель картографа из истины Gazebo; выдаёт только при /worm/land_cmd
        Node(package='drone_sim', executable='worm_land_target_node',
             name='worm_land_target_node', output='screen', condition=IfCondition(worm),
             parameters=[sim_time, {'world': os.environ.get('DEFAULT_WORLD', '')}]),
        Node(package='drone_sim', executable='worm_recorder_node',
             name='worm_recorder_node', output='screen',
             condition=IfCondition(PythonExpression(
                 ["'", worm, "' == 'true' and '", record, "' == 'true'"])),
             parameters=[sim_time,
                         {'world': os.environ.get('DEFAULT_WORLD', ''),
                          'session': os.environ.get('SIM_SESSION', 'sim'),
                          # слои сигнала s1_*/s2_* в записи (отладка, layer_check.py);
                          # WORM_RECORD_LAYERS=0 перед подъёмом стенда — выключить
                          'record_layers': os.environ.get('WORM_RECORD_LAYERS', '1') != '0',
                          'run_id': ParameterValue(run_id, value_type=str)}]),
        Node(package='drone_sim', executable='wall_gt_node',
             name='wall_gt_node', output='screen', condition=UnlessCondition(worm),
             parameters=[sim_time,
                         {'arena': arena,
                          'pose_source': ParameterValue(gt_source, value_type=str),
                          'world': world}]),
        Node(package='drone_sim', executable='yaw_slave_node',
             name='yaw_slave_node', output='screen', condition=UnlessCondition(worm),
             parameters=[sim_time,
                         {'follow_dir': ParameterValue(follow_dir, value_type=int)}]),
        Node(package='drone_sim', executable='vel_setpoint_mux',
             name='vel_setpoint_mux', output='screen', condition=UnlessCondition(worm),
             parameters=[sim_time,
                         {'hold_alt': ParameterValue(hold_alt, value_type=float),
                          'latch_alt_from_odom': ParameterValue(latch_alt, value_type=bool)}]),
        # crash-детект (TASK-099): gz contact-sensor → ROS → /krot/collision
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='crash_contacts_bridge', output='screen',
             arguments=['/drone/crash_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts']),
        Node(package='drone_sim', executable='collision_node',
             name='collision_node', output='screen', respawn=True, respawn_delay=2.0,
             parameters=[sim_time]),
        # reset эпизода (TASK-100): /krot/episode_reset → переспавн+взлёт → /krot/episode_ready
        # respawn — страховка автономного трейна: упавший reset_node поднимается сам
        # (живой-но-глухой случай закрыт discovery на loopback + gz CLI killpg)
        Node(package='drone_sim', executable='reset_node',
             name='reset_node', output='screen', respawn=True, respawn_delay=2.0,
             condition=UnlessCondition(worm),
             parameters=[sim_time,
                         {'world': os.environ.get('DEFAULT_WORLD', ''),
                          'hold_alt_m': ParameterValue(hold_alt, value_type=float)}]),
        # полётные логи (TASK-104): gt/odom/cmd/tof/events per эпизод, t = sim-time
        # (/clock бриджится базовым стеком drone.launch; топики /krot/* без header —
        # штамп на приёме). Границы эпизодов = /krot/episode_reset.
        Node(package='drone_sim', executable='flight_recorder',
             name='flight_recorder', output='screen',
             condition=IfCondition(PythonExpression(
                 ["'", worm, "' != 'true' and '", record, "' == 'true'"])),
             parameters=[sim_time,
                         {'world': os.environ.get('DEFAULT_WORLD', ''),
                          'run_id': ParameterValue(run_id, value_type=str),
                          'model': ParameterValue(model, value_type=str),
                          'train_log': ParameterValue(train_log, value_type=str),
                          'hold_alt_m': ParameterValue(hold_alt, value_type=float)}]),
    ])
