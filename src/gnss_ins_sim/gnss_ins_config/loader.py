"""Resolve YAML into one set of typed parameters, without importing ROS."""

from dataclasses import dataclass
import math
from pathlib import Path

import yaml


# Order is the public numeric ABI of the C++ selectors. Strings are aliases.
LOOSE = ('ekf', 'iekf', 'robust_adaptive_ekf', 'complementary', 'ukf', 'ckf', 'stkf')
TIGHT = ('eskf', 'iekf', 'robust_ekf', 'adaptive_ekf', 'ukf', 'ckf', 'stkf',
         'robust_adaptive_ekf', 'inekf', 'fgo')
MODELS = ('code', 'tdcp', 'rtk', 'rtk_tdcp')
PROFILES = ('awesome_config.yaml', 'urbannav_config.yaml')
INPUTS = {
    'imu_topic': '/imu/data_raw', 'gnss_topic': '/gnss/fix',
    'rover_observation_topic': '/gnss/raw_observations/trimble',
    'base_observation_topic': '/gnss/base_observations/trimble',
    'ephemeris_topic': '/gnss/broadcast_ephemeris',
}
OUTPUTS = {
    'odometry_topic': '/ins/odometry', 'fused_fix_topic': '/ins/fix',
    'path_topic': '/ins/path', 'update_topic': '/ins/gnss_update',
}
FLOATS = {'accel_noise_density', 'gyro_noise_density', 'accel_bias_random_walk',
          'gyro_bias_random_walk', 'reorder_window_s', 'imu_gap_warning_s'}
INTEGERS = {'path_publish_stride', 'path_point_stride', 'path_max_points', 'buffer_capacity'}


@dataclass(frozen=True)
class RunConfig:
    profile: Path
    bag: Path
    label: str
    playback_rate: float
    parameters: dict


def _mapping(value, key):
    if not isinstance(value, dict):
        raise ValueError(f'{key} must be a YAML mapping')
    return value


def _merge(parent, child):
    merged = parent.copy()
    for key, value in child.items():
        if isinstance(value, dict) and isinstance(parent.get(key), dict):
            value = _merge(parent[key], value)
        merged[key] = value
    return merged


def _load(path, ancestors=()):
    if path in ancestors:
        raise ValueError(f'Configuration cycle at {path}')
    config = _mapping(yaml.safe_load(path.read_text(encoding='utf-8')), path)
    if 'dataset_index' in config:
        index = config['dataset_index']
        if type(index) is not int or index not in range(len(PROFILES)):
            raise ValueError('dataset_index must be 0 (Awesome GINS) or 1 (UrbanNav)')
        if len(config) != 1:
            raise ValueError('Use extends for overrides, not dataset_index')
        return _load((path.parent / PROFILES[index]).resolve(), (*ancestors, path))
    if 'extends' in config:
        parent_path = (path.parent / _text(config.pop('extends'), 'extends')).resolve()
        _, parent = _load(parent_path, (*ancestors, path))
        config = _merge(parent, config)
    return path, config


def _text(value, key):
    if not isinstance(value, str) or not value.strip() or '\n' in value or '\r' in value:
        raise ValueError(f'{key} must be a non-empty single-line string')
    return value


def _number(value, key, minimum=0.0):
    if type(value) not in (int, float) or not math.isfinite(value) or value < minimum:
        raise ValueError(f'{key} must be finite and >= {minimum}')
    return float(value)


def _vector(value, key):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f'{key} must contain exactly three numbers')
    return [_number(v, key, -math.inf) for v in value]


def _boolean(value, key):
    if type(value) is not bool:
        raise ValueError(f'{key} must be true or false')
    return value


def _select(config, key, choices):
    value = config.get(key, 0)
    if type(value) is int and value in range(len(choices)):
        return value
    if isinstance(value, str):
        name = value.lower().replace('-', '_').replace('+', '_')
        if name in choices:
            return choices.index(name)
    raise ValueError(f'{key} must be an ID in [0, {len(choices)-1}] or one of {choices}')


def _profile(config, collection, key):
    profiles = _mapping(config.get(collection), collection)
    index = config.get(key, 0)
    if type(index) is not int or index not in profiles:
        raise ValueError(f'No {collection} entry for {key}={index!r}')
    return _mapping(profiles[index], f'{collection}[{index}]')


def _common(config, sensor, run):
    fusion = _mapping(config.get('fusion', {}), 'fusion')
    unknown = fusion.keys() - INPUTS.keys() - OUTPUTS.keys() - FLOATS - INTEGERS
    if unknown:
        raise ValueError(f'Unknown fusion options: {unknown}')
    params = {}
    for key, default in INPUTS.items():
        params[key] = _text(sensor.get(key, fusion.get(key, default)), key)
    for key, default in OUTPUTS.items():
        params[key] = _text(fusion.get(key, default), key)
    for key in sorted(FLOATS & fusion.keys()):
        params[key] = _number(fusion[key], key)
    if params.get('imu_gap_warning_s') == 0:
        raise ValueError('imu_gap_warning_s must be positive')
    for key in sorted(INTEGERS & fusion.keys()):
        if type(fusion[key]) is not int or not 0 < fusion[key] <= 2147483647:
            raise ValueError(f'{key} must be a positive 32-bit integer')
        params[key] = fusion[key]
    arm = _vector(sensor.get('lever_arm', sensor.get('lever_arm_imu_to_gnss_m', [0]*3)), 'lever_arm')
    if math.hypot(*arm) > 100.0:
        raise ValueError('lever_arm exceeds 100 m')
    rpy = _vector(run.get('initial_rpy_deg', sensor.get('initial_rpy_deg', [0]*3)), 'initial_rpy_deg')
    params.update(zip(('lever_arm_x', 'lever_arm_y', 'lever_arm_z'), arm))
    params.update(zip(('initial_roll_deg', 'initial_pitch_deg', 'initial_yaw_deg'), rpy))
    params['gnss_fusion_enabled'] = _boolean(config.get('gnss_fusion_enabled', True), 'gnss_fusion_enabled')
    params['gnss_fusion_rate_hz'] = _number(config.get('gnss_fusion_rate_hz', 1.0), 'gnss_fusion_rate_hz')
    return params


def _tight(config, run, params):
    model = _select(config, 'tight_coupling_method', MODELS)
    params['tight_coupling_method'] = model
    params['tight_fusion_method'] = _select(config, 'tight_fusion_method', TIGHT)
    if 'initial_position_ecef_m' in config:
        seed = _vector(config['initial_position_ecef_m'], 'initial_position_ecef_m')
        if not 6.2e6 <= math.hypot(*seed) <= 6.5e6:
            raise ValueError('initial_position_ecef_m must be an ECEF vector in metres')
        params['initial_position_ecef_m'] = seed
    base = run.get('base_position_ecef_m', config.get('base_position_ecef_m'))
    if base is not None:
        base = _vector(base, 'base_position_ecef_m')
        if not 6.3e6 <= math.hypot(*base) <= 6.4e6:
            raise ValueError('base_position_ecef_m must be an ECEF vector in metres')
        params['base_position_ecef_m'] = base
    params['rtk_fix_enabled'] = _boolean(config.get('rtk_fix_enabled', False), 'rtk_fix_enabled')
    if model in (2, 3):
        if params['rtk_fix_enabled'] and base is None:
            raise ValueError('FIX requires surveyed base_position_ecef_m')
        if params['base_observation_topic'] == params['rover_observation_topic']:
            raise ValueError('base and rover observation topics must be different')


def resolve_config(path, *, workspace=None):
    """Load a selector, a complete legacy profile or a relative extends chain."""
    path, config = _load(Path(path).expanduser().resolve())
    sensor = _profile(config, 'sensors', 'sensor_index')
    run = _profile(config, 'runs', 'run_index') if 'runs' in config else {}
    params = _common(config, sensor, run)
    mode = params['coupling_mode'] = config.get('coupling_mode', 'loose')
    if mode == 'tight':
        if config.get('dataset') != 'urbannav':
            raise ValueError('Tight input requires UrbanNav raw observations')
        _tight(config, run, params)
        method = f"{MODELS[params['tight_coupling_method']]} / {TIGHT[params['tight_fusion_method']]}"
    elif mode == 'loose':
        if not _boolean(config.get('loose_coupling_available', True), 'loose_coupling_available'):
            raise ValueError('This dataset has no decoded NavSatFix topic')
        params['fusion_method'] = _select(config, 'fusion_method', LOOSE)
        method = LOOSE[params['fusion_method']]
    else:
        raise ValueError('coupling_mode must be loose or tight')
    playback = _number(config.get('playback_rate', 1.0), 'playback_rate')
    if playback == 0:
        raise ValueError('playback_rate must be positive')
    root = Path(_text(config.get('data_root', 'data/Awesome GINS Dataset'), 'data_root')).expanduser()
    bag = _text(run.get('bag', sensor.get('bag')), 'bag')
    if Path(bag).name != bag or bag in ('.', '..'):
        raise ValueError('bag must be a single directory name')
    label = ' / '.join(_text(v, 'name') for v in (run.get('name'), sensor.get('name', bag), method) if v)
    return RunConfig(path, (Path(workspace or Path.cwd()) / root / bag).resolve(), label, playback, params)
