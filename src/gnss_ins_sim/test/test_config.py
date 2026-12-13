from pathlib import Path

import pytest
import yaml

from gnss_ins_config.loader import resolve_config

CONFIG = Path(__file__).resolve().parents[3] / 'config'


def override(tmp_path, profile='urbannav_config.yaml', **values):
    path = tmp_path / 'overlay.yaml'
    path.write_text(yaml.safe_dump({'extends': str(CONFIG / profile), **values}), encoding='utf-8')
    return resolve_config(path)


def test_selector_and_profiles(tmp_path):
    selected = resolve_config(CONFIG / 'dataset_selector.yaml')
    assert selected.parameters['coupling_mode'] in ('loose', 'tight')
    for index, bag in enumerate(['adis16460', 'adis16465', 'icm20602', 'i300']):
        run = override(tmp_path, 'awesome_config.yaml', sensor_index=index, fusion_method='ckf')
        assert run.bag.name == bag
        assert run.parameters['fusion_method'] == 5
    run = override(tmp_path, run_index=1, sensor_index=1, tight_coupling_method='rtk_tdcp',
                   tight_fusion_method='robust_adaptive_ekf')
    assert run.bag.name == 'shinjuku_flu'
    assert run.parameters['rover_observation_topic'].endswith('/ublox')
    assert run.parameters['tight_coupling_method'] == 3
    assert run.parameters['tight_fusion_method'] == 7


def test_sensor_precedence_and_numeric_compatibility(tmp_path):
    run = override(tmp_path, sensor_index=0, tight_coupling_method=2, tight_fusion_method=9,
                   sensors={0: {'imu_topic': '/specific'}}, fusion={'imu_topic': '/global'})
    params = run.parameters
    assert params['imu_topic'] == '/specific'
    assert params['tight_coupling_method'] == 2
    assert params['tight_fusion_method'] == 9
    assert params['rover_observation_topic'].endswith('/trimble')
    assert 'fusion_method' not in params


@pytest.mark.parametrize('values', [
    {'sensor_index': True}, {'run_index': 8}, {'tight_fusion_method': True},
    {'tight_fusion_method': 10}, {'tight_coupling_method': 'bad'}, {'coupling_mode': 'loose'},
    {'playback_rate': 0}, {'gnss_fusion_rate_hz': float('inf')}, {'gnss_fusion_enabled': 0},
    {'initial_position_ecef_m': [0, 1]}, {'initial_position_ecef_m': [35, 139, 0]},
    {'base_position_ecef_m': [1, 2, 3]},
    {'tight_coupling_method': 'rtk', 'rtk_fix_enabled': True, 'base_position_ecef_m': None},
    {'fusion': {'gyro_noise_density': -1}}, {'fusion': {'reorder_window_s': -0.1}},
    {'fusion': {'buffer_capacity': 0}}, {'fusion': {'path_point_stride': 1.5}},
    {'sensors': {0: {'imu_topic': None}}, 'sensor_index': 0},
])
def test_invalid_profiles_fail_before_launch(tmp_path, values):
    with pytest.raises(ValueError):
        override(tmp_path, **values)


def test_cyclic_inheritance(tmp_path):
    path = tmp_path / 'cycle.yaml'
    path.write_text('extends: cycle.yaml\n')
    with pytest.raises(ValueError, match='cycle'):
        resolve_config(path)
