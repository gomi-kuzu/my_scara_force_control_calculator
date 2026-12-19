import os

import pytest

URDF = os.path.join(os.path.dirname(__file__), '..', '..', 'three_d_mouse_leader', 'urdf',
                    'my_4dof_scara', 'urdf', 'my_4dof_scara.urdf')


@pytest.fixture(scope='session')
def urdf_path():
    path = os.environ.get('SCARA_URDF', os.path.abspath(URDF))
    if not os.path.exists(path):
        pytest.skip(f'URDF がありません: {path} (SCARA_URDF で指定)')
    return path
