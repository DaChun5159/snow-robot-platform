import io
from pathlib import Path
import pytest
from snow_robot_description.geometry import fixed_transform, matvec

URDF = Path(__file__).resolve().parents[1]/'urdf'/'snow_robot.urdf'

def test_installed_mounting_and_shared_ground_origin():
    imu = fixed_transform(URDF, 'base_link', 'imu_link')
    assert imu.translation == pytest.approx((-.255, 0, .332))
    main = fixed_transform(URDF, 'base_footprint', 'gnss_main_mount')
    aux = fixed_transform(URDF, 'base_footprint', 'gnss_aux_mount')
    assert main.translation == pytest.approx((-.065, .4725, .390))
    assert aux.translation == pytest.approx((-.065, -.4725, .390))
    lidar = fixed_transform(URDF, 'base_footprint', 'lidar_link')
    midpoint = tuple((a+b)/2 for a,b in zip(main.translation, aux.translation))
    assert midpoint[0]-lidar.translation[0] == pytest.approx(-.085)
    assert midpoint[1] == pytest.approx(0.)
    assert main.translation[1]-aux.translation[1] == pytest.approx(.945)
    assert fixed_transform(URDF, 'base_footprint', 'imu_link').translation == pytest.approx((-.255, 0, .372))

def test_composition_uses_parent_rotation_and_rejects_moving_joint():
    text = '''<robot name="t"><link name="a"/><link name="b"/><link name="c"/>
    <joint name="ab" type="fixed"><parent link="a"/><child link="b"/>
    <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/></joint>
    <joint name="bc" type="fixed"><parent link="b"/><child link="c"/>
    <origin xyz="1 0 0"/></joint></robot>'''
    transform = fixed_transform(io.StringIO(text), 'a', 'c')
    assert transform.translation == pytest.approx((1, 1, 0))
    assert matvec(transform.rotation, (1, 0, 0)) == pytest.approx((0, 1, 0))
    with pytest.raises(ValueError):
        fixed_transform(io.StringIO(text.replace('type="fixed"', 'type="revolute"')), 'a', 'c')
    with pytest.raises(ValueError):
        fixed_transform(io.StringIO(text), 'a', 'unknown')
