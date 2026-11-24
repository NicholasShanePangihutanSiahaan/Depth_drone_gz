"""Reference-only validation checks; a motionless world cannot pass a motion test."""
import importlib.util
import json
from pathlib import Path
import pytest
pytest.importorskip('rclpy')
pytest.importorskip('gz.transport13')


def load_fixture():
    path=Path(__file__).parents[1]/'scripts/run_bievr_gazebo.py'
    spec=importlib.util.spec_from_file_location('bievr_gazebo_fixture',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('moves',[True,False])
def test_reference_motion_gate_and_report_json_serialization(moves):
    fixture=load_fixture()
    rows=[dict(stamp=t,body=dict(position=[t if moves else 0.,0.,0.],
                                quaternion=[0.,0.,0.,1.])) for t in [0.,.5,.9]]
    result=fixture.reference_coverage(rows,[('forward',1.,[1.,0.,0.],[0.,0.,0.])],0.)
    assert result['forward']['passed'] is moves
    json.dumps(result,allow_nan=False)
