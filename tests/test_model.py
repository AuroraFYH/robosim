"""Offline test of the public example configurations and generated geometry."""
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
import yaml
import numpy as np

root=Path('src/robot_gazebo')
generate=runpy.run_path(str(root/'scripts/rig.py'))['generate']
for config in [root/'config/rig.yaml', *Path('docs/examples').glob('*.yaml')]:
    with TemporaryDirectory() as d:
        output=Path(d)
        generate(root,config,'ideal',output)
        model=ET.parse(output/'rover.sdf')
        c=yaml.safe_load((output/'calibration.yaml').read_text())
        assert model.findtext('.//publish_odom_tf')=='false'
        assert model.findtext('.//publish_odom')=='false'
        for kind in ['color','stereo','depth']:
            sensor=model.find(f'.//sensor[@name="{kind}"]')
            assert (sensor is not None)==c[kind]['enabled']
            if sensor is not None:
                assert float(sensor.findtext('update_rate'))==c[kind]['hz']
        cams=c['cameras']
        tf=np.linalg.inv(cams['infra1']['T_base_camera']) @ cams['infra2']['T_base_camera']
        np.testing.assert_allclose(tf,c['T_infra1_infra2'],atol=1e-12)
        assert abs(float(model.findtext('.//camera[@name="infra2"]/pose').split()[1])+c['baseline'])<1e-8
        print(config,'OK')
