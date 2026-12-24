import math
from pathlib import Path
from unittest.mock import patch, Mock
import pytest
from demo_motion.runtime import disturbed, manual_command, validate_mode, validate_nav_mode, ModuleOwner


def test_manual_watchdog_and_ackermann():
    values=(.2,0,0,0,0,1.)
    assert manual_command(values,.1,'base_link') == (.2,.5)
    assert manual_command((-.1,0,0,0,0,1),.1,'base_link') == (-.1,.25)
    assert manual_command((0,0,0,0,0,1),.1,'base_link') == (0.,0.)
    for age in (-.01,.21,math.nan):
        assert manual_command(values,age,'base_link') == (0.,0.)
    assert manual_command(values,0,'camera') == (0.,0.)
    for index in range(6):
        bad=list(values);bad[index]=math.nan
        assert manual_command(bad,0,'base_link') == (0.,0.)
    for index in (1,2,3,4):
        bad=list(values);bad[index]=.1
        assert manual_command(bad,0,'base_link') == (0.,0.)


def test_fixed_mode_whitelist_and_exact_target():
    assert validate_mode('FOLLOW','3:19') == 'FOLLOW'
    for mode,target in [('FOLLOW;reboot',''),('FACE','3:19'),('FOLLOW','../x'),('FOLLOW','3:4:5')]:
        with pytest.raises(ValueError):validate_mode(mode,target)


def test_cgroup_must_stop_before_another_start(tmp_path):
    (tmp_path/'scripts').mkdir();(tmp_path/'scripts/run_demo_module.sh').touch()
    owner=ModuleOwner(tmp_path)
    with patch.object(owner,'active',return_value=True),patch.object(owner,'run') as runner:
        with pytest.raises(RuntimeError):owner.start('FACE')
        runner.assert_not_called()
    with patch('demo_motion.runtime.subprocess.run',return_value=Mock(returncode=0)),patch.object(owner,'active',return_value=True):
        with pytest.raises(RuntimeError):owner.stop()


def test_navigation_runtime_modes_and_custom_limits():
    for mode in ('IDLE','ROS_CONTROL','NAVIGATION'):
        assert validate_nav_mode(mode) == mode
    for mode,target in [('FOLLOW',''),('FACE',''),('NAVIGATION','3:19'),('navigation','')]:
        with pytest.raises(ValueError):validate_nav_mode(mode,target)
    # The navigation runtime passes its own turn radius; |w| <= |v| / radius still holds.
    assert manual_command((.2,0,0,0,0,1.),.1,'base_link',max_linear=.2,max_angular=.5,radius=.5) == (.2,.4)


def test_only_real_motion_or_authority_disturbs_localization():
    free={'authority_state':'DISARMED','command_mode':'IDLE'}
    before=(3,(1.,2.))
    assert not disturbed(before,before,free)  # late messages change nothing
    assert not disturbed(before,(3,(1.02,2.)),free)
    assert disturbed(before,(4,(1.,2.)),free)
    assert disturbed(before,(3,(1.1,2.)),free)  # moved while messages were lost
    assert disturbed(before,before,dict(free,authority_state='ARMED_MANUAL'))
    assert disturbed(before,before,dict(free,command_mode='EXTERNAL'))
