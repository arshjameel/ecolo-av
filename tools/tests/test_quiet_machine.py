"""Is this computer quiet enough to judge the car (tools/quiet_machine.py)? No ROS."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import quiet_machine as qm  # noqa: E402

PS = ''.join((
    '  101 /x/install/aav_simulator/lib/aav_simulator/simulator --ros-args -r __node:=simulator',
    ' HOME=/u ROS_DOMAIN_ID=187 PATH=/bin\n',
    '  102 /x/.pixi/envs/default/bin/python /x/bin/ros2 launch aav_bringup sim.launch.py',
    ' world:=proving_ground HOME=/u PATH=/bin\n',
    '  103 cargo run --release --manifest-path /x/ros/sim/aav_sim_cameras/Cargo.toml -- --ros',
    ' SHELL=/bin/zsh ROS_DOMAIN_ID=12\n',
)) + """\
  104 /x/target/release/sim_cameras --ros --pose truth ROS_DOMAIN_ID=12 HOME=/u
  105 /usr/bin/python3 tools/ladder.py all --sim ROS_DOMAIN_ID=187
  106 /Applications/Safari.app/Contents/MacOS/Safari
"""


def test_it_reads_each_program_and_its_ros_domain():
    found = {p.pid: p for p in qm.processes(PS)}
    assert found[101].domain == '187' and found[101].program == 'simulator'
    assert found[101].command.endswith('__node:=simulator'), 'the environment is not the command'
    assert found[102].domain == '0', "no ROS_DOMAIN_ID set: ROS's default, 0"
    assert found[102].program == 'ros2 launch sim.launch.py'
    assert found[106].domain is None, "no environment shown: someone else's, not known"
    assert [p.pid for p in found.values() if qm.is_simulator(p.command)] == [101, 102, 103, 104]


def test_a_simulator_on_another_domain_is_busy_ours_is_not():
    found = qm.processes(PS)
    why = qm.busy(found, '187', load=2.0, cores=16)
    assert len(why) == 2, why
    assert why[0].startswith('another simulator runs on this computer (ROS domain 0)')
    assert '103 cargo' in why[1] and '104 sim_cameras' in why[1] and 'ROS domain 12' in why[1]
    assert not any('101' in w for w in why), 'the one on our domain is the one we use'
    assert qm.busy(found, '187', 2.0, 16, me=(102, 103, 104)) == []


def test_a_load_over_the_cores_is_busy():
    assert qm.busy([], '0', load=8.0, cores=16) == []
    why = qm.busy([], '0', load=20.4, cores=16)
    assert why == ["the load is 20.4, over 16 (16 cores): the simulator's sensors would fall "
                   'below their rates']
