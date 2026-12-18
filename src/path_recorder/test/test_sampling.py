"""Exercise timestamp selection without a DDS graph."""

from types import SimpleNamespace

from nav_msgs.msg import Odometry

from path_recorder.path_to_csv_recorder import PathRecorder


def test_sampling():
    """Skip missing, stale, future and duplicate odometry."""
    rows = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**10))
    state = SimpleNamespace(latest_odom=None, last_stamp=None, start_time=None,
                            get_clock=lambda: clock, writer=SimpleNamespace(writerow=rows.append),
                            csv_file=SimpleNamespace(flush=lambda: None))
    PathRecorder.record_pose(state)
    state.latest_odom = Odometry()
    for sec in [8, 12, 10, 10]:
        state.latest_odom.header.stamp.sec = sec
        PathRecorder.record_pose(state)
    assert len(rows) == 1
    assert rows[0][:2] == [10., 0.]
