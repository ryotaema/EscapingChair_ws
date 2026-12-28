"""実機や ROS を起動せずに，通信スレッドの指令と記録を照合する．"""
from collections import deque
from unittest.mock import Mock, call

from chair_hw import mcu_link


def test_trace_records_zero_after_deadline(monkeypatch):
    mcu = Mock()
    monkeypatch.setattr(mcu_link.cm, 'Mcu', lambda port: mcu)
    link = mcu_link.Link('fake')
    link.drive_trace = deque(maxlen=10)

    def poll(_timeout):
        link.running = False
        return []

    mcu.poll.side_effect = poll
    for hold in (10, -1):
        link.running = True
        link.drive(-3888, 3888, hold_s=hold)
        link.run()

    assert mcu.drive.call_args_list == [call(-3888, 3888, False), call(0, 0, False)]
    assert [row[1:] for row in link.drive_trace] == [
        ('tx_mv', -3888, 3888, False), ('tx_mv', 0, 0, True)]
