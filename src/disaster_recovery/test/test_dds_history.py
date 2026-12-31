"""The research recorder never writes to any controller or original sensor topic."""
from base64 import b64decode
import json
import pytest

from disaster_recovery import dds_history as history


def recorder():
    output = []
    return history.Journal(output.append), output


def test_empty_then_exact_bytes_and_sequence_across_topics():
    journal, output = recorder()
    journal.flush()
    assert not output and journal.status()['through'] == 0
    body = b'\x00\x01\xff\x00' * 9
    for topic in ('/odom', '/scan', '/imu'):
        journal.add(topic, body)
    assert journal.status()['through'] == 0
    journal.flush()
    [page] = [json.loads(line) for line in output]
    assert journal.status()['through'] == 3
    assert page['first'] == 1 and page['session'] == journal.status()['session']
    assert [row.split(':')[0] for row in page['rows']] == ['/odom', '/scan', '/imu']
    assert all(b64decode(row.split(':')[1]) == body for row in page['rows'])
    assert journal.status()['session'] != recorder()[0].status()['session']


def test_bounds_and_partial_batch():
    journal, output = recorder()
    for _ in range(2 * history.ROWS + 1):
        journal.add('/imu', b'x')
    journal.flush()
    assert [json.loads(s)['first'] for s in output] == [1, history.ROWS + 1, 2 * history.ROWS + 1]
    for _ in range(2):
        journal.add('/scan', b'a' * (history.RAW_LIMIT // 2 + 1))
    journal.flush()
    assert len(output) == 5
    assert journal.status()['errors'] == 0


def test_excess_and_unknown_topics_cannot_look_complete():
    journal, output = recorder()
    journal.add('/odom', b'one')
    journal.add('/scan', b'x' * (history.RAW_LIMIT + 1))
    journal.add('/imu', b'three')
    journal.flush()
    assert [json.loads(s)['first'] for s in output] == [1, 3]
    assert journal.status()['errors'] == 1
    assert journal.status()['through'] == 3
    with pytest.raises(ValueError):
        journal.add('/cmd_vel', b'bad')


def test_never_advertise_unpublished_rows():
    def fail(_):
        raise RuntimeError("writer failed")

    journal = history.Journal(fail)
    journal.add('/scan', b'x')
    with pytest.raises(RuntimeError):
        journal.flush()
    assert journal.status()['through'] == 0


def test_topics_private_and_bounded():
    assert history.PAGES == 256
    assert {history.DATA_TOPIC, history.STATUS_TOPIC} == {'/_matlab_dds/v1/pages', '/_matlab_dds/v1/status'}
    assert set(history.SOURCES) == {'/odom', '/scan', '/imu'}
