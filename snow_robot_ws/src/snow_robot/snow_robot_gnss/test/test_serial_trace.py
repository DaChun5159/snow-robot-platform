import hashlib,json
from snow_robot_gnss.serial_trace import SerialTrace

def test_disabled_trace_creates_nothing(tmp_path):
    t=SerialTrace();t.record(b'abc',10);t.close();assert list(tmp_path.iterdir())==[]

def test_trace_preserves_original_bytes_offsets_and_times(tmp_path):
    t=SerialTrace(str(tmp_path));t.record(b'$partial',10);t.record(b'\r\n#record\r\n',20);t.close({'checksum_failures':2})
    data=(tmp_path/'raw.bin').read_bytes();assert data==b'$partial\r\n#record\r\n'
    rows=[json.loads(x) for x in (tmp_path/'chunks.jsonl').read_text().splitlines()]
    assert rows==[dict(received_ns=10,offset=0,size=8),dict(received_ns=20,offset=8,size=11)]
    report=json.loads((tmp_path/'summary.json').read_text());assert report['sha256']==hashlib.sha256(data).hexdigest();assert report['decoder_counters']['checksum_failures']==2

def test_capture_limit_does_not_reject_driver_data(tmp_path):
    t=SerialTrace(str(tmp_path),5);t.record(b'abc',10);t.record(b'defgh',20);t.record(b'ij',30);t.close()
    assert (tmp_path/'raw.bin').read_bytes()==b'abcde'
    report=json.loads((tmp_path/'summary.json').read_text());assert report['truncated'] and report['dropped_bytes']==5

def test_capture_io_failure_never_raises(tmp_path):
    target=tmp_path/'file';target.write_text('existing');t=SerialTrace(str(target));t.record(b'data',10);t.close();assert t.error

def test_existing_capture_is_never_overwritten(tmp_path):
    p=tmp_path/'raw.bin';p.write_bytes(b'existing');t=SerialTrace(str(tmp_path));t.record(b'new',10);t.close();assert t.error and p.read_bytes()==b'existing'

def test_close_is_idempotent_and_blocks_late_writes(tmp_path):
    t=SerialTrace(str(tmp_path));t.record(b'abc',10);t.close();t.record(b'def',20);t.close();assert (tmp_path/'raw.bin').read_bytes()==b'abc'
