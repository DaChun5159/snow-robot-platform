import hashlib
import json
import os
from pathlib import Path
import tempfile
import unittest
import zlib

from snow_robot_gnss.protocol import GnssDecoder
from snow_robot_gnss.serial_trace import SerialTrace
from snow_robot_gnss.trace_audit import audit_trace, chinese_report


def nmea(body):
    check=0
    for char in body:check^=ord(char)
    return ('$'+body+'*%02X\r\n'%check).encode('ascii')


def heading():
    body='UNIHEADINGA,78,GPS,FINE,2438,286433000,0,0,18,14;SOL_COMPUTED,NARROW_INT,0.945,20.0,0.0,0.0,0.4,0.3,"999",28,24,24,16,3,01,3,f3'
    crc=zlib.crc32(body.encode('ascii'),0xffffffff)^0xffffffff
    return ('#'+body+'*%08x\r\n'%crc).encode('ascii')


def position(time='073335.00',quality=4):
    return nmea('GNGGA,%s,4350.69708257,N,08743.90163878,E,%d,24,1.3,854.6720,M,-63.4450,M,1.0,1457'%(time,quality))


def anchor():
    return nmea('GNRMC,073335.00,A,4350.69708257,N,08743.90163878,E,0.017,62.5,300926,1.6,E,R,S')


class TraceAuditTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(dir=os.environ.get('SNOW_TEST_TMPDIR'))
        self.root=Path(self.temp.name)
    def tearDown(self):self.temp.cleanup()
    def capture(self,parts,limit=8*1024*1024):
        decoder=GnssDecoder();trace=SerialTrace(str(self.root),limit)
        for i,part in enumerate(parts):
            trace.record(part,1_790_754_000_000_000_000+i*100_000_000);decoder.feed(part)
        trace.close(dict(checksum_failures=decoder.checksum_failures,malformed_messages=decoder.malformed_messages,valid_messages=decoder.valid_messages))
    def test_fragmented_wire_matches_live_decoder_without_exposing_coordinates(self):
        data=anchor()+position()+heading()+position('073335.10')
        self.capture([data[:3],data[3:80],data[80:-7],data[-7:]])
        result=audit_trace(self.root)
        self.assertTrue(result['integrity']['ok']);self.assertEqual(result['position']['fixed'],2)
        self.assertEqual(result['heading']['fixed'],1);self.assertEqual(result['fixed_exact_timestamp_pairs'],1)
        self.assertEqual(result['position']['unique_measurement_rate_hz'],10.)
        self.assertTrue(all(result['recorded_counter_matches'].values()))
        encoded=json.dumps(result);self.assertNotIn('4350.697',encoded);self.assertNotIn('08743.901',encoded)
        self.assertEqual(result['source_sha256'],hashlib.sha256(data).hexdigest())
        self.assertIn('位置固定：2/2',chinese_report(result))
    def test_regular_measurement_and_arrival_intervals_are_separate(self):
        self.capture([anchor()+position(),position('073335.10'),position('073335.20')])
        result=audit_trace(self.root);p=result['position']
        self.assertAlmostEqual(p['measurement_gap_s']['max'],.1)
        self.assertAlmostEqual(p['arrival_gap_s']['max'],.1)
        self.assertEqual(p['same_arrival_pairs'],0)

    def test_regular_measurements_delivered_in_batch_keep_actual_gap(self):
        decoder=GnssDecoder();trace=SerialTrace(str(self.root));base=1_790_754_000_000_000_000
        parts=[anchor()+position(),b''.join(position(x) for x in ('073335.10','073335.20','073335.30','073335.40'))]
        for offset,data in zip((0,400_000_000),parts):trace.record(data,base+offset);decoder.feed(data)
        trace.close(dict(checksum_failures=decoder.checksum_failures,malformed_messages=decoder.malformed_messages))
        result=audit_trace(self.root);p=result['position']
        self.assertAlmostEqual(p['unique_measurement_rate_hz'],10.)
        self.assertAlmostEqual(p['measurement_gap_s']['max'],.1)
        self.assertAlmostEqual(p['arrival_gap_s']['max'],.4)
        self.assertEqual(p['same_arrival_pairs'],3)
        self.assertEqual(result['decoder_counters']['checksum_failures'],0)
        self.assertIn('主机最大接收间隔（含启动）：位置0.400秒',chinese_report(result))

    def test_arrival_clock_regression_is_preserved_and_flagged(self):
        trace=SerialTrace(str(self.root));base=1_790_754_000_000_000_000
        trace.record(anchor()+position(),base);trace.record(position('073335.10'),base-100_000_000);trace.close()
        result=audit_trace(self.root)
        self.assertEqual(result['position']['arrival_out_of_order'],1)
        self.assertAlmostEqual(result['position']['arrival_gap_s']['min'],-.1)
        self.assertIn('arrival_clock_regression',result['integrity']['warnings'])

    def test_legacy_audit_report_without_arrival_fields_remains_readable(self):
        self.capture([anchor()+position()]);result=audit_trace(self.root)
        for key in ['position','heading']:
            for field in ['arrival_gap_s','same_arrival_pairs','arrival_out_of_order']:result[key].pop(field,None)
        text=chinese_report(result)
        self.assertIn('无可用值',text);self.assertIn('未统计',text)

    def test_corrupt_checksum_is_never_recovered_as_fixed_observation(self):
        corrupted=position().replace(b',4,24,',b',5,24,')
        self.capture([anchor()+corrupted+heading()+position()])
        result=audit_trace(self.root)
        self.assertEqual(result['decoder_counters']['checksum_failures'],1)
        self.assertEqual(result['position']['messages'],1);self.assertEqual(result['position']['fixed'],1)
        self.assertEqual(result['rejected_examples'][0]['offset'],len(anchor()))
        self.assertNotIn('raw',result['rejected_examples'][0])
    def test_non_ascii_and_semantic_errors_are_classified_like_production(self):
        self.capture([anchor()+b'\xffbad\n'+nmea('GNGGA,073335.00,9960,N,08743,E,4,24')+b'garbage\n'])
        result=audit_trace(self.root)
        self.assertTrue(result['integrity']['ok']);self.assertEqual(result['decoder_counters']['malformed_messages'],3)
        self.assertEqual(result['rejected_line_categories']['non_ascii'],1)
    def test_partial_tail_and_limit_are_explicit_not_fabricated_messages(self):
        self.capture([anchor()+position()+b'$partial'],limit=1024)
        result=audit_trace(self.root)
        self.assertEqual(result['integrity']['unparsed_final_bytes'],8)
        self.assertIn('incomplete_final_line',result['integrity']['warnings'])
        self.assertEqual(result['position']['fixed'],1)
    def test_truncation_is_reported_even_when_prefix_is_valid(self):
        self.capture([anchor()+position(),heading()],limit=len(anchor()+position()))
        result=audit_trace(self.root)
        self.assertIn('capture_truncated_at_configured_limit',result['integrity']['warnings'])
        self.assertEqual(result['heading']['messages'],0)
    def test_tampered_raw_fails_integrity(self):
        self.capture([anchor()+position()]);p=self.root/'raw.bin';p.write_bytes(p.read_bytes().replace(b'4350',b'4351',1))
        result=audit_trace(self.root)
        self.assertFalse(result['integrity']['ok']);self.assertIn('raw_sha256_mismatch',result['integrity']['errors'])
    def test_overlapping_or_incomplete_index_is_rejected(self):
        self.capture([anchor(),position()]);p=self.root/'chunks.jsonl';rows=[json.loads(x) for x in p.read_text().splitlines()];rows[1]['offset']-=1;p.write_text('\n'.join(json.dumps(x) for x in rows)+'\n')
        with self.assertRaisesRegex(ValueError,'gap, overlap'):audit_trace(self.root)
    def test_unfinalized_capture_and_absent_satellite_date_remain_explicit(self):
        self.capture([position()]);(self.root/'summary.json').unlink();result=audit_trace(self.root)
        self.assertFalse(result['integrity']['finalized']);self.assertEqual(result['position']['missing_measurement_stamp'],1)
        self.assertEqual(result['position']['valid'],0);self.assertEqual(result['fixed_exact_timestamp_pairs'],0)
    def test_duplicates_and_regressions_do_not_inflate_unique_frequency(self):
        self.capture([anchor()+position()+position()+position('073335.20')+position('073335.10')])
        result=audit_trace(self.root)
        self.assertEqual(result['position']['duplicate_stamps'],1);self.assertEqual(result['position']['out_of_order'],1)
        self.assertAlmostEqual(result['position']['unique_measurement_rate_hz'],10.)
    def test_oversized_noise_matches_live_bounded_buffer_behavior(self):
        self.capture([b'x'*65537,anchor()+position()]);result=audit_trace(self.root)
        self.assertTrue(result['integrity']['ok']);self.assertEqual(result['rejected_line_categories']['overlong_partial'],1)
        self.assertEqual(result['position']['fixed'],1)


if __name__=='__main__':unittest.main()
