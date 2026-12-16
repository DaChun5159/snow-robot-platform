import json
import tempfile
from pathlib import Path
import unittest
from snow_robot_gnss.framing import MixedFramer, crc24q
from snow_robot_gnss.protocol import GnssDecoder
from snow_robot_gnss.serial_trace import SerialTrace
from snow_robot_gnss.trace_audit import audit_trace
import test_protocol as fixture


def rtcm(payload):
    data=b'\xd3'+len(payload).to_bytes(2,'big')+payload
    return data+crc24q(data).to_bytes(3,'big')


class MixedFramingTests(unittest.TestCase):
    def test_crc24q_known_check_value(self):
        self.assertEqual(crc24q(b'123456789'),0xcde703)

    def test_byte_fragmentation_keeps_binary_opaque_and_ascii_complete(self):
        anchor=fixture.nmea('GNRMC,073335.00,A,4350.69,N,08743.90,E,0,0,300926,,,R,S')
        stream=anchor+rtcm(b'\x3e\xe0\n\x00\x80\r')+fixture.gga()+fixture.native(fixture.HEADING)
        for size in (1,2,7,31,256,len(stream)):
            d=GnssDecoder();rows=[]
            for at in range(0,len(stream),size):rows.extend(d.feed(stream[at:at+size]))
            self.assertEqual([r['kind'] for r in rows],['time','fix','heading'])
            self.assertEqual(d.framer.rtcm_frames,1);self.assertEqual(d.malformed_messages,0);self.assertEqual(d.checksum_failures,0)

    def test_valid_binary_payload_is_never_interpreted_as_ascii(self):
        d=fixture.dated_decoder();self.assertEqual(d.feed(rtcm(fixture.gga()+fixture.native(fixture.HEADING))),[])
        self.assertEqual(d.framer.rtcm_frames,1);self.assertEqual(d.malformed_messages,0)

    def test_corrupt_binary_payload_cannot_create_a_fixed_position(self):
        d=fixture.dated_decoder();bad=bytearray(rtcm(fixture.gga()));bad[-1]^=1
        self.assertEqual(d.feed(bad),[]);self.assertEqual(d.checksum_failures,1)
        self.assertEqual(d.feed(fixture.gga())[0]['kind'],'fix')

    def test_incomplete_binary_is_not_salvaged_as_text(self):
        d=fixture.dated_decoder();partial=b'\xd3\x03\xff'+fixture.gga()
        self.assertEqual(d.feed(partial),[]);self.assertEqual(len(d.buffer),len(partial))
        self.assertEqual(d.feed(b'\0'*(1029-len(partial))),[]);self.assertEqual(d.checksum_failures,1)

    def test_interrupted_heading_is_rejected_but_next_checked_frame_is_retained(self):
        d=fixture.dated_decoder();partial=fixture.native(fixture.HEADING).split(b'*')[0][:100]
        rows=d.feed(partial+fixture.gga())
        self.assertEqual([r['kind'] for r in rows],['fix']);self.assertEqual(d.malformed_messages,1)

    def test_adjacent_checked_sentences_do_not_require_a_shared_newline(self):
        d=fixture.dated_decoder();rows=d.feed(fixture.gga().rstrip(b'\r\n')+fixture.native(fixture.HEADING))
        self.assertEqual([r['kind'] for r in rows],['fix','heading']);self.assertEqual(d.malformed_messages,0)

    def test_bad_ascii_checksum_is_still_rejected(self):
        d=fixture.dated_decoder();rows=d.feed(rtcm(b'\x00\x00')+fixture.gga().replace(b',4,24,',b',5,24,'))
        self.assertEqual(rows,[]);self.assertEqual(d.checksum_failures,1)

    def test_extra_checksum_digit_does_not_accept_a_valid_prefix(self):
        d=fixture.dated_decoder();raw=fixture.gga().rstrip(b'\r\n')+b'0\r\n'
        self.assertEqual(d.feed(raw),[]);self.assertEqual(d.malformed_messages,1)

    def test_noise_and_overlong_buffer_remain_explicit(self):
        d=fixture.dated_decoder();d.feed(b'\xffnoise'+fixture.gga());self.assertEqual(d.malformed_messages,1)
        d.feed(b'x'*65537);self.assertEqual(len(d.buffer),0);self.assertEqual(d.malformed_messages,2)

    def test_audit_agrees_with_live_decoder_and_reports_rtcm_separately(self):
        data=fixture.nmea('GNRMC,073335.00,A,4350.69,N,08743.90,E,0,0,300926,,,R,S')+rtcm(b'\x3e\xe0\n\r')+fixture.gga()+fixture.native(fixture.HEADING)
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);d=GnssDecoder();capture=SerialTrace(str(folder))
            for offset in range(0,len(data),37):
                part=data[offset:offset+37];capture.record(part,1_790_754_000_000_000_000+offset*1000);d.feed(part)
            capture.close(dict(checksum_failures=d.checksum_failures,malformed_messages=d.malformed_messages,valid_messages=d.valid_messages))
            audit=audit_trace(folder)
            self.assertTrue(audit['integrity']['ok']);self.assertTrue(all(audit['recorded_counter_matches'].values()))
            self.assertEqual(audit['rtcm3_binary']['valid_frames'],1);self.assertEqual(audit['decoder_counters']['malformed_messages'],0)
            self.assertEqual(audit['position']['fixed'],1);self.assertEqual(audit['heading']['fixed'],1)


if __name__=='__main__':unittest.main()
