import unittest
from snow_robot_base.protocol import build_authority_frame,parse_telemetry_frame,xor_checksum
from test_protocol import telemetry_frame

class AuthorityProtocolTests(unittest.TestCase):
    def test_explicit_requests_never_contain_a_motion_vector(self):
        for acquire in (False,True):
            frame=build_authority_frame(acquire)
            self.assertEqual(frame[:3],bytes((0x7b,3,int(acquire))))
            self.assertEqual(frame[3:9],bytes(6))
            self.assertEqual(frame[9],xor_checksum(frame[:9]))
            self.assertEqual(frame[-1],0x7d)

    def test_legacy_feedback_does_not_claim_authority_capability(self):
        for stamp in (None,123):
            p=parse_telemetry_frame(telemetry_frame(mcu_time_ms=stamp))
            self.assertFalse(p.authority_supported)
            self.assertFalse(p.host_control_active)

    def test_manual_and_automatic_sources_are_reported(self):
        for flags,source,active,manual in ((0xe2,1,False,False),(0xec,2,True,False),(0xf2,1,False,True),(0xc6,3,False,False)):
            frame=bytearray(telemetry_frame(mcu_time_ms=123));frame[1]=flags;frame[-2]=xor_checksum(frame[:-2]);p=parse_telemetry_frame(bytes(frame))
            self.assertTrue(p.authority_supported)
            self.assertEqual(p.control_source,source)
            self.assertEqual(p.host_control_active,active)
            self.assertEqual(p.manual_override,manual)

if __name__=='__main__':unittest.main()
