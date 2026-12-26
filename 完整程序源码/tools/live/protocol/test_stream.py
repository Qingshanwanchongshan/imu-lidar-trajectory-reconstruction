import io
import math
import socket
import struct
import unittest

import stream


class ShortReads:
    def __init__(self, payload):
        self.data = io.BytesIO(payload)

    def recv(self, size):
        return self.data.read(min(size, 3))


class ProtocolTests(unittest.TestCase):
    def test_round_trip_preserves_exact_integer_time_and_raw_payload(self):
        payload = struct.pack('<6d', 1., 2., 9.81, .01, -.02, .03)
        encoded = stream.encode_packet(1, 60000, 21492445643700, payload)
        packet = stream.read_packet(ShortReads(encoded))
        self.assertEqual((packet.kind, packet.seq, packet.stamp_ns), (1, 60000, 21492445643700))
        self.assertEqual(packet.payload, payload)

    def test_multiple_frames_and_clean_disconnect(self):
        data = stream.encode_packet(2, 0, 42, struct.pack('<4f', 1., 2., 3., 7.))
        connection = ShortReads(data + data)
        self.assertEqual(stream.read_packet(connection).stamp_ns, 42)
        self.assertEqual(stream.read_packet(connection).stamp_ns, 42)
        self.assertIsNone(stream.read_packet(connection))

    def test_truncated_header_and_body_are_reported(self):
        data = stream.encode_packet(1, 1, 10, struct.pack('<6d', *([0.] * 6)))
        for cut in (1, 20, len(data)-1):
            with self.subTest(cut=cut), self.assertRaises(EOFError):
                stream.read_packet(ShortReads(data[:cut]))

    def test_invalid_shape_or_header_fails_before_body_allocation(self):
        for kind, payload in ((1, b''), (1, b'123'), (2, b''), (2, b'123'), (9, b'')):
            with self.subTest(kind=kind, size=len(payload)), self.assertRaises(ValueError):
                stream.encode_packet(kind, 1, 2, payload)
        for magic, version, flags, kind, length in ((b'XXXX',1,0,1,48), (b'IIR1',2,0,1,48),
                (b'IIR1',1,1,1,48), (b'IIR1',1,0,3,48), (b'IIR1',1,0,2,3_000_000)):
            header = struct.pack('!4sBBHQQI', magic, version, kind, flags, 1, 2, length)
            with self.assertRaises(ValueError):
                stream.read_packet(ShortReads(header))

    def test_invalid_integer_fields_and_nonfinite_values(self):
        payload = struct.pack('<6d', *([0.] * 6))
        for seq, stamp in ((-1,1), (1,-1), (2**64,1), (1,2**64), (True,1)):
            with self.assertRaises(ValueError):
                stream.encode_packet(1,seq,stamp,payload)
        for kind, values, layout in ((1,[math.nan,0,0,0,0,0],'<6d'),(2,[0,0,math.inf,1],'<4f')):
            with self.assertRaises(ValueError):
                stream.encode_packet(kind,1,2,struct.pack(layout,*values))


if __name__ == '__main__':
    unittest.main()
