import struct
import unittest
from unittest.mock import Mock

from focscope.protocol import CMD, TAIL, pack_cmd
from focscope.serial_io import SerialIO


class TestSerialIO(unittest.TestCase):
    def test_invalid_scalar_is_not_sent_or_treated_as_a_link_error(self):
        io = SerialIO()
        io.ser = Mock()

        for value in (float("nan"), float("inf"), 1e300, "invalid"):
            self.assertFalse(io.send(CMD["torque"], value))
        io.ser.write.assert_not_called()
        self.assertFalse(io.link_lost)

    def test_complete_write_updates_tx_count(self):
        io = SerialIO()
        io.ser = Mock()
        frame = pack_cmd(CMD["heartbeat"])
        io.ser.write.return_value = len(frame)

        self.assertTrue(io.send(CMD["heartbeat"]))
        io.ser.write.assert_called_once_with(frame)
        self.assertEqual(io.tx_bytes, len(frame))
        self.assertFalse(io.link_lost)

    def test_short_write_marks_link_lost_and_stops_sending(self):
        io = SerialIO()
        io.ser = Mock()
        io.ser.write.return_value = 2

        self.assertFalse(io.send(CMD["enable"]))
        self.assertTrue(io.link_lost)
        self.assertFalse(io.send(CMD["heartbeat"]))
        self.assertEqual(io.tx_bytes, 2)
        self.assertEqual(io.ser.write.call_count, 1)

    def test_close_drops_pending_frames_and_configuration(self):
        io = SerialIO()
        port = io.ser = Mock()
        io.q.put((1.0, 2.0))
        io.cfg_q.put("$FOCFG,PROF=2")
        io.status_q.put("$FOCSW,ARM=0")

        io.close()

        port.close.assert_called_once_with()
        self.assertFalse(io.is_open())
        self.assertEqual(io.poll(), [])
        self.assertEqual(io.poll_config(), [])
        self.assertEqual(io.poll_status(), [])

    def test_ingest_splits_configuration_status_and_waveform(self):
        io = SerialIO()
        buffer = bytearray()
        frame = struct.pack("<2f", 1.25, 2.5) + TAIL
        data = (b"$FOCFG,CAL=1,PP=14\n" +
                b"$FOCSW,STATUS=0x0005,ERRORS=0x0000,ARM=1,ON=1,REACH=0\n" +
                frame)
        io._ingest(buffer, data)

        self.assertEqual(io.poll_config(), ["$FOCFG,CAL=1,PP=14"])
        self.assertEqual(io.poll_status(), [
            "$FOCSW,STATUS=0x0005,ERRORS=0x0000,ARM=1,ON=1,REACH=0"
        ])
        self.assertEqual(io.poll(), [(1.25, 2.5)])

    def test_ingest_handles_split_status_prefix(self):
        io = SerialIO()
        buffer = bytearray()
        io._ingest(buffer, b"$FOCS")
        self.assertEqual(buffer, b"$FOCS")
        io._ingest(buffer, b"W,STATUS=0x0000,ERRORS=0,ARM=0,ON=0,REACH=0\n")

        self.assertEqual(io.poll_status(), [
            "$FOCSW,STATUS=0x0000,ERRORS=0,ARM=0,ON=0,REACH=0"
        ])
        self.assertEqual(io.poll(), [])

    def test_late_reader_error_does_not_close_the_new_port(self):
        io = SerialIO()
        old_port = io.ser = Mock()
        new_port = Mock()

        def old_port_read(_size):
            io.ser = new_port
            raise OSError("previous port closed")

        old_port.read.side_effect = old_port_read
        io._reader(old_port)

        self.assertFalse(io.link_lost)
        self.assertIs(io.ser, new_port)


if __name__ == "__main__":
    unittest.main()
