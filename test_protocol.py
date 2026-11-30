"""Strict version/framing validation and explicit missing-feedback compatibility tests."""
import unittest
from unittest.mock import patch
from adapters import Brain
from protocol import decode, validate_reply


class ProtocolTest(unittest.TestCase):
    def test_versions(self):
        for version in (None, 0, 2, "1", 1.0, True):
            reply = dict(ok=True, body_velocity=[0,0], omega=0)
            if version is not None:
                reply["version"] = version
            with self.subTest(version=version), self.assertRaisesRegex(ValueError, "version mismatch"):
                validate_reply(reply)

    def test_framing_and_duplicate_fields(self):
        for line in (b'{"version":1}', b'{"version":1,"version":1}\n',
                     b'{"version":1,"omega":NaN}\n', b'[]\n'):
            with self.subTest(line=line), self.assertRaises(ValueError):
                decode(line)
        self.assertEqual(decode(b'{"version":1}\r\n'), {"version":1})

    def test_bad_feedback(self):
        for velocity in ([True,0], ["1",0], [0], [0,float("inf")]):
            with self.subTest(velocity=velocity), self.assertRaises(ValueError):
                validate_reply(dict(version=1,ok=True,body_velocity=velocity,omega=0))

    def test_mismatch_closes_link_without_replay(self):
        class Wire:
            closed = False
            writes = []
            def write(self, data):
                self.writes.append(data)
            def flush(self):
                pass
            def readline(self, size):
                return b'{"version":2,"ok":true}\n'
            def close(self):
                self.closed = True
        wire = Wire()
        with patch("adapters.serial.Serial", return_value=wire):
            brain = Brain("", 0, "/fake")
            with self.assertRaisesRegex(ValueError, "version mismatch"):
                brain.request("stop")
        self.assertTrue(wire.closed)
        self.assertEqual(len(wire.writes), 1)
        self.assertEqual(decode(wire.writes[0]), dict(version=1,type="stop"))

    def test_optional_feedback_fallback(self):
        result = validate_reply(dict(version=1, ok=True), True)
        self.assertEqual(result["body_velocity"], [0, 0])
        self.assertEqual(result["assumed_feedback"], ["body_velocity", "omega"])
        result = validate_reply(dict(version=1, ok=True, body_velocity=[.2,-.1], omega=None), True)
        self.assertEqual(result["body_velocity"], [.2,-.1])
        self.assertEqual(result["assumed_feedback"], ["omega"])
        for reply in (dict(version=2, ok=True), dict(version=1,ok=False),
                      dict(version=1,ok=True,omega="bad"),
                      dict(version=1,ok=True,body_velocity=[True,0])):
            with self.subTest(reply=reply), self.assertRaises(ValueError):
                validate_reply(reply, True)
        with self.assertRaises(ValueError):
            validate_reply(dict(version=1,ok=True))
