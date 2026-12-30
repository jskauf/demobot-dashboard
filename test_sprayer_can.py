import unittest
from sprayer_can import FRAME, STATUS_ID, Sprayer, command, decode


def reply(seq=0, count=0, flags=0, first=0, second=0, faults=0, errors=0):
    return FRAME.pack(STATUS_ID, 8, bytes((flags, first, second, seq, faults, errors, count, 1)))


class SprayerTest(unittest.TestCase):
    def setUp(self):
        self.s = Sprayer()

    def connect(self):
        self.s.receive(reply(255, 255, faults=1), 0)
        self.assertEqual(self.s.tick(0, enabled=True), command(0, 0, 0))
        self.s.receive(reply(), .01)
        self.assertTrue(self.s.ready)

    def test_wire_format(self):
        for flags, first, second in ((0,0,0),(1,35,0),(2,0,75),(3,100,50)):
            frame=command(first,second,42)
            self.assertEqual(FRAME.unpack(frame), (0x120,4,bytes([flags,first,second,42,0,0,0,0])))
            self.assertEqual(decode(reply(42,9,flags,first,second)).applied,(first,second))
        for value in (True,1.5,-1,101):
            with self.assertRaises(ValueError):
                command(value,0,0)

    def test_unrelated_frames_do_not_enable_commands(self):
        for can_id in (0x581,0x601,0x80000121,0x40000121,0x20000121):
            self.s.receive(FRAME.pack(can_id,8,reply()[8:]),0)
        self.assertIsNone(self.s.tick(0,enabled=True))
        with self.assertRaises(RuntimeError):
            self.s.hold(10,0,0)

    def test_timeout_needs_off_ack_and_new_hold(self):
        self.connect()
        self.s.hold(20,0,.02)
        self.assertIsNone(self.s.tick(.09,enabled=True))
        self.assertEqual(self.s.tick(.1,enabled=True),command(20,0,1))
        self.s.receive(reply(1,1,1,20),.11)
        self.assertEqual(self.s.tick(.2,enabled=True),command(20,0,2))
        self.s.receive(reply(2,2,1,20),.21)
        self.assertEqual(self.s.tick(.28,enabled=True),command(0,0,3))
        self.s.receive(reply(3,3),.29)
        self.assertEqual(self.s.tick(.4,enabled=True),command(0,0,4))

    def test_faults_and_bad_ack(self):
        for fault in (reply(1,1,1,80,faults=2),reply(1,1,1,80,errors=1),
                      reply(1,1,1,50),reply(1,0,1,80),reply(0,0)):
            self.s=Sprayer()
            self.connect()
            self.s.hold(80,0,.02)
            self.s.tick(.1,enabled=True)
            self.s.receive(fault,.13)
            self.assertEqual(self.s.tick(.2,enabled=True),command(0,0,2))
            self.assertFalse(self.s.ready)

    def test_interlock_during_unacknowledged_start_sends_immediate_off(self):
        self.connect()
        self.s.hold(50,0,.02)
        self.s.tick(.1,enabled=True)
        self.assertEqual(self.s.tick(.105,enabled=False),command(0,0,2))

    def test_disabled_listener_and_malformed_status(self):
        self.s.receive(reply(5,5,1,20),0)
        self.assertIsNone(self.s.tick(.05))
        self.assertFalse(self.s.ready)
        for data in (FRAME.pack(STATUS_ID,7,bytes(8)),reply(first=101),reply(flags=2)):
            with self.assertRaises(ValueError):
                self.s.receive(data,.08)

    def test_feedback_loss_and_interlock(self):
        self.connect()
        self.s.hold(0,20,.02)
        self.s.tick(.1,enabled=True)
        self.s.receive(reply(1,1,2,0,20),.11)
        self.assertEqual(self.s.tick(.12,enabled=False), command(0,0,2))
        self.s.receive(reply(2,2),.13)
        self.assertIsNone(self.s.tick(.15,enabled=False))
        self.assertFalse(self.s.ready)
        self.s=Sprayer()
        self.connect()
        self.s.hold(0,20,.02)
        self.s.tick(.1,enabled=True)
        self.assertEqual(self.s.tick(.3,enabled=True),command(0,0,2))
        self.assertIsNone(self.s.tick(.4,enabled=True))
