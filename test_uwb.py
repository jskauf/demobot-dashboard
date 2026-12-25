import unittest
from unittest.mock import patch
from uwb import Frames, Ranges


def packet(n, block, text='status="SUCCESS", distance[cm]=73', peer=0):
    return (f'SESSION_INFO_NTF: {{session_handle=1, sequence_number={n}, block_index={block}, '
            f'n_measurements=1\r\n\r [mac_address=0x{peer:04x}, {text}]}}\r\n').encode()


class TestUwb(unittest.TestCase):
    def test_fragmented(self):
        raw = b'garbage SESSION_INFO_NTF: {truncated' + packet(2,18) + packet(3,19,'status="RX_TIMEOUT"')
        for chunk in (1, 3, 25, len(raw)):
            f = Frames()
            rows = [r for i in range(0,len(raw),chunk) for r in f.feed(raw[i:i+chunk])]
            self.assertEqual(rows, [(2,18,73,'SUCCESS'),(3,19,None,'RX_TIMEOUT')])

    def test_filter(self):
        data = packet(0,1,peer=1) + b''.join(packet(i,i,f'status="SUCCESS", distance[cm]={x}')
                         for i,x in enumerate((0,-1,65535))) + packet(5,6,'status="RX_PHY_DEC_FAILED"')
        self.assertEqual([r[2] for r in Frames().feed(data)], [0, None, None, None])
        f = Frames()
        list(f.feed(b'SESSION_INFO_NTF: {'+b'x'*10000))
        self.assertLess(len(f.buf), 32)

    def test_incremental(self):
        u=Ranges()
        u.link(1, True)
        frame=(5,18,19,'SUCCESS')
        u.record(1,frame)
        u.record(1,frame)
        s=u.snapshot()
        self.assertEqual(len(s['rows']),1)
        self.assertEqual(u.snapshot(s['epoch'],s['cursor'])['rows'],[])
        u.record(2,(987,18,21,'SUCCESS'))
        self.assertEqual(len(u.snapshot(s['epoch'],s['cursor'])['rows']),1)
        self.assertTrue(u.snapshot('old',1)['reset'])
        u.link(1,False)
        self.assertNotIn(1,u.snapshot()['latest'])
        u.link(1,True)
        u.record(1,frame)
        self.assertEqual(u.snapshot()['cursor'],3)

    def test_expiry(self):
        u=Ranges()
        with patch('uwb.now_ms',return_value=5000):
            u.record(1,(0,0,0,'SUCCESS'))
        with patch('uwb.now_ms',return_value=400000):
            self.assertEqual(u.snapshot()['rows'],[])
            u.record(1,(0,0,0,'SUCCESS'))
            self.assertEqual(len(u.snapshot()['rows']),1)
