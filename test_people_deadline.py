import unittest, json, socket, struct, threading
from person_detector import _serve, associate_legs

class DeadlineTest(unittest.TestCase):
    def test_pose_deadline_returns_only_current_boxes_and_recovers(self):
        a,b = socket.socketpair()
        slow = threading.Event()
        done = threading.Event()
        def detect(jpeg,partial):
            if jpeg==b'1':
                partial.extend([[1]])
                slow.wait(2)
                done.set()
            return [[int(jpeg), 5]]
        def worker():
            with a,a.makefile('rb') as r:
                _serve(a,r,detect)
        thread = threading.Thread(target=worker)
        thread.start()
        def read(i):
            b.sendall(struct.pack('!I',1)+i)
            size,=struct.unpack('!H',b.recv(2))
            return json.loads(b.recv(size))
        try:
            b.settimeout(1)
            self.assertEqual(b.recv(1),b'R')
            self.assertEqual(read(b'1'),[[1]])
            self.assertIsNone(read(b'2'))
            slow.set()
            self.assertTrue(done.wait(.5))
            self.assertEqual(read(b'3'),[[3,5]])
        finally:
            slow.set()
            b.close()
            thread.join(2)

    def test_groups_multiple_people_without_sharing_poses(self):
        a=[.05,.1,.25,.8,.85]
        b=[.6,.2,.8,.9,.81]
        self.assertEqual(associate_legs([a,b,b],[b+['right'],a+['left']]),['left','right',None])
