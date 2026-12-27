import unittest
from unittest.mock import patch
import numpy as np
from PIL import Image
from person_detector import _appearance, _descriptor, _verify_batches

def model(batch):
    return {'fc': np.tile(batch[:,0,0,0,None],(1,512)).astype(np.float32) +
                  np.arange(512,dtype=np.float32)[None,:]}

def fixture():
    img = Image.new('RGB',(400,300))
    for i in range(4):
        img.paste((20*i+1,77,12), (100*i,0,100*(i+1),300))
    boxes = [[i/4,0,(i+1)/4,1,s] for i,s in enumerate([.80,.90,.83,.93])]
    return img,boxes


class BatchTests(unittest.TestCase):
    def test_appearance_stays_in_camera_order(self):
        img,boxes=fixture()
        for n in (2,3,4):
            expected=_appearance(img,boxes[:n],model,{},None)
            calls=[]
            def group(x):
                calls.append(x.shape)
                return model(x)
            group.verified_batches={n}
            partial=[{}]
            actual=_appearance(img,boxes[:n],group,{},partial)
            self.assertEqual(actual,expected)
            self.assertEqual(actual,partial[0]['reid'])
            self.assertEqual(calls,[(n,256,128,3)])
            self.assertEqual(len(set(actual)),n)

    def test_bad_batch_never_assigns_partial_results(self):
        img,boxes=fixture()
        for bad in (np.ones((1,512)),np.ones((4,256)),np.ones((2,1024))):
            calls=[]
            def wrong(batch):
                calls.append(len(batch))
                return {'out':bad} if len(batch)>1 else model(batch)
            wrong.verified_batches={2,4}
            partial=[{'reid':[None]*4}]
            self.assertEqual(_appearance(img,boxes,wrong,{},partial),[None]*4)
            self.assertEqual(calls,[4])
            self.assertEqual(partial[0]['reid'],[None]*4)
            self.assertEqual(wrong.verified_batches,{2})
            self.assertEqual(_appearance(img,boxes,wrong,{},None),_appearance(img,boxes,model,{},None))
            self.assertEqual(calls,[4,1,1,1,1])

    def test_probe_rejects_swapped_rows_and_slow_sizes(self):
        # Per-sample feature rows with exact output order and fake latency.
        def probe(reverse=False):
            clock=[0.]
            def run(batch):
                clock[0]+=.01 if len(batch)<4 else .05
                v=batch[:,200:208,:64,0].copy().reshape(len(batch),512)
                return {'fc':v[::-1] if reverse else v}
            with patch('person_detector.time.monotonic',side_effect=lambda:clock[0]):
                return _verify_batches(run)
        self.assertEqual(probe(False)[0],{2,3})
        self.assertEqual(probe(True)[0],set())

    def test_empty_small_and_single_boxes_do_not_trigger_batch(self):
        img,boxes=fixture()
        calls=[]
        def run(batch):
            calls.append(len(batch))
            return model(batch)
        run.verified_batches={2,3,4}
        self.assertEqual(_appearance(img,[],run,{},None),[])
        result=_appearance(img,[boxes[0],[0,0,.001,.001,.9]],run,{},None)
        self.assertEqual(calls,[1])
        self.assertTrue(result[0])
        self.assertIsNone(result[1])
