"""Test the camera pipeline with synthetic images only."""
from io import BytesIO
import unittest
from unittest.mock import patch, Mock
from PIL import Image
import dashboard as d


class CameraDelivery(unittest.TestCase):
    def test_follow_capture_pairs_inputs_and_keeps_grid_private(self):
        raw={'id':23}
        sample={'map':(23,1,{}),'follow_grid':(24,1,raw)}
        obs=dict(radio={'rows':[]},camera={'frame':7},reason='ready')
        with patch.object(d,'samples',sample), patch.object(d.inputs,'observation',return_value=obs) as read:
            packet,grid=d.telemetry(follow_capture=True)
            self.assertIs(grid,raw)
            self.assertEqual(packet['mapping']['id'],grid['id'])
            self.assertNotIn('follow_grid',d.telemetry())
            snapshot=d.follow_snapshot(None)
            self.assertEqual(snapshot['_bearing'],(obs['camera'],'ready'))
            self.assertEqual(snapshot['radio']['rows'],[])
            read.assert_called_once()

    def test_raw_cadence_uses_camera_arrivals_despite_an_isolated_gap(self):
        for period in (33,50,67):
            stamps={i:10000+i*period+(period if i>=5 else 0) for i in range(1,11)}
            with patch.object(d,'camera_times',stamps), patch.object(d,'sample',return_value=(10,b'jpeg')):
                self.assertEqual(d.camera_source(),(10,b'jpeg',stamps[10],period))

    def test_jpeg_output_does_not_mutate_detector_input(self):
        image = Image.effect_noise((1280,720), 40).convert('RGB')
        b = BytesIO()
        image.save(b, 'JPEG', quality=92)
        original = b.getvalue()
        display = d.parked_display(original)
        self.assertLess(len(display),len(original))
        with Image.open(BytesIO(display)) as decoded:
            decoded.load()
            self.assertEqual(decoded.size, image.size)
        self.assertEqual(original,b.getvalue())
        self.assertIs(d.parked_display(b'small'),b'small')
        bad=b'x'*70_000
        self.assertIs(d.parked_display(bad),bad)

    def test_native_capture_and_on_demand_preview(self):
        stream=BytesIO()
        source=BytesIO()
        Image.new('RGB',d.CAMERA_SIZE).save(source,'JPEG')
        jpeg=source.getvalue()
        stream.write(b'--boundary\r\nContent-Type: image/jpeg\r\nContent-length: %d\r\n\r\n'%len(jpeg))
        stream.write(jpeg)
        stream.seek(0)
        with patch.object(d,'samples',{}),patch.object(d,'camera_times',{}),patch.object(d,'hardware_process',return_value=Mock(stdout=stream)),patch.object(d,'close_process'):
            d.capture_frames(20,True)
            self.assertNotIn('camera_preview',d.samples)
            frame,raw=d.sample('camera')
            self.assertTrue(frame)
            self.assertEqual(raw,jpeg)
            preview_id,reduced=d.camera_preview()
            self.assertEqual(preview_id,frame)
            with Image.open(BytesIO(reduced)) as image:
                self.assertEqual(image.size,d.DRIVING_CAMERA_SIZE)
            self.assertIs(d.camera_preview()[1],reduced)
            self.assertEqual(d.sample('camera'),(frame,raw))

    def test_capture_prefers_native_30_and_keeps_previous_fallback(self):
        with patch.object(d,'capture_frames',side_effect=OSError('offline test')) as take, \
                patch.object(d,'stop_event') as stopped:
            stopped.is_set.return_value=False
            d.camera()
            self.assertEqual([c.args for c in take.call_args_list],
                             [(30,True),(20,True),(20,False),(15,False)])

    @staticmethod
    def _part(jpeg):
        return b'--frame\r\nContent-length: %d\r\n\r\n'%len(jpeg) + jpeg + b'\r\n'

    def test_corrupt_part_does_not_change_rate_or_publish_a_bad_frame(self):
        out = BytesIO()
        Image.new('RGB',d.CAMERA_SIZE).save(out,'JPEG')
        good = out.getvalue() + bytes(7)
        parts = (good, b'no start marker', good, good[:-10], good)
        pipe = Mock(stdout=BytesIO(b''.join(map(self._part, parts))))
        with patch.object(d,'hardware_process',return_value=pipe), patch.object(d,'close_process'), \
                patch.object(d,'record') as publish, patch.object(d,'warm_up_camera'):
            self.assertTrue(d.capture_frames(30,True))
            self.assertEqual([c.args for c in publish.call_args_list],[('camera',good)]*3)

    def test_repeated_bad_parts_allow_fallback(self):
        pipe = Mock(stdout=BytesIO(self._part(b'malformed')*3))
        with patch.object(d,'hardware_process',return_value=pipe), patch.object(d,'close_process'), \
                patch.object(d,'record') as publish:
            with self.assertRaisesRegex(ValueError,'Repeated incomplete'):
                d.capture_frames(30,True)
            publish.assert_not_called()

    def test_broken_pipe_retries_preferred_format_once(self):
        with patch.object(d,'capture_frames',side_effect=[True,True,False,False,False]) as take, \
                patch.object(d,'stop_event') as stop:
            stop.wait.return_value=stop.is_set.return_value=False
            d.camera()
            self.assertEqual([c.args for c in take.call_args_list][:3],[(30,True),(30,True),(20,True)])

    def test_multiple_clients_share_encoder_and_never_reuse_old_boxes(self):
        import web_gateway as web
        cache=web.DisplayFrames()
        picture=lambda key: (dict(status=200,headers={'X-Frame-Id':str(key),'X-Capture-Ms':str(key+700),
            'X-Person-Boxes':'[]'}),b'raw')
        fetch=Mock(side_effect=[picture(1),picture(1),picture(2)])
        with patch.object(web.time,'monotonic',side_effect=[1.,1.01,1.02,1.03,1.1]), \
                patch.object(web.app,'parked_display',return_value=b'encoded') as encode:
            self.assertEqual(cache.get(fetch,False,False,0),(1,b'encoded',None,701))
            self.assertEqual(cache.get(fetch,False,True,0),(1,b'encoded',b'[]',701))
            self.assertEqual(cache.get(fetch,False,True,0),(1,b'encoded',b'[]',701))
            self.assertIsNone(cache.get(fetch,False,True,1)[1])
            encode.assert_called_once()
            self.assertEqual(cache.get(fetch,False,False,1),(2,b'encoded',None,702))
            self.assertEqual(encode.call_count,2)

    def test_preview_sizes_and_codec_fallback(self):
        import web_gateway as web
        b = BytesIO()
        Image.effect_noise(d.CAMERA_SIZE,40).convert('RGB').save(b,'JPEG',quality=90)
        for codec in (web.simplejpeg, None, Mock(decode_jpeg=Mock(side_effect=ValueError))):
            with patch.object(web,'simplejpeg',codec):
                for size in (d.CAMERA_SIZE, (960,540), d.DRIVING_CAMERA_SIZE):
                    out = web.encode_preview(b.getvalue(),size)
                    with Image.open(BytesIO(out)) as im:
                        self.assertEqual(im.size,size)
                        im.load()

    def test_pending_overlay_never_queues_or_blocks_and_preserves_frame(self):
        from concurrent.futures import Future
        import web_gateway as web
        cache = web.DisplayOverlay()
        pending = Future()
        with patch.object(cache.executor,'submit',return_value=pending) as submit, \
             patch.object(web.time,'monotonic',return_value=1):
            for i in range(3):
                self.assertEqual(cache.poll(None,0,i,900),(0,None))
            submit.assert_called_once()
            pending.set_result((12,1000,b'payload'))
            self.assertEqual(cache.poll(None,0,11,990),(0,None))
            self.assertEqual(cache.poll(None,0,13,1050),(12,b'payload'))
            self.assertEqual(cache.poll(None,12,14,1110),(12,None))
            self.assertEqual(cache.poll(None,0,16,1210),(0,None))
            cache.pending = Future()
            cache.pending.set_exception(OSError('detector disconnected'))
            self.assertEqual(cache.poll(None,0,17,1220),(0,None))

    def test_missing_async_overlay_leaves_zero_length_field_on_wire(self):
        import struct
        h=Mock(headers={'X-BotBox-Video':'2','X-BotBox-People':'1'},async_overlay=True)
        h.stream_frame.return_value=(17,b'jpeg',None,123)
        with patch.object(d.stop_event,'is_set',side_effect=[False,True]):
            d.Handler.stream_camera(h,False)
        payload=h.write_chunk.call_args.args[0]
        self.assertEqual(struct.unpack('!IIdH',payload[:18]),(17,14,123,0))
        self.assertEqual(payload[18:],b'jpeg')
