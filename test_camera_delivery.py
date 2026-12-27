"""Test the camera pipeline with synthetic images only."""
from io import BytesIO
import unittest
from unittest.mock import patch, Mock
from PIL import Image
import dashboard as d


class CameraDelivery(unittest.TestCase):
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
