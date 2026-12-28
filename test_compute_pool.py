import time
from unittest import TestCase
from unittest.mock import patch
import compute_pool as pool
import control_bus as bus

class BackgroundTests(TestCase):
    def test_one_core_clear_only_for_large_allowed_sets(self):
        with patch.object(pool.os,'sched_getaffinity',create=True,return_value={1,3,5,8}), \
             patch.object(pool.os,'sched_setaffinity',create=True) as setter:
            self.assertTrue(pool.limit_background())
            setter.assert_called_once_with(0,{1,3,5})

    def test_does_not_shrink_small_cpusets(self):
        with patch.object(pool.os,'sched_getaffinity',create=True,return_value={0,1}), \
             patch.object(pool.os,'sched_setaffinity',create=True) as setter:
            self.assertFalse(pool.limit_background())
            setter.assert_not_called()

    def test_kernel_refusal_leaves_worker_usable(self):
        with patch.object(pool.os,'sched_getaffinity',create=True,side_effect=OSError()):
            self.assertFalse(pool.limit_background())

    def test_background_runqueue_sampler_expires(self):
        with patch.object(bus,'_active_channel',(12,time.monotonic())), \
             patch.object(bus.Path,'read_text',return_value='420 2333456 17') as read:
            self.assertEqual(bus.channel_delay(),dict(channelTid=12,channelRunqueueUs=2333))
            read.side_effect=FileNotFoundError()
            self.assertEqual(bus.channel_delay(),{})
            bus._active_channel = (12,time.monotonic()-5)
            self.assertEqual(bus.channel_delay(),{})
            self.assertEqual(read.call_count,2)

    def test_route_connection_uses_the_core_left_out_of_bulk_workers(self):
        with patch.object(pool.os,'sched_getaffinity',create=True,return_value={2,4,5,7}), \
             patch.object(pool.os,'sched_setaffinity',create=True) as setter:
            self.assertTrue(pool.prefer_control_core())
            setter.assert_called_once_with(0,{7})
            setter.side_effect = OSError()
            self.assertFalse(pool.prefer_control_core())
        with patch.object(pool.os,'sched_getaffinity',create=True,return_value={1,2,3}), \
             patch.object(pool.os,'sched_setaffinity',create=True) as setter:
            self.assertFalse(pool.prefer_control_core())
            setter.assert_not_called()
