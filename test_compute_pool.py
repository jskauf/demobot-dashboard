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

    def test_only_demote_the_calling_renderer(self):
        with patch.object(pool.sys,'platform','linux'), patch.object(pool,'limit_background') as limit, \
                patch.object(pool.os,'getpriority',create=True,return_value=0) as read, \
                patch.object(pool.os,'setpriority',create=True) as write, \
                patch.object(pool.os,'PRIO_PROCESS',0,create=True):
            pool.presentation_thread()
            limit.assert_called_once()
            write.assert_called_once_with(0,0,4)
            read.return_value = 10
            pool.presentation_thread()
            write.assert_called_with(0,0,10)
            write.side_effect = OSError()
            pool.presentation_thread()

    def test_background_runqueue_sampler_expires(self):
        with patch.object(bus,'_active_channel',(12,time.monotonic())), \
             patch.object(bus.Path,'read_text',return_value='420 2333456 17') as read:
            self.assertEqual(bus.channel_delay(),dict(channelTid=12,channelRunqueueUs=2333))
            read.side_effect=FileNotFoundError()
            self.assertEqual(bus.channel_delay(),{})
            bus._active_channel = (12,time.monotonic()-5)
            self.assertEqual(bus.channel_delay(),{})
            self.assertEqual(read.call_count,2)

    def test_control_endpoints_have_two_choices_in_the_existing_mask(self):
        with patch.object(pool.os,'sched_getaffinity',create=True,return_value={2,4,5,7}), \
             patch.object(pool.os,'sched_setaffinity',create=True) as setter:
            self.assertTrue(pool.prefer_control_core())
            setter.assert_called_once_with(0,{5,7})
            setter.reset_mock()
            self.assertTrue(pool.prefer_control_core(112))
            setter.assert_called_once_with(112,{5,7})
            setter.side_effect = OSError()
            self.assertFalse(pool.prefer_control_core())
        with patch.object(pool.os,'sched_getaffinity',create=True,return_value={1,2,3}), \
             patch.object(pool.os,'sched_setaffinity',create=True) as setter:
            self.assertFalse(pool.prefer_control_core())
            setter.assert_not_called()


    def test_control_and_bulk_share_one_cpu_on_a_four_core_pi(self):
        with patch.object(pool.os,'sched_getaffinity',create=True,return_value={0,1,2,3}), \
             patch.object(pool.os,'sched_setaffinity',create=True) as setter:
            self.assertTrue(pool.limit_background())
            setter.assert_called_once_with(0,{0,1,2})
            setter.reset_mock()
            self.assertTrue(pool.prefer_control_core())
            setter.assert_called_once_with(0,{2,3})

class ControlSliceTests(TestCase):
    def fake(self, runtime=2100000, policy=0, flags=0, denied=False):
        import struct
        from unittest.mock import Mock
        fields = struct.Struct('=IIQiIQQQII')
        lib = Mock()
        def read(tid, attrs, size, opts):
            fields.pack_into(attrs,0,size,policy,flags,4,0,runtime,0,0,0,0)
            return 0
        lib.sched_getattr.side_effect = read
        lib.sched_setattr.return_value = int(denied)
        with patch.object(pool.sys,'platform','linux'), patch.object(pool.os,'SCHED_OTHER',0,create=True), \
                patch('ctypes.CDLL',return_value=lib):
            result = pool.shorten_control_slice(42)
        return result,lib

    def test_only_fair_slice_changes(self):
        import struct
        result,lib = self.fake()
        self.assertTrue(result)
        tid,buf,flags = lib.sched_setattr.call_args.args
        self.assertEqual((tid,flags), (42,0))
        self.assertEqual(struct.unpack('=IIQiIQQQII',buf),(56,0,0,4,0,300000,0,0,0,0))

    def test_unsupported_or_custom_schedule_preserved(self):
        for kw in (dict(runtime=0),dict(runtime=200000),dict(policy=1),dict(flags=1)):
            ok,lib = self.fake(**kw)
            self.assertFalse(ok)
            lib.sched_setattr.assert_not_called()
        self.assertFalse(self.fake(denied=True)[0])
        with patch.object(pool.sys,'platform','linux'), patch('ctypes.CDLL',return_value=object()):
            self.assertFalse(pool.shorten_control_slice())
