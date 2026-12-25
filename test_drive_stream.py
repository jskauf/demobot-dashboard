"""Pure unit tests. No motor thread, hardware, HTTP or socket connections."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, call, patch, mock_open

ROOT = Path(__file__).resolve().parent


def load(path, modules):
    spec = importlib.util.spec_from_file_location(Path(path).stem, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict('sys.modules', modules), patch('builtins.open', mock_open(read_data=b'{}')):
        spec.loader.exec_module(module)
    return module


class SocketTests(unittest.IsolatedAsyncioTestCase):
    async def test_late_input_returns_ack_and_brake_passes(self):
        registered = []
        class Capture:
            def __init__(self, handle, *args, **kwargs):
                registered.append(handle)
            async def __aenter__(self):
                pass
            async def __aexit__(self, *args):
                pass
        stream = load('drive_stream.py', {
            'websockets.asyncio.server':SimpleNamespace(serve=Capture),
            'websockets.exceptions':SimpleNamespace(ConnectionClosed=ConnectionError)})
        stream.time = SimpleNamespace(time=lambda:10.)
        forward = Mock(return_value=(200, {'mine':True}))
        await stream.run_drive_stream([], [], 8090, Mock(), forward)
        class FakeSocket:
            send = AsyncMock()
            async def __aiter__(self):
                cmd = dict(time_ms=9000,id='session001',pin='',v=.1,w=0)
                yield json.dumps(cmd)
                yield json.dumps(dict(cmd,time_ms=10000,follow='wrong-transport'))
                yield json.dumps(dict(cmd,v=0))
        socket = FakeSocket()
        await registered[0](socket)
        replies = [json.loads(c.args[0]) for c in socket.send.call_args_list]
        self.assertIn('expired', replies[1]['error'])
        self.assertIn('error', replies[2])
        self.assertTrue(replies[3]['status']['mine'])
        forward.assert_called_once_with(dict(id='session001',pin='',v=0,w=0))


if __name__ == '__main__':
    unittest.main()
