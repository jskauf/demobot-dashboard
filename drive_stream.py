"""Persistent, same-origin drive commands for the private DemoBot dashboard."""

import asyncio
from http import HTTPStatus
from ipaddress import ip_address
import json
import math
import re
import time

from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

PORT = 8092

async def run_drive_stream(networks, origins, web_port, stop, forward):
    def check_origin(socket, request):
        peer = ip_address(socket.remote_address[0])
        local = ip_address(socket.local_address[0])
        origin = request.headers.get('Origin', '')
        host = request.headers.get('Host', '').partition(':')[0]
        if (request.path != '/drive'
                or origin != f'http://{host}:{web_port}'
                or (origin != f'http://{local}:{web_port}' and origin not in origins)
                or not any(peer in network and local in network for network in networks)):
            return socket.respond(HTTPStatus.FORBIDDEN, 'Open the DemoBot dashboard directly.')
        return None

    async def handle(socket):
        try:
            await socket.send(json.dumps({'clock_ms': round(time.time() * 1000)}))
            async for message in socket:
                try:
                    data = json.loads(message)
                    origin_time = data['time_ms']
                    speed, turn, pin, source = (data[k] for k in ('v', 'w', 'pin', 'id'))
                    if (type(origin_time) is not int
                            or any(k in data for k in ('follow', 'start_follow', 'end_follow'))
                            or not isinstance(pin, str) or len(pin) > 48
                            or not isinstance(source, str) or not re.fullmatch(r'[a-z0-9]{8,12}', source)
                            or any(type(v) not in (float, int) or not math.isfinite(v) or abs(v) > 1 for v in (speed, turn))
                            or abs(speed) + abs(turn) > 1.000001):
                        raise ValueError
                except (KeyError, TypeError, ValueError, OverflowError):
                    await socket.send(json.dumps({'error': 'Invalid drive command'}))
                    continue
                delay = time.time() * 1000 - origin_time
                if (speed or turn) and not -200 <= delay <= 475:
                    await socket.send(json.dumps({'error': 'Drive command expired. Release and press again.',
                                                  'time_ms': origin_time}))
                    continue
                code, status = await asyncio.to_thread(forward, {
                    'v': speed, 'w': turn, 'pin': pin, 'id': source,
                })
                await socket.send(json.dumps({'status': status} if code == 200 else status))
        except ConnectionClosed:
            pass

    async with serve(
        handle, '0.0.0.0', PORT, process_request=check_origin, max_size=512, max_queue=1,
        compression=None, ping_interval=3, ping_timeout=3, close_timeout=.35,
    ):
        await asyncio.to_thread(stop.wait)
