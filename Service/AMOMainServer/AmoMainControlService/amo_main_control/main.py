"""Entry point: HTTP on 18088 (health, later the AI Interface) and the FMS TCP
port 18087, in one asyncio loop. See runtime.py for what is served when.
"""

from __future__ import annotations

import asyncio
import logging
import threading
from contextlib import ExitStack

import uvicorn

from amo_main_control.adapters.http.app import create_app
from amo_main_control.adapters.tcp.gateway import FMS_ROUTES, TcpGateway, routes
from amo_main_control.config import Settings
from amo_main_control.runtime import Runtime, build


async def serve(settings: Settings, runtime: Runtime) -> None:
    http = uvicorn.Server(
        uvicorn.Config(create_app(), host=settings.host, port=settings.http_port)
    )
    gateway = None
    if runtime.staff is not None:
        gateway = TcpGateway(
            create_app(runtime.staff),
            routes(FMS_ROUTES),
            settings.fms_host,
            settings.fms_port,
        )
        await gateway.start()
    try:
        await http.serve()  # Until Ctrl+C / SIGTERM.
    finally:
        if gateway is not None:
            await gateway.close()


def main() -> None:
    logging.basicConfig(
        level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s'
    )
    settings = Settings.from_env()
    with ExitStack() as stack:
        runtime = build(settings, stack)
        stop = threading.Event()
        loops = list(runtime.workers)
        if runtime.simulator is not None:
            loops.append(runtime.simulator.run)
        for index, loop in enumerate(loops):
            worker = threading.Thread(
                target=loop, args=(stop,), name=f'worker-{index}', daemon=True
            )
            worker.start()
            stack.callback(worker.join, 5)
        if loops:
            stack.callback(stop.set)  # Runs before the joins (last in, first out).
        try:
            asyncio.run(serve(settings, runtime))
        except KeyboardInterrupt:
            pass  # Ctrl+C: uvicorn has shut down; the stack stops the rest.


if __name__ == '__main__':
    main()
