import asyncio
from contextlib import asynccontextmanager, suppress
from types import SimpleNamespace


@asynccontextmanager
async def publishing_camera(track):
    pixels = track.latest_frame.copy()
    height, width = pixels.shape[:2]
    message = SimpleNamespace(width=width, height=height, encoding="bgr8",
                              step=width * 3, data=pixels.tobytes())

    async def publish():
        while True:
            track._image_callback(message)
            await asyncio.sleep(.05)

    task = asyncio.create_task(publish())
    try:
        await asyncio.sleep(0)
        yield
    finally:
        task.cancel()
        with suppress(asyncio.CancelledError):
            await task
