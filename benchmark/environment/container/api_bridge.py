#!/usr/bin/env python3
"""Inside the container: carry 127.0.0.1:8080 to the logging proxy outside it.

The container has no network interface except loopback. The proxy's Unix socket,
mounted at /run/api/api.sock, is the only way out, and it reaches only the
model's API.
"""
import asyncio


async def copy(reader, writer):
    try:
        while data := await reader.read(65536):
            writer.write(data)
            await writer.drain()
    except (ConnectionError, OSError):
        pass
    finally:
        writer.close()


async def carry(reader, writer):
    try:
        up_reader, up_writer = await asyncio.open_unix_connection('/run/api/api.sock')
    except OSError:
        writer.close()
        return
    await asyncio.gather(copy(reader, up_writer), copy(up_reader, writer))


async def main():
    server = await asyncio.start_server(carry, '127.0.0.1', 8080)
    async with server:
        await server.serve_forever()


asyncio.run(main())
