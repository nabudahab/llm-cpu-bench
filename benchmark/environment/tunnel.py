#!/usr/bin/env python3
"""The only way out of a contestant container whose agent program signs in itself.

It listens on a Unix socket that is mounted into the container and answers one
kind of request: "CONNECT host:443", for the hosts it is started with. It then
copies the encrypted bytes both ways. The connection is between the agent program
and its provider; nothing here can read or change it, and no sign-in passes
through in the clear. Every other address is refused. Both are logged.
"""
import argparse
import asyncio
import json
import time
from pathlib import Path


async def copy(reader, writer):
    """Relay bytes from reader to writer until EOF or error; return bytes copied."""
    count = 0
    try:
        while data := await reader.read(65536):
            count += len(data)
            writer.write(data)
            await writer.drain()
    except (ConnectionError, OSError):
        pass
    finally:
        writer.close()
    return count


async def serve(args):
    """Listen on the Unix socket and forward allowed CONNECT tunnels."""
    log = args.log.open('a', buffering=1)

    async def carry(reader, writer):
        entry, started = {}, time.time()
        try:
            head = (await reader.readuntil(b'\r\n\r\n')).decode('latin-1').split('\r\n')
        except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, ConnectionError):
            writer.close()
            return
        method, target = [*head[0].split(), '', ''][:2]
        host, _, port = target.rpartition(':')
        entry = {'time': started, 'request': f'{method} {target}'[:200]}
        if method != 'CONNECT' or host not in args.host or port != '443':
            log.write(json.dumps({**entry, 'refused': True}) + '\n')
            writer.write(b'HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\nConnection: close\r\n\r\n')
            await writer.drain()
            writer.close()
            return
        try:
            if args.stand_in:
                up_reader, up_writer = await asyncio.open_connection('127.0.0.1', args.stand_in)
            else:
                up_reader, up_writer = await asyncio.open_connection(host, 443)
        except OSError as error:
            log.write(json.dumps({**entry, 'error': str(error)}) + '\n')
            writer.write(b'HTTP/1.1 502 Bad Gateway\r\nContent-Length: 0\r\nConnection: close\r\n\r\n')
            await writer.drain()
            writer.close()
            return
        writer.write(b'HTTP/1.1 200 Connection established\r\n\r\n')
        sent, received = await asyncio.gather(copy(reader, up_writer), copy(up_reader, writer))
        summary = {**entry, 'seconds': round(time.time() - started, 1), 'sent': sent, 'received': received}
        log.write(json.dumps(summary) + '\n')

    server = await asyncio.start_unix_server(carry, args.socket)
    async with server:
        await server.serve_forever()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--host', action='append', required=True, help='a host that may be reached')
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--stand-in', type=int, help='self-test only: a port on this machine that plays every host')
    asyncio.run(serve(parser.parse_args()))


if __name__ == '__main__':
    main()
