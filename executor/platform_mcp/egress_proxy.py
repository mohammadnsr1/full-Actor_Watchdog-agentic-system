#!/usr/bin/env python3
"""The executor agent's only way out of its container: an HTTPS CONNECT proxy with an allowlist.

    python3 executor/platform_mcp/egress_proxy.py --listen 172.30.57.1:9023 --allow api.anthropic.com:443 \
        --log records/authoring/<session>/egress.jsonl

Mohammad, 2026-12-04: the executor agent has no internet, as the labmate's container reaches
only the model API. The container's network forwards nothing past the host (the DOCKER-USER
rule runner/run_baseline.sh checks for); Claude Code reaches the model through this proxy
(HTTPS_PROXY), which opens a tunnel only to an allowed host:port and refuses everything else.
Every request, allowed or refused, is one line of the session's egress.jsonl.
"""
from __future__ import annotations

import argparse
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from runner.jsonl import JsonlLog  # noqa: E402

LOG: JsonlLog | None = None


def _log(event: str, **fields) -> None:
    if LOG is not None:
        LOG.write(event, **fields)


async def _pipe(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> int:
    n = 0
    try:
        while data := await reader.read(65536):
            n += len(data)
            writer.write(data)
            await writer.drain()
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        try:
            writer.close()
        except Exception:  # noqa: BLE001
            pass
    return n


def parse_connect(head: bytes) -> tuple[str, int] | None:
    """`CONNECT host:port HTTP/1.x` -> (host, port); anything else None."""
    try:
        line = head.split(b"\r\n", 1)[0].decode("ascii")
        method, target, _ = line.split(" ", 2)
        host, port = target.rsplit(":", 1)
        return (host.lower(), int(port)) if method == "CONNECT" else None
    except ValueError:
        return None


def make_handler(allow: set[str]):
    async def handle(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        peer = writer.get_extra_info("peername")
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 10.0)
        except Exception:  # noqa: BLE001
            writer.close()
            return
        target = parse_connect(head)
        if target is None or f"{target[0]}:{target[1]}" not in allow:
            first = head.split(b"\r\n", 1)[0].decode("latin-1")[:200]
            _log("refused", peer=str(peer), request=first)
            writer.write(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
            await writer.drain()
            writer.close()
            return
        try:
            up_r, up_w = await asyncio.wait_for(asyncio.open_connection(*target), 15.0)
        except Exception as exc:  # noqa: BLE001
            _log("upstream_failed", peer=str(peer), target=f"{target[0]}:{target[1]}", error=str(exc))
            writer.write(b"HTTP/1.1 502 Bad Gateway\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
            await writer.drain()
            writer.close()
            return
        writer.write(b"HTTP/1.1 200 Connection Established\r\n\r\n")
        await writer.drain()
        up, down = await asyncio.gather(_pipe(reader, up_w), _pipe(up_r, writer))
        _log("tunnel", peer=str(peer), target=f"{target[0]}:{target[1]}", bytes_up=up, bytes_down=down)

    return handle


async def serve(host: str, port: int, allow: set[str]) -> None:
    server = await asyncio.start_server(make_handler(allow), host, port)
    _log("listening", listen=f"{host}:{port}", allow=sorted(allow))
    async with server:
        await server.serve_forever()


def main() -> int:
    global LOG
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--listen", required=True, help="host:port (the container network's gateway)")
    ap.add_argument("--allow", nargs="+", required=True, help="host:port pairs a tunnel may open to")
    ap.add_argument("--log", required=True, help="JSONL file of every request")
    args = ap.parse_args()
    LOG = JsonlLog(args.log)
    host, port = args.listen.rsplit(":", 1)
    try:
        asyncio.run(serve(host, int(port), {a.lower() for a in args.allow}))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
