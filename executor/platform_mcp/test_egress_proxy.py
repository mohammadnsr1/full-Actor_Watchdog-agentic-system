"""The egress proxy tunnels only to allowed host:port pairs and logs every request."""
import asyncio
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import egress_proxy as E  # noqa: E402


def test_parse_connect():
    assert E.parse_connect(b"CONNECT API.anthropic.com:443 HTTP/1.1\r\nHost: x\r\n\r\n") == ("api.anthropic.com", 443)
    assert E.parse_connect(b"GET http://example.com/ HTTP/1.1\r\n\r\n") is None
    assert E.parse_connect(b"garbage") is None


def test_tunnels_allowed_and_refuses_the_rest(tmp_path):
    async def run():
        # an "upstream" echo server stands in for the allowed host
        async def echo(r, w):
            w.write(await r.read(5)); await w.drain(); w.close()
        up = await asyncio.start_server(echo, "127.0.0.1", 0)
        up_port = up.sockets[0].getsockname()[1]
        E.LOG = E.JsonlLog(tmp_path / "egress.jsonl")
        proxy = await asyncio.start_server(E.make_handler({f"127.0.0.1:{up_port}"}), "127.0.0.1", 0)
        p_port = proxy.sockets[0].getsockname()[1]

        r, w = await asyncio.open_connection("127.0.0.1", p_port)
        w.write(f"CONNECT 127.0.0.1:{up_port} HTTP/1.1\r\n\r\n".encode()); await w.drain()
        assert (await r.readuntil(b"\r\n\r\n")).startswith(b"HTTP/1.1 200")
        w.write(b"hello"); await w.drain()
        assert await r.read(5) == b"hello"
        w.close()

        r, w = await asyncio.open_connection("127.0.0.1", p_port)
        w.write(b"CONNECT example.com:443 HTTP/1.1\r\n\r\n"); await w.drain()
        assert (await r.read(100)).startswith(b"HTTP/1.1 403")
        w.close()
        await asyncio.sleep(0.2)
        proxy.close(); up.close()

    asyncio.run(run())
    events = [json.loads(l)["event"] for l in (tmp_path / "egress.jsonl").read_text().splitlines()]
    assert "refused" in events and "tunnel" in events
