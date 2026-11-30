#!/usr/bin/env python3
"""Call one tool on a loopback HTTP MCP server (the baseline's platform 9020 or kit gateway 9021).

    python tools/kit_call.py 9021 lab__resolve '{"ref": "tcp"}'
    python tools/kit_call.py 9020 read_consultations '{}'
    python tools/kit_call.py 9021 --list
"""
import asyncio
import json
import sys


async def main(port: str, tool: str, args: dict) -> None:
    from mcp import ClientSession
    from mcp.client.streamable_http import streamablehttp_client

    async with streamablehttp_client(f"http://127.0.0.1:{port}/mcp") as (read, write, _):
        async with ClientSession(read, write) as client:
            await client.initialize()
            if tool == "--list":
                for t in (await client.list_tools()).tools:
                    print(t.name)
                return
            result = await client.call_tool(tool, args)
            for c in result.content:
                print(getattr(c, "text", c))


if __name__ == "__main__":
    asyncio.run(main(sys.argv[1], sys.argv[2], json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}))
