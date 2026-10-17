"""Handshake with the SolidWorks MCP server over stdio and list its tools."""
import asyncio
import sys
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

ROOT = Path(__file__).resolve().parents[1]
SERVER = ROOT / "tools" / "vendor" / "Solidworks-MCP-Server" / "server.py"


async def main() -> int:
    params = StdioServerParameters(command=sys.executable, args=[str(SERVER)])
    async with stdio_client(params) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            tools = (await session.list_tools()).tools
            print(f"{len(tools)} tools")
            print(", ".join(sorted(t.name for t in tools)))
    return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
