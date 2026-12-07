"""Tools run in a worker thread and stream progress to the client while they work."""
import time
import unittest
from unittest import mock

import anyio
from mcp.server.fastmcp import FastMCP
from mcp.shared.memory import create_connected_server_and_client_session

from missionplanner_mcp import progress, server


class ProgressTests(unittest.TestCase):
    def call(self, fn, arguments):
        app = FastMCP("progress-test")
        with mock.patch.object(server, "mcp", app):
            server.tool(fn)
        updates = []

        async def note(*update):
            updates.append(update)

        async def run():
            async with create_connected_server_and_client_session(app._mcp_server) as client:
                tools = (await client.list_tools()).tools
                result = await client.call_tool(fn.__name__, arguments,
                                                progress_callback=note)
                return tools, result

        tools, result = anyio.run(run)
        return tools, result, updates

    def test_progress_reaches_the_client(self):
        def slow_job(steps: int = 4) -> dict:
            """A job that reports as it goes."""
            for n in range(steps):
                progress.report(n, steps, f"step {n}")
                time.sleep(.6)
            return {"done": steps}

        tools, result, updates = self.call(slow_job, {"steps": 4})
        self.assertEqual(tools[0].description, "A job that reports as it goes.")
        self.assertNotIn("ctx", tools[0].inputSchema["properties"])
        self.assertFalse(result.isError)
        self.assertIn('"done": 4', result.content[0].text)
        self.assertGreaterEqual(len(updates), 2)
        self.assertEqual(updates[0][1], 4.0)
        self.assertTrue(all(u[2].startswith("step") for u in updates))

    def test_errors_and_quiet_tools(self):
        def failing() -> dict:
            """Fails."""
            raise ValueError("no link")

        _, result, updates = self.call(failing, {})
        self.assertTrue(result.isError)
        self.assertIn("no link", result.content[0].text)
        self.assertEqual(updates, [])

    def test_report_outside_a_tool_is_ignored(self):
        progress.report(1, 2, "nobody listening")


if __name__ == "__main__":
    unittest.main()
