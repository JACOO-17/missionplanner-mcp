"""Progress of long tool calls. Tool bodies run in a worker thread; what they report here goes back to the
client as MCP progress notifications when the call asked for them (it carried a progress token)."""
import contextlib
import contextvars

_reporter = contextvars.ContextVar("missionplanner_mcp_progress", default=None)


def report(done, total=None, message=None):
    """Report how far the current tool call has got; a no-op outside a tool call or without a listener."""
    reporter = _reporter.get()
    if reporter is not None:
        reporter(float(done), None if total is None else float(total), message)


@contextlib.contextmanager
def reporting(callback):
    token = _reporter.set(callback)
    try:
        yield
    finally:
        _reporter.reset(token)
