"""Which HTTP requests the robot panel answers: those a page it served itself could make."""

from __future__ import annotations

from collections.abc import Mapping

LOOPBACK = ('127.0.0.1', 'localhost', '[::1]')


def request_allowed(headers: Mapping[str, str], bind_host: str, port: int) -> bool:
    """Return whether a request may act on the robot.

    The Host header must name the address the panel is bound to (so a rebound DNS name is
    refused) and an Origin header, which browsers send on a cross-site POST, must be the panel's
    own page. A request without Origin (curl, the page's own GET) passes on the Host alone.

    Args:
        headers: The request's headers.
        bind_host: The address the panel listens on; 0.0.0.0 accepts any Host.
        port: The panel's port.
    """
    host = headers.get('Host', '')
    if bind_host != '0.0.0.0':
        names = LOOPBACK if bind_host in ('127.0.0.1', 'localhost') else (bind_host,)
        if host not in {f'{name}:{port}' for name in names}:
            return False
    origin = headers.get('Origin')
    return origin is None or origin == f'http://{host}'
