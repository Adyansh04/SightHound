"""The panel refuses requests from other sites and from other host names."""

from __future__ import annotations

from request_guard import request_allowed


def test_a_request_from_the_panels_own_page_passes() -> None:
    headers = {'Host': '127.0.0.1:8091', 'Origin': 'http://127.0.0.1:8091'}
    assert request_allowed(headers, '127.0.0.1', 8091)


def test_a_post_from_another_site_is_refused() -> None:
    headers = {'Host': '127.0.0.1:8091', 'Origin': 'http://evil.example'}
    assert not request_allowed(headers, '127.0.0.1', 8091)


def test_a_host_name_the_panel_is_not_bound_to_is_refused() -> None:
    assert not request_allowed({'Host': 'evil.example:8091'}, '127.0.0.1', 8091)


def test_a_request_without_origin_passes_on_the_host_alone() -> None:
    assert request_allowed({'Host': '192.168.123.222:8091'}, '192.168.123.222', 8091)
