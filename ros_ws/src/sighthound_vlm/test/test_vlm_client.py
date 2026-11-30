"""Tests for the vision-language model client: the request, reading replies, a stub server."""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest
from sighthound_vlm.vlm_client import (
    PROMPT,
    SCHEMA,
    Answer,
    VlmError,
    accepts,
    ask,
    parse_answer,
    request_body,
)


def test_request_body_holds_the_image_then_the_question_decoded_greedily() -> None:
    body = request_body('qwen3.5-9b', b'\xff\xd8jpeg')
    assert body['model'] == 'qwen3.5-9b'
    assert (body['temperature'], body['max_tokens']) == (0, 60)
    image, question = body['messages'][0]['content']
    assert image['image_url']['url'].startswith('data:image/jpeg;base64,')
    assert question['text'] == PROMPT


def test_request_asks_for_json_matching_the_answers_schema() -> None:
    for provider in ('local', 'openai'):
        fmt = request_body('m', b'jpeg', provider=provider)['response_format']
        assert fmt['type'] == 'json_schema'
        assert fmt['json_schema']['strict'] is True
        assert fmt['json_schema']['schema'] == SCHEMA


def test_an_answer_counts_for_a_known_stance_at_the_minimum_confidence() -> None:
    assert accepts(Answer('lying', 0.8, ''), 0.8)
    assert not accepts(Answer('lying', 0.79, ''), 0.8)
    assert not accepts(Answer('', 0.0, 'no idea'), 0.0 + 1e-9)
    assert not accepts(Answer('sitting', 0.99, ''), 0.8)


def test_request_body_for_openai_takes_max_completion_tokens_and_no_temperature() -> None:
    body = request_body('gpt-vision', b'jpeg', provider='openai', max_tokens=1024)
    assert body['max_completion_tokens'] == 1024
    assert 'temperature' not in body and 'max_tokens' not in body
    with pytest.raises(ValueError):
        request_body('m', b'jpeg', provider='other')


@pytest.mark.parametrize(
    ('reply', 'stance', 'confidence'),
    [
        ('{"stance": "lying", "confidence": 0.95}', 'lying', 0.95),
        ('Sure! {"stance": "Standing", "confidence": 0.8} as asked.', 'standing', 0.8),
        ('```json\n{"stance": "leaning", "confidence": 1}\n```', 'leaning', 1.0),
        ('{"stance": "sitting", "confidence": 0.9}', '', 0.0),
        ('{"stance": "lying", "confidence": 1.5}', '', 0.0),
        ('{"stance": "lying", "confidence": NaN}', '', 0.0),
        ('{"stance": "lying", "confidence": "high"}', '', 0.0),
        ('no idea', '', 0.0),
        ('[1, 2]', '', 0.0),
    ],
)
def test_parse_answer_takes_only_a_known_stance_and_a_confidence_from_0_to_1(
    reply: str, stance: str, confidence: float
) -> None:
    answer = parse_answer(reply)
    assert (answer.stance, answer.confidence, answer.raw) == (stance, confidence, reply)


class _Stub(BaseHTTPRequestHandler):
    """Answers each chat completion with the server's set reply, after its set delay."""

    def do_POST(self) -> None:  # noqa: N802 (http.server's name)
        server = self.server
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        server.seen.append((self.path, self.headers.get('Authorization'), body))
        time.sleep(server.delay_s)
        status, text = server.reply
        payload = json.dumps({'choices': [{'message': {'content': text}}]}).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def log_message(self, *_args) -> None:
        pass


@pytest.fixture
def server():
    """A stub model server on a free local port, shut down after the test."""
    httpd = HTTPServer(('127.0.0.1', 0), _Stub)
    httpd.seen, httpd.delay_s = [], 0.0
    httpd.reply = (200, '{"stance": "lying", "confidence": 0.97}')
    thread = threading.Thread(target=httpd.serve_forever)
    thread.start()
    yield httpd
    httpd.shutdown()
    thread.join()
    httpd.server_close()


def url(httpd: HTTPServer) -> str:
    return f'http://127.0.0.1:{httpd.server_address[1]}/v1'


def test_ask_returns_the_models_answer_and_sends_the_key_only_when_given(server) -> None:
    assert ask(url(server), 'm', b'jpeg', timeout_s=5.0) == Answer(
        'lying', 0.97, '{"stance": "lying", "confidence": 0.97}'
    )
    ask(url(server), 'm', b'jpeg', timeout_s=5.0, api_key='secret')
    (path, no_key, _), (_, key, _) = server.seen
    assert path == '/v1/chat/completions'
    assert no_key is None
    assert key == 'Bearer secret'


def test_ask_raises_when_the_server_fails_or_is_slow(server) -> None:
    server.reply = (500, 'broken')
    with pytest.raises(VlmError):
        ask(url(server), 'm', b'jpeg', timeout_s=5.0)
    server.reply, server.delay_s = (200, '{}'), 1.0
    with pytest.raises(VlmError):
        ask(url(server), 'm', b'jpeg', timeout_s=0.2)


def test_ask_raises_when_nothing_listens() -> None:
    with pytest.raises(VlmError):
        ask('http://127.0.0.1:9/v1', 'm', b'jpeg', timeout_s=1.0)
