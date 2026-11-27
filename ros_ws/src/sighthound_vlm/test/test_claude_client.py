"""Tests for the Claude client against a stub of the Anthropic Messages API (no network)."""

from __future__ import annotations

import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

anthropic = pytest.importorskip('anthropic')

from sighthound_vlm.claude_client import ask_claude  # noqa: E402
from sighthound_vlm.vlm_client import PROMPT, VlmError  # noqa: E402


class _Stub(BaseHTTPRequestHandler):
    """Answers each message with the server's set status, stop reason and text."""

    def do_POST(self) -> None:  # noqa: N802 (http.server's name)
        server = self.server
        server.seen.append(json.loads(self.rfile.read(int(self.headers['Content-Length']))))
        status, stop_reason, text = server.reply
        payload = json.dumps(
            {'id': 'msg_1', 'type': 'message', 'role': 'assistant', 'model': 'claude-haiku-5-5',
             'content': [{'type': 'text', 'text': text}], 'stop_reason': stop_reason,
             'stop_sequence': None, 'usage': {'input_tokens': 10, 'output_tokens': 5}}
            if status == 200 else
            {'type': 'error', 'error': {'type': 'api_error', 'message': 'broken'}}).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def log_message(self, *_args) -> None:
        pass


@pytest.fixture
def stub():
    """A stub Messages API on a free local port, and a client of it without retries."""
    httpd = HTTPServer(('127.0.0.1', 0), _Stub)
    httpd.seen = []
    httpd.reply = (200, 'end_turn', '{"stance": "lying", "confidence": 0.93}')
    thread = threading.Thread(target=httpd.serve_forever)
    thread.start()
    client = anthropic.Anthropic(api_key='test-key', max_retries=0, timeout=5.0,
                                 base_url=f'http://127.0.0.1:{httpd.server_address[1]}')
    yield httpd, client
    httpd.shutdown()
    thread.join()
    httpd.server_close()


def test_ask_claude_sends_the_image_and_question_and_reads_the_answer(stub) -> None:
    httpd, client = stub
    answer = ask_claude(client, 'claude-haiku-5-5', b'\xff\xd8jpeg')
    assert (answer.stance, answer.confidence) == ('lying', 0.93)
    (body,) = httpd.seen
    assert body['model'] == 'claude-haiku-5-5'
    image, question = body['messages'][0]['content']
    assert image['source']['media_type'] == 'image/jpeg'
    assert question['text'] == PROMPT
    assert body['output_config']['format']['type'] == 'json_schema'


def test_ask_claude_raises_on_a_refusal_or_a_failing_api(stub) -> None:
    httpd, client = stub
    httpd.reply = (200, 'refusal', '')
    with pytest.raises(VlmError, match='declined'):
        ask_claude(client, 'claude-haiku-5-5', b'jpeg')
    httpd.reply = (500, 'end_turn', '')
    with pytest.raises(VlmError, match='500'):
        ask_claude(client, 'claude-haiku-5-5', b'jpeg')
    httpd.reply = (401, 'end_turn', '')
    with pytest.raises(VlmError, match='key'):
        ask_claude(client, 'claude-haiku-5-5', b'jpeg')
