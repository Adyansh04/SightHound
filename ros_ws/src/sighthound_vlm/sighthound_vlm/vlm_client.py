"""A vision-language model's answer about a ladder's stance, from an OpenAI-compatible server:
the local model server (llama.cpp) or OpenAI's API.

Python because it is an HTTP client of a model server (see the package README).
"""

from __future__ import annotations

import base64
import json
import math
import urllib.error
import urllib.request
from dataclasses import dataclass

#: The question Phase 0 measured (16 Nov 2026: Qwen3.5-9B on plain crops with a 25 % margin got
#: 191 of 192 fallen-or-upright right and called no upright ladder lying).
PROMPT = (
    'Is the main ladder in this picture standing on its feet (open or folded), leaning '
    'against something, or lying on the ground (fallen or laid flat)? Answer with JSON '
    'only: {"stance": "standing" | "leaning" | "lying", "confidence": a number from 0 to 1}.'
)
#: The stances the model may answer.
STANCES = ('standing', 'leaning', 'lying')
#: The reply's shape, which the request asks the server to hold the model to.
SCHEMA = {
    'type': 'object',
    'properties': {
        'stance': {'type': 'string', 'enum': list(STANCES)},
        'confidence': {'type': 'number'},
    },
    'required': ['stance', 'confidence'],
    'additionalProperties': False,
}
#: Servers that speak OpenAI's chat completions: the local llama.cpp server, and OpenAI itself,
#: whose newer models take max_completion_tokens and only their default temperature.
PROVIDERS = ('local', 'openai')


class VlmError(RuntimeError):
    """The model server could not be reached or gave no reply in the expected shape."""


@dataclass(frozen=True, slots=True)
class Answer:
    """What the model said about one crop.

    Args:
        stance: 'standing', 'leaning' or 'lying'; empty when the reply held none of them.
        confidence: The model's own confidence, 0 to 1; 0 when the reply was not understood.
        raw: The reply's text as it came.
    """

    stance: str
    confidence: float
    raw: str


def request_body(model: str, jpeg: bytes, *, provider: str = 'local', max_tokens: int = 60) -> dict:
    """Return the chat completion request for one crop.

    Args:
        model: The model's name on the server.
        jpeg: The crop, JPEG-encoded.
        provider: 'local' (decoded greedily, as Phase 0 measured) or 'openai' (its newer models
            reject max_tokens and a temperature other than their default).
        max_tokens: The longest reply, in tokens; reasoning models count their reasoning too.

    Returns:
        The request's JSON body: the image, then the question, and the reply's JSON schema.

    Raises:
        ValueError: For a provider other than those of PROVIDERS.
    """
    if provider not in PROVIDERS:
        raise ValueError(f'provider must be one of {PROVIDERS}, not {provider!r}')
    image = base64.b64encode(jpeg).decode()
    body = {
        'model': model,
        'messages': [
            {
                'role': 'user',
                'content': [
                    {'type': 'image_url', 'image_url': {'url': f'data:image/jpeg;base64,{image}'}},
                    {'type': 'text', 'text': PROMPT},
                ],
            }
        ],
        'response_format': {
            'type': 'json_schema',
            'json_schema': {'name': 'ladder_stance', 'strict': True, 'schema': SCHEMA},
        },
    }
    if provider == 'openai':
        body['max_completion_tokens'] = max_tokens
    else:
        body.update(temperature=0, max_tokens=max_tokens)
    return body


def accepts(answer: Answer, min_confidence: float) -> bool:
    """Return whether an answer counts: a known stance at `min_confidence` or more."""
    return answer.stance in STANCES and answer.confidence >= min_confidence


def parse_answer(text: str) -> Answer:
    """Return the stance and confidence in a reply, with any text round its JSON ignored.

    Args:
        text: The reply.

    Returns:
        The answer; with an empty stance when the reply holds no known stance and a confidence
        from 0 to 1.
    """
    try:
        data = json.loads(text[text.index('{') : text.rindex('}') + 1])
        stance = str(data.get('stance', '')).strip().lower()
        confidence = float(data.get('confidence', 0.0))
    except (ValueError, TypeError, AttributeError):
        return Answer('', 0.0, text)
    if stance not in STANCES or not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
        return Answer('', 0.0, text)
    return Answer(stance, confidence, text)


def ask(
    base_url: str,
    model: str,
    jpeg: bytes,
    *,
    timeout_s: float,
    api_key: str | None = None,
    provider: str = 'local',
    max_tokens: int = 60,
) -> Answer:
    """Ask the model the stance of the ladder in one crop.

    Args:
        base_url: The server's OpenAI-compatible root, such as http://127.0.0.1:18081/v1 or
            https://api.openai.com/v1.
        model: The model's name on the server.
        jpeg: The crop, JPEG-encoded.
        timeout_s: How long to wait for the reply, in seconds.
        api_key: The server's key, when it needs one.
        provider: 'local' or 'openai' (see request_body).
        max_tokens: The longest reply, in tokens.

    Returns:
        The model's answer.

    Raises:
        VlmError: When the server cannot be reached, times out or replies in another shape.
    """
    headers = {'Content-Type': 'application/json'}
    if api_key:
        headers['Authorization'] = f'Bearer {api_key}'
    body = request_body(model, jpeg, provider=provider, max_tokens=max_tokens)
    request = urllib.request.Request(
        f'{base_url.rstrip("/")}/chat/completions', json.dumps(body).encode(), headers
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout_s) as reply:  # noqa: S310
            text = json.loads(reply.read())['choices'][0]['message']['content']
    except (OSError, ValueError, KeyError, IndexError, TypeError) as err:
        raise VlmError(f'no answer from {base_url}: {err}') from err
    return parse_answer(text if isinstance(text, str) else '')
