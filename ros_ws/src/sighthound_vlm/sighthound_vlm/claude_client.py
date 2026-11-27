"""A Claude model's answer about a ladder's stance, through the Anthropic API (the anthropic SDK).

Python because it is an API client (see the package README).
"""

from __future__ import annotations

import base64

import anthropic

from sighthound_vlm.vlm_client import PROMPT, STANCES, Answer, VlmError, parse_answer

#: The answer's shape, which structured outputs hold the reply to.
SCHEMA = {'type': 'object',
          'properties': {'stance': {'type': 'string', 'enum': list(STANCES)},
                         'confidence': {'type': 'number'}},
          'required': ['stance', 'confidence'],
          'additionalProperties': False}


def ask_claude(client: anthropic.Anthropic, model: str, jpeg: bytes, *,
               max_tokens: int = 1024) -> Answer:
    """Ask a Claude model the stance of the ladder in one crop.

    Args:
        client: The API client, with its key, timeout and retries.
        model: The model's id, such as claude-haiku-5-5.
        jpeg: The crop, JPEG-encoded.
        max_tokens: The longest reply, in tokens, thinking included.

    Returns:
        The model's answer.

    Raises:
        VlmError: When the API cannot be reached, refuses the key or the request, or declines.
    """
    image = base64.standard_b64encode(jpeg).decode('utf-8')
    try:
        response = client.messages.create(
            model=model, max_tokens=max_tokens,
            # A short look at one picture: low effort, and the reply held to the answer's shape.
            output_config={'effort': 'low',
                           'format': {'type': 'json_schema', 'schema': SCHEMA}},
            messages=[{'role': 'user', 'content': [
                {'type': 'image',
                 'source': {'type': 'base64', 'media_type': 'image/jpeg', 'data': image}},
                {'type': 'text', 'text': PROMPT}]}])
    except anthropic.AuthenticationError as err:
        raise VlmError('the Anthropic API refused the key') from err
    except anthropic.RateLimitError as err:
        raise VlmError('the Anthropic API is rate limiting') from err
    except anthropic.APIStatusError as err:
        raise VlmError(f'the Anthropic API answered {err.status_code}: {err.message}') from err
    except anthropic.APIConnectionError as err:
        raise VlmError(f'no answer from the Anthropic API: {err}') from err
    if response.stop_reason == 'refusal':
        raise VlmError('the model declined the request')
    text = next((block.text for block in response.content if block.type == 'text'), '')
    return parse_answer(text)
