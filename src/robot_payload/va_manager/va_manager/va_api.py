"""
The video analytics container's HTTP API. Everything about it is in this file.

The API below is our own stand-in's (goaway_mock/va_mock) until the other department's is known;
only this file changes then.

    GET /status  {"anomalies": [{"kind", "score", "at", "image": "/images/3.jpg"}]}: what is wrong
                 right now
"""

from dataclasses import dataclass
import http.client
import json
from typing import Optional
import urllib.parse
import urllib.request

MAX_BYTES = 20 * 1024 * 1024


@dataclass
class Detection:
    kind: str                   # 'intrusion' or 'fire', as in C2's workflows
    score: Optional[float]
    at: Optional[float]         # epoch seconds, by the VA's clock
    image_url: str              # '' without a picture


def _number(v):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


class VaApi:

    def __init__(self, url, timeout):
        self._url = url.rstrip('/')
        self._timeout = timeout

    def _get(self, url):
        try:
            with urllib.request.urlopen(url, timeout=self._timeout) as resp:  # noqa: S310
                return resp.read(MAX_BYTES)
        except http.client.HTTPException as exc:
            raise OSError(f'broken answer: {exc!r}') from exc

    def poll(self):
        """Ask what is wrong right now: [Detection]. OSError or ValueError: no usable answer."""
        data = json.loads(self._get(f'{self._url}/status'))
        if not isinstance(data, dict) or not isinstance(data.get('anomalies'), list):
            raise ValueError('no "anomalies" list in the answer')
        out = []
        for a in data['anomalies']:
            if not isinstance(a, dict) or not isinstance(a.get('kind'), str):
                continue
            image = a.get('image')
            out.append(Detection(
                a['kind'], _number(a.get('score')), _number(a.get('at')),
                urllib.parse.urljoin(self._url + '/', image)
                if isinstance(image, str) and image else ''))
        return out

    def fetch_image(self, url):
        """Get the picture's bytes; OSError or ValueError without one."""
        if not url.startswith(('http://', 'https://')):
            raise ValueError(f'not an HTTP address: {url}')
        data = self._get(url)
        if not data:
            raise ValueError('empty picture')
        return data
