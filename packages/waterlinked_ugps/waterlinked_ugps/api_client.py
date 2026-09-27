"""HTTP client for the Water Linked Underwater GPS G2 API.

API reference:
  https://docs.waterlinked.com/underwater-gps/integration/api/
  https://demo.waterlinked.com/swagger/
"""

from __future__ import annotations

import threading
from typing import Any, Dict, Optional

import requests


class UgpsApiError(RuntimeError):
    """Raised when the UGPS HTTP API returns an error or is unreachable."""


class UgpsApiClient:
    """Thin wrapper around the UGPS G2 REST endpoints."""

    def __init__(
        self,
        base_url: str,
        timeout_s: float = 0.5,
        session: Optional[requests.Session] = None,
    ) -> None:
        self.base_url = base_url.rstrip('/')
        self.timeout_s = timeout_s
        self._session = session or requests.Session()
        self._lock = threading.Lock()

    def close(self) -> None:
        with self._lock:
            self._session.close()

    def _url(self, path: str) -> str:
        if not path.startswith('/'):
            path = '/' + path
        return f'{self.base_url}{path}'

    def get_json(self, path: str) -> Dict[str, Any]:
        try:
            with self._lock:
                response = self._session.get(self._url(path), timeout=self.timeout_s)
        except requests.RequestException as exc:
            raise UgpsApiError(f'GET {path} failed: {exc}') from exc

        if response.status_code != requests.codes.ok:
            raise UgpsApiError(
                f'GET {path} returned {response.status_code}: {response.text[:200]}'
            )

        try:
            return response.json()
        except ValueError as exc:
            raise UgpsApiError(f'GET {path} returned non-JSON body') from exc

    def put_json(self, path: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        try:
            with self._lock:
                response = self._session.put(
                    self._url(path),
                    json=payload,
                    timeout=self.timeout_s,
                )
        except requests.RequestException as exc:
            raise UgpsApiError(f'PUT {path} failed: {exc}') from exc

        if response.status_code != requests.codes.ok:
            raise UgpsApiError(
                f'PUT {path} returned {response.status_code}: {response.text[:200]}'
            )

        if not response.content:
            return {}

        try:
            return response.json()
        except ValueError:
            return {}

    def about(self) -> Dict[str, Any]:
        return self.get_json('/api/v1/about')

    def acoustic_filtered(self) -> Dict[str, Any]:
        """Kalman-filtered acoustic position (~4 Hz)."""
        return self.get_json('/api/v1/position/acoustic/filtered')

    def acoustic_raw(self) -> Dict[str, Any]:
        """Unfiltered acoustic position (deprecated by Water Linked; optional)."""
        return self.get_json('/api/v1/position/acoustic/raw')

    def global_position(self) -> Dict[str, Any]:
        """Global WGS84 position of the locator (~4 Hz)."""
        return self.get_json('/api/v1/position/global')

    def master_position(self) -> Dict[str, Any]:
        """Global WGS84 position of the topside master (~1 Hz)."""
        return self.get_json('/api/v1/position/master')

    def set_external_depth(self, depth_m: float, temp_c: float) -> Dict[str, Any]:
        """Push external depth/temp (required for Locator-A1)."""
        return self.put_json(
            '/api/v1/external/depth',
            {'depth': float(depth_m), 'temp': float(temp_c)},
        )
