from __future__ import annotations

import queue
import time
from typing import Any, Dict, Tuple

import requests
from PyQt5.QtCore import QThread, pyqtSignal


class CameraApiThread(QThread):
    config_received = pyqtSignal(dict)
    status_received = pyqtSignal(dict)
    action_finished = pyqtSignal(str, dict)
    request_error = pyqtSignal(str)

    def __init__(self, camera_ip: str) -> None:
        super().__init__()
        self.base_url = f"http://{camera_ip}"
        self._running = True
        self._commands: "queue.Queue[Tuple[str, Any]]" = queue.Queue()
        self._session = self._new_session()

    @staticmethod
    def _new_session() -> requests.Session:
        session = requests.Session()
        # Never send ESP32 AP traffic through a Windows/system HTTP proxy.
        session.trust_env = False
        # ESP32 WebServer is markedly more stable without stale keep-alive
        # sockets, especially while UDP JPEG fragments are being transmitted.
        session.headers.update({"Connection": "close", "Cache-Control": "no-cache"})
        return session

    def _reconnect(self) -> None:
        self._session.close()
        self._session = self._new_session()

    def stop(self) -> None:
        self._running = False
        self.wait(1800)
        self._session.close()

    def get_config(self) -> None:
        self._commands.put(("get", None))

    def put_config(self, config: Dict[str, Any], revision: int) -> None:
        payload = {key: int(value) if isinstance(value, bool) else value
                   for key, value in config.items()}
        payload["expected_revision"] = revision
        self._commands.put(("put", payload))

    def action(self, name: str) -> None:
        self._commands.put((name, None))

    @staticmethod
    def _decode(response: requests.Response) -> dict:
        data = response.json()
        if not response.ok or not data.get("ok"):
            raise RuntimeError(data.get("error", f"HTTP {response.status_code}"))
        return data

    def _request(self, method: str, path: str, timeout: float,
                 data: Dict[str, Any] | None = None, attempts: int = 1) -> dict:
        last_error: Exception | None = None
        for attempt in range(attempts):
            try:
                response = self._session.request(
                    method, self.base_url + path, data=data, timeout=timeout)
                try:
                    return self._decode(response)
                finally:
                    response.close()
            except Exception as exc:
                last_error = exc
                self._reconnect()
                if attempt + 1 < attempts:
                    time.sleep(0.05)
        raise RuntimeError(str(last_error))

    def _confirmed_put(self, payload: Dict[str, Any]) -> dict:
        try:
            # Do not blindly retry PUT: the first request may have been applied
            # even if its response was lost.
            return self._request("PUT", "/api/v1/config", 1.6, payload, 1)
        except Exception as original_error:
            actual = self._request("GET", "/api/v1/config", 1.2, attempts=2)
            device = actual.get("config", {})
            wanted = {key: value for key, value in payload.items()
                      if key != "expected_revision"}
            if all(int(device.get(key, -1)) == int(value)
                   for key, value in wanted.items()):
                return actual
            raise original_error

    def run(self) -> None:
        while self._running:
            try:
                command, payload = self._commands.get(timeout=0.10)
                if command == "get":
                    data = self._request(
                        "GET", "/api/v1/config", 1.2, attempts=2)
                    self.config_received.emit(data)
                elif command == "put":
                    data = self._confirmed_put(payload)
                    self.config_received.emit(data)
                    self.action_finished.emit("临时参数已由设备回读确认", data)
                elif command in ("save", "reload", "reset"):
                    data = self._request(
                        "POST", f"/api/v1/config/{command}", 1.5, attempts=2)
                    self.config_received.emit(data)
                    self.action_finished.emit(command, data)
            except queue.Empty:
                pass
            except Exception as exc:
                self.request_error.emit(str(exc))
