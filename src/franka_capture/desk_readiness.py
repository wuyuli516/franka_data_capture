"""Read-only Desk preflight for the operator's standalone local UI."""

from __future__ import annotations

import hashlib
import hmac
import http.client
import ipaddress
import json
import re
import socket
import ssl
import time
from pathlib import Path
from threading import Lock


class DeskStatusError(RuntimeError):
    """No verified readiness state could be read from Desk."""


class _DeskConnection(http.client.HTTPSConnection):
    def __init__(self, address: str, fingerprint: str) -> None:
        # The robot's leaf certificate may be expired. Verify the locally pinned
        # certificate before sending any request instead of trusting arbitrary TLS peers.
        self._desk_context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        self._desk_context.check_hostname = False
        self._desk_context.verify_mode = ssl.CERT_NONE
        super().__init__("robot.franka.de", timeout=1, context=self._desk_context)
        self.address = address
        self.fingerprint = fingerprint

    def connect(self) -> None:
        raw = socket.create_connection((self.address, self.port), self.timeout)
        try:
            encrypted = self._desk_context.wrap_socket(raw, server_hostname=self.host)
        except OSError:
            raw.close()
            raise
        actual = hashlib.sha256(encrypted.getpeercert(binary_form=True)).hexdigest()
        if not hmac.compare_digest(actual, self.fingerprint):
            encrypted.close()
            raise DeskStatusError("Desk 证书指纹不匹配")
        self.sock = encrypted


class DeskReadiness:
    def __init__(self, config: Path) -> None:
        self._error = ""
        self._address = self._fingerprint = ""
        self._lock = Lock()
        self._latest: dict | None = None
        self._expires = 0.0
        try:
            values = json.loads(config.read_text())
            self._address = str(ipaddress.IPv4Address(values["address"]))
            self._fingerprint = values["certificate_sha256"].lower().replace(":", "")
            if not re.fullmatch(r"[0-9a-f]{64}", self._fingerprint):
                raise ValueError("invalid fingerprint")
        except FileNotFoundError:
            self._error = "缺少本机 Desk 状态配置 config/desk-status.json"
        except (OSError, ValueError, AttributeError, KeyError, TypeError):
            self._error = "本机 Desk 状态配置无效"

    def _get(self, path: str) -> object:
        conn = _DeskConnection(self._address, self._fingerprint)
        try:
            conn.request("GET", path, headers={"Accept": "application/json"})
            response = conn.getresponse()
            if response.status in (401, 403):
                raise DeskStatusError("Desk 要求登录")
            if response.status != 200:
                raise DeskStatusError(f"Desk 返回 HTTP {response.status}")
            if response.headers.get_content_type() != "application/json":
                raise DeskStatusError("Desk 状态接口没有返回 JSON")
            body = response.read(4097)
            if len(body) > 4096:
                raise DeskStatusError("Desk 状态响应过大")
            return json.loads(body)
        except (OSError, ValueError, http.client.HTTPException) as exc:
            raise DeskStatusError("Desk 只读接口连接失败或返回格式无效") from exc
        finally:
            conn.close()

    def _read(self) -> dict:
        result = {"fci": "unknown", "brakes": "unknown", "locked_joints": [], "ready": False}
        errors = []
        if self._error:
            return {**result, "issues": [self._error]}
        try:
            fci = self._get("/api/fci")
            if not isinstance(fci, dict) or fci.get("status") not in ("Active", "Inactive"):
                raise DeskStatusError("Desk 返回了未知 FCI 状态")
            result["fci"] = fci["status"].lower()
            if result["fci"] == "inactive":
                errors.append("FCI 未开启")
        except DeskStatusError as exc:
            errors.append(f"无法确认 FCI 状态（{exc}）")

        try:
            raw = self._get("/api/arm/joints")
            if (
                not isinstance(raw, list)
                or len(raw) != 7
                or any(
                    not isinstance(joint, dict)
                    or type(joint.get("joint")) is not int
                    or joint.get("brakeStatus") not in ("Locked", "Unlocked")
                    for joint in raw
                )
            ):
                raise DeskStatusError("Desk 未返回完整的关节锁状态")
            joints = {joint["joint"]: joint["brakeStatus"] for joint in raw}
            if set(joints) != set(range(1, 8)):
                raise DeskStatusError("Desk 未返回 J1–J7 全部关节")
            locked = [joint for joint in range(1, 8) if joints[joint] == "Locked"]
            result["locked_joints"] = locked
            result["brakes"] = "locked" if locked else "unlocked"
            if locked:
                names = "、".join(f"J{joint}" for joint in locked)
                errors.append(f"关节已锁定（{names}）")
        except DeskStatusError as exc:
            errors.append(f"无法确认关节锁状态（{exc}）")
        return {
            **result,
            "ready": result["fci"] == "active" and result["brakes"] == "unlocked",
            "issues": errors,
        }

    def status(self, *, fresh: bool = False) -> dict:
        """Refresh before starting motion; briefly cache ordinary UI polling."""
        with self._lock:
            if fresh or self._latest is None or time.monotonic() >= self._expires:
                self._latest = self._read()
                self._expires = time.monotonic() + 0.5
            return self._latest
