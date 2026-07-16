from __future__ import annotations

import socket
import time

from PyQt5.QtCore import QThread, pyqtSignal

from .protocol import FrameAssembler


class UdpImageReceiver(QThread):
    frame_ready = pyqtSignal(bytes, dict)
    statistics = pyqtSignal(dict)
    connection_error = pyqtSignal(str)

    def __init__(self, camera_ip: str, local_port: int = 8888,
                 subscribe_port: int = 8889) -> None:
        super().__init__()
        self.camera_ip = camera_ip
        self.local_port = local_port
        self.subscribe_port = subscribe_port
        self._running = True

    def stop(self) -> None:
        self._running = False
        self.wait(1200)

    def run(self) -> None:
        # Windows scheduling and Wi-Fi retransmission can occasionally spread a
        # QVGA frame beyond 100 ms. Two-frame eviction still prevents backlog,
        # while 200 ms substantially improves complete-frame probability.
        assembler = FrameAssembler(0.2)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        try:
            sock.bind(("0.0.0.0", self.local_port))
            sock.settimeout(0.05)
        except OSError as exc:
            self.connection_error.emit(f"UDP端口绑定失败：{exc}")
            sock.close()
            return
        last_subscribe = 0.0
        last_stats = time.monotonic()
        last_completed = 0
        while self._running:
            now = time.monotonic()
            if now - last_subscribe >= 1.0:
                try:
                    sock.sendto(f"SUB2,{self.local_port}\n".encode("ascii"),
                                (self.camera_ip, self.subscribe_port))
                except OSError:
                    pass
                last_subscribe = now
            try:
                packet, _ = sock.recvfrom(1600)
                completed = assembler.push(packet)
                if completed:
                    jpeg, meta = completed
                    self.frame_ready.emit(jpeg, {
                        "frame_id": meta.frame_id, "timestamp_ms": meta.timestamp_ms,
                        "view_mode": meta.view_mode, "width": meta.width,
                        "height": meta.height,
                        "valid": meta.valid, "path_state": meta.path_state,
                        "final_delta_mmps": meta.final_delta_mmps,
                        "assembly_ms": (time.monotonic() - meta.received_at) * 1000.0,
                    })
            except socket.timeout:
                pass
            except OSError as exc:
                if self._running:
                    self.connection_error.emit(f"UDP接收失败：{exc}")
                break
            if now - last_stats >= 1.0:
                elapsed = max(0.001, now - last_stats)
                frames = assembler.completed - last_completed
                self.statistics.emit({
                    "fps": frames / elapsed, "completed": assembler.completed,
                    "dropped": assembler.dropped, "crc_errors": assembler.crc_errors,
                    "packet_errors": assembler.packet_errors,
                })
                last_completed = assembler.completed
                last_stats = now
        sock.close()
