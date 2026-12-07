"""Network peer shared by both simulated control boxes and their Base-facing services."""
import os
from http.server import BaseHTTPRequestHandler
from ipaddress import IPv4Address


def base_ip():
    return str(IPv4Address(os.environ.get("TIANJI_SIM_CONSOLE_IP", "127.0.0.1")))


class BaseRequestHandler(BaseHTTPRequestHandler):
    def parse_request(self):
        if not super().parse_request():
            return False
        peer = self.client_address[0]
        if peer == base_ip() or (peer == "127.0.0.1" and self.command == "GET" and self.path == "/v1/health"):
            return True
        self.close_connection = True
        self.send_error(403, "Only the configured tianji_base may access this device")
        return False
