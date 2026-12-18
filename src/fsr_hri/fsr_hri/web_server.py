#!/usr/bin/env python3
"""
Lightweight offline-first HTTP server for FSR One HRI web views.

Serves static files from `fsr_hri/web/` and exposes `/api/config`
(menu.yaml + tables.yaml as JSON) so all views share one source of truth.
"""

from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import socket
import threading
import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node


def _get_local_ip():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('8.8.8.8', 80))
            return s.getsockname()[0]
    except OSError:
        return '127.0.0.1'


class FsrWebHandler(SimpleHTTPRequestHandler):

    def __init__(self, *args, directory=None, config_provider=None, **kwargs):
        self._config_provider = config_provider
        super().__init__(*args, directory=directory, **kwargs)

    def do_GET(self):
        if self.path.split('?')[0] == '/api/config':
            payload = json.dumps(self._config_provider()).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Content-Length', str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            return
        super().do_GET()

    def log_message(self, format, *args):
        # Suppress noisy per-asset HTTP logs in ROS console
        pass


class FsrWebServer(Node):

    def __init__(self):
        super().__init__('fsr_web_server')

        pkg_share = get_package_share_directory('fsr_hri')
        self.declare_parameter('port', 8080)
        self.declare_parameter('web_dir', os.path.join(pkg_share, 'web'))
        self.declare_parameter('menu_config', os.path.join(pkg_share, 'config', 'menu.yaml'))
        self.declare_parameter('tables_config', os.path.join(pkg_share, 'config', 'tables.yaml'))
        self.declare_parameter('rosbridge_port', 9090)

        self.port = int(self.get_parameter('port').value)
        self.web_dir = str(self.get_parameter('web_dir').value)
        self.menu_path = str(self.get_parameter('menu_config').value)
        self.tables_path = str(self.get_parameter('tables_config').value)
        self.rosbridge_port = int(self.get_parameter('rosbridge_port').value)

        handler = partial(
            FsrWebHandler,
            directory=self.web_dir,
            config_provider=self._load_config,
        )
        ThreadingHTTPServer.allow_reuse_address = True
        self._httpd = ThreadingHTTPServer(('0.0.0.0', self.port), handler)
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()

        ip = _get_local_ip()
        self.get_logger().info(f'Serving HRI web UI from {self.web_dir}')
        self.get_logger().info(f'  Robot Face   : http://{ip}:{self.port}/')
        self.get_logger().info(f'  Customer App : http://{ip}:{self.port}/order.html')
        self.get_logger().info(f'  Kitchen Board: http://{ip}:{self.port}/kitchen.html')

    def _load_config(self):
        menu = {}
        tables = {}
        try:
            with open(self.menu_path, 'r', encoding='utf-8') as f:
                menu = yaml.safe_load(f) or {}
        except Exception as exc:
            self.get_logger().warn(f'Failed to read menu config: {exc}')
        try:
            with open(self.tables_path, 'r', encoding='utf-8') as f:
                tables = yaml.safe_load(f) or {}
        except Exception as exc:
            self.get_logger().warn(f'Failed to read tables config: {exc}')
        return {
            'menu': menu,
            'tables': tables,
            'rosbridge_port': self.rosbridge_port,
        }

    def shutdown(self):
        self._httpd.shutdown()
        self._httpd.server_close()


def main(args=None):
    rclpy.init(args=args)
    node = FsrWebServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

