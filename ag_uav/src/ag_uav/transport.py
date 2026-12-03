"""Exchange serialized ROS snapshots over HTTP on a direct TCP connection."""

from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from threading import Thread

from genpy import DeserializationError


STATE_PATH = "/ag/v1/state"
QR_PATH = "/ag/v1/qr"
TRANSFER_ERRORS = (OSError, HTTPException, DeserializationError)


def serve(address, routes, on_not_modified=None):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            provider = routes.get(self.path)
            if provider is None:
                self.send_error(404)
                return

            etag, message = provider()
            if etag and etag == self.headers.get("If-None-Match"):
                if on_not_modified is not None:
                    on_not_modified(self.path, etag)
                self.send_response(304)
                self.send_header("ETag", etag)
                self.end_headers()
                return

            buffer = BytesIO()
            message.serialize(buffer)
            payload = buffer.getbuffer()
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(len(payload)))
            if etag:
                self.send_header("ETag", etag)
            try:
                self.end_headers()
                self.wfile.write(payload)
            except OSError:
                # The peer can disconnect during an image transfer.
                pass

        def log_message(self, *_args):
            pass

    server = ThreadingHTTPServer(address, Handler)
    Thread(target=server.serve_forever, daemon=True).start()
    return server


def fetch(address, timeout, path, message_type, etag=None):
    connection = HTTPConnection(*address, timeout=timeout)
    try:
        headers = {"If-None-Match": etag} if etag else {}
        connection.request("GET", path, headers=headers)
        response = connection.getresponse()
        if response.status == 304 and etag:
            return etag, None
        if response.status != 200:
            raise HTTPException(f"{path}: HTTP {response.status}")
        return response.getheader("ETag"), message_type().deserialize(response.read())
    finally:
        connection.close()
