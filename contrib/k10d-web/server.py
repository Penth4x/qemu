#!/usr/bin/env python3
"""Serve the K10D browser page: python3 server.py [port] [rom.bin]

Sends the COOP/COEP headers that SharedArrayBuffer (wasm threads) needs, serves the emulator from
../../build-wasm, and, if a ROM image is given, serves it as fw.bin (otherwise the page asks for one).
Binds 127.0.0.1 only."""
import http.server, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "..", "..", "build-wasm")
PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8090
ROM = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else None

class H(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=HERE, **k)

    def translate_path(self, path):
        name = path.split("?", 1)[0].lstrip("/")
        if name in ("qemu-system-frn.js", "qemu-system-frn.wasm"):
            return os.path.join(BUILD, name)
        if name == "fw.bin":
            return ROM or os.path.join(HERE, "no-rom")
        return super().translate_path(path)

    def end_headers(self):
        self.send_header("Cross-Origin-Opener-Policy", "same-origin")
        self.send_header("Cross-Origin-Embedder-Policy", "require-corp")
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

H.extensions_map[".wasm"] = "application/wasm"
H.extensions_map[".js"] = H.extensions_map[".mjs"] = "text/javascript"
http.server.ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
