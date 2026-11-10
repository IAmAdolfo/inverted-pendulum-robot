"""Serve only the static speed demo on loopback; never connect to hardware."""
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from functools import partial
from pathlib import Path
import webbrowser
root=Path(__file__).resolve().parent
server=ThreadingHTTPServer(('127.0.0.1',0),partial(SimpleHTTPRequestHandler,directory=str(root/'web')))
url=f'http://127.0.0.1:{server.server_port}/speed.html'
(root/'build').mkdir(exist_ok=True)
(root/'build'/'speed-url.txt').write_text(url)
print(url,flush=True)
server.serve_forever()
