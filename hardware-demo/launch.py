"""Serve only the demo UI on loopback. Web Serial stays in the browser.
No serial port is opened or motor enabled by this launcher.
"""
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from pathlib import Path
import argparse
import webbrowser
ROOT=Path(__file__).resolve().parent
class Handler(SimpleHTTPRequestHandler):
    def __init__(self,*args,**kwargs):super().__init__(*args,directory=str(ROOT/'web'),**kwargs)
    def log_message(self,*args):pass
    def do_GET(self):
        if self.headers.get('Host')!='127.0.0.1:'+str(self.server.server_port):
            self.send_error(403);return
        if self.path not in ('/','/index.html','/app.js','/model.js'):
            self.send_error(404);return
        super().do_GET()
    def end_headers(self):
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'")
        super().end_headers()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--no-browser',action='store_true');p.add_argument('--port',type=int,default=0);args=p.parse_args()
    with ThreadingHTTPServer(('127.0.0.1',args.port),Handler) as server:
        url=f'http://127.0.0.1:{server.server_port}/'
        (ROOT/'build').mkdir(exist_ok=True);(ROOT/'build/url.txt').write_text(url)
        print('Open in desktop Chrome or Edge: '+url,flush=True)
        print('Leave this window open. Ctrl+C stops the page server.',flush=True)
        if not args.no_browser:webbrowser.open(url)
        try:server.serve_forever()
        except KeyboardInterrupt:pass
