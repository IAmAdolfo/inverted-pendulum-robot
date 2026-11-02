"""Open the common dashboard in Hardware mode; never open serial or arm a motor."""
from pathlib import Path
import argparse
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pc-sim'))
from server import serve
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--no-browser',action='store_true');p.add_argument('--port',type=int,default=0);args=p.parse_args()
    serve(args.port,not args.no_browser,initial_mode='hardware')
