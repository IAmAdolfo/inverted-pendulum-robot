"""Exercise the shared HTTP dashboard against the real compiled controller."""
import http.client
import json
from pathlib import Path
import re
import subprocess
import sys
import unittest
from urllib.parse import urlsplit, urljoin

class DashboardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.process=subprocess.Popen([sys.executable,str(Path(__file__).parents[1]/'hardware-demo/launch.py'),'--no-browser'],stdout=subprocess.PIPE,text=True)
        line=cls.process.stdout.readline()
        cls.url=urlsplit(line.split(': ',1)[1].strip())
        cls.port=cls.url.port
    @classmethod
    def tearDownClass(cls):
        cls.process.terminate();cls.process.wait(timeout=10);cls.process.stdout.close()
    def request(self,path='/',data=None,headers=None):
        conn=http.client.HTTPConnection('127.0.0.1',self.port,timeout=90)
        conn.request('POST' if data is not None else 'GET',path,json.dumps(data) if data is not None else None,headers or {})
        response=conn.getresponse();body=response.read().decode();status=response.status;conn.close()
        return status,body
    def test_browser_script_dependency_graph(self):
        # Fetch scripts through the real launcher, rather than loading modules
        # directly from disk (which bypasses HTTP routing and MIME checks).
        status,page=self.request('/')
        self.assertEqual(status,200)
        pending=re.findall(r'<script\b[^>]*\bsrc="([^"]+)"',page)
        visited=set()
        while pending:
            path=urljoin('/',pending.pop())
            if path in visited:continue
            visited.add(path)
            conn=http.client.HTTPConnection('127.0.0.1',self.port,timeout=10)
            conn.request('GET',path)
            response=conn.getresponse();source=response.read().decode();conn.close()
            self.assertEqual(response.status,200,path)
            self.assertIn('javascript',response.getheader('Content-Type',''),path)
            for dependency in re.findall(r"(?:from\s*|import\s*)['\"](\./[^'\"]+)['\"]",source):
                pending.append(urljoin(path,dependency))
        self.assertIn('/app.js',visited)
        self.assertIn('/course_status.js',visited)

    def test_shared_page_and_protected_actions(self):
        status,page=self.request('/?mode=hardware');self.assertEqual(status,200)
        self.assertIn('sourceMode',page);self.assertIn('Simulation',page)
        self.assertEqual(self.request('/?mode=simulation')[1],page)
        token=re.search('name="sim-token" content="([^"]+)"',page)[1]
        for asset in ('app.js','model.js','simulation.js'):self.assertEqual(self.request('/'+asset)[0],200)
        self.assertEqual(self.request('/../../README.md')[0],404)
        self.assertEqual(self.request(headers={'Host':'evil.example'})[0],403)
        self.assertEqual(self.request('/action',{'action':'run'})[0],403)
        headers={'X-Sim-Token':token,'Content-Type':'application/json'}
        def action(data):
            status,body=self.request('/action',data,headers);self.assertEqual(status,200,body);return json.loads(body)
        s=action({'action':'reset','initial':1});self.assertFalse(s['running']);self.assertEqual(s['counts'],0)
        self.assertTrue(action({'action':'run'})['running'])
        s=action({'action':'force','force':1.25,'duration':.5});self.assertEqual(s['push'],1.25)
        self.assertEqual(self.request('/action',{'action':'force','force':float('nan')},headers)[0],400)
        self.assertEqual(action({'action':'force','force':0})['push'],0)
        s=action({'action':'pause'});self.assertFalse(s['running'])
        self.assertIn('acceleration',s);self.assertEqual(len(s['command']),9)
        self.assertEqual(len(s['currents']),2)

if __name__=='__main__':unittest.main()
