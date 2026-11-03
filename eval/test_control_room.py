"""New independent image channels retain strict source-stamp freshness."""
import sys,time,json,threading,urllib.request,urllib.error
from pathlib import Path
from http.server import ThreadingHTTPServer
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'dashboard'))
from telemetry import SharedState
from dashboard_server import make_handler

def test_pca_raw_channels_are_independent_and_stale_on_no_new_frames():
 s=SharedState({});assert 'pca' in s.images and 'raw' in s.images
 now=time.monotonic();assert s.touch('pca',1,now=now);assert s.touch('raw',5,now=now)
 assert not s.touch('pca',1,now=now+1)
 assert s.health(now+2.1)['pca']['state']=='stale'
 assert s.touch('raw',6,now=now+2)
 assert s.health(now+2.1)['raw']['state']=='ok'

def test_image_endpoints_do_not_serve_stale_pca_or_raw():
 s=SharedState({});server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(s,None));threading.Thread(target=server.serve_forever,daemon=True).start()
 try:
  for channel in ['pca','raw']:
   s.images[channel]=b'test-image';s.touch(channel,1)
   url=f'http://127.0.0.1:{server.server_port}/api/{channel}.jpg'
   assert urllib.request.urlopen(url).read()==b'test-image'
   s.samples[channel]['received']-=3
   try:urllib.request.urlopen(url)
   except urllib.error.HTTPError as e:assert e.code==503
   else:assert False,'stale image served'
 finally:server.shutdown();server.server_close()
