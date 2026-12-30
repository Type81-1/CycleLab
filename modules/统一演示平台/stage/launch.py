from pathlib import Path
import subprocess,sys,os,urllib.request,json
def open_page():
 subprocess.Popen(['/mnt/c/Windows/explorer.exe','http://127.0.0.1:18762/'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
def check():
 try:
  with urllib.request.urlopen('http://127.0.0.1:18762/ping',timeout=1) as r:return json.load(r).get('app')=='cyclelab'
 except Exception:return False
if __name__=='__main__':
 if check():
  if '--test' not in sys.argv:open_page()
  print('CycleLab is already running.')
 else:
  from live import *
  server=ThreadingHTTPServer((local,port),API)
  print('CycleLab  |  http://127.0.0.1:18762/\nKeep this window open. Press Ctrl+C to stop.',flush=True)
  if '--test' not in sys.argv:open_page()
  try:server.serve_forever()
  except KeyboardInterrupt:pass
  finally:cancel();server.server_close()
