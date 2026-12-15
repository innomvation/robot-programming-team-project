# 노트북 BT 보기: LIMO XML 트리 + 로그(BT·Nav2·팔) 실시간. LIMO 는 읽기만 (ssh tail)
import glob,os,sys,re,json,subprocess,threading,queue,http.server,socketserver,xml.etree.ElementTree as ET
D=os.path.dirname(os.path.abspath(__file__)); trees={}
LIMO=os.environ.get('LIMO_SSH','limo')   # LIMO ssh 이름 (~/.ssh/config Host). 예: LIMO_SSH=wego@100.74.196.60
XML=os.environ.get('BT_XML_DIR',D+'/xml')
if not glob.glob(XML+'/*.xml'):       # 처음 한 번 LIMO 에서 BT XML 을 받아 옴 (읽기만)
    os.makedirs(XML,exist_ok=True)
    subprocess.run(['scp','-q',LIMO+':ts_demo/bt/ts_task_manager/scenarios/table_setting/*.xml',XML+'/'])
for f in glob.glob(XML+'/*.xml'):
    try:
        for bt in ET.parse(f).getroot().iter('BehaviorTree'): trees[bt.get('ID')]=bt
    except Exception: pass
def node(e,depth=0,seen=()):
    tag=e.tag; a=dict(e.attrib)
    if tag=='SubTree' and a.get('ID') in trees and a['ID'] not in seen and depth<12:
        return {'tag':'SubTree','name':a['ID'],'kids':[node(k,depth+1,seen+(a['ID'],)) for k in trees[a['ID']]]}
    name=a.get('label') or (f"{tag}[{a.get('target')}{':'+a['toward'] if a.get('toward') else ''}]" if a.get('target') else tag)
    return {'tag':tag,'name':name,'attrs':a,'kids':[node(k,depth+1,seen) for k in e]}
TREE={'tag':'root','name':'table_setting','kids':[node(k) for k in trees.get('table_setting',[])]}
exec(open(D+'/status_part.py').read(),globals()); import collections; HIST=collections.deque(maxlen=400); subs=[]; LOGS={'bt':'/tmp/ts_bt.log','nav2':'/tmp/ts_nav2.log','arm':'/tmp/ts_arm_bridge.log'}
def tail(k,p):
    while True:
        pr=subprocess.Popen(['ssh','-o','ServerAliveInterval=5',LIMO,f'docker exec ts_apps tail -n 60 -F {p}'],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True)
        for line in pr.stdout:
            if k=='nav2' and 'Control loop missed' in line: continue
            msg=json.dumps({'k':k,'l':line.rstrip()[:400]})
            HIST.append(msg)
            for q in list(subs): q.put(msg)
for k,p in LOGS.items(): threading.Thread(target=tail,args=(k,p),daemon=True).start()
class H(http.server.SimpleHTTPRequestHandler):
    def __init__(s,*a,**k): super().__init__(*a,directory=D,**k)
    def log_message(s,*a): pass
    def do_GET(s):
        if s.path=='/status': b=json.dumps(STATUS).encode(); s.send_response(200); s.send_header('Content-Type','application/json'); s.end_headers(); s.wfile.write(b); return
        if s.path=='/tree': b=json.dumps(TREE).encode(); s.send_response(200); s.send_header('Content-Type','application/json'); s.end_headers(); s.wfile.write(b); return
        if s.path=='/events':
            q=queue.Queue(); [q.put(m) for m in list(HIST)]; subs.append(q); s.send_response(200); s.send_header('Content-Type','text/event-stream'); s.end_headers()
            try:
                while True: s.wfile.write(f"data: {q.get()}\n\n".encode()); s.wfile.flush()
            except Exception: subs.remove(q); return
        return super().do_GET()
class S(socketserver.ThreadingMixIn,http.server.HTTPServer): daemon_threads=True
PORT=int(os.environ.get('PORT','8766')); print(f'브라우저로 http://127.0.0.1:{PORT}/ 열기 (LIMO={LIMO})',flush=True); S(('127.0.0.1',PORT),H).serve_forever()
