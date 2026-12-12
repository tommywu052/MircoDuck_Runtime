"""Run the four public console scenarios and save actual reports; no hardware access."""
import argparse
import json
from pathlib import Path
import time
import urllib.request

BASE='http://127.0.0.1:19561'
OUT=Path(__file__).resolve().parents[2]/'output/duck_navigation'


def request(path,body=None):
    req=urllib.request.Request(BASE+path,data=json.dumps(body).encode() if body is not None else None,
                               headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=5) as r:return json.load(r)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--scenarios',nargs='+',default=['center','offset','blocked','absent','hidden','moving','drift','sealed'])
    parser.add_argument('--output',default='recovery-validation.json')
    args=parser.parse_args()
    output_directory=Path(request('/api/info')['runs_directory'])
    result=[]
    for scenario in args.scenarios:
        # An operator or earlier validation can already own the single simulator.
        deadline=time.monotonic()+900
        while True:
            try:
                run=request('/api/start',{'scenario':scenario,'goal':'走到門口'})['run'];break
            except urllib.error.HTTPError as e:
                if e.code!=409 or time.monotonic()>deadline:raise
                time.sleep(3)
        print('START',scenario,run,flush=True)
        deadline=time.monotonic()+900
        while time.monotonic()<deadline:
            state=request('/api/state?run='+run)
            if not state['status'].get('running'):
                item={'run':run,'scenario':scenario,'report':state['report'],'status':state['status']}
                result.append(item)
                (output_directory/args.output).write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
                print('RESULT',scenario,state['report'] or state['status'],flush=True)
                break
            time.sleep(3)
        else:raise TimeoutError('Scenario exceeded 15 minutes')
    print('COMPLETE',flush=True)


if __name__=='__main__':main()
