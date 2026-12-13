import argparse, pathlib, serial, time

def fnv(data):
    h=2166136261
    for b in data: h=((h^b)*16777619)&0xffffffff
    return h
p=argparse.ArgumentParser();p.add_argument('port');p.add_argument('action',choices=['list','backup','clean','restore']);p.add_argument('--folder',default='core2_backup');p.add_argument('--file');a=p.parse_args()
folder=pathlib.Path(a.folder);folder.mkdir(parents=True,exist_ok=True)
with serial.Serial(a.port,115200,timeout=10) as s:
    time.sleep(2);s.reset_input_buffer()
    def send(x): s.write((x+'\n').encode())
    def read():
        while True:
            b=s.readline()
            if not b: raise RuntimeError('Serial timeout')
            t=b.decode('ascii',errors='replace').strip()
            if t: return t
    def expect(x):
        t=read()
        if t!=x: raise RuntimeError(t)
    def listing():
        send('LIST'); files={}
        while True:
            t=read()
            if t=='END': return files
            if not t.startswith('FILE '): raise RuntimeError(t)
            name,n=t[5:].rsplit(' ',1);files[name]=int(n)
    def get(name):
        send('GET '+name);t=read()
        if not t.startswith('BEGIN '): raise RuntimeError(t)
        n=int(t.split()[1]);data=bytearray()
        while True:
            t=read()
            if t.startswith('END '):
                if len(data)!=n or fnv(data)!=int(t.split()[1],16): raise RuntimeError('Integrity check failed: '+name)
                return bytes(data)
            data.extend(bytes.fromhex(t))
    def local(name):
        if not name.startswith('/') or '/' in name[1:] or '\\' in name or name[1:] in ('','.','..'): raise RuntimeError('Unsafe name')
        return folder/name[1:]
    if a.action=='list':
        send('INFO');print(read());print(listing())
    elif a.action=='backup':
        for name in listing():
            data=get(name);f=local(name)
            if f.exists() and f.read_bytes()!=data: raise RuntimeError('Different existing backup: '+str(f))
            f.write_bytes(data)
            if f.read_bytes()!=data: raise RuntimeError('PC verification failed')
            print('Verified:',f,len(data))
    elif a.action=='clean':
        files=listing(); candidates=[]
        for name in files:
            if name.endswith('.csv') and (not a.file or name==a.file):
                f=local(name)
                if f.is_file() and f.read_bytes()==get(name): candidates.append(name)
        print('Verified CSVs eligible for deletion:',*candidates,sep='\n')
        if candidates and input('Type DELETE to remove these CSVs: ')=='DELETE':
            for name in candidates:
                send('DELETE '+name);expect('CONFIRM '+name);send('CONFIRM '+name);expect('OK');print('Deleted',name)
        send('INFO');print(read())
    else:
        if not a.file or not a.file.endswith('.bin'): raise RuntimeError('Specify --file /name.bin')
        data=local(a.file).read_bytes()
        if a.file in listing(): raise RuntimeError('Existing file protected')
        send(f'RESTORE {a.file} {len(data)} {fnv(data):08x}');expect('OK')
        for i in range(0,len(data),128): send('DATA '+data[i:i+128].hex());expect('OK')
        send('FINISH');expect('OK')
        if get(a.file)!=data: raise RuntimeError('Restore verification failed')
        print('Restored and verified',a.file)
