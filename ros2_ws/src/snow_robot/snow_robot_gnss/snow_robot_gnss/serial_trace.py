"""Bounded, optional raw serial evidence. Capture errors never stop GNSS reception."""
import hashlib
import json
from pathlib import Path
import time

class SerialTrace:
    def __init__(self, directory='', max_bytes=8*1024*1024):
        if max_bytes<=0:raise ValueError('serial capture limit must be positive')
        self.directory=Path(directory).expanduser() if directory else None
        self.limit=int(max_bytes);self.error=None;self.raw=None;self.index=None;self.opened=False;self.closed=False
        self.written=0;self.dropped=0;self.chunks=0;self.started_ns=None;self.last_ns=None;self.flushed_ns=0;self.digest=hashlib.sha256()
    def record(self, data, received_ns):
        if not data or self.directory is None or self.error or self.closed:return
        try:
            if not self.opened:
                self.directory.mkdir(parents=True,exist_ok=True)
                self.raw=(self.directory/'raw.bin').open('xb')
                self.index=(self.directory/'chunks.jsonl').open('x',encoding='utf-8')
                self.opened=True;self.started_ns=int(received_ns)
            self.last_ns=int(received_ns);size=min(len(data),max(0,self.limit-self.written));self.dropped+=len(data)-size
            if size:
                part=data[:size];self.raw.write(part);self.digest.update(part)
                self.index.write(json.dumps(dict(received_ns=int(received_ns),offset=self.written,size=size),separators=(',',':'))+'\n')
                self.written+=size;self.chunks+=1
            if received_ns-self.flushed_ns>=1_000_000_000:
                self.raw.flush();self.index.flush();self.flushed_ns=received_ns
        except (OSError,ValueError) as error:
            self.error=str(error)
    def close(self, counters=None):
        if self.closed:return
        self.closed=True
        for stream in (self.raw,self.index):
            if stream:
                try:stream.close()
                except OSError as error:self.error=str(error)
        if self.opened:
            report=dict(bytes=self.written,dropped_bytes=self.dropped,chunks=self.chunks,max_bytes=self.limit,started_ns=self.started_ns,last_ns=self.last_ns,truncated=self.dropped>0,error=self.error,sha256=self.digest.hexdigest(),decoder_counters=counters or {})
            try:(self.directory/'summary.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
            except OSError as error:self.error=str(error)
