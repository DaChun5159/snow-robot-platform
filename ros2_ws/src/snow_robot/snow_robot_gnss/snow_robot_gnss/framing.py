"""Frame observed RTCM3 and ASCII on one byte stream; never decode binary payload.

RTCM3: 0xD3, 6 reserved zero bits, 10-bit payload length, CRC-24Q.
The length/CRC framing is independently consistent with RTKLIB src/rtcm.c.
Binary frames stay opaque even if their payload contains ASCII-looking sentences.
"""
from collections import Counter
import re


def crc24q(data):
    crc=0
    for byte in data:
        crc^=byte<<16
        for unused in range(8):
            crc<<=1
            if crc&0x1000000:crc^=0x1864cfb
    return crc&0xffffff


class MixedFramer:
    def __init__(self,max_pending=65536):
        self.buffer=bytearray();self.offset=0;self.max_pending=max_pending
        self.rtcm_frames=0;self.rtcm_bytes=0;self.rtcm_types=Counter();self.rtcm_crc_failures=0

    def feed(self,data):
        self.buffer.extend(data);frames=[]
        def emit(kind,size,reason=None):
            raw=bytes(self.buffer[:size]);frames.append(dict(kind=kind,offset=self.offset,raw=raw,reason=reason))
            del self.buffer[:size];self.offset+=size
        def skip(size):
            del self.buffer[:size];self.offset+=size
        while self.buffer:
            if self.buffer[0] in (10,13):skip(1);continue
            if self.buffer[0]==0xd3:
                if len(self.buffer)<3:break
                if self.buffer[1]&0xfc:
                    emit('error',1,'rtcm_header');continue
                size=6+((self.buffer[1]&3)<<8)+self.buffer[2]
                if len(self.buffer)<size:break
                if crc24q(self.buffer[:size-3])==int.from_bytes(self.buffer[size-3:size],'big'):
                    frame=bytes(self.buffer[:size]);self.rtcm_frames+=1;self.rtcm_bytes+=size
                    if size>=8:self.rtcm_types[int.from_bytes(frame[3:5],'big')>>4]+=1
                    emit('rtcm3',size);continue
                self.rtcm_crc_failures+=1;emit('error',size,'rtcm_crc');continue
            starts=[i for token in (b'$',b'#',b'\xd3') if (i:=self.buffer.find(token,1))>=0]
            newline=self.buffer.find(b'\n')
            if self.buffer[0] in (ord('$'),ord('#')):
                command=self.buffer.startswith(b'$command,')
                digits=8 if self.buffer[0]==ord('#') else 2
                # A checksummed sentence must terminate before another frame,
                # CR/LF, or binary preamble. Extra checksum digits are rejected.
                trailer=None if command else re.search(rb'\*[0-9a-fA-F]{'+str(digits).encode()+rb'}(?=[\r\n$#\xd3])',self.buffer)
                boundary=min(starts+[newline] if newline>=0 else starts,default=len(self.buffer))
                if trailer is not None and trailer.end()<=boundary:
                    raw=self.buffer[:trailer.end()]
                    if all(32<=b<=126 for b in raw):emit('ascii',trailer.end());continue
                if starts and (newline<0 or min(starts)<newline):
                    emit('error',min(starts),'interrupted_ascii');continue
                if newline>=0:
                    size=newline+1;emit('ascii',size);continue
            else:
                candidates=starts+([newline+1] if newline>=0 else [])
                if candidates:emit('error',min(candidates),'unexpected_bytes');continue
            if len(self.buffer)>self.max_pending:
                emit('error',len(self.buffer),'overlong_partial');continue
            break
        return frames

    def summary(self):
        return dict(valid_frames=self.rtcm_frames,bytes=self.rtcm_bytes,
                    message_types=dict(self.rtcm_types),crc_failures=self.rtcm_crc_failures)
