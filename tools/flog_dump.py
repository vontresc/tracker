#!/usr/bin/env python3
"""Decode a tracker/base LittleFS partition dump into TlmRec rows (CSV on stdout).
Layout per tracker-fw/lib/flog: <dir>/sNNNN 16 KB segments; slot = [u32 seq][42 B TlmRec][u16 crc16]."""
import struct, sys, csv
from littlefs import LittleFS

REC = struct.Struct('<IIHHiiihhhIhHBBbb')   # 42 bytes, matches flog::TlmRec
SLOT = 4 + REC.size + 2
SEG = 16 * 1024
HDR = 32

def crc16(d):  # CRC-16/CCITT-FALSE as in flog.cpp
    c = 0xFFFF
    for b in d:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c

def main(img, logdir):
    data = open(img, 'rb').read()
    fs = LittleFS(block_size=4096, block_count=len(data) // 4096, mount=False)
    fs.context.buffer = bytearray(data); fs.mount()
    segs = sorted(n for n in fs.listdir(logdir) if n.startswith('s') and n[1:].isdigit())
    blob = bytearray()
    for n in segs:
        idx = int(n[1:])
        with fs.open(f'{logdir}/{n}', 'rb') as f: b = f.read()
        need = (idx + 1) * SEG
        if len(blob) < idx * SEG: blob += b'\xff' * (idx * SEG - len(blob))
        blob[idx * SEG: idx * SEG + len(b)] = b
    rows, bad = [], 0
    for off in range(0, len(blob) - SLOT + 1, SLOT):
        s = blob[off:off + SLOT]
        seq = struct.unpack_from('<I', s)[0]
        if seq in (0, 0xFFFFFFFF): continue
        if crc16(s[:4 + REC.size]) != struct.unpack_from('<H', s, 4 + REC.size)[0]:
            # try crc over payload only
            if crc16(s[4:4 + REC.size]) != struct.unpack_from('<H', s, 4 + REC.size)[0]: bad += 1; continue
        rows.append((seq,) + REC.unpack_from(s, 4))
    rows.sort()
    w = csv.writer(sys.stdout)
    w.writerow(['seq','unix','uptime_ms','id','pkt','lat','lon','alt_m','vn','ve','vd','p_pa','temp_c','batt_v','sats','flags','rssi','snr'])
    for r in rows:
        seq,u,up,i,pk,la,lo,al,vn,ve,vd,p,t,bm,sa,fl,rs,sn = r
        w.writerow([seq,u,up,f'{i:04X}',pk,la/1e7,lo/1e7,al/100,vn/100,ve/100,vd/100,p,t/100,bm/1000,sa,fl,rs,sn/4])
    print(f'# {len(rows)} records, {bad} bad crc, segments {len(segs)}', file=sys.stderr)

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
