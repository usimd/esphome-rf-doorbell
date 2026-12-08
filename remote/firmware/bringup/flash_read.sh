#!/usr/bin/env bash
# build, flash, let it run, read the HEF log row
set -e
cd "$(dirname "$0")"; B=$PWD/build
DFP=$HOME/.mchp_packs/Microchip/PIC12-16F1xxx_DFP/1.8.254/xc8
IPE=/opt/microchip/mplabx/v6.20/mplab_platform/mplab_ipe
mkdir -p build
/opt/microchip/xc8/v3.10/bin/xc8-cc -mcpu=12LF1552 -mdfp=$DFP -O2 -mreserve=rom@0x7E0:0x7FF -o build/bringup.elf main.c >/dev/null
[ "${1:-}" = read ] || (cd $IPE && ./ipecmd.sh -TPPK5 -P12LF1552 -W3.3 -M -F$B/bringup.hex -OL | grep -E "Succeeded|Failed|rror")
sleep 1
(cd $IPE && ./ipecmd.sh -TPPK5 -P12LF1552 -W3.3 -GF$B/read.hex | grep -E "Read|Failed|rror")
python3 - build/read.hex <<'P'
import sys
mem={};base=0
for l in open(sys.argv[1]):
  l=l.strip();n=int(l[1:3],16);a=int(l[3:7],16);t=int(l[7:9],16);d=bytes.fromhex(l[9:9+2*n])
  if t==4: base=int.from_bytes(d,'big')<<16
  if t==0:
    for i in range(0,n,2): mem[(base+a+i)//2]=d[i]|d[i+1]<<8
k=['magic','seq','version','opmode','sync','boots','presses']
for r in (0x7E0,0x7F0): print(hex(r),' '.join(f"{n}={mem.get(r+i,0x3FFF):#04x}" for i,n in enumerate(k)))
P
