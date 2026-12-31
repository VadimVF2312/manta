import struct, sys
sys.path.insert(0, r"tests")
import disasm_mips as dm
d=open(r"tests\research\sles_514_66.elf",'rb').read()
e_phoff=struct.unpack_from('<I',d,0x1c)[0]; e_phentsize,e_phnum=struct.unpack_from('<HH',d,0x2a)
ram=bytearray(0x02000000)
for i in range(e_phnum):
    o=e_phoff+i*e_phentsize
    pt,po,pv,pp,pf,pm,fl,al=struct.unpack_from('<IIIIIIII',d,o)
    if pf: ram[pv:pv+pf]=d[po:po+pf]
def gstr(a):
    b=bytes(ram[a:a+120]); z=b.find(b'\0'); return b[:z if z>=0 else 120]
def dis(a0,end):
    lui={}
    for a in range(a0,end,4):
        w=struct.unpack_from('<I',ram,a)[0]
        op=(w>>26)&63; rs=(w>>21)&31; rt=(w>>16)&31; imm=w&0xffff
        simm=imm-0x10000 if imm&0x8000 else imm
        s=dm.disasm(a,w)
        if op==0x0f: lui[rt]=(imm<<16)
        elif op in (9,13,0x20,0x24,0x25,0x28,0x2c,0x2b) and rs in lui and rs!=0:
            addr=(lui[rs]+simm)&0xffffffff
            st=gstr(addr)
            if st and all(32<=c<127 for c in st): s+='  ; -> %08x "%s"'%(addr,st.decode('latin1'))
        print("%08x: %s"%(a,s))
import sys as _s
a0=int(_s.argv[1],16); a1=int(_s.argv[2],16)
dis(a0,a1)
