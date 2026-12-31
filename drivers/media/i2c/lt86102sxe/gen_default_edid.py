#!/usr/bin/env python3
"""Generate our own generic KVM default EDID (256 bytes: base + CEA-861).

Independent creation from the VESA E-EDID / CEA-861 specs (the timing numbers
are standard DMT/CEA facts, not copied from any vendor's EDID). Identity is
LNX (the generic Linux PnP vendor code) / "KVM" -- no third-party trademark.

Preferred/native = 1920x1080p60; also advertises 1080p50, 720p60, and common
VESA modes, plus an HDMI VSDB and LPCM audio so sources send HDMI (with audio),
and a Video Capability block so sources say which RGB range they send.

Emits: raw .bin, contiguous-hex .txt, and a C array for embedding in a driver.
"""
import sys

def dtd(pclk_khz, ha, hb, hso, hsw, va, vb, vso, vsw, hmm=520, vmm=290):
    pc = pclk_khz // 10  # 10 kHz units
    d = bytearray(18)
    d[0] = pc & 0xff; d[1] = (pc >> 8) & 0xff
    d[2] = ha & 0xff; d[3] = hb & 0xff
    d[4] = ((ha >> 8) << 4) | ((hb >> 8) & 0xf)
    d[5] = va & 0xff; d[6] = vb & 0xff
    d[7] = ((va >> 8) << 4) | ((vb >> 8) & 0xf)
    d[8] = hso & 0xff; d[9] = hsw & 0xff
    d[10] = ((vso & 0xf) << 4) | (vsw & 0xf)
    d[11] = (((hso >> 8) & 3) << 6) | (((hsw >> 8) & 3) << 4) | \
            (((vso >> 4) & 3) << 2) | ((vsw >> 4) & 3)
    d[12] = hmm & 0xff; d[13] = vmm & 0xff
    d[14] = ((hmm >> 8) << 4) | ((vmm >> 8) & 0xf)
    d[15] = 0; d[16] = 0
    d[17] = 0x1e  # digital separate sync, Vsync+, Hsync+
    return bytes(d)

# standard timings (VESA DMT / CEA fields, i.e. facts)
P1080p60 = (148500, 1920, 280, 88,  44, 1080, 45, 4, 5)
P1080p50 = (148500, 1920, 720, 528, 44, 1080, 45, 4, 5)
P720p60  = (74250,  1280, 370, 110, 40, 720,  30, 5, 5)

def srgb_chroma():
    pts = [(0.640,0.330),(0.300,0.600),(0.150,0.060),(0.3127,0.3290)]  # R,G,B,W
    v = []
    for x,y in pts:
        v.append(round(x*1024)); v.append(round(y*1024))
    lo = bytearray(2); hi = bytearray(8)
    # v = [Rx,Ry,Gx,Gy,Bx,By,Wx,Wy]
    lo[0] = ((v[0]&3)<<6)|((v[1]&3)<<4)|((v[2]&3)<<2)|(v[3]&3)
    lo[1] = ((v[4]&3)<<6)|((v[5]&3)<<4)|((v[6]&3)<<2)|(v[7]&3)
    for i in range(8): hi[i] = (v[i]>>2)&0xff
    return bytes(lo)+bytes(hi)

def mfr_id(s):
    n = ((ord(s[0])-64)<<10)|((ord(s[1])-64)<<5)|(ord(s[2])-64)
    return bytes([(n>>8)&0xff, n&0xff])

def desc_name(txt):
    d = bytearray(18); d[3]=0xfc
    d[5:18] = (txt+"\n").ljust(13)[:13].encode()
    return bytes(d)

def desc_range():
    # V 24-75 Hz, H 15-81 kHz, max pixel clock 180 MHz, no GTF
    d = bytearray(18); d[3]=0xfd
    d[5:11] = bytes([24, 75, 15, 81, 18, 0x00])
    d[11]=0x0a; d[12:18]=b"\x20"*6
    return bytes(d)

def base_block(mfr="LNX", name="KVM"):
    e = bytearray(128)
    e[0:8]  = bytes([0,0xff,0xff,0xff,0xff,0xff,0xff,0])
    e[8:10] = mfr_id(mfr)
    e[10:12]= bytes([0x01,0x00])     # product 0x0001
    e[12:16]= bytes([0,0,0,0])       # no serial number
    e[16]=0; e[17]=0x24              # week 0, year 2026 (0x24=36 -> 1990+36)
    e[18]=1; e[19]=3                 # EDID 1.3
    e[20]=0x80                       # digital input (1.3)
    e[21]=0;  e[22]=0                # display size undefined
    e[23]=0x78                       # gamma 2.2
    e[24]=0x02                       # features: preferred timing is native
    e[25:35]= srgb_chroma()
    e[35]=0x21; e[36]=0x08; e[37]=0x00   # established: 640x480@60,800x600@60,1024x768@60
    # standard timings
    st = [(0xD1,0xC0),(0x81,0xC0),(0x81,0x80),(0x95,0x00)]  # 1080p60,720p60,1280x1024@60,1440x900@60
    st += [(0x01,0x01)]*(8-len(st))
    off=38
    for a,b in st: e[off]=a; e[off+1]=b; off+=2
    e[54:72]   = dtd(*P1080p60)      # preferred/native
    e[72:90]   = dtd(*P1080p50)
    e[90:108]  = desc_range()
    e[108:126] = desc_name(name)
    e[126]=1                         # one extension (CEA)
    e[127]=(256-(sum(e[:127])&0xff))&0xff
    return bytes(e)

def cea_block():
    b = bytearray(128)
    # data blocks
    vdb = bytes([0x44, 0x90, 0x1F, 0x04, 0x03])        # video: VIC16(native),31,4,3
    adb = bytes([0x23, 0x09, 0x07, 0x07])              # audio: LPCM 2ch 32/44.1/48k 16/20/24b
    vsdb= bytes([0x65, 0x03,0x0C,0x00, 0x10,0x00])     # HDMI VSDB: OUI 00-0C-03, phys 1.0.0.0
    vcdb= bytes([0xE2, 0x00, 0x40])                    # RGB quantization range selectable
    data = vdb+adb+vsdb+vcdb
    dtd_off = 4 + len(data)
    b[0]=0x02; b[1]=0x03; b[2]=dtd_off; b[3]=0x41      # rev3, basic audio, 1 native DTD
    b[4:4+len(data)] = data
    b[dtd_off:dtd_off+18] = dtd(*P720p60)              # one extra detailed timing
    b[127]=(256-(sum(b[:127])&0xff))&0xff
    return bytes(b)

def build(mfr="LNX", name="KVM"):
    return base_block(mfr,name)+cea_block()

# ---- validation ----
def decode_dtd(d):
    pc=(d[1]<<8|d[0])*10
    ha=((d[4]>>4)<<8)|d[2]; va=((d[7]>>4)<<8)|d[5]
    hb=((d[4]&0xf)<<8)|d[3]; vb=((d[7]&0xf)<<8)|d[6]
    htot=ha+hb; vtot=va+vb
    refresh=pc*1000/(htot*vtot) if htot and vtot else 0
    return ha,va,pc,round(refresh,2)

def validate(e):
    ok=True
    def chk(c,m):
        nonlocal ok
        print(("  OK  " if c else "  FAIL")+" "+m); ok = ok and c
    chk(len(e)==256,"length 256")
    chk(list(e[0:8])==[0,255,255,255,255,255,255,0],"header")
    chk(sum(e[0:128])&0xff==0,"base checksum")
    chk(sum(e[128:256])&0xff==0,"CEA checksum")
    mid=(e[8]<<8)|e[9]
    letters=''.join(chr(((mid>>s)&0x1f)+64) for s in (10,5,0))
    chk(letters=="LNX",f"manufacturer id = {letters}")
    # monitor name
    nm=None
    for o in (54,72,90,108):
        if e[o:o+3]==b'\x00\x00\x00' and e[o+3]==0xfc:
            nm=e[o+5:o+18].split(b'\n')[0].decode()
    chk(nm=="KVM",f"monitor name = {nm!r}")
    ha,va,pc,rr=decode_dtd(e[54:72])
    chk((ha,va)==(1920,1080) and 59.5<rr<60.5,f"preferred DTD = {ha}x{va}@{rr} pclk {pc}kHz")
    ha2,va2,_,rr2=decode_dtd(e[72:90])
    print(f"  --  DTD2 = {ha2}x{va2}@{rr2}")
    chk(e[128]==0x02 and e[129]==0x03,"CEA tag/rev")
    # walk CEA data blocks
    off=4; end=e[130]
    blocks=[]
    while off<end:
        tag=e[128+off]>>5; ln=e[128+off]&0x1f; blocks.append((tag,ln)); off+=1+ln
    chk(any(t==3 for t,_ in blocks),"HDMI VSDB present")
    chk(any(t==1 for t,_ in blocks),"audio data block present")
    chk(any(t==2 for t,_ in blocks),"video data block present")
    chk(any(t==7 for t,_ in blocks),"video capability block present")
    cdtd=decode_dtd(e[128+e[130]:128+e[130]+18])
    print(f"  --  CEA DTD = {cdtd[0]}x{cdtd[1]}@{cdtd[3]}")
    return ok

def c_array(e, varname="comet_default_edid"):
    lines=[f"static const u8 {varname}[256] = {{"]
    for i in range(0,256,12):
        row=", ".join(f"0x{b:02x}" for b in e[i:i+12])
        lines.append(f"\t{row},")
    lines.append("};")
    return "\n".join(lines)

if __name__=="__main__":
    out = sys.argv[1] if len(sys.argv)>1 else "."
    e = build("LNX","KVM")
    open(f"{out}/comet_default_edid.bin","wb").write(e)
    open(f"{out}/comet_default_edid.txt","w").write(e.hex()+"\n")
    open(f"{out}/comet_default_edid.carray","w").write(c_array(e)+"\n")
    print("=== validation ===")
    good = validate(e)
    print("=== C array ===")
    print(c_array(e))
    print("\nVALIDATION:", "PASS" if good else "FAIL")
