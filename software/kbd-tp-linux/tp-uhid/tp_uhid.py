#!/usr/bin/env python3
# TagosBook: Framework 13 touchpad (PixArt I2C-HID, 0x2C on M6 i2c-8) -> /dev/uhid bridge.
# IRQ on gpio41 (GPIO1_B1, M6 header pin 21, active low). Runtime only: no DT/boot changes.
# Run as root:  nohup python3 tp_uhid.py > /tmp/tp_uhid.log 2>&1 &   Stop: pkill -f tp_uhid.py
import os, struct, ctypes, fcntl, select, signal
BUS, ADDR, GPIO = 8, 0x2c, 41
I2C_RDWR, I2C_M_RD = 0x0707, 1
class Msg(ctypes.Structure):
    _fields_=[("addr",ctypes.c_uint16),("flags",ctypes.c_uint16),("len",ctypes.c_uint16),("buf",ctypes.c_void_p)]
class RdWr(ctypes.Structure):
    _fields_=[("msgs",ctypes.POINTER(Msg)),("nmsgs",ctypes.c_uint32)]
i2c = os.open(f"/dev/i2c-{BUS}", os.O_RDWR)
def xfer(w=b"", rlen=0):
    msgs=[]; keep=[]
    if w:
        b=ctypes.create_string_buffer(bytes(w),len(w)); keep.append(b)
        msgs.append(Msg(ADDR,0,len(w),ctypes.cast(b,ctypes.c_void_p)))
    if rlen:
        r=ctypes.create_string_buffer(rlen); keep.append(r)
        msgs.append(Msg(ADDR,I2C_M_RD,rlen,ctypes.cast(r,ctypes.c_void_p)))
    arr=(Msg*len(msgs))(*msgs)
    fcntl.ioctl(i2c, I2C_RDWR, RdWr(arr,len(msgs)))
    return r.raw if rlen else b""
hd = xfer(b"\x20\x00", 30)                      # HID descriptor (reg 0x0020)
rd_len, = struct.unpack_from("<H", hd, 4)
MAXIN, = struct.unpack_from("<H", hd, 10)
VID, PID, VER = struct.unpack_from("<HHH", hd, 20)
rd = xfer(b"\x21\x00", rd_len)                  # report descriptor (reg 0x0021, 687 B)
print(f"desc ok: rd_len={rd_len} vid={VID:04x} pid={PID:04x} maxin={MAXIN}", flush=True)
CMD, DATA = b"\x22\x00", b"\x23\x00"
def cmd_bytes(op, rtype, rid):
    if rid < 15: return CMD + bytes([(rtype<<4)|rid, op])
    return CMD + bytes([(rtype<<4)|15, op, rid])
xfer(CMD + b"\x00\x08")                         # SET_POWER ON
EV=4376
uh = os.open("/dev/uhid", os.O_RDWR)
def ev(t, payload): os.write(uh, (struct.pack("<I",t)+payload).ljust(EV,b"\0"))
ev(11, struct.pack("<128s64s64sHHIIII", b"TagosBook Touchpad (PixArt via kbd-tp-v2)", b"i2c-8-002c", b"",
                   rd_len, 0x18, VID, PID, VER, 0) + rd)   # UHID_CREATE2, BUS_I2C
g=f"/sys/class/gpio/gpio{GPIO}"
if not os.path.exists(g): open("/sys/class/gpio/export","w").write(str(GPIO))
open(g+"/direction","w").write("in")
gv=os.open(g+"/value",os.O_RDONLY)
run=True
def stop(*a):
    global run; run=False
signal.signal(signal.SIGTERM, stop); signal.signal(signal.SIGINT, stop)
UT={0:3,1:2,2:1}  # uhid rtype -> i2c-hid type (feature=3, output=2, input=1)
n=0
while run:
    r,_,_=select.select([uh],[],[],0.003)
    if r:
        d=os.read(uh,EV); t,=struct.unpack_from("<I",d,0)
        if t==9:      # UHID_GET_REPORT -> I2C-HID GET_REPORT
            rid_, rnum, rtype = struct.unpack_from("<IBB",d,4)
            try:
                raw = xfer(cmd_bytes(0x02, UT[rtype], rnum) + DATA, 256)
                ln,=struct.unpack_from("<H",raw,0); data=raw[2:ln] if ln>=2 else b""
                ev(10, struct.pack("<IHH",rid_,0,len(data))+data)
            except Exception as e:
                print("get_report err",e,flush=True); ev(10, struct.pack("<IHH",rid_,5,0))
        elif t==13:   # UHID_SET_REPORT -> I2C-HID SET_REPORT (hid-multitouch sets PTP input mode here)
            rid_, rnum, rtype, size = struct.unpack_from("<IBBH",d,4)
            data=d[12:12+size]
            try:
                xfer(cmd_bytes(0x03, UT[rtype], rnum) + DATA + struct.pack("<H",len(data)+2) + data)
                ev(14, struct.pack("<IH",rid_,0))
            except Exception as e:
                print("set_report err",e,flush=True); ev(14, struct.pack("<IH",rid_,5))
        elif t in (2,4): print("uhid event",t,flush=True)
    os.lseek(gv,0,0)
    if os.read(gv,2)[:1]==b"0":                 # IRQ low = report pending
        try: raw=xfer(b"",MAXIN)
        except Exception: continue
        ln,=struct.unpack_from("<H",raw,0)
        if ln>2:
            data=raw[2:ln]; ev(12, struct.pack("<H",len(data))+data); n+=1   # UHID_INPUT2
            if n in (1,10,100,1000): print("reports",n,flush=True)
ev(1,b""); print("stopped",flush=True)
