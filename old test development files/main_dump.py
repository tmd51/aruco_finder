from machine import Pin, PWM
import utime, ujson, sys, select
PWM_FREQ = 20000
PWM_MAX = 65535
CMD_TIMEOUT_MS = 2000
LOOP_MS = 20
TELEM_MS = 50
FL_PHASE=Pin(0,Pin.OUT);FL_ENABLE=PWM(Pin(1))
FR_PHASE=Pin(2,Pin.OUT);FR_ENABLE=PWM(Pin(3))
RL_PHASE=Pin(4,Pin.OUT);RL_ENABLE=PWM(Pin(5))
RR_PHASE=Pin(6,Pin.OUT);RR_ENABLE=PWM(Pin(7))
MOTORS=[(FL_PHASE,FL_ENABLE),(FR_PHASE,FR_ENABLE),(RL_PHASE,RL_ENABLE),(RR_PHASE,RR_ENABLE)]
for _,p in MOTORS:
    p.freq(PWM_FREQ);p.duty_u16(0)
enc_counts=[0,0,0,0]
ENC_FL_A=Pin(8,Pin.IN,Pin.PULL_UP);ENC_FL_B=Pin(9,Pin.IN,Pin.PULL_UP)
ENC_FR_A=Pin(10,Pin.IN,Pin.PULL_UP);ENC_FR_B=Pin(11,Pin.IN,Pin.PULL_UP)
ENC_RL_A=Pin(12,Pin.IN,Pin.PULL_UP);ENC_RL_B=Pin(13,Pin.IN,Pin.PULL_UP)
ENC_RR_A=Pin(14,Pin.IN,Pin.PULL_UP);ENC_RR_B=Pin(15,Pin.IN,Pin.PULL_UP)
def make_a(idx,pb):
    def f(p):
        if pb.value():
            enc_counts[idx]-=1
        else:
            enc_counts[idx]+=1
    return f
def make_b(idx,pa):
    def f(p):
        if pa.value():
            enc_counts[idx]+=1
        else:
            enc_counts[idx]-=1
    return f
def make_a_rev(idx,pb):
    def f(p):
        if pb.value():
            enc_counts[idx]+=1
        else:
            enc_counts[idx]-=1
    return f
def make_b_rev(idx,pa):
    def f(p):
        if pa.value():
            enc_counts[idx]-=1
        else:
            enc_counts[idx]+=1
    return f
ENC_FL_A.irq(trigger=Pin.IRQ_RISING,handler=make_a(0,ENC_FL_B))
ENC_FL_B.irq(trigger=Pin.IRQ_RISING,handler=make_b(0,ENC_FL_A))
ENC_FR_A.irq(trigger=Pin.IRQ_RISING,handler=make_a(1,ENC_FR_B))
ENC_FR_B.irq(trigger=Pin.IRQ_RISING,handler=make_b(1,ENC_FR_A))
ENC_RL_A.irq(trigger=Pin.IRQ_RISING,handler=make_a(2,ENC_RL_B))
ENC_RL_B.irq(trigger=Pin.IRQ_RISING,handler=make_b(2,ENC_RL_A))
ENC_RR_A.irq(trigger=Pin.IRQ_RISING,handler=make_a_rev(3,ENC_RR_B))
ENC_RR_B.irq(trigger=Pin.IRQ_RISING,handler=make_b_rev(3,ENC_RR_A))
def set_motor(ph,pw,s):
    s=max(-1.0,min(1.0,s));ph.value(1 if s>=0 else 0);pw.duty_u16(int(abs(s)*PWM_MAX))
def stop_all():
    for ph,pw in MOTORS:ph.value(0);pw.duty_u16(0)
def mecanum_ik(vx,vy,omega):
    fl=vx-vy-omega;fr=vx+vy+omega;rl=vx+vy-omega;rr=vx-vy+omega
    pk=max(abs(fl),abs(fr),abs(rl),abs(rr),1.0)
    return fl/pk,fr/pk,rl/pk,rr/pk
_lc=[0,0,0,0];_lu=utime.ticks_us();wv=[0.0,0.0,0.0,0.0]
def upd_vel():
    global _lc,_lu,wv
    now=utime.ticks_us();dt=utime.ticks_diff(now,_lu)/1e6
    if dt<0.005:return
    sn=enc_counts[:]
    for i in range(4):wv[i]=(sn[i]-_lc[i])/dt;_lc[i]=sn[i]
    _lu=now
_buf='';tgt=[0.0,0.0,0.0];_lcm=utime.ticks_ms()
def read_serial():
    global _buf,tgt,_lcm
    while select.select([sys.stdin],[],[],0)[0]:
        ch=sys.stdin.read(1)
        if ch==chr(10):
            line=_buf.strip();_buf=''
            if line:
                try:
                    m=ujson.loads(line)
                    if m.get('type')=='twist':
                        tgt[0]=float(m.get('vx',0));tgt[1]=float(m.get('vy',0));tgt[2]=float(m.get('omega',0))
                        _lcm=utime.ticks_ms()
                except:pass
        else:
            _buf+=ch
            if len(_buf)>256:_buf=''
def send_telem():
    sys.stdout.write(ujson.dumps({'type':'odom','enc':enc_counts[:],'vel':[round(v,2) for v in wv],'ms':utime.ticks_ms()})+chr(10))
LED=Pin(25,Pin.OUT)
stop_all()
sys.stdout.write('{'+chr(34)+'type'+chr(34)+':'+chr(34)+'info'+chr(34)+','+chr(34)+'msg'+chr(34)+':'+chr(34)+'direct_drive_ready'+chr(34)+'}'+chr(10))
_lt=utime.ticks_ms()
while True:
    now=utime.ticks_ms()
    read_serial()
    if utime.ticks_diff(now,_lcm)>CMD_TIMEOUT_MS:tgt[0]=tgt[1]=tgt[2]=0.0
    upd_vel()
    ik=mecanum_ik(tgt[0],tgt[1],tgt[2])
    for i,(ph,pw) in enumerate(MOTORS):set_motor(ph,pw,ik[i])
    if utime.ticks_diff(now,_lt)>=TELEM_MS:send_telem();_lt=now;LED.toggle()
    utime.sleep_ms(LOOP_MS)
