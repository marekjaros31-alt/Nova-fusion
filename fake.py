# falešný uzel: pošle na všechny UDP porty aplikace ukázkový stav rádií (jen pro snímky)
import subprocess,json,socket,sys,time
sh=lambda c:subprocess.run(['adb','shell',c],capture_output=True,text=True).stdout
uid=[l for l in sh('pm list packages -U cz.maros.phonemodule').split() if 'uid:' in l][0].split(':')[1]
ports=set()
for f in('/proc/net/udp','/proc/net/udp6'):
    for l in sh('cat '+f).splitlines()[1:]:
        p=l.split()
        if p[7]==uid: ports.add(int(p[1].split(':')[1],16))
print('ports',ports)
base=dict(maros='radio',node='rtk-base',base=True)
pin={k:-1 for k in()}
msgs=[dict(maros='radioNode',node='rtk-base',base=True,max=4,spi=True,uartFree=1,me='!a1b2c3d4',log=dict(on=True,total=1523)),
 dict(base,slot=0,role=4,iface=0,chip=0,mod=0,sf=8,bw=125,cr=5,freq=869.525,pwr=22,calc=dict(legal=0,lText='V pořádku, 869,4–869,65 MHz do 500 mW, 10 %',air240=380,bps=610,range=14000,dutyEff=10),st=dict(ok=True,text='Běží, RTCM teče',tx=1820,rxRtcm=0,rxRelay=412,rxPing=12,crc=3,drops=0,used=4.2,rxAgo=800,rssi=-87,snr=8.5,rtt=140,peer='sensor-hub-drone',pRssi=-91,pSnr=7.2)),
 dict(base,slot=1,role=6,iface=0,chip=1,mod=0,sf=11,bw=250,cr=5,freq=869.525,pwr=22,calc=dict(legal=0,lText='V pořádku',air240=900,bps=260,range=22000,dutyEff=10),st=dict(ok=True,text='Běží',tx=14,rx=95,crc=1,drops=0,used=0.6,rxAgo=5200,rssi=-104,snr=-3.5),fx=dict(kind='mt',me='!a1b2c3d4',ch='Private',hash=8,nodes=6,seq=9,rx=95,tx=14)),
 dict(base,slot=2,role=9,iface=0,chip=1,mod=0,sf=7,bw=62.5,cr=5,freq=868,pwr=10,st=dict(ok=False,text='LR11xx neodpovídá (typ 0x00): zkontroluj SPI, NSS, BUSY, NRST',re=2)),
 dict(maros='mesh',node='rtk-base',slot=1,kind='mt',now=int(time.time()),rx=95,chans=[dict(n='Private'),dict(n='Meshtastic')],next=10,msgs=[dict(s=1,f='!9f31c2aa',fn='Karel',to='!ffffffff',c=0,ts=int(time.time())-900,r=-98,n=2.5,x='Jsem na kopci, slyšíte mě?'),dict(s=2,o=True,f='!a1b2c3d4',to='!ffffffff',c=0,a=2,ts=int(time.time())-840,x='Slyším dobře, base jede.'),dict(s=3,f='!71d0aa13',fn='Brno-Opakovač',to='!ffffffff',c=1,ts=int(time.time())-300,r=-110,n=-6,x='Test sítě')])]
g=24000+int(time.time())%8000
for p in ports:
    g+=1; subprocess.run(['adb','emu','redir','add','udp:%d:%d'%(g,p)])
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    for _ in range(2):
        for m in msgs: s.sendto(json.dumps(m).encode(),('127.0.0.1',g)); time.sleep(.05)
