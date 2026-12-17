"""EV9 KovaLink WebSocket only. No CAN or cereal publishers."""
import time, threading, os, binascii, json, queue, shutil
from pathlib import Path
from types import SimpleNamespace as NS

ROOT=Path('/data/ev9-link-display')
def signed(n,b):
  return (n^(1<<(b-1)))-(1<<(b-1))

class Decoder:
  def __init__(self):
    self.serial=10000
    self.reset()
  def reset(self):
    self.batch={}
    self.previous={}
    self.last=None
  def feed(self,t,a,d):
    if len(d)!=24 or (binascii.crc_hqx(d[2:]+a.to_bytes(2,'little'),0)^0x819d)!=int.from_bytes(d[:2],'little'):
      self.reset()
      return
    c=d[2]
    if self.batch and (a in self.batch or self.counter!=c or not 0<=t-self.started<=50000000):
      self.reset()
    if not self.batch:self.counter,self.started=c,t
    self.batch[a]=d
    if len(self.batch)!=32:return
    batch,self.batch=self.batch,{}
    if self.last:
      ts,prev=self.last
      if t<=ts or prev==c:
        self.previous={}
        return
      if (prev+1)%256!=c or t-ts>80000000:self.previous={}
    self.last=t,c
    current={}
    for addr,data in batch.items():
      if data[5]<=10:continue
      raw=int.from_bytes(data,'little')
      x=((raw>>63)&8191)*.05
      y=signed((raw>>76)&4095,12)*.05
      v=signed((raw>>88)&16383,14)*.01
      if not 0<x<205 or abs(y)>30:continue
      p=self.previous.get(addr)
      if not p or abs(x-p.dRel-p.vRel*(t-p.ts)*1e-9)>5 or abs(y-p.yRel)>2.5 or abs(v-p.vRel)>3:
        self.serial+=1
        ident=self.serial
      else:ident=p.trackId
      current[addr]=NS(trackId=ident,dRel=x,yRel=y,vRel=v,ts=t)
    self.previous=current
    return list(current.values())

class View(dict):
  pass

class Display:
  def __init__(self):
    from openpilot.kovapilot.gateway.radar_objects import RadarObjects
    from openpilot.selfdrive.controls.radard import match_vision_to_track
    self.match=match_vision_to_track
    self.draw=RadarObjects()
    self.decoder=Decoder()
  def update(self,t,points,car,model):
    tracks={p.trackId:p for p in points}
    def lead(l):
      p=self.match(car.vEgo,l,tracks) if tracks and l.prob>.5 and all(len(getattr(l,k)) for k in ('x','y','v','xStd','yStd','vStd')) else None
      return NS(present=p is not None,radar=p is not None,radarTrackId=p.trackId if p else -1)
    if len(model.leadsV3)<2:return []
    errors=NS(canError=False,radarFault=False,wrongConfig=False,radarUnavailableTemporary=False)
    view=View(carState=car,modelV2=model,radarTracks=NS(points=points,errors=errors),
              radarState=NS(leadOne=lead(model.leadsV3[0]),leadTwo=lead(model.leadsV3[1])))
    view.valid=view.alive=view.updated=dict.fromkeys(view,True)
    view.logMonoTime=dict.fromkeys(view,t)
    return self.draw._objects(view,t) or []

class Link:
  def __init__(self):
    self.until=self.retry=0
    self.thread=None
    self.latest=None
    self.logs=queue.Queue(160)
  def worker(self):
    try:
      os.setpriority(os.PRIO_PROCESS,threading.get_native_id(),15)
      from openpilot.cereal import messaging
      from opendbc.car import structs
      from openpilot.common.params import Params
      raw=Params().get("CarParams")
      if not raw:return
      with structs.CarParams.from_bytes(raw) as cp:
        if cp.carFingerprint!='KIA_EV9' or not cp.radarUnavailable:return
      display=Display()
      sm=messaging.SubMaster(['carState','modelV2','radarTracks'])
      sock=messaging.sub_sock('can',timeout=100)
      check=0
      path=ROOT/'sent.jsonl'
      while time.monotonic()<self.until:
        if time.monotonic()>check:
          if Params().get("CarParams")!=raw or (ROOT/'disabled').exists():return
          check=time.monotonic()+3
        sm.update(0)
        for e in messaging.drain_sock(sock,wait_for_one=True):
          t=e.logMonoTime
          if not e.valid or not 0<=time.monotonic_ns()-t<140000000:
            self.latest=None
            display.decoder.reset()
            continue
          for f in e.can:
            if f.src!=1 or not 933<=f.address<=964:continue
            pts=display.decoder.feed(t,f.address,bytes(f.dat))
            if pts is None:continue
            if not all(sm.valid[k] and sm.alive[k] and abs(t-sm.logMonoTime[k])<100000000 for k in ('carState','modelV2')) or not sm['carState'].canValid or (sm.valid['radarTracks'] and len(sm['radarTracks'].points)):
              self.latest=None
              display.draw.reset()
              continue
            self.latest=t,display.update(t,pts,sm['carState'],sm['modelV2']),len(pts)
        if not self.logs.empty():
          try:
            data=[]
            for _ in range(32):
              if self.logs.empty():break
              data.append(json.dumps(self.logs.get_nowait(),allow_nan=False,separators=(',',':'))+'\n')
            if path.exists() and path.stat().st_size>16777216:
              path.replace(ROOT/'previous.jsonl')
            if shutil.disk_usage(ROOT).free>1073741824:
              with path.open('a') as out:out.writelines(data)
          except Exception:pass
    except Exception:
      pass
    finally:
      self.latest=None
      self.retry=time.monotonic()+5
  def attach(self,frame):
    now=time.monotonic()
    self.until=now+3
    if now>=self.retry and (self.thread is None or not self.thread.is_alive()):
      self.thread=threading.Thread(target=self.worker,daemon=True)
      self.thread.start()
    snap=self.latest
    if not snap or not 0<=time.monotonic_ns()-snap[0]<150000000:return frame,None
    original=frame.get('objects') or []
    if any(p['id']>=0 for p in original):return frame,None
    objects=snap[1]+list(original)
    objects.sort(key=lambda p:p['distanceMeters'])
    return dict(frame,objects=objects),(snap[0],snap[2])
  def sent(self,frame,info):
    if info is not None:
      self.logs.put_nowait(dict(sent=time.monotonic_ns(),scene=frame['monotonicTimeNanos'],radar=info[0],points=info[1],
                                speed=frame.get('speedMps'),objects=frame['objects']))
link=Link()
