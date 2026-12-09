"""Hardware-independent regression checks for the optional EV9 experiment."""
import ast
import importlib.util
import json
import math
import unittest
import textwrap
import numpy as np
from pathlib import Path
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[3]
MODULE = ROOT / "selfdrive/controls/lib/ev9_clearance.py"
spec = importlib.util.spec_from_file_location("ev9_clearance", MODULE)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def fixture():
  line = lambda y: NS(x=[0., 5., 10., 15., 20.], y=[y]*5)
  model = NS(action=NS(desiredCurvature=.01), laneLines=[line(-5),line(-1.6),line(1.6)],
             laneLineProbs=[0.,.99,.99],position=line(-.6),meta=NS(laneChangeState="off"))
  cs = NS(vEgo=12.,steeringPressed=False,leftBlinker=False,rightBlinker=False,
          steerFaultTemporary=False,steerFaultPermanent=False)
  args = dict(enabled=True,fingerprint="KIA_EV9",lateral_active=True,laneless=True,
              fresh=True,model_time=0.,requested=.01)
  return model,cs,args


def engage():
  test = mod.EV9ClearanceTest()
  model,cs,args = fixture()
  for i in range(20):
    args["model_time"]=i*.05
    assert test.adjust(model,cs,**args)==model.action.desiredCurvature
  model.action.desiredCurvature=-.01
  args["requested"]=-.01
  for i in range(20,50):
    args["model_time"]=i*.05
    test.adjust(model,cs,**args)
  assert test.delta>0
  return test,model,cs,args


class TestEV9Clearance(unittest.TestCase):
  def test_default_registration(self):
    text=(ROOT/"common/params_keys.h").read_text(encoding="utf-8")
    self.assertIn('{"EV9ClearanceTest", {PERSISTENT, INT, "0"}}',text)
    catalog=json.loads((ROOT/"selfdrive/carrot_settings.json").read_text(encoding="utf-8"))
    entries=[p for p in catalog["params"] if p.get("name")=="EV9ClearanceTest"]
    self.assertEqual(len(entries),1)
    self.assertEqual((entries[0]["default"],entries[0]["min"],entries[0]["max"]),(0,0,1))

  def test_each_inhibition_clears_and_needs_new_right_turn(self):
    cases=[("enabled",False),("fingerprint","OTHER"),("lateral_active",False),
           ("laneless",False),("fresh",False)]
    for key,value in cases:
      with self.subTest(key=key):
        test,m,c,args=engage()
        saved=args[key];args[key]=value
        self.assertEqual(test.adjust(m,c,**args),-.01)
        self.assertEqual(test.delta,0)
        args[key]=saved
        for i in range(50,70):
          args["model_time"]=i*.05
          self.assertEqual(test.adjust(m,c,**args),-.01)

  def test_driver_blinkers_and_faults_clear(self):
    for key in ("steeringPressed","leftBlinker","rightBlinker","steerFaultTemporary","steerFaultPermanent"):
      with self.subTest(key=key):
        test,m,c,args=engage()
        setattr(c,key,True)
        self.assertEqual(test.adjust(m,c,**args),-.01)
        self.assertEqual(test.delta,0)

  def test_no_right_turn_correction_after_activation(self):
    test,m,c,args=engage()
    m.action.desiredCurvature=.005
    args["requested"]=.005
    self.assertEqual(test.adjust(m,c,**args),.005)
    self.assertEqual(test.delta,0)

  def test_confidence_decay_timeout(self):
    test,m,c,args=engage()
    old=test.delta
    m.laneLineProbs=[0.,.3,.3]
    args["model_time"]+=.05
    test.adjust(m,c,**args)
    self.assertGreater(test.delta,0)
    self.assertLess(test.delta,old)
    for _ in range(6):
      args["model_time"]+=.05
      test.adjust(m,c,**args)
    self.assertEqual(test.delta,0)

  def test_held_model_does_not_repeat_filter_update(self):
    test,m,c,args=engage()
    previous=test.delta
    for _ in range(5):
      test.adjust(m,c,**args)
      self.assertEqual(test.delta,previous)

  def test_speed_and_geometry_rejection(self):
    for speed in (0.,4.9,25.1,math.nan):
      test,m,c,args=engage();c.vEgo=speed
      self.assertEqual(test.adjust(m,c,**args),-.01)
    test,m,c,args=engage()
    m.laneLines[1].y=[math.nan]*5
    args["model_time"]+=.05
    self.assertEqual(test.adjust(m,c,**args),-.01)

  def test_opposite_clearance(self):
    test,m,c,args=engage()
    m.position.y=[.6]*5
    args["model_time"]+=.05
    self.assertEqual(test.adjust(m,c,**args),-.01)

  def test_cap_and_sign(self):
    test,m,c,args=engage()
    self.assertGreater(test.delta,0)
    self.assertLessEqual(test.delta,.10/c.vEgo**2)
    self.assertLessEqual(test.delta,.08*abs(m.action.desiredCurvature))
    self.assertLess(test.adjust(m,c,**args),0)

  def test_distant_turnback_keeps_valid_near_field(self):
    m,c,args=fixture()
    for p in [*m.laneLines,m.position]:
      p.x.extend([18.,16.]);p.y.extend([p.y[-1]]*2)
    self.assertTrue(mod.preview_margins(m)[2])

  def test_normal_clearance_zero(self):
    test,m,c,args=engage()
    m.position.y=[0.]*5
    for i in range(50,300):
      args["model_time"]=i*.05
      test.adjust(m,c,**args)
    self.assertEqual(test.delta,0)

  def test_controlsd_integration_structure(self):
    source=(ROOT/"selfdrive/controls/controlsd.py").read_text(encoding="utf-8")
    ast.parse(source)
    self.assertIn("target_curvature = ev9_target",source)
    self.assertLess(source.index("ev9_target ="),source.index("target_curvature = ev9_target"))
    self.assertLess(source.index("target_curvature = ev9_target"),
                    source.index("self.desired_curvature, curvature_limited = clip_curvature"))
    self.assertIn('self.params.get_int("EV9ClearanceTest") == 1',source)

  def test_executed_control_stage_off_matches_stock_and_on_uses_limits(self):
    source=(ROOT/"selfdrive/controls/controlsd.py").read_text(encoding="utf-8")
    start=source.index("    ev9_enabled =")
    end=source.index("    actuators.curvature =",start)
    stage=compile(textwrap.dedent(source[start:end]),"controlsd_curvature_stage","exec")
    tree=ast.parse((ROOT/"selfdrive/controls/lib/drive_helpers.py").read_text(encoding="utf-8"))
    tree.body=[n for n in tree.body if
               isinstance(n,ast.FunctionDef) and n.name in ("clamp","clip_curvature","laneless_curvature_smooth_tau") or
               isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id.isupper()]
    helpers=dict(np=np,DT_CTRL=.01,ACCELERATION_DUE_TO_GRAVITY=9.81)
    exec(compile(tree,"drive_helpers","exec"),helpers)

    class SM(dict):
      def all_checks(self,services):
        return True

    model,cs,args=fixture()
    toggle=[0]
    sm=SM(frame=0)
    sm.frame=0
    sm.recv_frame={"modelV2":0}
    sm.logMonoTime={"modelV2":0}
    control=NS(CP=NS(carFingerprint="KIA_EV9"),params=NS(get_int=lambda _:toggle[0]),
               ev9_clearance=mod.EV9ClearanceTest(),ev9_clearance_last_status=None,
               sm=sm,desired_curvature=.01,curvature=.01,is_vw_meb=False,lanefull_mode_enabled=False)
    smooth=lambda value,old,tau:old+(1-math.exp(-.01/tau))*(value-old)
    scope=dict(helpers,self=control,model_v2=model,CS=cs,CC=NS(latActive=True),
               cloudlog=NS(info=lambda *_:None),lp=NS(roll=0.),smooth_value=smooth)
    def cycle(frame):
      sm.frame=frame
      sm.recv_frame["modelV2"]=frame-frame%5
      sm.logMonoTime["modelV2"]=(frame-frame%5)*10_000_000
      prior=control.desired_curvature
      exec(stage,scope)
      self.assertLessEqual(abs(control.desired_curvature-prior),5/cs.vEgo**2*.01+1e-12)
    for i in range(200):
      model.action.desiredCurvature=.01*math.cos(i/50)
      prior=control.desired_curvature
      tau=helpers["laneless_curvature_smooth_tau"](cs.vEgo,model.action.desiredCurvature,prior)
      expected=helpers["clip_curvature"](cs.vEgo,prior,smooth(model.action.desiredCurvature,prior,tau),0.)[0]
      cycle(i)
      self.assertEqual(control.desired_curvature,expected)
    toggle[0]=1
    for i in range(200,300):
      model.action.desiredCurvature=.01
      cycle(i)
      self.assertEqual(control.ev9_clearance.delta,0)
    for i in range(300,500):
      model.action.desiredCurvature=-.01
      cycle(i)
    self.assertGreater(control.ev9_clearance.delta,0)
    toggle[0]=0
    cycle(500)
    self.assertEqual(control.ev9_clearance.delta,0)
    for i in range(501,700):cycle(i)
    self.assertAlmostEqual(control.desired_curvature,-.01,places=8)


if __name__=="__main__":
  unittest.main()
