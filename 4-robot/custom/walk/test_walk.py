"""Exercise the command lifecycle with a simulated ROS transport; no robot I/O."""
import contextlib
import importlib.util
import io
from pathlib import Path
import signal
import sys
import types
import unittest
from unittest.mock import patch

S = types.SimpleNamespace
spec = importlib.util.spec_from_file_location('walk_under_test', Path(__file__).with_name('walk.py'))
walk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(walk)


class World:
    def __init__(self, deny=False, drop=False, cancel=False, bad_register=False, lose_owner=False):
        self.now=0.0
        self.deny,self.drop,self.cancel,self.bad_register,self.lose_owner=deny,drop,cancel,bad_register,lose_owner
        self.calls=[]
        self.frames=[]
        self.source=''
        self.shutdown=False
        self.mode='BIPED_WALK_RUN'
        self.timers=[]

    def count_motion(self):
        return sum(v!=0 for _,v in self.frames)

    def request(self):
        return S(request=S(header=S(stamp=None)),action=S(value=0),input_source=S(name='',priority=0,timeout=0))

    def client(self, name):
        def call(req):
            self.calls.append((name,req))
            if name=='GetMcAction':
                response=S(header=S(code=0),info=S(action_desc=self.mode,status=S(value=100)))
            elif name=='GetCurrentInputSource':
                foreign=self.deny or (self.lose_owner and self.count_motion()>2)
                response=S(response=S(header=S(code=0)),input_source=S(name='app_proxy' if foreign else self.source))
            elif name=='SetMcInputSource':
                self.source=req.input_source.name
                state=2 if self.bad_register and req.action.value==1001 else 1
                response=S(response=S(header=S(code=0),state=S(value=state,reason=0)))
            else:
                raise AssertionError('Unexpected call '+name)
            return S(done=lambda:True,result=lambda:response,cancel=lambda:None)
        return S(wait_for_service=lambda **kw:True,call_async=call)

    def modules(self):
        world=self
        class FakeNode:
            def __init__(self,*args): pass
            def create_publisher(self,*args):
                def pub(msg): world.frames.append((world.now,msg.forward_velocity))
                return S(publish=pub)
            def create_client(self,typ,name): return world.client(name.rsplit('/',1)[1])
            def get_clock(self): return S(now=lambda:S(to_msg=lambda:None))
            def create_timer(self,period,cb):
                timer=S(active=True,cb=cb)
                timer.cancel=lambda:setattr(timer,'active',False)
                world.timers.append(timer)
                return timer
            def destroy_node(self): pass
        def spin(node,timeout_sec=0.02):
            world.now+=max(timeout_sec,0.001)
            if world.cancel and world.count_motion()>2:
                signal.getsignal(signal.SIGTERM)(signal.SIGTERM,None)
                world.cancel=False
            for timer in world.timers:
                if timer.active: timer.cb()
        modules={}
        for name in ['rclpy','rclpy.node','rclpy.signals','aimdk_msgs','aimdk_msgs.msg','aimdk_msgs.srv','common','common.mc_action_switcher']:
            modules[name]=types.ModuleType(name)
        ros=modules['rclpy']
        ros.init=lambda **kw:None
        ros.ok=lambda:not world.shutdown
        ros.shutdown=lambda:setattr(world,'shutdown',True)
        ros.spin_once=spin
        modules['rclpy.node'].Node=FakeNode
        modules['rclpy.signals'].SignalHandlerOptions=S(NO=0)
        msg=modules['aimdk_msgs.msg']
        msg.McLocomotionVelocity=lambda:S(header=S(stamp=None))
        msg.McInputAction=S(INPUTACTION_ADD=1001,INPUTACTION_DELETE=1003)
        msg.McActionStatus=S(RUNNING=100)
        msg.CommonState=S(SUCCESS=1)
        for kind in ['GetMcAction','GetCurrentInputSource','SetMcInputSource','SetMcAction']:
            setattr(modules['aimdk_msgs.srv'],kind,S(Request=world.request))
        class Switcher:
            def __init__(self,node): pass
            def switch_to(self,mode,options):
                world.calls.append(('MODE_SWITCH',mode))
                world.mode=mode
                return S(success=True)
        modules['common.mc_action_switcher'].McActionSwitcher=Switcher
        modules['common.mc_action_switcher'].McActionSwitchOptions=lambda **kw:S(**kw)
        return modules


class WalkTests(unittest.TestCase):
    def run_case(self,world,args):
        output=io.StringIO()
        with patch.dict(sys.modules,world.modules()), patch.object(walk.time,'monotonic',lambda:world.now), \
             patch.object(walk,'link_ready',lambda:not(world.drop and world.count_motion()>2)), \
             contextlib.redirect_stdout(output):
            status=walk.main(args)
        return status,output.getvalue()

    def assert_stopped(self,world):
        self.assertEqual(world.frames[-1][1],0.0)
        changes=[req for name,req in world.calls if name=='SetMcInputSource']
        self.assertEqual(changes[-1].action.value,1003)

    def test_default_is_read_only(self):
        w=World(); status,_=self.run_case(w,[])
        self.assertEqual(status,0)
        self.assertFalse(w.frames)
        self.assertEqual([kind for kind,_ in w.calls],['GetMcAction'])

    def test_no_link_exits_before_ros(self):
        with patch.object(walk,'link_ready',return_value=False),contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(walk.main(['--walk']),2)

    def test_walk_finishes_and_releases(self):
        w=World(); status,_=self.run_case(w,['--walk','--seconds','1'])
        self.assertEqual(status,0); self.assertGreater(w.count_motion(),30); self.assert_stopped(w)
        moving=[t for t,v in w.frames if v]
        self.assertLessEqual(moving[-1]-moving[0],1.0)

    def test_standing_uses_sdk_transition(self):
        w=World(); w.mode='BIPED_STAND_DEFAULT'
        status,_=self.run_case(w,['--walk'])
        self.assertEqual(status,0); self.assertIn(('MODE_SWITCH','BIPED_WALK_RUN'),w.calls)

    def test_passive_does_not_override_stop(self):
        w=World(); w.mode='PASSIVE_DEFAULT'
        status,_=self.run_case(w,['--walk'])
        self.assertEqual(status,1); self.assertFalse(w.frames)

    def test_foreign_owner_never_moves(self):
        w=World(deny=True); status,_=self.run_case(w,['--walk'])
        self.assertEqual(status,1); self.assertEqual(w.count_motion(),0); self.assert_stopped(w)

    def test_failed_registration_never_moves(self):
        w=World(bad_register=True); status,_=self.run_case(w,['--walk'])
        self.assertEqual(status,1); self.assertEqual(w.count_motion(),0); self.assert_stopped(w)

    def test_lost_link_stops(self):
        w=World(drop=True); status,_=self.run_case(w,['--walk'])
        self.assertEqual(status,1); self.assertLess(w.count_motion(),10); self.assert_stopped(w)

    def test_sigterm_stops(self):
        w=World(cancel=True); status,_=self.run_case(w,['--walk'])
        self.assertEqual(status,1); self.assertLess(w.count_motion(),10); self.assert_stopped(w)

    def test_lost_control_stops(self):
        w=World(lose_owner=True); status,_=self.run_case(w,['--walk'])
        self.assertEqual(status,1); self.assert_stopped(w)

    def test_rejects_invalid_parameters(self):
        for args in [['--forward','nan'],['--forward','0.1'],['--forward','2'],['--seconds','inf'],['--seconds','0'],['--seconds','6']]:
            with self.subTest(args=args),contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                walk.parameters(args)

if __name__=='__main__': unittest.main(verbosity=2)
