"""Exercise both Quest controllers in the actual dual page, without hardware."""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import unittest

from playwright.sync_api import sync_playwright

ROOT=Path(__file__).resolve().parents[1]

FAKE_SOCKET = r"""
window.__dualSockets=[];
class FakeSocket {
  static OPEN=1;
  constructor(url) {
    this.url=url;this.readyState=1;this.sent=[];this.owned=false;this.epoch=0;this.seq=0;
    this.side=url.endsWith('/left')?'left':url.endsWith('/right')?'right':null;
    if(!this.side)throw new Error('Unexpected control endpoint: '+url);
    this.feedbackFresh=window.__initialFeedback?.[this.side]??true;
    this.q=[0,-.3,.2,.4,0,.1,.2];
    window.__dualSockets.push(this);
    this.timer=setInterval(()=>this.emit(),50);setTimeout(()=>this.emit(),0);
  }
  emit() {
    this.onmessage?.({data:JSON.stringify({type:'state',mode:'real',solver:'fake',epoch:this.epoch,seq:this.seq,
      q:this.feedbackFresh?this.q:Array(7).fill(0),closure:.2,status:'Holding',active:false,returning_to_reset:false,
      hardware:{armed:this.owned,owned_by_this_client:this.owned,allow_motion:true,
        feedback_fresh:this.feedbackFresh,drives_enabled:true,start_blockers:[],blockers:[],reset_pose_blockers:[],resetting:false,
        gripper:{enabled:true,width_m:.08,blockers:[]}}})});
  }
  send(raw) {
    const data=JSON.parse(raw);this.sent.push(data);this.epoch=data.epoch;this.seq=data.seq;
    if(data.type==='arm'){this.owned=true;this.emit();}
    if(data.type==='reset_pose'){this.owned=true;this.emit();}
    if(data.type==='disarm'){this.owned=false;this.emit();}
  }
  close() {clearInterval(this.timer);this.readyState=3;this.onclose?.();}
}
window.WebSocket=FakeSocket;
"""


class QuietHandler(SimpleHTTPRequestHandler):
    def log_message(self,*args):pass


class DualBrowserTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server=ThreadingHTTPServer(('127.0.0.1',0),partial(QuietHandler,directory=str(ROOT/'web')))
        cls.thread=threading.Thread(target=cls.server.serve_forever,daemon=True);cls.thread.start()
        cls.url=f'http://127.0.0.1:{cls.server.server_port}/dual.html?test=1'
        cls.pw=sync_playwright().start()
        cls.browser=cls.pw.chromium.launch(executable_path=os.environ.get('CHROME_PATH','/usr/bin/google-chrome'),
            headless=True,args=['--no-sandbox','--enable-unsafe-swiftshader','--use-gl=angle','--use-angle=swiftshader'])
    @classmethod
    def tearDownClass(cls):
        cls.browser.close();cls.pw.stop();cls.server.shutdown();cls.server.server_close();cls.thread.join()
    def setUp(self):
        self.page=self.browser.new_page(viewport={'width':1440,'height':1000})
        self.errors=[];self.page.on('pageerror',lambda e:self.errors.append(str(e)))
        self.page.add_init_script(FAKE_SOCKET)
        self.page.route('**/dual-config',lambda route:route.fulfill(content_type='application/json',body=json.dumps({
            'geometry_verified':True,'target_smoothing_ms':8,'feedback_smoothing_ms':12,
            'arms':{'left':{'can_interface':'can1','base_xyz_m':[0,.4,0],'base_yaw_rad':3.141592653589793},
                                           'right':{'can_interface':'can0','base_xyz_m':[0,-.4,0],'base_yaw_rad':3.141592653589793}}})))
        self.page.goto(self.url)
        self.page.wait_for_function('window.neroDualTest',timeout=60000)
        self.page.evaluate('neroDualTest.renderer.setAnimationLoop(null)')
    def tearDown(self):
        self.assertFalse(self.errors);self.page.close()
    def test_two_models_and_explicit_controller_routes(self):
        data=self.page.evaluate('''() => ({urls:__dualSockets.map(s=>s.url),
          mapping:Object.fromEntries(Object.entries(neroDualTest.arms).map(([k,a])=>[k,a.channel])),
          count:Object.keys(neroDualTest.arms).length,loading:document.getElementById('loading').hidden})''')
        self.assertEqual(data['count'],2);self.assertTrue(data['loading'])
        self.assertTrue(data['urls'][0].endswith('/ws/left'));self.assertTrue(data['urls'][1].endswith('/ws/right'))
        self.assertEqual(data['mapping'],{'left':'can1','right':'can0'})
    def test_start_and_stop_controls_are_independent(self):
        result=self.page.evaluate('''() => {
          neroDualTest.menuAction('left');
          const first=__dualSockets.map(s=>s.owned);
          neroDualTest.menuAction('right');
          const both=__dualSockets.map(s=>s.owned);
          neroDualTest.menuAction('left');
          const rightOnly=__dualSockets.map(s=>s.owned);
          neroDualTest.stopAll();
          return {first,both,rightOnly,stopped:__dualSockets.map(s=>s.owned)};
        }''')
        self.assertEqual(result,{'first':[True,False],'both':[True,True],'rightOnly':[False,True],'stopped':[False,False]})

    def test_missing_arm_feedback_never_displays_default_upright_pose(self):
        self.page.add_init_script('window.__initialFeedback={right:false};')
        self.page.reload()
        self.page.wait_for_function('window.neroDualTest',timeout=60000)
        result=self.page.evaluate('''() => {
          const a=neroDualTest;a.renderer.setAnimationLoop(null);
          a.updateVisuals(.025);a.updateUI();
          return {leftVisible:a.arms.left.root.visible,rightVisible:a.arms.right.root.visible,
            badge:document.getElementById('mode-badge').textContent,
            status:document.getElementById('right-status').textContent,
            joints:document.getElementById('right-joints').textContent,
            disabled:document.getElementById('start-right').disabled};
        }''')
        self.assertTrue(result['leftVisible'])
        self.assertFalse(result['rightVisible'])
        self.assertEqual(result['badge'],'1/2 ARMS WITH LIVE FEEDBACK')
        self.assertIn('No live arm feedback',result['status'])
        self.assertEqual(result['joints'],'Joint positions unavailable')
        self.assertTrue(result['disabled'])

    def test_feedback_loss_hides_model_and_reconnect_uses_measured_pose(self):
        result=self.page.evaluate('''() => {
          const a=neroDualTest,right=__dualSockets.find(s=>s.side==='right');
          clearInterval(right.timer);right.feedbackFresh=false;right.emit();
          a.updateVisuals(.025);a.updateUI();
          const hidden=!a.arms.right.root.visible;
          const preserved=a.arms.right.kinematics.q[1];
          right.q=[.1,-1.2,.3,1.4,.2,.1,.4];right.feedbackFresh=true;right.emit();
          a.updateVisuals(.001);a.updateUI();
          const restored={visible:a.arms.right.root.visible,q:[...a.arms.right.display.q],
            badge:document.getElementById('mode-badge').textContent};
          a.arms.right.feedbackAt-=301;a.updateVisuals(.025);a.updateUI();
          return {hidden,preserved,restored,expired:!a.arms.right.root.visible,
            disabled:document.getElementById('start-right').disabled,
            motionCommands:right.sent.filter(m=>['arm','reset_pose','target','gripper','open_gripper'].includes(m.type))};
        }''')
        self.assertTrue(result['hidden'])
        self.assertAlmostEqual(result['preserved'],-.3)
        self.assertTrue(result['restored']['visible'])
        self.assertEqual(result['restored']['q'],[.1,-1.2,.3,1.4,.2,.1,.4])
        self.assertEqual(result['restored']['badge'],'2/2 ARMS WITH LIVE FEEDBACK')
        self.assertTrue(result['expired'])
        self.assertTrue(result['disabled'])
        self.assertEqual(result['motionCommands'],[])

    def test_feedback_status_updates_when_page_rendering_is_paused(self):
        self.page.evaluate("__dualSockets.find(s=>s.side==='right').feedbackFresh=false")
        self.page.wait_for_function("document.getElementById('mode-badge').textContent==='1/2 ARMS WITH LIVE FEEDBACK'")
        self.assertIn('No live arm feedback',self.page.locator('#right-status').inner_text())
        self.assertEqual(self.page.locator('#right-joints').inner_text(),'Joint positions unavailable')




    def test_index_trigger_controls_gripper_with_side_grip_released(self):
        result=self.page.evaluate('''async () => {
          const T=await import('three'),a=neroDualTest;
          a.renderer.xr.setReferenceSpace({});a.rig.updateMatrixWorld(true);
          const socket=__dualSockets.find(s=>s.side==='left');socket.owned=true;socket.emit();socket.sent=[];
          const source={handedness:'left',gripSpace:'left',gamepad:{mapping:'xr-standard',
            buttons:Array.from({length:6},()=>({value:0}))}};
          const frame={getViewerPose:()=>({transform:{matrix:new T.Matrix4().toArray()}}),
            getPose:()=>({transform:{matrix:new T.Matrix4().makeTranslation(-.2,1,-.6).toArray()}})};
          let time=0;const tick=()=>{a.arms.left.client.lastGripperSend=-Infinity;
            a.processXR(frame,{visibilityState:'visible',inputSources:[source]},time+=20);};
          source.gamepad.buttons[0].value=.8;tick();
          const closed=socket.sent.filter(s=>s.type==='gripper').at(-1).closure;
          source.gamepad.buttons[0].value=0;tick();
          return {closed,opened:socket.sent.filter(s=>s.type==='gripper').at(-1).closure,
            armTargets:socket.sent.filter(s=>s.type==='target').length};
        }''')
        self.assertEqual(result,{'closed':.8,'opened':0,'armTargets':0})

    def test_turning_each_arm_keeps_left_side_and_faces_operator(self):
        result=self.page.evaluate('''async () => {
          const T=await import('three'),a=neroDualTest;
          a.rig.updateMatrixWorld(true);
          const l=new T.Vector3().setFromMatrixPosition(a.arms.left.root.matrixWorld);
          const r=new T.Vector3().setFromMatrixPosition(a.arms.right.root.matrixWorld);
          const origin=new T.Vector3().applyMatrix4(a.arms.left.root.matrixWorld);
          const forward=new T.Vector3(1,0,0).applyMatrix4(a.arms.left.root.matrixWorld).sub(origin);
          return {leftX:l.x,rightX:r.x,forwardZ:forward.z};
        }''')
        self.assertLess(result['leftX'],result['rightX'])
        self.assertGreater(result['forwardZ'],0)

    def test_menu_hover_does_not_interrupt_and_grip_blocks_menu_click(self):
        result=self.page.evaluate('''async () => {
          const T=await import('three'),a=neroDualTest;
          a.hud.visible=true;a.hud.position.set(0,0,-1);a.hud.quaternion.identity();
          const source={targetRaySpace:'ray',gamepad:{buttons:Array.from({length:6},()=>({value:0}))}};
          const frame={getPose:()=>({transform:{matrix:new T.Matrix4().toArray()}})};
          const before=__dualSockets.map(s=>s.sent.length);
          const hover=a.processMenu(frame,source,{});
          source.gamepad.buttons[1].value=1;source.gamepad.buttons[0].value=1;
          const gripping=a.processMenu(frame,source,{});
          return {hover,gripping,unchanged:__dualSockets.every((s,i)=>s.sent.length===before[i])};
        }''')
        self.assertEqual(result,{'hover':False,'gripping':False,'unchanged':True})





    def test_origin_change_with_old_browser_state_still_uses_display_protocol(self):
        result=self.page.evaluate('''() => {
          const a=neroDualTest;
          for(const s of __dualSockets){clearInterval(s.timer);s.owned=true;s.emit();s.sent=[];}
          // Reset may be arming before its state/feedback reaches the browser.
          for(const arm of Object.values(a.arms)){arm.feedbackAt-=1000;arm.state.returning_to_reset=false;}
          a.referenceSpaceReset();
          return {messages:__dualSockets.map(s=>s.sent.map(m=>m.type)),
            held:Object.values(a.arms).every(arm=>arm.client.mode==='hold'&&arm.clutch.mustRelease)};
        }''')
        self.assertEqual(result['messages'],[['display_recenter'],['display_recenter']])
        self.assertTrue(result['held'])
    def test_two_hands_grippers_and_tracking_loss_are_isolated(self):
        result=self.page.evaluate('''async () => {
          const T=await import('three'),a=neroDualTest;
          a.renderer.xr.setReferenceSpace({});a.rig.updateMatrixWorld(true);
          for(const s of __dualSockets){s.owned=true;s.emit();s.sent=[];}
          const buttons=()=>Array.from({length:6},()=>({value:0}));
          const sources=['left','right'].map(hand=>({handedness:hand,gripSpace:hand,
            gamepad:{mapping:'xr-standard',buttons:buttons()}}));
          const positions={left:new T.Vector3(-.2,1,-.6),right:new T.Vector3(.2,1,-.6)};
          const tracked={left:true,right:true};let time=0;
          const frame={getViewerPose:()=>({transform:{matrix:new T.Matrix4().toArray()}}),
            getPose:hand=>tracked[hand]?{transform:{matrix:new T.Matrix4().makeTranslation(...positions[hand].toArray()).toArray()}}:null};
          const session={visibilityState:'visible',inputSources:sources};
          const tick=()=>{for(const arm of Object.values(a.arms)){arm.client.lastSend=-Infinity;arm.client.lastGripperSend=-Infinity;}
                          a.processXR(frame,session,time+=20);};
          tick();for(const s of sources)s.gamepad.buttons[1].value=1;
          sources[0].gamepad.buttons[0].value=.25;sources[1].gamepad.buttons[0].value=.75;
          tick();const before=__dualSockets.map(s=>s.sent.filter(x=>x.type==='target').at(-1));
          positions.left.x+=.02;tick();
          const after=__dualSockets.map(s=>s.sent.filter(x=>x.type==='target').at(-1));
          const delta=(i)=>Math.hypot(...after[i].position.map((x,j)=>x-before[i].position[j]));
          sources[0].gamepad.buttons[1].value=0;tick();
          const released={left:!a.arms.left.clutch.engaged,right:a.arms.right.clutch.engaged};
          sources[0].gamepad.buttons[1].value=1;tick();tracked.left=false;tick();
          const loss={left:!a.arms.left.clutch.engaged,right:a.arms.right.clutch.engaged,
                      requiresRelease:a.arms.left.clutch.mustRelease};
          return {leftDelta:delta(0),rightDelta:delta(1),closures:__dualSockets.map(s=>s.sent.filter(x=>x.type==='gripper').at(-1).closure),released,loss};
        }''')
        self.assertAlmostEqual(result['leftDelta'],.02*(1-__import__('math').exp(-20/8)),places=8)
        self.assertAlmostEqual(result['rightDelta'],0,places=8)
        self.assertEqual(result['closures'],[.25,.75])
        self.assertEqual(result['released'],{'left':True,'right':True})
        self.assertEqual(result['loss'],{'left':True,'right':True,'requiresRelease':True})


    def test_y_b_reset_once_require_release_and_keep_ownership(self):
        result=self.page.evaluate('''async () => {
          const T=await import('three'),a=neroDualTest;
          a.renderer.xr.setReferenceSpace({});a.rig.updateMatrixWorld(true);
          const sources=['left','right'].map(hand=>({handedness:hand,gripSpace:hand,
            gamepad:{mapping:'xr-standard',buttons:Array.from({length:6},()=>({value:0}))}}));
          const tracked={left:true,right:true};let time=0;
          const frame={getViewerPose:()=>({transform:{matrix:new T.Matrix4().toArray()}}),
            getPose:hand=>tracked[hand]?{transform:{matrix:new T.Matrix4().makeTranslation(hand==='left'?-.2:.2,1,-.6).toArray()}}:null};
          const session={visibilityState:'visible',inputSources:sources};
          const tick=()=>{for(const arm of Object.values(a.arms))arm.client.lastSend=-Infinity;
                          a.processXR(frame,session,time+=20);};
          const count=(side,type)=>__dualSockets.find(s=>s.side===side).sent.filter(m=>m.type===type).length;
          sources.forEach(s=>s.gamepad.buttons[5].value=1);tick();
          const heldAtStartup=count('left','reset_pose')+count('right','reset_pose');
          sources.forEach(s=>s.gamepad.buttons[5].value=0);tick();
          sources[0].gamepad.buttons[1].value=1;sources[0].gamepad.buttons[5].value=1;
          tick();tick();tick();
          const leftArmedOnce=count('left','reset_pose')===1&&count('right','reset_pose')===0;
          const gripMustRelease=count('left','target')===0;
          sources[0].gamepad.buttons[1].value=0;tick();sources[0].gamepad.buttons[1].value=1;tick();
          const followsAfterRelease=count('left','target')>0;
          tracked.right=false;sources[1].gamepad.buttons[5].value=1;tick();
          tracked.right=true;tick();const noUntrackedStart=count('right','reset_pose')===0;
          sources[1].gamepad.buttons[5].value=0;tick();sources[1].gamepad.buttons[5].value=1;tick();
          const rightArmed=count('right','reset_pose')===1;
          sources[0].gamepad.buttons[5].value=0;tick();
          sources[0].gamepad.buttons[5].value=1;tick();tick();
          return {heldAtStartup,leftArmedOnce,gripMustRelease,followsAfterRelease,noUntrackedStart,rightArmed,
                  leftResetTwice:count('left','reset_pose')===2&&__dualSockets[0].owned,rightStillArmed:__dualSockets[1].owned};
        }''')
        self.assertEqual(result.pop('heldAtStartup'),0)
        self.assertTrue(all(result.values()),result)


if __name__=='__main__':unittest.main()
