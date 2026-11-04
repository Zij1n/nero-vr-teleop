"""Exercise the real browser modules with official assets and synthetic XR poses."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import unittest
import urllib.request

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]


class BrowserTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        cls.url = f'http://127.0.0.1:{port}'
        cls.server = subprocess.Popen([sys.executable, str(ROOT / 'serve.py'), '--port', str(port)],
                                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(100):
            try:
                urllib.request.urlopen(cls.url + '/health', timeout=1).close()
                break
            except OSError:
                time.sleep(0.05)
        cls.pw = sync_playwright().start()
        cls.browser = cls.pw.chromium.launch(
            executable_path=os.environ.get('CHROME_PATH', '/usr/bin/google-chrome'),
            headless=True, args=['--no-sandbox', '--enable-unsafe-swiftshader',
                                 '--use-gl=angle', '--use-angle=swiftshader'])
        cls.page = cls.browser.new_page(viewport={'width': 1440, 'height': 1000})
        cls.errors = []
        cls.page.on('pageerror', lambda error: cls.errors.append(str(error)))
        cls.page.goto(cls.url + '/?test=1')
        cls.page.wait_for_function('window.neroTest', timeout=60000)
        # Numerical regressions are deterministic and don't depend on headless FPS.
        cls.page.evaluate('neroTest.renderer.setAnimationLoop(null); neroTest.detachRemote()')

    @classmethod
    def tearDownClass(cls):
        cls.browser.close()
        cls.pw.stop()
        cls.server.terminate()
        cls.server.wait(timeout=10)

    def setUp(self):
        self.page.evaluate('neroTest.home()')

    def test_official_model_and_loading(self):
        result = self.page.evaluate('''() => ({
            joints: neroTest.kinematics.model.armJoints,
            revision: neroTest.kinematics.model.revision,
            limits: neroTest.kinematics.arm.map(j=>j.limit),
            hidden: document.getElementById('loading').hidden,
            alpha: neroTest.renderer.getClearAlpha()
        })''')
        self.assertEqual(result['joints'], [f'joint{i}' for i in range(1, 8)])
        self.assertEqual(result['revision'], '680fa925cd00db7e2628563d2edc5540963045de')
        self.assertAlmostEqual(result['limits'][5]['lower'], -0.7330383)
        self.assertAlmostEqual(result['limits'][5]['upper'], 0.8726646)
        self.assertTrue(result['hidden'])
        self.assertEqual(result['alpha'], 0)
        self.assertFalse(self.errors)

    def test_forward_kinematics_and_gripper(self):
        data = self.page.evaluate('''() => {
          const k=neroTest.kinematics;
          const zero=k.forward(Array(7).fill(0));
          const open=k.forward(k.q,0), closed=k.forward(k.q,1);
          const gap=fk=>new THREE.Vector3().setFromMatrixPosition(fk.frames.get('gripper_link1'))
              .distanceTo(new THREE.Vector3().setFromMatrixPosition(fk.frames.get('gripper_link2')));
          return {zero:zero.position.toArray(),home:k.forward().position.toArray(),gapOpen:gap(open),gapClosed:gap(closed)};
        }'''.replace('() => {', 'async () => { const THREE = await import("three");', 1))
        # Independent reference: multiplication of the pinned URDF transforms.
        for actual, expected in zip(data['zero'], [0, 0, 0.93501]):
            self.assertAlmostEqual(actual, expected, places=5)
        for actual, expected in zip(data['home'], data['zero']):
            self.assertAlmostEqual(actual, expected, places=8)
        self.assertAlmostEqual(data['gapOpen'], 0.1, places=7)
        self.assertAlmostEqual(data['gapClosed'], 0, places=7)

    def test_zero_home_resets_joints_target_and_clutch(self):
        data = self.page.evaluate('''() => {
          const k=neroTest.kinematics;
          const configured=[...k.model.home];
          k.q=[.1,-.5,.2,-.6,.1,.2,.3]; k.gripper=.8;
          neroTest.home();
          return {configured,q:k.q,gripper:k.gripper,engaged:neroTest.clutch.engaged,
            mustRelease:neroTest.clutch.mustRelease,
            targetError:k.forward().position.distanceTo(neroTest.target.position)};
        }''')
        self.assertEqual(data['configured'], [0] * 7)
        self.assertEqual(data['q'], [0] * 7)
        self.assertEqual(data['gripper'], 0)
        self.assertFalse(data['engaged'])
        self.assertFalse(data['mustRelease'])
        self.assertAlmostEqual(data['targetError'], 0)



    def test_real_xr_handler_with_synthetic_frames(self):
        data = self.page.evaluate('''async () => {
          const T=await import('three'), api=neroTest;
          api.renderer.xr.setReferenceSpace({});
          const buttons=()=>Array.from({length:6},()=>({value:0}));
          const right={handedness:'right',gripSpace:'right',gamepad:{mapping:'xr-standard',buttons:buttons()}},
            left={handedness:'left',gripSpace:'left',targetRaySpace:'ray',gamepad:{mapping:'xr-standard',buttons:buttons(),axes:[0,0,0,0]}};
          let rightPosition=new T.Vector3(0,1,-.5),tracked=true,time=0;
          const matrix=p=>new T.Matrix4().makeTranslation(...p.toArray()).toArray();
          const frame={getViewerPose:()=>({transform:{matrix:new T.Matrix4().toArray()}}),getPose:(space)=>
            space==='right' ? (tracked?{transform:{matrix:matrix(rightPosition)}}:null):null};
          const session={visibilityState:'visible',inputSources:[left,right]};
          const tick=()=>{api.setXRState({placed:true,placing:false,time});time+=14;api.processXR(frame,session,time)};
          tick();right.gamepad.buttons[1].value=1;tick();
          const before=api.kinematics.forward();
          rightPosition.z-=.025;right.gamepad.buttons[0].value=.6;tick();
          const delta=api.target.position.x-before.position.x, closure=api.kinematics.gripper;
          tracked=false;tick();const lost=!api.clutch.engaged;
          tracked=true;tick();const blocked=!api.clutch.engaged;
          right.gamepad.buttons[1].value=0;tick();right.gamepad.buttons[1].value=1;tick();
          const recovered=api.clutch.engaged;
          right.gamepad.buttons[5].value=1;tick();const frozen=!api.clutch.engaged;
          right.gamepad.buttons[5].value=0;right.gamepad.buttons[1].value=0;tick();
          left.gamepad.buttons[4].value=1;tick();const placing=api.getState().placing;
          return {delta,closure,lost,blocked,recovered,frozen,placing};
        }''')
        # The requested 180° base turn reverses world-forward in base coordinates.
        self.assertAlmostEqual(data['delta'], -0.025, places=8)
        self.assertAlmostEqual(data['closure'], 0.6)
        for key in ['lost', 'blocked', 'recovered', 'frozen', 'placing']:
            self.assertTrue(data[key], key)

    def test_real_trigger_sends_command_without_faking_measured_gripper(self):
        result=self.page.evaluate('''async () => {
          const T=await import('three'), api=neroTest;
          const original={modeName:api.motion.modeName,ready:api.motion.ready,
            hardware:api.motion.hardware,hold:api.motion.hold,follow:api.motion.follow};
          const originalGripper=api.kinematics.gripper;
          try {
          api.detachRemote(); api.motion.modeName='real'; api.motion.ready=true;
          api.motion.hardware={owned_by_this_client:true};
          api.motion.hold=()=>{};
          let requested=null;
          api.motion.follow=(pose,closure)=>{requested=closure};
          api.kinematics.gripper=.3;
          api.renderer.xr.setReferenceSpace({});
          const right={handedness:'right',gripSpace:'right',gamepad:{mapping:'xr-standard',
            buttons:Array.from({length:6},()=>({value:0}))}};
          const matrix=new T.Matrix4().makeTranslation(0,1,-.5).toArray();
          const frame={getViewerPose:()=>({transform:{matrix:new T.Matrix4().toArray()}}),
            getPose:()=>({transform:{matrix}})};
          const session={visibilityState:'visible',inputSources:[right]};
          api.setXRState({placed:true,placing:false,time:0});api.processXR(frame,session,14);
          right.gamepad.buttons[1].value=1;right.gamepad.buttons[0].value=1;
          api.processXR(frame,session,28);
          return {requested,measured:api.kinematics.gripper};
          } finally {
            Object.assign(api.motion,original);
            api.kinematics.gripper=originalGripper;
          }
        }''')
        self.assertEqual(result['requested'],1)
        self.assertEqual(result['measured'],.3)

    def test_ui_gripper_modes_and_simulated_export(self):
        self.page.locator('#gripper').evaluate('(el)=>{el.value=".4";el.dispatchEvent(new Event("input"))}')
        self.assertAlmostEqual(self.page.evaluate('neroTest.kinematics.gripper'), 0.4)
        self.page.locator('#rotate').click()
        self.assertIn('selected', self.page.locator('#rotate').get_attribute('class'))
        self.page.locator('#translate').click()
        with self.page.expect_download() as info:
            self.page.locator('#export').click()
        data = json.loads(Path(info.value.path()).read_text())
        self.assertTrue(data['simulation_only'])
        self.assertEqual(len(data['joint_positions_rad']), 7)
        self.assertEqual(data['schema'], 'nero-virtual-pose/v1')
        self.page.locator('#home').click()
        self.assertEqual(self.page.evaluate('neroTest.kinematics.gripper'), 0)
        self.assertFalse(self.errors)

    def test_table_placement_and_head_heading(self):
        data = self.page.evaluate('''async () => {
          const T=await import('three'),api=neroTest;
          api.renderer.xr.setReferenceSpace({});
          const buttons=Array.from({length:6},()=>({value:0}));
          const left={handedness:'left',targetRaySpace:'ray',gamepad:{mapping:'xr-standard',buttons,axes:[0,0,0,0]}};
          const ray=new T.Matrix4().compose(new T.Vector3(.2,1.1,-.3),
            new T.Quaternion().setFromAxisAngle(new T.Vector3(1,0,0),-Math.PI/4),new T.Vector3(1,1,1));
          const head=new T.Matrix4().compose(new T.Vector3(0,1.6,0),
            new T.Quaternion().setFromAxisAngle(new T.Vector3(0,1,0),Math.PI/2),new T.Vector3(1,1,1));
          const frame={getViewerPose:()=>({transform:{matrix:head.toArray()}}),getPose:()=>({transform:{matrix:ray.toArray()}})};
          const session={visibilityState:'visible',inputSources:[left]};
          api.setXRState({placed:false,placing:true,time:0,firstFrame:true});
          api.processXR(frame,session,14);
          const preview=api.getState();
          buttons[0].value=1;
          api.setXRState({placed:false,placing:true,time:14});api.processXR(frame,session,28);
          const committed=api.getState();
          return {preview,committed};
        }''')
        self.assertTrue(data['preview']['placing'])
        for actual, expected in zip(data['preview']['basePosition'], [0.2, 0.75, -0.65]):
            self.assertAlmostEqual(actual, expected, places=7)
        self.assertAlmostEqual(data['preview']['mountYaw'], -1.57079632679)
        self.assertTrue(data['committed']['placed'])
        self.assertFalse(data['committed']['placing'])
        self.assertFalse(data['committed']['following'])

    def test_placement_can_be_confirmed_without_a_left_ray(self):
        data = self.page.evaluate('''async () => {
          const T=await import('three'), api=neroTest;
          api.renderer.xr.setReferenceSpace({});
          const buttons=Array.from({length:6},()=>({value:0}));
          const right={handedness:'right',gripSpace:'right',gamepad:{mapping:'xr-standard',buttons}};
          const frame={getViewerPose:()=>({transform:{matrix:new T.Matrix4().toArray()}}),getPose:()=>null};
          const session={visibilityState:'visible',inputSources:[right]};
          api.setXRState({placed:false,placing:true,time:0});api.processXR(frame,session,14);
          buttons[4].value=1;
          api.setXRState({placed:false,placing:true,time:14});api.processXR(frame,session,28);
          return api.getState();
        }''')
        self.assertTrue(data['placed'])
        self.assertFalse(data['placing'])
        self.assertFalse(data['following'])

    def test_reference_reset_does_not_reopen_placement(self):
        data = self.page.evaluate('''() => {
          neroTest.setXRState({placed:true,placing:false,time:0});
          neroTest.handleReferenceReset();
          return {...neroTest.getState(),mustRelease:neroTest.clutch.mustRelease};
        }''')
        self.assertTrue(data['placed'])
        self.assertFalse(data['placing'])
        self.assertFalse(data['following'])
        self.assertFalse(data['mustRelease'])

    def test_xr_session_rejection_keeps_desktop_available(self):
        page = self.browser.new_page()
        page.add_init_script('''Object.defineProperty(navigator,'xr',{value:{
          isSessionSupported:async()=>true,
          requestSession:async()=>{throw new Error('Immersive session denied for test');},
          addEventListener:()=>{}, removeEventListener:()=>{}
        }});''')
        try:
            page.goto(self.url + '/?test=1')
            page.wait_for_function('window.neroTest')
            page.locator('#enter-xr').click()
            page.wait_for_function("document.getElementById('xr-status').textContent.includes('denied for test')")
            self.assertFalse(page.evaluate("document.body.classList.contains('xr-active')"))
            page.locator('#home').click()
            self.assertFalse(page.evaluate('neroTest.getState().following'))
        finally:
            page.close()

    def test_headset_menu_raycast_and_real_start_gates(self):
        data = self.page.evaluate('''async () => {
          const T=await import('three'), api=neroTest, m=api.motion;
          const original={send:m.send,modeName:m.modeName,hardware:m.hardware,ready:m.ready};
          const sent=[]; m.send=(type,extra)=>sent.push({type,...extra});
          m.modeName='real'; m.hardware={owned_by_this_client:false,
            start_blockers:['Physical arm reports EMERGENCY STOP']}; m.ready=true;
          api.setXRState({placed:true,placing:false,time:0});
          api.hud.visible=true; api.hud.position.set(0,0,-1); api.hud.quaternion.identity();
          try {
            api.runHUDAction('start'); const blocked=sent.length===0;
            const noExtraSteps=api.hudButtons().every(b=>!['align','mode'].includes(b.id));
            const noExtraElements=!document.getElementById('practice-mode')&&!document.getElementById('confirm-alignment');
            m.hardware.start_blockers=[];
            const b=api.hudButtons().find(b=>b.id==='start');
            const target=new T.Vector3(((b.x+b.width/2)/1000-.5)*.66,
              (.5-(b.y+b.height/2)/570)*.3762,-1);
            const matrix=new T.Matrix4().makeRotationFromQuaternion(new T.Quaternion()
              .setFromUnitVectors(new T.Vector3(0,0,-1),target.normalize()));
            const hit=api.processMenu({getPose:()=>({transform:{matrix:matrix.toArray()}})},
              {targetRaySpace:'ray'},{},true);
            const started=sent.some(s=>s.type==='arm');
            m.hardware.owned_by_this_client=true;
            api.runHUDAction('start'); const stopped=sent.some(s=>s.type==='disarm');
            api.recenterArm();
            return {blocked,hit,noExtraSteps,noExtraElements,started,stopped,
              following:api.getState().following};
          } finally {Object.assign(m,original);api.hud.visible=false;}
        }''')
        for key in ['blocked','hit','noExtraSteps','noExtraElements','started','stopped']:
            self.assertTrue(data[key],key)
        self.assertFalse(data['following'])

    def test_server_health_and_module_headers(self):
        health = json.load(urllib.request.urlopen(self.url + '/health'))
        self.assertEqual(health['mode'], 'simulation')
        self.assertFalse(health['hardware_connected'])
        self.assertEqual(health['solver'], 'nero-ipopt-ruckig-v1')
        response = urllib.request.urlopen(self.url + '/app.js')
        self.assertIn('javascript', response.headers['Content-Type'])
        self.assertEqual(response.headers['Permissions-Policy'], 'xr-spatial-tracking=(self)')

    def test_freeze_cancels_homing_even_from_hold_mode(self):
        result=self.page.evaluate('''() => {
          const m=neroTest.motion, original={send:m.send,mode:m.mode};
          const sent=[];m.send=type=>sent.push(type);m.mode='hold';
          try {
            m.onState({homing:true});
            neroTest.hold('Frozen');
            return sent;
          } finally {m.onState({homing:false});Object.assign(m,original);}
        }''')
        self.assertEqual(result,['hold'])

    def test_clear_estop_uses_single_confirmation_click(self):
        result=self.page.evaluate('''async () => {
          const T=await import('three'),api=neroTest,m=api.motion;
          const original={send:m.send,modeName:m.modeName,hardware:m.hardware,ready:m.ready};
          const sent=[];m.send=(type,extra)=>{m.sequence++;sent.push({type,...extra});};
          m.ready=true;m.modeName='real';m.hardware={armed:false,reset_blockers:[]};
          api.hud.visible=true;api.hud.position.set(0,0,-1);api.hud.quaternion.identity();
          let matrix;
          const aim=id=>{
            const b=api.hudButtons().find(b=>b.id===id);
            const target=new T.Vector3(((b.x+b.width/2)/1000-.5)*.66,
              (.5-(b.y+b.height/2)/570)*.3762,-1);
            matrix=new T.Matrix4().makeRotationFromQuaternion(new T.Quaternion()
              .setFromUnitVectors(new T.Vector3(0,0,-1),target.normalize())).toArray();
          };
          const frame={getPose:()=>({transform:{matrix}})},right={targetRaySpace:'ray'};
          const click=pressed=>api.processMenu(frame,right,{},pressed);
          try {
            aim('clear-estop');click(true);
            const warned=!document.getElementById('reset-warning').hidden;
            aim('reset-confirm');click(false);
            const requiresConfirmation=!sent.some(s=>s.type==='clear_estop');
            click(true); // The confirmation click sends immediately; no timer.
            api.runHUDAction('reset-confirm');api.runHUDAction('start');
            return {warned,requiresConfirmation,resets:sent.filter(s=>s.type==='clear_estop'),
              automaticStart:sent.some(s=>s.type==='arm')};
          } finally {
            m.onState({hardware:{resetting:false,last_reset:{cleared:true,timestamp:123}}});
            api.cancelResetDialog();api.hud.visible=false;Object.assign(m,original);
          }
        }''')
        self.assertTrue(result['warned'])
        self.assertTrue(result['requiresConfirmation'])
        self.assertEqual(len(result['resets']),1)
        self.assertTrue(result['resets'][0]['arm_supported'])
        self.assertTrue(result['resets'][0]['area_clear'])
        self.assertFalse(result['automaticStart'])


if __name__ == '__main__':
    unittest.main()
