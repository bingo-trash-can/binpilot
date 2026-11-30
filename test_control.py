"""Control leases, all manual directions and HTTP-to-production-loop integration with fake hardware."""
import json
import re
import shutil
import subprocess
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.request import Request, urlopen

import numpy as np
from control import Controls
from preview import Preview
from start_pi import Console


class ControlTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which('node'), 'Optional JavaScript syntax check requires Node on the development machine')
    def test_embedded_browser_scripts_parse(self):
        from start_pi import PAGE as console_page
        from preview import PAGE as preview_page
        from tuning import FORM
        for source in (Path(__file__).parent/'web').glob('*.js'):
            result = subprocess.run(['node','--check',str(source)],text=True,capture_output=True)
            self.assertEqual(result.returncode,0,result.stderr)
        for html in (console_page, preview_page.decode(), FORM):
            for script in re.findall(r'<script>(.*?)</script>', html, re.S):
                result = subprocess.run(['node', '--check'], input=script, text=True, capture_output=True)
                self.assertEqual(result.returncode, 0, result.stderr)

    def test_identical_camera_serials_use_distinct_port_paths(self):
        paths = ['/dev/v4l/by-path/usb-left-video-index0', '/dev/v4l/by-path/usb-right-video-index0']
        with patch('start_pi.glob.glob', return_value=paths) as listing, \
                patch('start_pi.serial.tools.list_ports.comports', return_value=[]):
            self.assertEqual(Console.devices()['cameras'], paths)
            listing.assert_called_once_with('/dev/v4l/by-path/*usb*-video-index0')

    def test_camera_aliases_are_deduplicated(self):
        with patch('start_pi.glob.glob', return_value=['/usb-a','/usbv2-a']), \
                patch('start_pi.os.path.realpath', return_value='/dev/video0'), \
                patch('start_pi.serial.tools.list_ports.comports', return_value=[]):
            self.assertEqual(Console.devices()['cameras'], ['/usb-a'])

    def test_start_stop_expiry_and_no_resurrection(self):
        control = Controls(True)
        drive = dict(type='drive', vx=.1, vy=.2, frame='body')
        self.assertEqual(control.select(drive), {'type': 'stop'})
        with patch('control.time.monotonic', return_value=10):
            control.update({'action': 'auto'})
            self.assertEqual(control.select(drive), drive)
        with patch('control.time.monotonic', return_value=11):
            control.update({'action': 'heartbeat'})
            self.assertEqual(control.select(drive), {'type': 'stop'})
        control.update({'action': 'jog', 'vx': -.1, 'vy': .1, 'omega': -15})
        self.assertEqual(control.select(drive)['omega'], -15)
        control.update({'action': 'stop'})
        self.assertEqual(control.select(drive), {'type': 'stop'})

    def test_other_browser_cannot_extend_lease(self):
        control = Controls(True)
        with patch('control.time.monotonic', return_value=10):
            control.update({'action':'auto', 'client':'one'})
        with patch('control.time.monotonic', return_value=10.5):
            control.update({'action':'heartbeat', 'client':'two'})
        with patch('control.time.monotonic', return_value=10.7):
            self.assertEqual(control.select({'type':'drive'}), {'type':'stop'})

    def test_all_manual_directions(self):
        control = Controls()
        for x,y,yaw in [(x,y,0) for x,y in ((.1,0),(-.1,0),(0,.1),(0,-.1),(.1,.1),(-.1,.1),(.1,-.1),(-.1,-.1))]+[(0,0,15),(0,0,-15)]:
            control.update(dict(action='jog',vx=x,vy=y,omega=yaw))
            self.assertEqual(control.select({}),dict(type='drive',vx=x,vy=y,omega=yaw,frame='body'))

    def test_autonomous_mode_survives_browser_loss_but_stops_on_stale_frames(self):
        control = Controls(True, autonomous=True)
        drive = dict(type='drive', vx=.1, vy=0, frame='body')
        control.update({'action':'auto'})
        with patch('control.time.monotonic', return_value=1e12):
            self.assertEqual(control.select(drive),drive)
            self.assertEqual(control.select(drive,fresh=False),{'type':'stop'})
            self.assertEqual(control.select(drive),drive)
            control.update({'action':'stop'})
            self.assertEqual(control.select(drive),{'type':'stop'})
        control.update({'action':'jog','vx':.1})
        with patch('control.time.monotonic', return_value=1e12):
            self.assertEqual(control.select(drive),{'type':'stop'})

    def test_missing_devices_retry_only_when_start_requested(self):
        console = Console()
        console.desired_running = True
        with patch.object(console,'start',side_effect=OSError('not connected')) as start:
            console.maintain()
            self.assertEqual(start.call_count,1)
            self.assertIn('not connected',console.error)
            console.maintain()
            self.assertEqual(start.call_count,1)
            console.stop_motion()
            console.retry_at = 0
            console.maintain()
            self.assertEqual(start.call_count,1)

    def test_invalid_motion_and_monocular_auto(self):
        control = Controls()
        for data in ({'action':'auto'}, {'action':'jog','vx':float('nan')},
                     {'action':'jog','vx':.3,'vy':.3}, {'action':'jog','omega':31},
                     {'action':'jog','vx':True}):
            with self.subTest(data=data), self.assertRaises(ValueError):
                control.update(data)

    def test_camera_loss_and_shutdown_cancel_motion(self):
        control = Controls(True)
        control.update({'action':'jog', 'vx':.1})
        self.assertEqual(control.select({}, fresh=False), {'type':'stop'})
        control.update({'action':'auto'})
        control.shutdown.set()
        self.assertEqual(control.select({'type':'drive'}), {'type':'stop'})

    def test_web_console_uses_production_loop_and_stops(self):
        class Camera:
            def set(self, *args): pass
            def read(self):
                time.sleep(.02)
                return True, np.zeros((480,640,3),np.uint8)
            def release(self): pass
        class Brain:
            packets = []
            def __init__(self, host, port, device, journal, fallback):
                self.journal = journal
            def request(self, kind, **fields):
                packet = dict(version=1,type=kind,**fields)
                self.packets.append(packet)
                self.journal.sent(packet)
                return dict(version=1,ok=True,body_velocity=[.07,-.02],omega=2)
            def close(self): pass
        with tempfile.TemporaryDirectory() as directory, \
                patch('start_pi.Path', side_effect=lambda p: Path(directory)/p), \
                patch('start_pi.parse_args') as parse, \
                patch('binpilot.cv2.VideoCapture', return_value=Camera()), \
                patch('binpilot.Brain', Brain):
            from binpilot import parse_args
            from rig import save_rig, default_rig
            save_rig(Path(directory)/'rig.json', default_rig())
            args = parse_args(['--webcam','0','--serial','fake'])
            args.calibration = str(Path(directory)/'rig.json')
            args.command_log = None
            parse.return_value = args
            console = Console()
            monitor = Preview(0, console=console)
            console.monitor = monitor
            base = 'http://127.0.0.1:'+str(monitor.server.server_port)
            def post(path, data):
                request = Request(base+path,json.dumps(data).encode(),
                                  {'X-BinPilot':'tuning','Content-Type':'application/json'})
                with urlopen(request, timeout=3) as response:
                    return json.load(response)
            try:
                post('/connect',dict(left='0',right='',serial='fake',dry=False,fallback=True))
                deadline = time.monotonic()+2
                while not monitor.latest and time.monotonic()<deadline:
                    time.sleep(.02)
                self.assertIsNotNone(monitor.latest, console.error)
                post('/control',dict(action='jog',vx=.15))
                deadline=time.monotonic()+1
                while not any(p['type']=='drive' for p in Brain.packets) and time.monotonic()<deadline:
                    time.sleep(.02)
                self.assertTrue(any(p.get('vx')==.15 for p in Brain.packets))
                with urlopen(base+'/status') as response:
                    status=json.load(response)
                self.assertEqual(status['reply']['body_velocity'],[.07,-.02])
                with urlopen(base+'/frame.jpg') as response:
                    self.assertTrue(response.read().startswith(b'\xff\xd8'))
                post('/limits',dict(rim=.75,speed=.4))
                self.assertEqual(console.args.max_speed,.4)
                self.assertEqual(console.args.rim,.75)
                self.assertEqual(console.controls.mode,'observe')
                self.assertEqual(console.selected['speed'],.4)
                post('/disconnect',{})
                self.assertEqual(Brain.packets[-1]['type'],'stop')
                self.assertFalse(console.worker.is_alive())
                with urlopen(base+'/') as response:
                    self.assertIn(b'id="start"',response.read())
            finally:
                console.handle('/disconnect',{})
                monitor.close()
