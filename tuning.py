"""Browser-controlled camera tuning with a fixed output path."""
import threading

from rig import build_rig, save_rig


FORM = """
<section id="tuning" hidden><h2>Camera tuning</h2>
<p>Keep the rig still. Geometry below estimates intrinsics from field of view and assumes zero
lens distortion. Verify distance with a tape measure. Settings apply immediately and save on the Pi.</p>
<form id="rig"><div id="fields"></div><button>Apply and save</button></form>
<p id="saved"></p></section>
<script>
const labels={
baseline:'Lens-center spacing (m)',height:'Lens height above floor (m)',
forward:'Lens position forward of bin center (m)',pitch:'Camera pitch up (degrees)',
left_yaw:'Left camera yaw left (degrees)',right_yaw:'Right camera yaw left (degrees)',
left_fov:'Left horizontal FOV after rotation (degrees)',right_fov:'Right horizontal FOV after rotation (degrees)',
left_rotation:'Left clockwise image rotation',right_rotation:'Right clockwise image rotation',
max_skew_ms:'Maximum corrected delivery skew (ms)',right_delay_ms:'Right delivery delay to subtract (ms)'};
async function initTuning(){
 const r=await fetch('/settings');if(!r.ok)return;
 const data=await r.json();document.getElementById('tuning').hidden=false;
 for(const [key,label] of Object.entries(labels)){
  const row=document.createElement('label');row.textContent=label+' ';
  const input=document.createElement(key.endsWith('rotation')?'select':'input');
  input.name=key;
  if(key.endsWith('rotation')){
   for(const angle of [0,90,180,270])input.add(new Option(angle+' degrees',angle));
  }else{input.type='number';input.step='any';input.required=true;}
  input.value=data[key];row.append(input);document.getElementById('fields').append(row);
 }
}
document.getElementById('rig').onsubmit=async e=>{
 e.preventDefault();const data=Object.fromEntries([...new FormData(e.target)].map(([k,v])=>[k,Number(v)]));
 const result=await fetch('/settings',{method:'POST',headers:{'Content-Type':'application/json','X-BinPilot':'tuning'},body:JSON.stringify(data)});
 const reply=await result.json();document.getElementById('saved').textContent=reply.message||reply.error;
};initTuning();
</script>
"""


class Tuner:
    """Validate and atomically persist approximate geometry while tracking live-update versions."""
    def __init__(self, path, calibration):
        """Require editable approximate calibration; measured calibrations remain read-only here."""
        if "tuning" not in calibration:
            raise ValueError("Measured calibration has no approximate tuning controls. Use a new --calibration file for --tune.")
        self.path = path
        self.calibration = calibration
        self.lock = threading.Lock()
        self.version = 0

    def settings(self):
        """Return a locked copy of the browser-editable settings."""
        with self.lock:
            return dict(self.calibration["tuning"])

    def update(self, settings):
        """Build and save validated geometry, then increment the version consumed by the camera loop."""
        with self.lock:
            updated = build_rig(dict(settings), self.calibration)
            save_rig(self.path, updated)
            self.calibration = updated
            self.version += 1
        return {"message": "Saved. New settings are applied to the next frames."}
