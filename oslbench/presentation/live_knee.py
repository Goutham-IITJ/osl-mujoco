"""Two stable browser views of one live independent simulation."""
from collections import deque
import math
from oslbench.presentation.replay import ReplayWebDashboard

# title, unit, category, signal keys. Only the angle comparison overlays signals.
GROUPS = [
 ('Knee drive torque', 'Nm', 'Torques', ['knee_drive_torque_Nm']),
 ('Actuator electromagnetic torque', 'Nm', 'Torques', ['actuator_torque_Nm']),
 ('Belt torque at actuator', 'Nm', 'Torques', ['belt_actuator_torque_Nm']),
 ('Actuator friction torque', 'Nm', 'Torques', ['friction_torque_Nm']),
 ('Belt deflection', 'rad', 'Belt', ['belt_deflection_rad']),
 ('Belt stiffness', 'Nm/rad', 'Belt', ['belt_stiffness_Nm_per_rad']),
 ('Belt energy', 'J', 'Belt', ['belt_energy_J']),
 ('Requested current', 'A', 'Current', ['current_requested_A']),
 ('Applied current', 'A', 'Current', ['current_applied_A']),
 ('Modelled current', 'A', 'Current', ['current_modelled_A']),
 ('Rotor equivalent layer current', 'A', 'Current', ['layer_current_A']),
 ('Proportional contribution', 'A', 'PID', ['pid_p_A']),
 ('Integral contribution', 'A', 'PID', ['pid_i_A']),
 ('Derivative contribution', 'A', 'PID', ['pid_d_A']),
 ('Simulated knee angle', 'degrees', 'Motion', ['sim_angle_deg']),
 ('Simulation target error', 'degrees', 'Motion', ['sim_tracking_error_deg']),
 ('Knee velocity', 'rad/s', 'Motion', ['knee_velocity_rad_s']),
 ('Actuator velocity', 'rad/s', 'Motion', ['actuator_velocity_rad_s']),
 ('Actuator angle', 'rad', 'Motion', ['actuator_angle_rad']),
]

from pathlib import Path
PAGE = Path(__file__).with_name('live_knee.html').read_text(encoding='utf-8')


class Presentation:
    def __init__(self, meta):
        self.meta=meta; self.comparison=deque(maxlen=2000); self.telemetry=deque(maxlen=2000)
        self.stop_requested=False; self.output_dir=''; self.count=0; self.valid=0; self.square=0.; self.peak=0.; self.status='WAITING'
        self.assumptions='Knee gains; C feedback; 200 Hz; provisional 0.5701 Nm/A; initial velocity/belt deflection zero'

    def key(self, key):
        if key == 'stop-recording':
            self.stop_requested = True

    def add(self, row):
        self.comparison.append(row); self.count+=1
        if row['difference_deg'] is not None:
            self.valid+=1; self.square+=row['difference_deg']**2
            self.peak=max(self.peak,abs(row['difference_deg']))

    def snapshot(self):
        def thin(rows):
            rows=list(rows)
            return rows[::max(1,len(rows)//200)]+([rows[-1]] if rows else [])
        return dict(output_dir=self.output_dir,status=self.status,source=self.meta['source'],session=self.meta['session_id'],
            assumptions=self.assumptions, comparison=thin(self.comparison),telemetry=thin(self.telemetry),
            metrics=dict(comparison_samples=self.count,valid_pairs=self.valid,
                RMS_sim_minus_hardware_deg=math.sqrt(self.square/self.valid) if self.valid else None,
                peak_abs_sim_minus_hardware_deg=self.peak if self.valid else None))


def dashboard(presentation,port,mode,other_port,open_browser):
    import json
    dash=ReplayWebDashboard(presentation,port,open_browser=False)
    dash.html=PAGE.replace('MODE',json.dumps(mode)).replace('OTHER',json.dumps(f'http://127.0.0.1:{other_port}/')).replace('GROUPS',json.dumps(GROUPS)).encode()
    if open_browser: dash._open()
    return dash
