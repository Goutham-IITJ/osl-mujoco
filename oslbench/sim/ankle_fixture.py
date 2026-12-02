"""Ankle fixture context using the existing PID, current conversion and drivetrain."""
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import mujoco
from oslbench.sim.live_knee import LiveKnee
from oslbench.sim.knee_fixture import FixtureSimulation
from oslbench.control.current import ConversionAudit, CurrentLimits, PIDGains, ANKLE_PAPER_CAD_BELT, CAD_BELT_RATIO
from oslbench.control.gait import JointCurrentConfig, make_gait_source
from oslbench.control.compliance import DrivetrainLayer


class AnkleFixtureReplay(LiveKnee):
    joint_name='ankle'

    @staticmethod
    def prepare(feedback='legacy'):
        path=Path(__file__).resolve().parents[2]/'models/osl_v2_ankle_fixture_with_foot.xml'
        m=mujoco.MjModel.from_xml_path(str(path))
        if (m.nq,m.nv,m.nu)!=(1,1,1) or abs(m.opt.timestep-.0005)>1e-12:
            raise ValueError('Ankle fixture structure/timestep changed')
        m.joint('ankle')
        b=SimpleNamespace(model=m,data=mujoco.MjData(m),path=str(path),timestep=float(m.opt.timestep))
        limits=CurrentLimits(sim_clip_A=60.)
        params=ANKLE_PAPER_CAD_BELT
        audit=ConversionAudit(.5701,'script','Hardware CSV torque/current slope; output-shaft interpretation provisional',
                              CAD_BELT_RATIO,'CAD 50/11; fitted drivetrain terms transferred assumptions',params,limits)
        cfg=JointCurrentConfig('ankle',PIDGains(2.,0.,.075,encoder_to_motor_sign=1),limits,1,
            'MuJoCo positive ankle angle mapped provisionally to displayed CSV angle',
            'User-confirmed gains 2 November 2026','Positive simulated current increases positive model coordinate',
            derivative_on='error')
        layer=DrivetrainLayer(params,enabled=True,substeps=1)
        source=make_gait_source(cfg,audit,np.array([0.]),10,layer,feedback)
        source.dt=b.timestep
        sim=FixtureSimulation(b,layer,source,joint_name='ankle')
        settings=SimpleNamespace(kp=2.,ki=0.,kd=.075,control_hz=200.,physics_dt_s=b.timestep,
            kt=.5701,feedback=feedback,current_clip_A=60.,joint='ankle',belt_ratio=CAD_BELT_RATIO)
        return settings,dict(bench=b,sim=sim,src=source,dt=b.timestep,layer=layer,audit=audit,cfg=cfg)
