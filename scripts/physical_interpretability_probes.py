"""Predeclared periodic reachable motion and labeled mathematical velocity slices."""
from pathlib import Path
import importlib.util,numpy as np,mujoco
ROOT=Path(__file__).resolve().parents[2]
s=importlib.util.spec_from_file_location('pi_sim_probes',ROOT/'experiments/20261126_physical_interpretability_identifiability/common.py');C=importlib.util.module_from_spec(s);s.loader.exec_module(C)
from src.model.collect_friction import _smooth_friction,_asymmetric_friction,_lugre_friction,_model_ids
def main():
    c=C.config();settings=C.read(ROOT/'pkan-robot-modeling/src/model/friction_collection_config.json');fc=np.array(settings['friction_base_nm']);bv=np.array(settings['viscous_base_nm_s_rad']);t=np.arange(0,120+.025,.05);center=np.array([0,-.6,1.1,0,.7,0]);amp=np.array([.16,.12,.16,.14,.12,.16]);ph=np.arange(6)*.3;omega=2*np.pi/20
    def curve(time):
        arg=time[:,None]*omega+ph;return center+amp*np.sin(arg),amp*omega*np.cos(arg),-amp*omega**2*np.sin(arg)
    q,v,a=curve(t);state=np.c_[np.sin(q),np.cos(q),v/.2,a/2];H=np.c_[state,*[curve(t-lag*.1)[1]/.2 for lag in range(1,21)]].astype('float32');model=mujoco.MjModel.from_xml_path(str(Path(c['models'])/'bare_p0.xml'));_,_,limits=_model_ids(model);assert np.all(q>limits[:,0]) and np.all(q<limits[:,1])
    delta=np.zeros((len(t),15,6))
    for n,strength in enumerate([.5,1.,1.5]):delta[:,6+n]=_smooth_friction(v,strength*fc,strength*bv,settings);delta[:,9+n]=_asymmetric_friction(v,strength*fc,strength*bv,settings);delta[:,12+n]=_lugre_friction(t,v,strength*fc,strength*bv,settings)
    C.save_npz(C.out('function_interpretability','PERIODIC_PROBE.npz'),raw_state=np.c_[q,v,a],history=H,time_s=t,delta=delta)
    vel=np.linspace(-.25,.25,201);qq=np.broadcast_to(center,(201,6));vv=np.broadcast_to(vel[:,None],(201,6));st=np.c_[np.sin(qq),np.cos(qq),vv/.2,np.zeros_like(vv)];hh=np.c_[st,*[vv/.2 for _ in range(20)]].astype('float32');dd=np.zeros((201,15,6))
    for n,strength in enumerate([.5,1.,1.5]):dd[:,6+n]=_smooth_friction(vv,strength*fc,strength*bv,settings);dd[:,9+n]=_asymmetric_friction(vv,strength*fc,strength*bv,settings)
    C.save_npz(C.out('function_interpretability','VELOCITY_PROBE.npz'),raw_state=np.c_[qq,vv,np.zeros_like(vv)],history=hh,velocity_rad_s=vel,delta=dd);C.dump(C.out('function_interpretability','PROBE_DESIGN.json'),{'status':'PASS','period_s':20,'cycles':6,'dt_s':.05,'joint_limits_pass':True,'steady_candidate_cycles':[4,5],'transient_cycle':0,'velocity_slice':'mathematical current-q-fixed, all21velocityinputs equal; no dynamic-state 1D recovery claim','velocity_bounds_rad_s':[-.25,.25],'current_partial_derivative':'vary H[:,:,0] only; lag inputs fixed','history_slice_derivative':'vary all21 velocity inputs together','velocity_derivative_step':.0001,'near_zero_derivative_excluded_rad_s':.002,'load_derivative_step_equivalent_nm':.001,'fundamental_phase_lag':'-arg(Tau_hat first harmonic * conjugate(Vel first harmonic)), positive means torque lags','state_torque_sign':'compensation torque added to required actuator torque; resisting torque has opposite sign','new_robot_or_closed_loop_runs':0});print('INTERPRETATION_PROBES_READY',len(t),len(vel),flush=True)
if __name__=='__main__':main()
