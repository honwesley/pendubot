"""UNFINISHED DRAFT. pip install mujoco numpy scipy, then run. Compares the arm layout planned for
Simscape, rebuilt in MuJoCo, with the equations in matlab/pendubot_dynamics.m over a 2 s fall."""
import mujoco, numpy as np
from scipy.integrate import solve_ivp
def P(m1,r1,I1,m2,r2,I2,l=.2794,g=9.81,b1=.002):
    return dict(m1=m1,r1=r1,I1=I1,m2=m2,r2=r2,I2=I2,l=l,g=g,b1=b1,a=I1+m1*r1**2+m2*l*l,d=I2+m2*r2**2,h=m2*l*r2,p=(m1*r1+m2*l)*g,s=m2*r2*g)
rho=2700;m=rho*.2794*.0508*.00635
for p in (P(m,.1397,m*.2794**2/12,m,.1397,m*.2794**2/12),P(.5765,.1467,.008302,.3449,.1051,.003331)):
    def f(t,x):
        q1,q2,a,b=x;c=np.cos(q2);s=np.sin(q2);s12=np.sin(q1+q2)
        M=[[p['a']+p['d']+2*p['h']*c,p['d']+p['h']*c],[p['d']+p['h']*c,p['d']]]
        w=[p['h']*s*(2*a*b+b*b)+p['p']*np.sin(q1)+p['s']*s12-p['b1']*a,-p['h']*s*a*a+p['s']*s12]
        return [a,b,*np.linalg.solve(M,w)]
    x0=[.3,.2,0,0]
    r=solve_ivp(f,(0,2),x0,rtol=1e-11,atol=1e-12,t_eval=[.5,1,1.5,2])
    I=lambda k:f'{p[k]} {p[k]*.05} {p[k]}'
    xml=f'''<mujoco><option timestep="0.0001" integrator="RK4" gravity="0 0 -9.81"/><worldbody>
    <body quat="0.70710678118 -0.70710678118 0 0"><body><joint type="hinge" axis="0 0 1" damping="0.002"/>
    <inertial pos="0 {-p['r1']} 0" mass="{p['m1']}" diaginertia="{I('I1')}"/>
    <body pos="0 -0.2794 0"><joint type="hinge" axis="0 0 1"/><inertial pos="0 {-p['r2']} 0" mass="{p['m2']}" diaginertia="{I('I2')}"/></body></body></body></worldbody></mujoco>'''
    M=mujoco.MjModel.from_xml_string(xml);D=mujoco.MjData(M);D.qpos[:]=x0[:2]
    for i in range(20000):
        mujoco.mj_step(M,D)
    print('final',r.y[:,-1],'mujoco',D.qpos,D.qvel,'max diff',np.abs(np.r_[D.qpos,D.qvel]-r.y[:,-1]).max())
