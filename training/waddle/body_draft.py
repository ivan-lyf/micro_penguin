"""Rerun both saved gaits with the body draft's masses: leg 26 g servos + 11 g shell + 12 g foot, CoM 83 mm, 406 g. h sets how low the trunk mass sits."""
import re,sys,numpy as np,mujoco
import waddle_head_flippers as w3
X=w3.xml
def xml(mass=.406,h=None,**k):
    s=X(mass=mass,**k)
    # hip carrier 6 g, shank 31 g, foot 12 g (49 g per leg, was 48)
    s=s.replace('mass=".014"','mass=".006"').replace('mass=".018" contype="0" conaffinity="0"/>\n <body','mass=".031" contype="0" conaffinity="0"/>\n <body').replace('mass=".016"/>\n','mass=".012"/>\n')
    if h is not None: s=s.replace('pos="0 0 .052" size',f'pos="0 0 {h:.4f}" size')
    return s
def com(h,mass=.406):
    m=mujoco.MjModel.from_xml_string(xml(mass,h));d=mujoco.MjData(m);mujoco.mj_forward(m,d);return d.subtree_com[0][2],m.body_subtreemass[1]
if __name__=="__main__":
    for h in(.03,.04,.052,.06):print(h,com(h))
