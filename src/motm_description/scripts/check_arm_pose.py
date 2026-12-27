# Dev tool: forward kinematics + mesh clearance check of an arm pose against the cart.
# usage: python3 -I check_arm_pose.py <xacro-expanded motm.urdf> <path to install/.../share>
import sys,struct,numpy as np,xml.etree.ElementTree as ET
from scipy.spatial import cKDTree
from scipy.optimize import least_squares
urdf=sys.argv[1]; share=sys.argv[2]
r=ET.parse(urdf).getroot()
def T(xyz,rpy):
    x,y,z=xyz;a,b,c=rpy
    Rx=np.array([[1,0,0],[0,np.cos(a),-np.sin(a)],[0,np.sin(a),np.cos(a)]])
    Ry=np.array([[np.cos(b),0,np.sin(b)],[0,1,0],[-np.sin(b),0,np.cos(b)]])
    Rz=np.array([[np.cos(c),-np.sin(c),0],[np.sin(c),np.cos(c),0],[0,0,1]])
    M=np.eye(4);M[:3,:3]=Rz@Ry@Rx;M[:3,3]=xyz;return M
J={j.find('child').get('link'):j for j in r.findall('joint')}
def fkall(q):  # link frames in cart_link
    out={};
    def rec(l):
        if l in out:return out[l]
        j=J.get(l)
        if l=='cart_link': out[l]=np.eye(4);return out[l]
        if j is None: return None
        P=rec(j.find('parent').get('link'))
        if P is None:return None
        o=j.find('origin');M=P@T([float(v) for v in o.get('xyz').split()],[float(v) for v in o.get('rpy').split()])
        if j.get('type')=='revolute':
            c,s=np.cos(q[j.get('name')]),np.sin(q[j.get('name')]);R=np.eye(4);R[:2,:2]=[[c,-s],[s,c]];M=M@R
        out[l]=M;return M
    for l in J: rec(l)
    return out
def stl(path):
    d=open(path,'rb').read()
    n=struct.unpack('<I',d[80:84])[0]
    if 84+50*n==len(d):
        a=np.frombuffer(d[84:],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]),count=n)
        return a['v'].reshape(-1,3).astype(float)
    pts=[l.split()[1:] for l in d.decode().splitlines() if l.strip().startswith('vertex')]
    return np.array(pts,float)
meshes={}
for l in r.findall('link'):
    c=l.find('collision/geometry/mesh')
    if c is not None and l.get('name').startswith('tm_'):
        p=c.get('filename').replace('package://tm_description/',share+'/tm_description/')
        v=stl(p); 
        if v.max()>10: v=v*0.001
        meshes[l.get('name')]=v
q0=lambda v:{f'tm_joint_{i+1}':v[i] for i in range(6)}
def report(v,verbose=True):
    F=fkall(q0(v));fl=F['tm_flange']; base=F['tm_base']
    rel=np.linalg.inv(base)@fl
    res={'flange_in_arm_base':rel[:3,3].round(3),'flange_z_axis_in_arm_base':rel[:3,2].round(2)}
    W={k:(F[k][:3,:3]@m.T).T+F[k][:3,3] for k,m in meshes.items()}
    # cart top / conveyor / board
    conv=(-0.45,0.45,0.05,0.45,0,0.1); board=(-0.15,0.15,0.125,0.375,0.10,0.12)
    def inbox(p,b): return ((p[:,0]>b[0])&(p[:,0]<b[1])&(p[:,1]>b[2])&(p[:,1]<b[3])&(p[:,2]>b[4])&(p[:,2]<b[5])).sum()
    for k,p in W.items():
        res[k+'_minz']=round(p[:,2].min(),3)
        res[k+'_inConveyor']=int(inbox(p,conv)); res[k+'_inBoard']=int(inbox(p,board))
    names=sorted(W); mind={}
    for i,a in enumerate(names):
        for b in names[i+2:]:  # skip adjacent
            d,_=cKDTree(W[b][::3]).query(W[a][::3]);mind[(a,b)]=round(d.min(),3)
    res['min_nonadjacent_dist']=min(mind.items(),key=lambda kv:kv[1])
    return res
if __name__=='__main__':
    for name,v in [('suggested',[0,-0.5,1.6,-1.1,1.57,0]),('zero',[0]*6)]+[( 'cand',eval(a)) for a in sys.argv[3:]]:
        print(name,v)
        for k,x in report(v).items(): print('  ',k,x)
