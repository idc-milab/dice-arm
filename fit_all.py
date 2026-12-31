import json,math,numpy as np,kin,cammodel as cm,sys
A=json.load(open('calibration_first.json'))['views']; B=json.load(open('views.json'))
z=-.133+.0125; sets=[[(q,np.array(uv)) for q,uv in A],[(q,np.array(uv)) for q,uv in B]]
# v = camera(10), dq2,dq3,dq4, table dz, then die xy per set
def run(sq4,srx,sj=math.radians(1.5),sz=.002,show=True):
    S=np.concatenate([cm.SIGMA,[sj,sj,sq4,sz],[.05]*4]); S[7]=srx
    m0=np.concatenate([cm.P0,[0]*4,[.17,-.075,.19,-.1]])
    def res(v):
        out=[]
        for n,s in enumerate(sets):
            for q,uv in s: out.append((cm.project(v[:10],[q[0],q[1]+v[10],q[2]+v[11],q[3]+v[12]],(v[14+2*n],v[15+2*n],z+v[13]))-uv)/2)
        return np.concatenate(out+[(v-m0)/S])
    v=m0.copy(); lam=1e-2; r=res(v)
    for _ in range(150):
        J=np.column_stack([(res(v+S[i]*1e-3*np.eye(len(v))[i])-r)/(S[i]*1e-3) for i in range(len(v))]); H=J.T@J
        s=np.linalg.solve(H+lam*np.diag(np.diag(H)),-J.T@r); r2=res(v+s)
        if r2@r2<r@r: v,r,lam=v+s,r2,lam/3
        else: lam=min(lam*5,1e8)
    C=np.sqrt(np.diag(np.linalg.inv(H))); n=2*sum(map(len,sets)); e=r[:n]*2
    if show: print(f"px rms {math.sqrt((e@e)/n):.2f} f {v[0]:.0f} k {v[1]:.3f} cx {v[2]:.0f} cy {v[3]:.0f} cam {np.round(v[4:7]*1000,1)} rot {np.round(np.degrees(v[7:10]),1)}+-{math.degrees(C[7]):.1f} dq {np.round(np.degrees(v[10:13]),1)}+-{np.round(np.degrees(C[10:13]),1)} dz {v[13]*1000:.1f} dice {np.round(v[14:]*1000)}")
    return v
if __name__=='__main__':
    run(1e-4,.07,1e-4,1e-5); run(1e-4,.2,1e-4,1e-5); run(math.radians(8),.05); run(math.radians(8),.2)
