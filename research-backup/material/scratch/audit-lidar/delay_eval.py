import sys, numpy as np; sys.path.insert(0,sys.argv[1]); from ate import evaluate
S=sys.argv[1]; G=np.load(S+'/out/gt_small.npz'); t0=1731338132.0003083; qt=G['prism_t']-t0; q=G['prism']
print('delay_ms  ATE_rmse_cm  corr_t_mm(med/p95)  corr_R_mrad(med/p95)  plane_rms_mm(med)  good_frac(med)  time ms/frame')
rows=[]
for d in (-20,-10,-5,0,5,10,20):
    T=np.load(S+(f'/out/gt1114_fwd_d{d}.npz' if d else '/out/gt1114_traj_d0.npz')); r,_,_=evaluate(T['times'],T['Rf'],T['tf'],qt,q); D=T['df']; mv=(T['times']>8)&(T['times']<305)&(D[:,0]>0); D=D[mv]
    rows.append((d,D[:,4].mean(),np.median(D[:,5]),np.sqrt(np.mean(D[:,5]**2)),np.median(D[:,3]),r['rmse']))
    print(f"{d:6d}   {100*r['rmse']:.2f}      {1e3*np.median(D[:,4]):.2f}/{1e3*np.percentile(D[:,4],95):.2f}      {1e3*np.median(D[:,5]):.3f}/{1e3*np.percentile(D[:,5],95):.3f}     {1e3*np.median(D[:,3]):.3f}    {np.median(D[:,2]/D[:,0]):.4f}   {1e3*float(T['t_fwd'])/len(T['times']):.1f}")
x=np.array(rows); 
for j,n in ((1,'mean translation correction'),(2,'median rotation correction'),(3,'rms rotation correction'),(4,'plane rms'),(5,'ATE')):
    k=np.argsort(x[:,j])[:1][0]; k=np.clip(k,1,len(x)-2); c=np.polyfit(x[k-1:k+2,0],x[k-1:k+2,j],2); print(n,'parabola minimum at',round(-c[1]/2/c[0],2),'ms')
