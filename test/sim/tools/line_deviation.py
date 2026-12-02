import sys,math
trk,tr,x0,x1=sys.argv[1],sys.argv[2],float(sys.argv[3]),float(sys.argv[4])
S=[tuple(map(float,l.split())) for l in open(trk) if l.strip()]
def dseg(px,py,a,b,c,d):
    dx,dy=c-a,d-b; L=dx*dx+dy*dy; t=0 if L==0 else max(0,min(1,((px-a)*dx+(py-b)*dy)/L)); return math.hypot(px-a-t*dx,py-b-t*dy)
mx=0;n=0;bad=0;E=0
for l in open(tr):
    f=l.split()
    if len(f)<5: continue
    t,x,y,h=map(float,f[:4]); bx=x+115*math.cos(math.radians(h)); by=y+115*math.sin(math.radians(h))
    if f[4]=='E': E+=1
    if not(x0<bx<x1): continue
    d=min(dseg(bx,by,*s) for s in S); mx=max(mx,d); n+=1; bad+= d>10
print("maxdev=%.0f off10=%d/%d E=%d"%(mx,bad,n,E))
