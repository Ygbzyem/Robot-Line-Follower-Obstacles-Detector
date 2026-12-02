// Firmware-in-the-loop simulator for the line-following robot.
// Compiles the contest sketch (its tabs merged into one file, given by -DFWFILE) against the stub headers in stubs/,
// and closes the loop through a planar model of the robot, the line sensor bar, the gyro and the VL53L0X.
// Build from the repository root:
//   cat src/competition/Robot_Competition/Robot_Competition.ino src/competition/Robot_Competition/[a-z]_*.ino > test/sim/fw_all.ino
//   g++ -O2 -std=gnu++17 -w -Itest/sim/stubs -DFWFILE='"fw_all.ino"' test/sim/sim.cpp -o test/sim/robot_sim
// Settings come from environment variables; see test/sim/README.md.
#include <vector>
#include <array>
#define setup ino_setup
#define loop ino_loop
#include FWFILE
#undef setup
#undef loop
#include <cmath>
static double T=0, X=-300, Y=0, TH=0, vl_=0, vr_=0, accL=0, accR=0;
static int pinSt[64]; static int duty[64];
static std::vector<std::array<double,4>> SG; static double ENDX=2400, ENDY=1e9, TMAX=30;
static double OBX0=1e9, OBX1=1e9, OBY0=0, OBY1=0; static int collide=0; static double W2X0=1e9,W2X1=1e9,W2Y0=0,W2Y1=0; static int collide2=0;
static bool inOb(double px,double py){ return (px>OBX0&&px<OBX1&&py>OBY0&&py<OBY1) || (px>W2X0&&px<W2X1&&py>W2Y0&&py<W2Y1); }
static double envf(const char*k,double d){ const char*v=getenv(k); return v?atof(v):d; }
static double STIC=0, DBND=0; static double VMAX, TAU, SENSP, PITCH, SDLY, GBIAS=0.7, SKEW;
HardwareSerial Serial; TwoWire Wire; WiFiClass WiFi;
static double segd(double px,double py,const std::array<double,4>&s){ double vx=s[2]-s[0],vy=s[3]-s[1],wx=px-s[0],wy=py-s[1]; double L=vx*vx+vy*vy; double t=L>0?(vx*wx+vy*wy)/L:0; t=t<0?0:(t>1?1:t); double dx=s[0]+t*vx-px,dy=s[1]+t*vy-py; return sqrt(dx*dx+dy*dy);}
static double ldist(double x,double y){ double m=1e9; for(auto&s:SG){ double d=segd(x,y,s); if(d<m)m=d;} return m; }
static void physics(double dt){
  double sL = (pinSt[PIN_AIN1]&&pinSt[PIN_AIN2]) ? 0 : (pinSt[PIN_AIN1]?1:(pinSt[PIN_AIN2]?-1:0));
  double sR = (pinSt[PIN_BIN1]&&pinSt[PIN_BIN2]) ? 0 : (pinSt[PIN_BIN1]?1:(pinSt[PIN_BIN2]?-1:0));
  bool bL = pinSt[PIN_AIN1]&&pinSt[PIN_AIN2], bR = pinSt[PIN_BIN1]&&pinSt[PIN_BIN2];
  double tl = -sL*duty[PIN_PWMA]/1023.0*VMAX, tr = sR*duty[PIN_PWMB]/1023.0*VMAX;   // REV_L = true
  if(DBND>0){ auto f=[&](double t){ double p=fabs(t)/VMAX*100; return (t>0?1:-1)*std::max(0.0,(p-DBND)/(100-DBND))*VMAX; }; tl=f(tl); tr=f(tr); }   // dead band: v = VMAX x (PWM - DBND) / (100 - DBND)
  if(bL) tl=0; if(bR) tr=0;
  if(STIC>0){ if(fabs(vl_)<5 && fabs(tl)<STIC/100.0*VMAX) tl=0; if(fabs(vr_)<5 && fabs(tr)<STIC/100.0*VMAX) tr=0; }   // static friction: a wheel at rest needs at least STIC % PWM to start
  double k=std::min(1.0,dt/TAU); vl_ += (tl-vl_)*(bL?std::min(1.0,3*k):k); vr_ += (tr-vr_)*(bR?std::min(1.0,3*k):k);
  double v=(vl_+vr_)/2, w=(vr_-vl_)/cfg.track; TH+=w*dt; X+=v*cos(TH)*dt; Y+=v*sin(TH)*dt;
  double cpmm = cfg.cpr/(PI*cfg.wheel), cpmmR = (getenv("CPRR")?atof(getenv("CPRR")):cfg.cpr)/(PI*cfg.wheel); accL+=vl_*dt*cpmm*(1+SKEW); accR+=vr_*dt*cpmmR*(1-SKEW);
  int iL=(int)accL, iR=(int)accR; rawL+=iL; rawR+=iR; accL-=iL; accR-=iR;
  for(double a=-30;a<=130;a+=10) for(double b=-78;b<=78;b+=13){ double px=X+a*cos(TH)-b*sin(TH), py=Y+a*sin(TH)+b*cos(TH); if(inOb(px,py)){ collide++; goto done; } } done:;
  if(X>ENDX || Y>ENDY || T>TMAX) aborted=true;
}
static void adv(double dt){ while(dt>0){ double s=std::min(dt,2e-4); T+=s; physics(s); dt-=s; } }
static FILE* trf=nullptr; static double lastTr=0;
unsigned long micros(){ adv(60e-6); if(trf && T-lastTr>0.02){ lastTr=T; fprintf(trf,"%.3f %.1f %.1f %.1f %c\n",T,X,Y,TH*57.2958,phase);} return (unsigned long)(T*1e6); }
unsigned long millis(){ micros(); return (unsigned long)(T*1e3); }
void delay(unsigned long ms){ adv(ms*1e-3); } void delayMicroseconds(unsigned us){ adv(us*1e-6); }
void pinMode(int,int){} void digitalWrite(int p,int v){ if(p>=0&&p<64) pinSt[p]=v; } int digitalRead(int){ return 1; }
bool ledcAttach(uint8_t,uint32_t,uint8_t){return true;} void ledcWrite(uint8_t p,uint32_t d){ if(p<64) duty[p]=d; } double ledcSetup(uint8_t,double,uint8_t){return 0;} void ledcAttachPin(uint8_t,uint8_t){}
void attachInterrupt(int, void (*)(), int){} int digitalPinToInterrupt(int p){return p;} void yield(){} void tone(int,unsigned,unsigned long){} void noTone(int){} long random(long){return 0;} long random(long a,long){return a;}
uint32_t analogReadMilliVolts(int){return 2000;} void analogReadResolution(int){}
static double lpf[8]={-1,-1,-1,-1,-1,-1,-1,-1}, lpT[8];
int analogRead(int pin){
  adv(12e-6);
  if(pin==PIN_VBAT) return 2178;
  for(int i=0;i<8;i++) if(LPIN[i]==pin){
    double lat=-(i-3.5)*PITCH; double sx=X+SENSP*cos(TH)-lat*sin(TH), sy=Y+SENSP*sin(TH)+lat*cos(TH);
    double d=ldist(sx,sy); static double LHW=envf("LHW",10), SRS=envf("SRS",4.5); double b=std::max(0.0,std::min(1.0,(LHW+SRS-d)/(2*SRS))); double v=300+2700*b;
    if(lpf[i]<0){lpf[i]=v;lpT[i]=T;}
    double a=SDLY>0?std::min(1.0,(T-lpT[i])/SDLY):1; lpf[i]+=(v-lpf[i])*a; lpT[i]=T;
    return (int)lpf[i]; }
  return 0; }
static int gq[2], gi=0;
int sim_endtx(int a){ return (a==0x68||a==0x29)?0:2; }
int sim_req(int a,int n){ double w=(vr_-vl_)/cfg.track; int r=(int)lrint((w*57.2958+GBIAS)*16.4); gq[0]=(r>>8)&0xFF; gq[1]=r&0xFF; gi=0; return n; }
int sim_read(){ return gq[gi++&1]; }
uint16_t sim_vl(){ double best=8190; double nx=X+130*cos(TH), ny=Y+130*sin(TH);
  for(double c=-12.5;c<=12.5;c+=2.5){ double a=TH+c/57.2958; for(double d=0; d<1200; d+=2){ double px=nx+d*cos(a), py=ny+d*sin(a); if(inOb(px,py)){ if(d<best) best=d; break;} } }
  if(getenv("VLMAX") && best>atof(getenv("VLMAX"))) best=8190; return (uint16_t)best; }
int main(){
  VMAX=envf("VMAXS",1157); TAU=envf("TAU",0.1); SENSP=envf("SENSP",115); PITCH=envf("PITCH",12); SDLY=envf("SDLY",0.008); SKEW=envf("WSKEW",0);
  ENDX=envf("ENDX",2400); ENDY=envf("ENDY",1e9); TMAX=envf("TMAX",30); X=envf("X0",-300); Y=envf("Y0",0); TH=envf("TH0",0)/57.2958; STIC=envf("STIC",0); DBND=envf("DBAND",0);
  if(getenv("OBX")){ double ox=atof(getenv("OBX")), L=envf("OBL",95), W=envf("OBW",205), oy=envf("OBY",0); OBX0=ox; OBX1=ox+L; OBY0=oy-W/2; OBY1=oy+W/2; }
  if(getenv("WALL")){ sscanf(getenv("WALL"),"%lf %lf %lf %lf",&W2X0,&W2X1,&W2Y0,&W2Y1); }
  FILE*f=fopen(getenv("TRK"),"r"); if(!f){ fprintf(stderr,"no TRK\n"); return 1; } double a,b,c,d; while(fscanf(f,"%lf %lf %lf %lf",&a,&b,&c,&d)==4) SG.push_back({a,b,c,d}); fclose(f);
  cfgLoad(); cfg.calOk=1; cfg.blackHigh=1; cfg.flip=0; for(int i=0;i<8;i++){cfg.lmin[i]=300;cfg.lmax[i]=3000;} cfg.sgnL=cfg.sgnR=1; cfg.gsgn=1;
  if(getenv("CMD")) runCmdLine(getenv("CMD"), false);
  mpuOk=mpuInit(); vlOk=true; oledOk=false;
  if(mpuOk) calibrateGyro();
  trf=fopen(getenv("TRACE")?getenv("TRACE"):"trace.txt","w");
  T=T; double t0=T; runCourse(); if(getenv("DUMP")) writeLog([](const char* l){ fputs(l, stdout); });
  printf("@@ RESULT why=%s t=%.2f X=%.0f Y=%.0f TH=%.0f contact=%d simT=%.1f\n", res.why, res.t, X, Y, TH*57.2958, collide, T-t0);
  return 0; }
