// Host test: src/main.cpp against 9 simulated SCS0009 servos and a scripted Xbox controller / console.
//   g++ -std=c++17 -O1 -Istub -I../src sim_s3.cpp -o sim_s3 && ./sim_s3        (NOECHO=1 ./sim_s3 : bus without echo)
// Checks: scan finds 9, console stand/sit reach the poses, pad A/B/stick walk (ripple and level) with every frame
// inside the safety window, release settles in stand, LB+RB drops all torque mid-walk, and stand after an e-stop with
// the legs flopped off the lift = knee path goes through the one-servo-at-a-time path.
#include "Arduino.h"
#include "Preferences.h"
#include <map>
#include <functional>
std::map<std::string,std::vector<uint8_t>> Preferences::m; std::map<std::string,int> Preferences::mi;
static uint64_t now_us = 0;
uint32_t millis(){ now_us += 5; return (uint32_t)(now_us / 1000); }
std::function<void()> hook;
void delay(uint32_t d){ for(uint32_t i=0;i<d;i++){ now_us += 1000; if(hook) hook(); } }
USBSer Serial; HardwareSerial Serial1;
bool ECHO = getenv("NOECHO") == nullptr;
struct Sv { uint8_t mem[70]; double pos; };
std::map<int,Sv> servos;
int syncFrames = 0;
void setw(Sv&s,int a,int v){s.mem[a]=v>>8;s.mem[a+1]=v&255;}
void reply(int id,const uint8_t*p,int n){ std::vector<uint8_t> pk={0xFF,0xFF,(uint8_t)id,(uint8_t)(n+2),0}; uint8_t sum=id+n+2; for(int i=0;i<n;i++){pk.push_back(p[i]);sum+=p[i];} pk.push_back(~sum); for(auto b:pk) Serial1.rx.push_back(b);}
void onFrame();
size_t HardwareSerial::write(const uint8_t*b,size_t n){
  if(ECHO) for(size_t i=0;i<n;i++) rx.push_back(b[i]);
  int id=b[2], len=b[3], ins=b[4]; const uint8_t*p=b+5; int np=len-2;
  uint8_t sum=0; for(int i=2;i<(int)n-1;i++) sum+=b[i]; if((uint8_t)~sum!=b[n-1]){printf("BADCHK\n"); exit(1);}
  if(ins==0x83 && id==0xFE){ int a=p[0], l=p[1];
    for(int k=2;k+l<np+1;k+=l+1){ int sid=p[k]; if(!servos.count(sid)) continue; Sv&s=servos[sid];
      for(int i=0;i<l;i++) s.mem[a+i]=p[k+1+i]; if(a==42 && s.mem[40]) s.pos=(s.mem[42]<<8)|s.mem[43]; }
    syncFrames++; onFrame(); return n; }
  if(!servos.count(id)) return n;
  Sv&s=servos[id]; setw(s,56,(int)lround(s.pos));
  if(ins==1) reply(id,nullptr,0);
  else if(ins==2) reply(id,s.mem+p[0],p[1]);
  else if(ins==3){ int a=p[0]; for(int i=1;i<np;i++) s.mem[a+i-1]=p[i];
     if(s.mem[40] && (a==42 || a==40)) s.pos=(s.mem[42]<<8)|s.mem[43];
     reply(id,nullptr,0); }
  return n; }

#include "../src/main.cpp"

int fails = 0;
void check(bool ok, const char* what){ printf("  [%s] %s\n", ok?"ok":"FAIL", what); if(!ok) fails++; }
double ang(int L,int j){ const Sv&s=servos[CAL_DEFAULT.id[L][j]]; return (s.pos-CAL_DEFAULT.zero[L][j])/(CAL_DEFAULT.sgn[L][j]*CPD); }
bool atPose(double y,double l,double k){ for(int L=0;L<3;L++){ if(fabs(ang(L,0)-y)>1||fabs(ang(L,1)-l)>1||fabs(ang(L,2)-k)>1) return false;} return true; }
double worstJump=0, prevA[9]; bool havePrev=false; int unsafe=0;
void onFrame(){ double a[9]; for(int i=0;i<9;i++) a[i]=ang(i/3,i%3);
  for(int L=0;L<3;L++){ double x[3]={a[L*3],a[L*3+1],a[L*3+2]}; if(!gait::safe(x)) unsafe++; }
  if(havePrev) for(int i=0;i<9;i++) worstJump=max(worstJump,fabs(a[i]-prevA[i]));
  memcpy(prevA,a,sizeof a); havePrev=true; }
int torqued(){ int n=0; for(auto&kv:servos) n+=kv.second.mem[40]; return n; }

// scripted pad
void pad(float y,bool A=false,bool B=false,bool back=false,bool estop=false){
  PadState s={}; s.conn=true; s.y=y; s.A=A; s.B=B; s.back=back; s.estop=estop;
  if(estop && !padShared.estop) estopFlag=true; padShared=s; }
std::vector<std::pair<uint64_t,std::function<void()>>> ev;
void at(double sec, std::function<void()> f){ ev.push_back({now_us+(uint64_t)(sec*1e6), f}); }   // relative to now
void fire(){ for(size_t i=0;i<ev.size();){ if(now_us>=ev[i].first){ auto f=ev[i].second; ev.erase(ev.begin()+i); f(); } else i++; } }
void runFor(double sec){ uint64_t end=now_us+(uint64_t)(sec*1e6); while(now_us<end) loop(); }
void console(const char* l){ printf(">> %s\n", l); for(const char*c=l;*c;c++) Serial.in.push_back(*c); Serial.in.push_back('\n'); }

int main(){
  for(int L=0;L<3;L++) for(int j=0;j<3;j++){ Sv s{}; int id=CAL_DEFAULT.id[L][j]; s.mem[5]=id; s.mem[62]=60; s.mem[63]=25; s.pos=CAL_DEFAULT.zero[L][j]; servos[id]=s; }
  hook = fire;
  setup();
  printf("== scan\n"); console("scan"); runFor(0.5);
  printf("== console stand (from the can)\n"); console("stand"); runFor(4);
  check(atPose(0,80,90), "stand reached: yaw 0, lift 80, knee 90 (rev 5.0)");
  check(torqued()==9, "all 9 holding");
  printf("== pad: stick forward 6 s (ripple)\n"); havePrev=false; worstJump=0; unsafe=0; int f0=syncFrames;
  pad(1.0f); at(6,[]{pad(0);}); runFor(10);
  printf("  frames %d, worst joint change per frame %.2f deg\n", syncFrames-f0, worstJump);
  check(syncFrames-f0>250, "walked (>250 frames at 50 Hz)");
  check(unsafe==0, "every frame inside the safety window");
  check(worstJump<6, "no joint jumps more than 6 deg in one 20 ms frame");
  check(atPose(0,80,90) && lastPose==POSE_STAND, "release: settled back in stand");
  printf("== pad: View -> level gait, stick back half-way 4 s\n"); pad(0,false,false,true); at(0.1,[]{pad(0);}); runFor(0.2);
  check(gaitSel==1, "gait switched to level");
  havePrev=false; worstJump=0; unsafe=0; f0=syncFrames; pad(-0.7f); at(4,[]{pad(0);}); runFor(7);
  printf("  frames %d, worst joint change per frame %.2f deg\n", syncFrames-f0, worstJump);
  check(unsafe==0 && worstJump<6 && atPose(0,80,90), "level gait backward: safe, smooth, back in stand");
  printf("== pad: walk, then LB+RB mid-step\n"); pad(1.0f); at(2,[]{pad(1.0f,false,false,false,true);}); at(2.1,[]{pad(0);}); runFor(2.3);
  check(torqued()==0, "e-stop: all 9 limp");
  check(lastPose==POSE_UNKNOWN, "pose forgotten after e-stop");
  // the legs flop: lift drops to 10, knee stays bent 70 (far off lift = knee)
  for(int L=0;L<3;L++){ servos[CAL_DEFAULT.id[L][1]].pos=CAL_DEFAULT.zero[L][1]+CAL_DEFAULT.sgn[L][1]*10*CPD; servos[CAL_DEFAULT.id[L][2]].pos=CAL_DEFAULT.zero[L][2]+CAL_DEFAULT.sgn[L][2]*70*CPD; }
  pad(0); runFor(0.2);
  printf("== pad: stick while not standing is ignored\n"); f0=syncFrames; pad(1.0f); at(1,[]{pad(0);}); runFor(1.2);
  check(syncFrames==f0, "no walking until stand");
  printf("== pad: A after e-stop (legs off path)\n"); pad(0,true); at(0.1,[]{pad(0);}); runFor(25);
  check(atPose(0,80,90) && lastPose==POSE_STAND, "stand reached through the one-servo-at-a-time path");
  printf("== pad: B sit\n"); pad(0,false,true); at(0.1,[]{pad(0);}); runFor(4);
  check(atPose(0,0,0) && lastPose==POSE_SIT, "sit reached (can shape)");
  printf("== console: legs 4.7, stand, walk f 2, sit\n"); console("legs 4.7"); runFor(0.2); console("gait ripple"); runFor(0.1);
  console("stand"); runFor(4); check(atPose(0,85,85), "rev 4.7 stand 85/85");
  havePrev=false; unsafe=0; console("walk f 2"); runFor(9); check(unsafe==0 && atPose(0,85,85), "walk f 2 safe, back in stand");
  console("legs 5.0"); runFor(0.2); console("sit"); runFor(5); check(atPose(0,0,0), "sit");
  printf("\n%s (%d failure(s))\n", fails?"FAILED":"ALL PASSED", fails);
  return fails?1:0;
}
