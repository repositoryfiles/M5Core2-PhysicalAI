#include <M5Unified.h>
#include <Wire.h>
#include <LittleFS.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <new>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
// Ver.4.1: read-only deployment of the latest valid learned checkpoints.
constexpr float KP=50, KD=1.7f, TAU=0.5f;
constexpr int LIMIT = 200;
constexpr uint32_t BALANCE_SEC = 60;
// Balance duration (seconds)
constexpr uint32_t PERIOD = 10000;
// Control period (microseconds)
constexpr uint32_t DURATION = BALANCE_SEC * 1000000UL;
constexpr int N = DURATION / PERIOD + 10;
constexpr uint8_t M1=0x64,M2=0x65,REG_OUTPUT=0x00,REG_MODE=0x01,REG_ERROR=0x0D,REG_CURRENT=0xB0;
constexpr uint16_t C_RED=0xF800,C_BLUE=0x001F,C_GREEN=0x07E0,C_YELLOW=0xFFE0,C_WHITE=0xFFFF;
struct Model {
  float w[8][2], b[8], v[8], c;
};
struct Checkpoint {
  uint32_t magic,version,trial,total;
  Model model;
  uint32_t crc;
};
struct ControlRow {
  uint32_t time,dt,proc,predictUs;
  float theta,gyro,raw,mix;
  int pd,ai,command;
  bool fallback;
  int action, state;
  float reward;
};
struct Run {
  const char* reason;
  uint32_t count,rise,maxDt,maxProc,eval,aiFull,fallbackCount;
  float rms,maxAngle;
  bool stopped,fallback;
};
static ControlRow* rows=nullptr;
static Model initialModel;
static uint32_t total=0,trial=0,modelTrial=0;
static float offset=0,bias=0;
static bool ready=false,busReady=false;
static constexpr int selected=3;
static const char* modes[]= {
  "PD","AI","RL TRAIN","RL EVAL"
};
static const int corrections[]= {
  -10,-5,0,5,10
};
struct RLData {
  uint32_t magic, generation, updates;
  float q[625][5];
  uint32_t crc;
};
static RLData rl= {
  0x524C3430,0,0, {
  },0
};
static RLData* scratch=nullptr;
static float rewardSum=0;
static uint32_t rewardN=0, explores=0;
uint32_t rlHash(const RLData& d) {
  const uint8_t* p=(const uint8_t*)&d;
  uint32_t h=2166136261u;
  for(size_t i=0; i<offsetof(RLData,crc); i++)h=(h^p[i])*16777619u;
  return h;
}
bool readRL(const char* path,RLData& d) {
  File f=LittleFS.open(path,"r");
  if(!f)return false;
  bool ok=f.size()==sizeof(d)&&f.read((uint8_t*)&d,sizeof(d))==sizeof(d);
  f.close();
  if(!ok||d.magic!=0x524C3430||d.crc!=rlHash(d))return false;
  for(auto& row:d.q)for(float v:row)if(!isfinite(v))return false;
  return true;
}
bool loadRL() {
  bool va=readRL("/rl40_a.bin",*scratch);
  if(va)rl=*scratch;
  bool vb=readRL("/rl40_b.bin",*scratch);
  if(vb&&(!va||scratch->generation>rl.generation))rl=*scratch;
  if(!va&&!vb)return false;
  return true;
}
int stateOf(float t,float g) {
  return constrain((int)lroundf(t/0.25f)+12,0,24)*25+constrain((int)lroundf(g/10)+12,0,24);
}
int greedy(int st) {
  int a=2;
  for(int i=0; i<5; i++)if(rl.q[st][i]>rl.q[st][a])a=i;
  return a;
}
bool wr8(uint8_t a,uint8_t r,uint8_t v) {
  Wire.beginTransmission(a);
  Wire.write(r);
  Wire.write(v);
  return Wire.endTransmission()==0;
}
bool current(uint8_t a,int u) {
  uint32_t v=(uint32_t)((int32_t)constrain(u,-LIMIT,LIMIT)*100);
  Wire.beginTransmission(a);
  Wire.write(REG_CURRENT);
  for(int i=0; i<4; i++) Wire.write((uint8_t)(v>>(8*i)));
  return Wire.endTransmission()==0;
}
int rd8(uint8_t a,uint8_t r) {
  Wire.beginTransmission(a);
  Wire.write(r);
  if(Wire.endTransmission(false)!=0) return -1;
  if(Wire.requestFrom(a,(uint8_t)1)!=1) return -1;
  return Wire.read();
}
bool stopMotors() {
  bool a=current(M1,0),b=current(M2,0),c=wr8(M1,REG_OUTPUT,0),d=wr8(M2,REG_OUTPUT,0);
  int x=rd8(M1,REG_OUTPUT),y=rd8(M2,REG_OUTPUT);
  return a&&b&&c&&d&&x==0&&y==0;
}
bool motorInit() {
  Wire.begin(32,33,100000);
  Wire.setTimeOut(5);
  busReady=true;
  if(!stopMotors()) return false;
  bool a=wr8(M1,REG_MODE,3),b=wr8(M2,REG_MODE,3);
  return a&&b&&stopMotors()&&rd8(M1,REG_MODE)==3&&rd8(M2,REG_MODE)==3&&rd8(M1,REG_ERROR)==0&&rd8(M2,REG_ERROR)==0;
}
void screen(const char* msg,uint16_t color=C_WHITE) {
  M5.Display.fillScreen(0);
  M5.Display.setTextColor(color);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4,4);
  M5.Display.println(msg);
  Serial.println(msg);
}
void fail(const char* msg) {
  ready=false;
  if(busReady&&!stopMotors()) screen("CUT MOTOR POWER",C_RED);
  else screen(msg,C_RED);
}
bool imu(float &a,float &g) {
  float x,y,z,gx,gy,gz;
  if(!M5.Imu.getAccel(&x,&y,&z)||!M5.Imu.getGyro(&gx,&gy,&gz)) return false;
  a=atan2f(y,z)*180.0f/PI;
  g=gx;
  return isfinite(a)&&isfinite(g);
}
void releaseA() {
  while(M5.BtnA.isPressed()) {
    M5.update();
    delay(10);
  } delay(120);
  M5.update();
}
bool calibrate() {
  float sa=0,sg=0;
  for(int i=0; i<200; i++) {
    float a,g;
    if(!imu(a,g)) return false;
    sa+=a;
    sg+=g;
    delay(10);
  } offset=sa/200;
  bias=sg/200;
  return true;
}
bool bumper() {
  float sum=0,lo=1e9f,hi=-1e9f,mg=0;
  int n=0;
  uint32_t t=millis();
  while(millis()-t<400) {
    float a,g;
    if(!imu(a,g)) return false;
    a-=offset;
    g-=bias;
    sum+=a;
    lo=fminf(lo,a);
    hi=fmaxf(hi,a);
    mg=fmaxf(mg,fabsf(g));
    n++;
    delay(10);
  } if(!n)return false;
  float a=sum/n;
  Serial.printf("Bumper %.3f span %.3f gyro %.3f\n",a,hi-lo,mg);
  return fabsf(a)>=4.5f&&fabsf(a)<=8&&hi-lo<=0.5f&&mg<=2;
}
bool finiteModel(const Model& m) {
  if(!isfinite(m.c))return false;
  for(int i=0; i<8; i++) if(!isfinite(m.w[i][0])||!isfinite(m.w[i][1])||!isfinite(m.b[i])||!isfinite(m.v[i]))return false;
  return true;
}
float predict(const Model& m,float theta,float gyro) {
  float p=m.c;
  for(int i=0; i<8; i++)p+=m.v[i]*tanhf(m.w[i][0]*theta/10+m.w[i][1]*gyro/200+m.b[i]);
  return p*200;
}
Run balance() {
  Run r= {
  };
  r.reason="Unknown";
  r.rms=NAN;
  float angle,g;
  if(!stopMotors()) {
    r.reason="Stop error";
    return r;
  }
  r.stopped=true;
  if(!imu(angle,g)) {
    r.reason="IMU error";
    return r;
  }
  if(rd8(M1,REG_MODE)!=3||rd8(M2,REG_MODE)!=3||rd8(M1,REG_ERROR)!=0||rd8(M2,REG_ERROR)!=0) {
    r.reason="Motor state error";
    return r;
  } M5.Display.fillScreen(C_GREEN);
  r.stopped=false;
  bool a=wr8(M1,REG_OUTPUT,1),b=wr8(M2,REG_OUTPUT,1);
  if(!a||!b) {
    r.reason="Enable error";
    r.stopped=stopMotors();
    return r;
  }
  uint32_t start=micros(),last=start,next=start+PERIOD;
  bool released=false;
  float sum=0;
  int prevS=-1,prevA=2,prevU=0;
  rewardSum=0;
  rewardN=0;
  explores=0;
  while(true) {
    while((int32_t)(next-micros())>0)delayMicroseconds(50);
    uint32_t now=micros(),dt=now-last,t=now-start;
    last=now;
    if(dt>r.maxDt)r.maxDt=dt;
    if(!dt||dt>20000) {
      r.reason="Cycle timeout";
      break;
    }
    M5.update();
    if(M5.BtnA.wasPressed()||M5.BtnC.isPressed()) {
      r.reason="Button stop";
      break;
    }
    if(t>=DURATION) {
      r.reason="Time limit";
      break;
    }
    if(r.count>=N) {
      r.reason="Buffer limit";
      break;
    }
    float aa,gx;
    if(!imu(aa,gx)) {
      r.reason="IMU error";
      break;
    }
    gx-=bias;
    float d=dt*1e-6f,alpha=TAU/(TAU+d);
    angle=alpha*(angle+gx*d)+(1-alpha)*aa;
    float theta=angle-offset;
    if(!isfinite(theta)||!isfinite(gx)||fabsf(theta)>=10) {
      r.reason="Safety angle";
      break;
    }
    if(!released&&fabsf(theta)<=4.5f) {
      released=true;
      r.rise=t/1000;
    }
    if(released&&fabsf(theta)>=8) {
      r.reason="Fall";
      break;
    }
    if(!released&&t>=1000000UL) {
      r.reason="Rise failure";
      break;
    }
    int pd=(int)constrain(-KP*theta-KD*gx,-200.0f,200.0f);
    uint32_t pt=micros();
    float raw=predict(initialModel,theta,gx);
    uint32_t pu=micros()-pt;
    if(!isfinite(raw)) {
      r.reason="AI nonfinite";
      break;
    }
    int ai=(int)constrain(raw,-200.0f,200.0f);
    float mix=(selected?1.0f:0.0f)*constrain((t- (float)2000000)/1000000.0f,0.0f,1.0f);
    // Latching fallback: never automatically re-enter AI during this trial.
    if(selected>0&&t>=2000000UL&&(fabsf(theta)>3.0f||fabsf(gx)>120.0f||abs(ai-pd)>30)) {
      r.fallback=true;
    }
    if(r.fallback)mix=0;
    int u=(int)lroundf((1-mix)*pd+mix*ai);
    u=constrain(u,-LIMIT,LIMIT);
    int st=stateOf(theta,gx),act=-1;
    float reward=NAN;
    bool active=selected>=2&&t>=3000000UL&&!r.fallback;
    if(prevS>=0) {
      reward=1-powf(theta/3,2)-0.1f*powf(gx/120,2)-0.01f*powf(prevU/200.0f,2);
      if(r.fallback)reward=-10;
      rewardSum+=reward;
      rewardN++;
      prevS=-1;
    }
    if(active) {
      act=greedy(st);
      u=constrain(ai+corrections[act],-LIMIT,LIMIT);
      if(abs(u-pd)>30) {
        r.fallback=true;
        mix=0;
        u=pd;
        act=-1;
      }
    }
    bool m1=current(M1,u),m2=current(M2,-u);
    if(!m1||!m2) {
      r.reason="Motor I2C error";
      break;
    }
    uint32_t i=r.count++;
    rows[i]= {
      t,dt,0,pu,theta,gx,raw,mix,pd,ai,u,r.fallback,act,st,reward
    };
    if(act>=0||(selected<2&&t>=3000000UL&&!r.fallback)) {
      prevS=st;
      prevA=act>=0?act:2;
      prevU=u;
    }
    if(mix==1.0f)r.aiFull++;
    if(r.fallback)r.fallbackCount++;
    bool fault=false;
    if(i%10==0) {
      int o1=rd8(M1,REG_OUTPUT),o2=rd8(M2,REG_OUTPUT),e1=rd8(M1,REG_ERROR),e2=rd8(M2,REG_ERROR);
      fault=o1!=1||o2!=1||e1!=0||e2!=0;
    }
    if(released&&t>=3000000UL) {
      sum+=theta*theta;
      r.eval++;
      r.maxAngle=fmaxf(r.maxAngle,fabsf(theta));
    }
    uint32_t proc=micros()-now;
    rows[i].proc=proc;
    if(proc>r.maxProc)r.maxProc=proc;
    if(fault) {
      r.reason="Motor diagnostic error";
      break;
    }
    if(proc>=PERIOD) {
      r.reason="Processing overrun";
      break;
    }
    next+=PERIOD;
  }
  r.stopped=stopMotors();
  if(!r.stopped)r.reason="STOP ERROR";
  if(r.eval)r.rms=sqrtf(sum/r.eval);
  return r;
}
uint32_t checksum(const Checkpoint& c) {
  const uint8_t* p=(const uint8_t*)&c;
  uint32_t h=2166136261u;
  for(size_t i=0; i<offsetof(Checkpoint,crc); i++) {
    h^=p[i];
    h*=16777619u;
  }
  return h;
}
bool readCheckpoint(const char* path,Checkpoint& c) {
  File f=LittleFS.open(path,"r");
  if(!f)return false;
  bool ok=f.size()==sizeof(c)&&f.read((uint8_t*)&c,sizeof(c))==sizeof(c);
  f.close();
  return ok&&c.magic==0x4E4E3231&&c.version==1&&c.crc==checksum(c)&&finiteModel(c.model);
}
bool loadModel() {
  Checkpoint a= {
  },b= {
  };
  bool va=readCheckpoint("/replay_model.bin",a),vb=readCheckpoint("/replay_model_backup.bin",b);
  if(!va&&!vb) {
    if(LittleFS.exists("/replay_model.bin")||LittleFS.exists("/replay_model_backup.bin"))return false;
    return false;
  }
  Checkpoint c=(!vb||(va&&(a.total>b.total||(a.total==b.total&&a.trial>=b.trial))))?a:b;
  initialModel=c.model;
  total=c.total;
  modelTrial=c.trial;
  trial=0;
  return true;
}
// No filesystem writes, no exploration, no training.
void menu() {
  screen("Ver.4.1 RL PLAY");
  M5.Display.printf("A: Start (%lu sec)\nB: Recalibrate\nQ updates: %lu\n",(unsigned long)BALANCE_SEC,(unsigned long)rl.updates);
}
void setup() {
  auto cfg=M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  delay(2000);
  screen("Ver.4.1 RL PLAY");
  if(!motorInit()) {
    fail("Motor init failed");
    return;
  }
  if(xPortGetCoreID()!=1) {
    fail("Wrong control core");
    return;
  }
  if(!LittleFS.begin(false)) {
    fail("LittleFS mount error");
    return;
  }
  rows=static_cast<ControlRow*>(heap_caps_calloc(N,sizeof(ControlRow),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
  scratch=static_cast<RLData*>(heap_caps_calloc(1,sizeof(RLData),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
  if(!rows||!scratch) {
    fail("PSRAM allocation failed");
    return;
  }
  for(int i=0; i<N; i++)new (&rows[i]) ControlRow {
  };
  new (scratch) RLData {
  };
  if(!loadRL()||rl.updates==0) {
    fail("Need trained Q table");
    return;
  }
  if(!loadModel()||total!=109890) {
    fail("Need 109890 updates");
    return;
  }
  LittleFS.end();
  Serial.printf("Model trial=%lu updates=%lu; Q generation=%lu updates=%lu\n",(unsigned long)modelTrial,(unsigned long)total,(unsigned long)rl.generation,(unsigned long)rl.updates);
  screen("Upright: A calibrate");
  for(;;) {
    M5.update();
    if(M5.BtnA.wasPressed())break;
    delay(10);
  }
  releaseA();
  if(!calibrate()) {
    fail("Calibration failed");
    return;
  }
  ready=true;
  menu();
}
void loop() {
  if(!ready) {
    if(busReady)stopMotors();
    delay(250);
    return;
  }
  M5.update();
  if(M5.BtnB.wasPressed()) {
    if(!stopMotors()) {
      fail("Stop error");
      return;
    }
    screen("Upright: A calibrate");
    for(;;) {
      M5.update();
      if(M5.BtnA.wasPressed())break;
      delay(10);
    }
    releaseA();
    if(!calibrate()) {
      fail("Calibration failed");
      return;
    }
    menu();
    return;
  }
  if(!M5.BtnA.wasPressed()) {
    delay(10);
    return;
  }
  releaseA();
  if(!stopMotors()) {
    fail("Stop error");
    return;
  }
  if(!bumper()) {
    screen("Start rejected\nA: Retry",C_YELLOW);
    return;
  }
  Run r=balance();
  if(!r.stopped) {
    fail("CUT MOTOR POWER");
    return;
  }
  bool success=strcmp(r.reason,"Time limit")==0&&!r.fallback;
  screen(success?"Completed":"Stopped - CHECK",success?C_WHITE:C_YELLOW);
  M5.Display.printf("%s\nRMS: %.3f deg\nFallback: %s\nQ updates: %lu\nA: Repeat B: Calibrate\n",r.reason,r.rms,r.fallback?"YES":"NO",(unsigned long)rl.updates);
  Serial.printf("%s RMS=%.5f fallback=%d maxDt=%lu maxProc=%lu Q=%lu\n",r.reason,r.rms,r.fallback,(unsigned long)r.maxDt,(unsigned long)r.maxProc,(unsigned long)rl.updates);
  if(!success) {
    fail("CHECK - reboot to retry");
    return;
  }
  delay(400);
}
