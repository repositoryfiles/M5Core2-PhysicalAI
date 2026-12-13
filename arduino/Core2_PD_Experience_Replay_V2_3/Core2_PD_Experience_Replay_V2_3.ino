#include <M5Unified.h>
#include <Wire.h>
#include <LittleFS.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

// Ver.2.3: PD only; stratified experience replay on Core 0.
#include <esp_heap_caps.h>
#include <stdlib.h>
constexpr float KP=50, KD=1.7f, TAU=0.5f, LR=0.02f;
constexpr int LIMIT=200, N=1000;
constexpr uint32_t PERIOD=10000;
constexpr uint8_t M1=0x64,M2=0x65,REG_OUTPUT=0x00,REG_MODE=0x01,REG_ERROR=0x0D,REG_CURRENT=0xB0;
constexpr uint16_t C_RED=0xF800,C_BLUE=0x001F,C_GREEN=0x07E0,C_YELLOW=0xFFE0,C_WHITE=0xFFFF;
struct Model { float w[8][2], b[8], v[8], c; };
struct Checkpoint { uint32_t magic,version,trial,total; Model model; uint32_t crc; };
struct Sample { int index; float theta,gyro,target; }; // index -1 = begin, -2 = end
struct ControlRow { uint32_t time,dt,proc; float theta,gyro; int command; bool released; };
struct LearnRow { float prediction; uint32_t cumulative,us; bool valid; };
struct LearnResult { uint32_t count,total,maxUs; float mae,rmse,first,last,meanUs; bool valid; Model model; };
struct Run { const char* reason; uint32_t count,dropped,rise,maxDt,maxProc,eval; float rms,maxAngle; bool stopped; };
static ControlRow rows[N];
static LearnRow learned[N];
static QueueHandle_t queueIn,queueOut;
static Model initialModel;
static uint32_t total=0,trial=0;
static float offset=0,bias=0;
static bool ready=false,busReady=false;
constexpr int CAP=16384, REPLAY=19;
struct Experience {float theta,gyro,target;};
static Experience* history=nullptr;
static uint16_t* priorityIds=nullptr;
static uint32_t used=0,priorityCount=0,baseTotal=0;
static Model evaluatedModel;
static bool addExperience(float theta,float gyro,float target){
 if(!isfinite(theta)||!isfinite(gyro)||!isfinite(target)||fabsf(theta)>=10||fabsf(target)>200||used>=CAP)return false;
 history[used]={theta,gyro,target};
 if(fabsf(theta)>=1.0f)priorityIds[priorityCount++]=used;
 used++;return true;
}


bool wr8(uint8_t a,uint8_t r,uint8_t v){ Wire.beginTransmission(a); Wire.write(r); Wire.write(v); return Wire.endTransmission()==0; }
bool current(uint8_t a,int u){ uint32_t v=(uint32_t)((int32_t)constrain(u,-LIMIT,LIMIT)*100); Wire.beginTransmission(a); Wire.write(REG_CURRENT); for(int i=0;i<4;i++) Wire.write((uint8_t)(v>>(8*i))); return Wire.endTransmission()==0; }
int rd8(uint8_t a,uint8_t r){ Wire.beginTransmission(a); Wire.write(r); if(Wire.endTransmission(false)!=0) return -1; if(Wire.requestFrom(a,(uint8_t)1)!=1) return -1; return Wire.read(); }
bool stopMotors(){ bool a=current(M1,0),b=current(M2,0),c=wr8(M1,REG_OUTPUT,0),d=wr8(M2,REG_OUTPUT,0); int x=rd8(M1,REG_OUTPUT),y=rd8(M2,REG_OUTPUT); return a&&b&&c&&d&&x==0&&y==0; }
bool motorInit(){ Wire.begin(32,33,100000); Wire.setTimeOut(5); busReady=true; if(!stopMotors()) return false; bool a=wr8(M1,REG_MODE,3),b=wr8(M2,REG_MODE,3); return a&&b&&stopMotors()&&rd8(M1,REG_MODE)==3&&rd8(M2,REG_MODE)==3&&rd8(M1,REG_ERROR)==0&&rd8(M2,REG_ERROR)==0; }
void screen(const char* msg,uint16_t color=C_WHITE){ M5.Display.fillScreen(0); M5.Display.setTextColor(color); M5.Display.setTextSize(2); M5.Display.setCursor(4,4); M5.Display.println(msg); Serial.println(msg); }
void fail(const char* msg){ ready=false; if(busReady&&!stopMotors()) screen("CUT MOTOR POWER",C_RED); else screen(msg,C_RED); }
bool imu(float &a,float &g){ float x,y,z,gx,gy,gz; if(!M5.Imu.getAccel(&x,&y,&z)||!M5.Imu.getGyro(&gx,&gy,&gz)) return false; a=atan2f(y,z)*180.0f/PI; g=gx; return isfinite(a)&&isfinite(g); }
void releaseA(){ while(M5.BtnA.isPressed()){ M5.update(); delay(10); } delay(120); M5.update(); }
bool calibrate(){ float sa=0,sg=0; for(int i=0;i<200;i++){ float a,g; if(!imu(a,g)) return false; sa+=a; sg+=g; delay(10); } offset=sa/200; bias=sg/200; return true; }
bool bumper(){ float sum=0,lo=1e9f,hi=-1e9f,mg=0; int n=0; uint32_t t=millis(); while(millis()-t<400){ float a,g; if(!imu(a,g)) return false; a-=offset; g-=bias; sum+=a; lo=fminf(lo,a); hi=fmaxf(hi,a); mg=fmaxf(mg,fabsf(g)); n++; delay(10); } if(!n)return false; float a=sum/n; Serial.printf("Bumper %.3f span %.3f gyro %.3f\n",a,hi-lo,mg); return fabsf(a)>=4.5f&&fabsf(a)<=8&&hi-lo<=0.5f&&mg<=2; }
bool finiteModel(const Model& m){ if(!isfinite(m.c))return false; for(int i=0;i<8;i++) if(!isfinite(m.w[i][0])||!isfinite(m.w[i][1])||!isfinite(m.b[i])||!isfinite(m.v[i]))return false; return true; }
float rnd(){ return (float)(esp_random()&0xffffff)/16777215.0f-0.5f; }
void randomModel(){ initialModel={}; for(int i=0;i<8;i++){ initialModel.w[i][0]=rnd(); initialModel.w[i][1]=rnd(); initialModel.v[i]=rnd(); } }
float train(Model& m,const Sample& s){ float x=s.theta/10,y=s.gyro/200,h[8],d[8],p=m.c; for(int i=0;i<8;i++){h[i]=tanhf(m.w[i][0]*x+m.w[i][1]*y+m.b[i]);p+=m.v[i]*h[i];} float e=p-s.target/200; for(int i=0;i<8;i++)d[i]=e*m.v[i]*(1-h[i]*h[i]); for(int i=0;i<8;i++){m.v[i]-=LR*e*h[i];m.w[i][0]-=LR*d[i]*x;m.w[i][1]-=LR*d[i]*y;m.b[i]-=LR*d[i];}m.c-=LR*e;return p*200; }
void learningTask(void*){ Model m=initialModel; uint32_t cumulative=total; LearnResult r={}; double ae=0,se=0,first=0,us=0; float tail[100]={}; bool active=false; Sample s; for(;;){ if(xQueueReceive(queueIn,&s,portMAX_DELAY)!=pdTRUE)continue; if(s.index==-1){r={};r.valid=finiteModel(m);ae=se=first=us=0;active=true;continue;} if(s.index==-2){r.total=cumulative;r.model=m;r.valid=r.valid&&active&&r.count>0; if(r.count){uint32_t k=r.count<100?r.count:100; float last=0;for(uint32_t i=0;i<k;i++)last+=tail[i];r.mae=ae/r.count;r.rmse=sqrt(se/r.count);r.first=first/k;r.last=last/k;r.meanUs=us/r.count;} xQueueOverwrite(queueOut,&r);active=false;continue;} if(!active||!r.valid||s.index<0||s.index>=N)continue; uint32_t t=micros();float p=train(m,s);bool ok=isfinite(p)&&finiteModel(m);uint32_t elapsed=micros()-t;if(!ok){r.valid=false;continue;}float e=p-s.target,ab=fabsf(e);ae+=ab;se+=(double)e*e;if(r.count<100)first+=ab;tail[r.count%100]=ab;r.count++;cumulative++;
 if(!addExperience(s.theta,s.gyro,s.target)){r.valid=false;continue;}
 for(int k=0;k<REPLAY;k++){
 uint32_t j=(k%2==0&&priorityCount)?priorityIds[esp_random()%priorityCount]:esp_random()%used;
 Experience e=history[j]; Sample q={0,e.theta,e.gyro,e.target};
 float pred=train(m,q);if(!isfinite(pred)||!finiteModel(m)){r.valid=false;break;}cumulative++;
 }
 elapsed=micros()-t;us+=elapsed;if(elapsed>r.maxUs)r.maxUs=elapsed;learned[s.index]={p,cumulative,elapsed,true};if(r.count%8==0)vTaskDelay(1); } }
bool marker(int i){ Sample s={};s.index=i;return xQueueSend(queueIn,&s,pdMS_TO_TICKS(1000))==pdTRUE; }
Run balance(){ Run r={};r.reason="Unknown";r.rms=NAN;float angle,g; if(!stopMotors()){r.reason="Stop error";return r;}r.stopped=true;if(!imu(angle,g)){r.reason="IMU error";return r;}if(rd8(M1,REG_MODE)!=3||rd8(M2,REG_MODE)!=3||rd8(M1,REG_ERROR)!=0||rd8(M2,REG_ERROR)!=0){r.reason="Motor state error";return r;} M5.Display.fillScreen(C_GREEN);r.stopped=false;bool a=wr8(M1,REG_OUTPUT,1),b=wr8(M2,REG_OUTPUT,1);if(!a||!b){r.reason="Enable error";r.stopped=stopMotors();return r;}uint32_t start=micros(),last=start,next=start+PERIOD;bool released=false;float sum=0;
 while(true){while((int32_t)(next-micros())>0)delayMicroseconds(50);uint32_t now=micros(),dt=now-last,t=now-start;last=now;if(dt>r.maxDt)r.maxDt=dt;if(!dt||dt>20000){r.reason="Cycle timeout";break;}M5.update();if(M5.BtnA.wasPressed()||M5.BtnC.isPressed()){r.reason="Button stop";break;}if(t>=10000000UL){r.reason="Time limit";break;}if(r.count>=N){r.reason="Buffer limit";break;}float aa,gx;if(!imu(aa,gx)){r.reason="IMU error";break;}gx-=bias;float d=dt*1e-6f,alpha=TAU/(TAU+d);angle=alpha*(angle+gx*d)+(1-alpha)*aa;float theta=angle-offset;if(!isfinite(theta)||!isfinite(gx)||fabsf(theta)>=10){r.reason="Safety angle";break;}if(!released&&fabsf(theta)<=4.5f){released=true;r.rise=t/1000;}if(released&&fabsf(theta)>=8){r.reason="Fall";break;}if(!released&&t>=1000000UL){r.reason="Rise failure";break;}int u=(int)constrain(-KP*theta-KD*gx,-200.0f,200.0f);bool m1=current(M1,u),m2=current(M2,-u);if(!m1||!m2){r.reason="Motor I2C error";break;}uint32_t i=r.count++;rows[i]={t,dt,0,theta,gx,u,released};Sample s={(int)i,theta,gx,(float)u};if(xQueueSend(queueIn,&s,0)!=pdTRUE)r.dropped++;bool fault=false;if(i%10==0){int o1=rd8(M1,REG_OUTPUT),o2=rd8(M2,REG_OUTPUT),e1=rd8(M1,REG_ERROR),e2=rd8(M2,REG_ERROR);fault=o1!=1||o2!=1||e1!=0||e2!=0;}if(released&&t>=2000000UL){sum+=theta*theta;r.eval++;r.maxAngle=fmaxf(r.maxAngle,fabsf(theta));}uint32_t proc=micros()-now;rows[i].proc=proc;if(proc>r.maxProc)r.maxProc=proc;if(fault){r.reason="Motor diagnostic error";break;}if(proc>=PERIOD){r.reason="Processing overrun";break;}next+=PERIOD; }
 r.stopped=stopMotors();if(!r.stopped)r.reason="STOP ERROR";if(r.eval)r.rms=sqrtf(sum/r.eval);return r; }

uint32_t checksum(const Checkpoint& c){ const uint8_t* p=(const uint8_t*)&c;uint32_t h=2166136261u;for(size_t i=0;i<offsetof(Checkpoint,crc);i++){h^=p[i];h*=16777619u;}return h; }
bool readCheckpoint(const char* path,Checkpoint& c){File f=LittleFS.open(path,"r");if(!f)return false;bool ok=f.size()==sizeof(c)&&f.read((uint8_t*)&c,sizeof(c))==sizeof(c);f.close();return ok&&c.magic==0x4E4E3231&&c.version==1&&c.crc==checksum(c)&&finiteModel(c.model);}
bool loadModel(){Checkpoint a={},b={};bool va=readCheckpoint("/replay_model.bin",a),vb=readCheckpoint("/replay_model_backup.bin",b);if(!va&&!vb){if(LittleFS.exists("/replay_model.bin")||LittleFS.exists("/replay_model_backup.bin"))return false;if(!readCheckpoint("/model.bin",a)||a.total!=9990)return false;initialModel=a.model;total=a.total;trial=0;}else{Checkpoint c=(!vb||(va&&a.trial>=b.trial))?a:b;initialModel=c.model;total=c.total;trial=c.trial;}evaluatedModel=initialModel;baseTotal=total;return true;}
bool loadHistory(){history=(Experience*)heap_caps_malloc(CAP*sizeof(Experience),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);priorityIds=(uint16_t*)heap_caps_malloc(CAP*sizeof(uint16_t),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);if(!history||!priorityIds)return false;
 for(int i=1;i<=10;i++){char path[48];snprintf(path,sizeof(path),"/trial_%03d.csv",i);File f=LittleFS.open(path,"r");if(!f)return false;String header=f.readStringUntil('\n');if(!header.startsWith("time_ms,theta,gyro,u_pd,")){f.close();return false;}int n=0;while(f.available()){String line=f.readStringUntil('\n');float t,a,g,u;if(sscanf(line.c_str(),"%f,%f,%f,%f,",&t,&a,&g,&u)!=4||!addExperience(a,g,u)){f.close();return false;}n++;}f.close();if(n!=999)return false;delay(1);}return used==9990;}
bool saveModel(const LearnResult& l){Checkpoint c={};c.magic=0x4E4E3231;c.version=1;c.trial=trial;c.total=l.total;c.model=l.model;c.crc=checksum(c);File f=LittleFS.open("/replay_model.tmp","w");if(!f)return false;bool ok=f.write((const uint8_t*)&c,sizeof(c))==sizeof(c);f.close();Checkpoint verify={};if(!ok||!readCheckpoint("/replay_model.tmp",verify))return false;Checkpoint old={};if(readCheckpoint("/replay_model.bin",old)){if(LittleFS.exists("/replay_model_backup.bin")&&!LittleFS.remove("/replay_model_backup.bin"))return false;if(!LittleFS.rename("/replay_model.bin","/replay_model_backup.bin"))return false;}else if(LittleFS.exists("/replay_model.bin")&&!LittleFS.remove("/replay_model.bin"))return false;return LittleFS.rename("/replay_model.tmp","/replay_model.bin"); }
void trialPath(char* p,size_t n,uint32_t id){snprintf(p,n,"/replay_%03lu.csv",(unsigned long)id);}
bool saveResults(const Run& r,const LearnResult& l){char path[48];trialPath(path,sizeof(path),trial);if(LittleFS.exists(path))return false;File f=LittleFS.open(path,"w");if(!f)return false;bool ok=f.println("time_ms,theta,gyro,u_pd,u_ai,error_ai_minus_pd,cumulative_samples,train_us,dt_us,proc_us,released,learn_valid")>0;for(uint32_t i=0;i<r.count&&ok;i++){const auto& c=rows[i];const auto& a=learned[i];ok=f.printf("%.3f,%.5f,%.5f,%d,",c.time/1000.0,c.theta,c.gyro,c.command)>0;if(a.valid)ok=ok&&f.printf("%.5f,%.5f,%lu,%lu,",a.prediction,a.prediction-c.command,(unsigned long)a.cumulative,(unsigned long)a.us)>0;else ok=ok&&f.print(",,,,")>0;ok=ok&&f.printf("%lu,%lu,%d,%d\n",(unsigned long)c.dt,(unsigned long)c.proc,c.released,a.valid)>0;}f.close();if(!ok)return false;bool header=!LittleFS.exists("/replay_summary.csv");f=LittleFS.open("/replay_summary.csv","a");if(!f)return false;if(header)ok=f.println("trial,reason,control_samples,rise_ms,angle_rms,max_angle,max_dt_us,max_proc_us,dropped,new_samples,cumulative_updates,mae,rmse,first100_mae,last100_mae,mean_batch_us,max_batch_us,learning_valid")>0;ok=ok&&f.printf("%lu,%s,%lu,%lu,%.5f,%.5f,%lu,%lu,%lu,%lu,%lu,%.5f,%.5f,%.5f,%.5f,%.2f,%lu,%d\n",(unsigned long)trial,r.reason,(unsigned long)r.count,(unsigned long)r.rise,r.rms,r.maxAngle,(unsigned long)r.maxDt,(unsigned long)r.maxProc,(unsigned long)r.dropped,(unsigned long)l.count,(unsigned long)l.total,l.mae,l.rmse,l.first,l.last,l.meanUs,(unsigned long)l.maxUs,l.valid)>0;f.close();return ok; }
void dumpFile(const char* path){File f=LittleFS.open(path,"r");if(!f)return;Serial.printf("\n===== BEGIN %s =====\n",path);uint8_t buf[256];while(f.available()){size_t n=f.read(buf,sizeof(buf));if(!n)break;Serial.write(buf,n);delay(1);}f.close();Serial.printf("\n===== END %s =====\n",path);}
float predict(const Model& m,float theta,float gyro){float p=m.c;for(int i=0;i<8;i++)p+=m.v[i]*tanhf(m.w[i][0]*theta/10+m.w[i][1]*gyro/200+m.b[i]);return p*200;}
bool saveGrid(){if(!stopMotors())return false;char path[64];snprintf(path,sizeof(path),"/replay_grid_%03lu.csv",(unsigned long)trial);if(LittleFS.exists(path)){dumpFile(path);return true;}if(LittleFS.totalBytes()-LittleFS.usedBytes()<160000)return false;File f=LittleFS.open(path,"w");if(!f)return false;bool ok=f.println("theta,gyro,u_pd,u_ai_raw,u_ai_clipped,error_raw,error_clipped")>0;double ae=0,se=0;uint32_t n=0;for(int i=-16;i<=16&&ok;i++){for(int j=-40;j<=40&&ok;j++){float theta=i*0.5f,gyro=j*5.0f;int pd=(int)constrain(-KP*theta-KD*gyro,-200.0f,200.0f);float raw=predict(evaluatedModel,theta,gyro);if(!isfinite(raw)){ok=false;break;}int clipped=(int)constrain(raw,-200.0f,200.0f);float e=raw-pd;ae+=fabsf(e);se+=(double)e*e;n++;ok=f.printf("%.2f,%.2f,%d,%.5f,%d,%.5f,%d\n",theta,gyro,pd,raw,clipped,e,clipped-pd)>0;}delay(1);}f.close();if(!ok){LittleFS.remove(path);return false;}Serial.printf("Grid points=%lu raw MAE=%.4f RMSE=%.4f\n",(unsigned long)n,ae/n,sqrt(se/n));screen("Grid saved - motors OFF");return true;}

void dumpAll(){screen("Exporting CSV...");dumpFile("/replay_summary.csv");File root=LittleFS.open("/");for(File f=root.openNextFile();f;f=root.openNextFile()){String name=f.name();f.close();if(!name.startsWith("/"))name="/"+name;if(name.startsWith("/replay_")&&name.endsWith(".csv")&&name!="/replay_summary.csv")dumpFile(name.c_str());}root.close();screen("Export complete\nA: Trial  B: Export");}
void setup(){auto cfg=M5.config();M5.begin(cfg);Serial.begin(115200);delay(2000);screen("Ver.2.3 REPLAY PD");if(!motorInit()){fail("Motor init failed");return;}if(xPortGetCoreID()!=1){fail("Wrong control core");return;}if(!LittleFS.begin(false)){fail("LittleFS mount error");return;}if(!loadModel()){fail("Model invalid");return;}if(!loadHistory()){fail("History/PSRAM error");return;}Serial.printf("History %lu priority %lu\n",(unsigned long)used,(unsigned long)priorityCount); // avoid overwriting any existing trial, including interrupted saves
 File root=LittleFS.open("/");for(File f=root.openNextFile();f;f=root.openNextFile()){String n=f.name();f.close();if(n.startsWith("/"))n.remove(0,1);if(n.startsWith("replay_")&&n.endsWith(".csv")){uint32_t id=strtoul(n.c_str()+7,nullptr,10);if(id>trial)trial=id;}}root.close();queueIn=xQueueCreate(128,sizeof(Sample));queueOut=xQueueCreate(1,sizeof(LearnResult));if(!queueIn||!queueOut||xTaskCreatePinnedToCore(learningTask,"NN",8192,nullptr,1,nullptr,0)!=pdPASS){fail("Learning init error");return;}screen("Upright: A calibrate\nB: Export CSV\nC: Grid (after cal)");for(;;){M5.update();if(M5.BtnB.wasPressed()){dumpAll();screen("Upright: A calibrate");}if(M5.BtnA.wasPressed())break;delay(10);}releaseA();if(!calibrate()){fail("Calibration failed");return;}ready=true;screen("Bumper: A start\nB: Export CSV\nC: Grid (after cal)");Serial.printf("Restored trial=%lu samples=%lu\n",(unsigned long)trial,(unsigned long)total);}
void loop(){if(!ready){if(busReady)stopMotors();delay(250);return;}M5.update();if(M5.BtnB.wasPressed()){dumpAll();return;}if(M5.BtnC.wasPressed()){if(!saveGrid())fail("Grid error");return;}if(!M5.BtnA.wasPressed()){delay(10);return;}releaseA();if(!stopMotors()){fail("Stop error");return;}if(LittleFS.totalBytes()-LittleFS.usedBytes()<160000){screen("Storage low\nB: Export CSV\nC: Grid (after cal)",C_YELLOW);return;}if(used+N>CAP){screen("RAM buffer full\nRestart to reload",C_YELLOW);return;}if(!bumper()){screen("Start rejected\nA: Retry",C_YELLOW);return;}trial++;memset(learned,0,sizeof(learned));if(!marker(-1)){fail("Queue begin error");return;}Run r=balance();if(!r.stopped){fail("CUT MOTOR POWER");return;}if(!marker(-2)){fail("Queue end error");return;}LearnResult l={};if(xQueueReceive(queueOut,&l,pdMS_TO_TICKS(3000))!=pdTRUE){fail("Learning timeout");return;} // queue completion synchronizes all learned[] writes
 if(!saveResults(r,l)){fail("CSV save error");return;}if(!l.valid||r.dropped||l.count!=r.count){fail("Learning invalid");return;}if(!saveModel(l)){fail("Model save error");return;}evaluatedModel=l.model;screen("Saved - REPLAY PD");M5.Display.printf("Trial: %lu\n%s\nRMS: %.3f deg\nMAE: %.3f\nLast100: %.3f\nUpdates: %lu\nDrop: %lu\nA: Next B: Export\n",(unsigned long)trial,r.reason,r.rms,l.mae,l.last,(unsigned long)l.total,(unsigned long)r.dropped);Serial.printf("Saved trial %lu: %s, RMS %.4f, MAE %.4f, train %lu, max dt %lu us\n",(unsigned long)trial,r.reason,r.rms,l.mae,(unsigned long)l.count,(unsigned long)r.maxDt);delay(400);}
