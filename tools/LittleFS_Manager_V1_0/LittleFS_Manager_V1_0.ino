#include <M5Unified.h>
#include <LittleFS.h>
// Disconnect motor cables before running this utility.
String line, pending;
File upload;
String dest;
uint32_t expected=0, received=0, hash=2166136261u, expectedHash=0;
bool mounted=false;
uint32_t stepHash(uint32_t h,uint8_t b){return (h^b)*16777619u;}
bool safeName(String p){if(!p.startsWith("/")||p.length()<2||p.length()>80)return false; for(unsigned i=1;i<p.length();i++){char c=p[i];if(!isalnum((unsigned char)c)&&c!='_'&&c!='-'&&c!='.')return false;}return p.indexOf("..")<0;}
void info(){Serial.printf("SPACE %lu %lu %lu\n",(unsigned long)LittleFS.totalBytes(),(unsigned long)LittleFS.usedBytes(),(unsigned long)(LittleFS.totalBytes()-LittleFS.usedBytes()));}
void listing(){File root=LittleFS.open("/"); File f=root.openNextFile();while(f){if(!f.isDirectory()){String p=f.name();if(!p.startsWith("/"))p="/"+p;Serial.printf("FILE %s %lu\n",p.c_str(),(unsigned long)f.size());}f.close();f=root.openNextFile();}root.close();Serial.println("END");}
void abortUpload(){if(upload)upload.close();LittleFS.remove("/.lfm_upload.tmp");dest="";}
int nib(char c){if(c>='0'&&c<='9')return c-'0';if(c>='a'&&c<='f')return c-'a'+10;if(c>='A'&&c<='F')return c-'A'+10;return -1;}
void command(String s){s.trim();if(!mounted){Serial.println("ERR mount");return;}
 if(dest.length()){
  if(s=="ABORT"){abortUpload();Serial.println("OK");return;}
  if(s=="FINISH"){upload.flush();upload.close();bool ok=received==expected&&hash==expectedHash&&!LittleFS.exists(dest)&&LittleFS.rename("/.lfm_upload.tmp",dest);if(!ok)abortUpload();else dest="";Serial.println(ok?"OK":"ERR restore");return;}
  if(!s.startsWith("DATA ")){Serial.println("ERR upload active");return;}String h=s.substring(5);if(h.length()%2||h.length()>512||received+h.length()/2>expected){abortUpload();Serial.println("ERR length");return;}uint8_t b[256];for(unsigned i=0;i<h.length()/2;i++){int a=nib(h[2*i]),z=nib(h[2*i+1]);if(a<0||z<0){abortUpload();Serial.println("ERR hex");return;}b[i]=a*16+z;}size_t n=h.length()/2;if(upload.write(b,n)!=n){abortUpload();Serial.println("ERR write");return;}for(size_t i=0;i<n;i++)hash=stepHash(hash,b[i]);received+=n;Serial.println("OK");return;
 }
 if(s=="INFO"){info();return;}if(s=="LIST"){listing();return;}if(s=="HELP"){Serial.println("INFO | LIST | CAT /file.csv | GET /file | DELETE /file.csv | CONFIRM /file.csv | CANCEL | RESTORE /file.bin size hash");return;}
 int k=s.indexOf(' ');String op=s.substring(0,k<0?s.length():k),p=k<0?"":s.substring(k+1);if(op=="CANCEL"){pending="";Serial.println("OK");return;}
 if(op=="RESTORE"){int a=p.indexOf(' '),b=p.lastIndexOf(' ');if(a<1||b<=a){Serial.println("ERR args");return;}String name=p.substring(0,a);expected=strtoul(p.substring(a+1,b).c_str(),nullptr,10);expectedHash=strtoul(p.substring(b+1).c_str(),nullptr,16);if(!safeName(name)||!name.endsWith(".bin")||LittleFS.exists(name)||LittleFS.exists("/.lfm_upload.tmp")||!expected||expected>LittleFS.totalBytes()-LittleFS.usedBytes()){Serial.println("ERR restore refused");return;}upload=LittleFS.open("/.lfm_upload.tmp","w");if(!upload){Serial.println("ERR open");return;}dest=name;received=0;hash=2166136261u;Serial.println("OK");return;}
 if(!safeName(p)){Serial.println("ERR name");return;}
 if(op=="DELETE"){if(!p.endsWith(".csv")||!LittleFS.exists(p)){Serial.println("ERR protected or missing");return;}pending=p;Serial.println("CONFIRM "+p);return;}
 if(op=="CONFIRM"){bool ok=p==pending&&p.endsWith(".csv");pending="";Serial.println(ok&&LittleFS.remove(p)?"OK":"ERR delete");return;}
 if(op=="GET"||op=="CAT"){if(op=="CAT"&&!p.endsWith(".csv")){Serial.println("ERR CSV only");return;}File f=LittleFS.open(p,"r");if(!f||f.isDirectory()){Serial.println("ERR open");return;}Serial.printf("BEGIN %lu\n",(unsigned long)f.size());uint8_t buf[128];uint32_t h=2166136261u;while(f.available()){size_t n=f.read(buf,sizeof(buf));if(!n)break;for(size_t i=0;i<n;i++)h=stepHash(h,buf[i]);if(op=="GET"){char out[257];const char* hex="0123456789abcdef";for(size_t i=0;i<n;i++){out[2*i]=hex[buf[i]>>4];out[2*i+1]=hex[buf[i]&15];}out[2*n]=0;Serial.println(out);}else Serial.write(buf,n);delay(1);}f.close();Serial.printf("\nEND %08lx\n",(unsigned long)h);return;}
 Serial.println("ERR command");}
void setup(){M5.begin();Serial.begin(115200);M5.Display.setTextSize(2);M5.Display.println("LittleFS Manager 1.0\nMOTORS DISCONNECTED");mounted=LittleFS.begin(false);M5.Display.println(mounted?"Serial: 115200\nHELP / INFO / LIST":"Mount failed\nNO FORMAT");Serial.println(mounted?"READY":"ERR mount");}
void loop(){while(Serial.available()){char c=Serial.read();if(c=='\n'){command(line);line="";}else if(c!='\r'){if(line.length()<600)line+=c;else{line="";Serial.println("ERR line too long");}}}delay(2);}
