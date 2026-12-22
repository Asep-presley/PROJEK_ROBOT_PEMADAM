#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <HX711.h>
#include <ESP32Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// ================================================================
// PROJEK UAS INSTRUMENTASI & SISTEM KENDALI                                          RALPH KONTOL
// ESP32-U / WROOM-32U 38 pin, conveyor RGB tiga keranjang                            RALPH KONTOL
// Kalibrasi dan START/STOP via Serial Monitor; web monitoring.                       RALPH KONTOL
// ================================================================

// --- GPIO (ESP32 klasik WROOM-32U, bukan ESP32-S3/C3) ---
const int HX_DT[3]  = {32, 25, 27};
const int HX_SCK[3] = {33, 26, 14};
const int FC_PIN[3] = {35, 36, 39};
const int SERVO_PIN[3] = {18, 19, 21};
const int COLOR_S2 = 16, COLOR_S3 = 17, COLOR_OUT = 34;
// TCS3200: S0 HIGH, S1 LOW (20%); OE LOW apabila tersedia.
const int MOTOR_EN = 22, MOTOR_IN1 = 13, MOTOR_IN2 = 23;
const int FC_ACTIVE = LOW; // Jika modul FC51 aktif HIGH, ubah menjadi HIGH.
const bool MOTOR_REVERSE = false; // Ubah jika arah motor terbalik.

// --- Pengaturan dan batas awal ---
const char* AP_NAME = "CONVEYOR-UAS";
const char* AP_PASSWORD = "conveyor123";
const char* NAME[3] = {"MERAH", "HIJAU", "BIRU"};
const char* COLOR_NAME[4] = {"KOSONG", "MERAH", "HIJAU", "BIRU"};
const double CAPACITY = 5000.0;  // Rating sensor dalam gram (beban fisik total).
const double DEFAULT_LIMIT = 1000.0; // Gram NET keranjang; ubah via LIMIT.
const int WEIGHT_WINDOW = 5, HX_CAL_SAMPLES = 80, COLOR_CAL_SAMPLES = 20;
const double MIN_CAL_RATIO = 10.0, ZERO_BAND = 1.0;
const double ALPHA_SLOW = 0.20, ALPHA_FAST = 0.85, FAST_CHANGE = 5.0;
const double NOISE_LIMIT = 10.0; // Peringatan; rentang sampel juga naik saat beban bergerak.
const unsigned long HX_STALE_MS = 1500, CAL_TIMEOUT_MS = 25000;
const unsigned long CAL_SETTLE_MS = 1000, FC_DEBOUNCE_MS = 25;
const unsigned long COLOR_PERIOD_MS = 12, COLOR_STALE_MS = 900;
const unsigned long GATE_WAIT_MS = 600, CLASSIFY_TIMEOUT_MS = 3000;
const unsigned long TRAVEL_TIMEOUT_MS = 12000, DROP_SETTLE_MS = 900;
const unsigned long DROP_TIMEOUT_MS = 4500;
const unsigned long COLOR_PULSE_TIMEOUT_US = 6000;
const float EMPTY_CHROMA = 0.045f, EMPTY_LEVEL = 0.20f;
const float COLOR_MAX_DISTANCE = 0.16f, COLOR_MARGIN = 0.025f;
const float MIN_PROFILE_DISTANCE = 0.06f;
const int COLOR_CONFIRM = 3;
const uint32_t MAGIC = 0x43565235UL;

enum Phase { STOPPED, WAIT_ITEM, CLASSIFY, OPEN_GATE, MOVING, WAIT_DROP, HOLD_FULL, FAULT };
enum WeightJob { W_IDLE, W_TARE, W_CAL };

struct Config {
  uint32_t magic;
  uint8_t scaleMask, colorMask;
  double factor[3], limit[3];
  float profile[4][3];
  uint8_t closeAngle[3], openAngle[3];
};
struct Bin {
  HX711 hx;
  Servo servo;
  bool online = false, tareReady = false, filterReady = false;
  bool full = false, gate = false, failed = false;
  bool fcRaw = false, fcStable = false;
  unsigned long fcChanged = 0, lastSample = 0;
  uint32_t count = 0;
  long raw = 0, window[WEIGHT_WINDOW] = {};
  int winCount = 0, winPos = 0;
  double offset = 0, tareNoise = 0, adc = 0, noise = 0;
  double rawWeight = 0, weight = 0, ratio = 0;
  WeightJob job = W_IDLE;
  unsigned long jobAt = 0;
  int jobCount = 0;
  double reference = 0;
  long cal[HX_CAL_SAMPLES] = {};
  const char* message = "Lakukan TARE dan CAL";
};
struct ColorJob {
  int index = -1, count = 0;
  unsigned long at = 0;
  float samples[COLOR_CAL_SAMPLES][3] = {};
};

// Prototipe eksplisit untuk tipe custom (Arduino sketch preprocessor).
void resetFilter(Bin &b);
bool weightValid(int i);
void abortWeight(int i, const char* message);
void fail(const char* message);
void setPhase(Phase p);
void startWeightJob(int i, WeightJob job, double reference);

Config cfg;
Bin bins[3];
ColorJob colorJob;
Preferences prefs;
WebServer server(80);
bool storageOK = false;
Phase phase = STOPPED;
bool armed = false, motorOn = false, needClear = false, monitorSerial = true;
int target = -1, candidate = -2, confirmations = 0;
unsigned long phaseAt = 0, dropClearAt = 0, lastPrint = 0;
const char* faultText = "";
const char* systemMessage = "STOP - lakukan kalibrasi";
int servoTest = -1;
unsigned long servoTestAt = 0;
float rgb[3] = {}, pendingRGB[3] = {};
bool rgbOK = false, rgbNew = false, cycleOK = true;
int colorChannel = 0;
unsigned long colorAt = 0, channelAt = 0;
int detected = -2;

// ================================================================
// MOTOR / SERVO / KESELAMATAN
// ================================================================
void motor(bool on) {
  if (!on) {
    digitalWrite(MOTOR_EN, LOW);
    motorOn = false;
    return;
  }
  if (!motorOn) {
    digitalWrite(MOTOR_IN1, MOTOR_REVERSE ? LOW : HIGH);
    digitalWrite(MOTOR_IN2, MOTOR_REVERSE ? HIGH : LOW);
    digitalWrite(MOTOR_EN, HIGH);
    motorOn = true;
  }
}
void gate(int i, bool open) {
  Bin &b = bins[i];
  if (b.gate == open) return;
  b.gate = open;
  if (b.servo.attached()) b.servo.write(open ? cfg.openAngle[i] : cfg.closeAngle[i]);
}
void closeAll() { for (int i=0;i<3;i++) gate(i,false); }
void safeStop() { motor(false); closeAll(); }
void setPhase(Phase p) { phase=p; phaseAt=millis(); }
void fail(const char* message) {
  armed=false; needClear=true; servoTest=-1;
  safeStop(); faultText=message; systemMessage=message;
  setPhase(FAULT);
  Serial.print("FAULT: "); Serial.println(message);
}
bool allFCclear() {
  for(int i=0;i<3;i++) if(bins[i].fcStable || bins[i].fcRaw) return false;
  return true;
}

// ================================================================
// PENYIMPANAN DATA
// ================================================================
void defaults() {
  memset(&cfg,0,sizeof(cfg));
  cfg.magic=MAGIC;
  for(int i=0;i<3;i++) {
    cfg.limit[i]=DEFAULT_LIMIT; cfg.closeAngle[i]=10; cfg.openAngle[i]=90;
  }
}
bool configValid() {
  if(cfg.magic!=MAGIC || (cfg.scaleMask&~7) || (cfg.colorMask&~15)) return false;
  for(int i=0;i<3;i++) {
    if(!isfinite(cfg.limit[i]) || cfg.limit[i]<=0 || cfg.limit[i]>CAPACITY) return false;
    if((cfg.scaleMask&(1<<i)) && (!isfinite(cfg.factor[i]) || fabs(cfg.factor[i])<1e-6)) return false;
    if(cfg.closeAngle[i]>180 || cfg.openAngle[i]>180 || cfg.closeAngle[i]==cfg.openAngle[i]) return false;
  }
  for(int i=0;i<4;i++) if(cfg.colorMask&(1<<i))
    for(int j=0;j<3;j++) if(!isfinite(cfg.profile[i][j])||cfg.profile[i][j]<=0) return false;
  return true;
}
void saveConfig() {
  if(storageOK && prefs.putBytes("cfg",&cfg,sizeof(cfg))==sizeof(cfg))
    Serial.println("Pengaturan tersimpan.");
  else Serial.println("PERINGATAN: gagal simpan NVS; data hanya aktif selama ESP32 menyala.");
}
void loadConfig() {
  defaults();
  storageOK=prefs.begin("conveyor-u5",false);
  if(storageOK && prefs.getBytesLength("cfg")==sizeof(cfg)) {
    if(prefs.getBytes("cfg",&cfg,sizeof(cfg))!=sizeof(cfg) || !configValid()) defaults();
  }
}

// ================================================================
// LOAD CELL: 3 HX711 INDEPENDEN, FILTER DAN KALIBRASI NONBLOCKING
// ================================================================
bool factorOK(int i) { return (cfg.scaleMask & (1<<i))!=0; }
bool adcValid(long v) { return v>-8388608L && v<8388607L; }
void resetFilter(Bin &b) {
  b.winCount=b.winPos=0; b.filterReady=false;
  b.rawWeight=b.weight=0;
}
void trimmed(long *v,int n,double &mean,double &noise) {
  for(int i=1;i<n;i++) {
    long x=v[i]; int j=i-1;
    while(j>=0&&v[j]>x) {v[j+1]=v[j];j--;}
    v[j+1]=x;
  }
  int t=n/5; int64_t total=0;
  for(int i=t;i<n-t;i++) total+=v[i];
  mean=(double)total/(n-2*t);
  noise=(double)v[n-t-1]-v[t];
}
bool weightValid(int i) {
  Bin &b=bins[i];
  return b.online && b.job==W_IDLE && b.tareReady && factorOK(i) && b.filterReady
         && isfinite(b.weight) && isfinite(b.rawWeight);
}
double displayWeight(int i) {
  return fabs(bins[i].weight)<=ZERO_BAND ? 0.0 : round(bins[i].weight*10.0)/10.0;
}
bool allFull() {
  for(int i=0;i<3;i++) if(!weightValid(i)||!bins[i].full) return false;
  return true;
}
bool anyCalibration() {
  if(colorJob.index>=0) return true;
  for(int i=0;i<3;i++) if(bins[i].job!=W_IDLE) return true;
  return false;
}
void abortWeight(int i,const char* message) {
  Bin &b=bins[i];
  if(b.job==W_IDLE)return;
  if(b.job==W_TARE)b.tareReady=false;
  if(b.job==W_CAL)cfg.scaleMask &= ~(1<<i);
  b.job=W_IDLE; b.failed=true; b.message=message;
  resetFilter(b);
  Serial.printf("HX%d GAGAL: %s\n",i+1,message);
}
void startWeightJob(int i,WeightJob job,double reference) {
  Bin &b=bins[i];
  if(job==W_TARE)b.tareReady=false;
  else {cfg.scaleMask &= ~(1<<i); cfg.factor[i]=0; b.ratio=0;}
  b.job=job; b.jobAt=millis(); b.jobCount=0; b.reference=reference;
  b.failed=false; b.full=false;
  b.message=job==W_TARE?"TARE sedang berjalan":"CAL sedang berjalan";
  resetFilter(b);
}
void finishWeightJob(int i) {
  Bin &b=bins[i];
  double mean,noise;
  trimmed(b.cal,HX_CAL_SAMPLES,mean,noise);
  WeightJob job=b.job;
  b.job=W_IDLE; resetFilter(b);
  if(job==W_TARE){
    b.offset=mean;b.tareNoise=noise;b.tareReady=true;
    b.message="TARE BERHASIL";
    Serial.printf("HX%d TARE OK | offset %.2f | noise ADC %.2f\n",i+1,mean,noise);
    return;
  }
  double delta=mean-b.offset;
  double n=fmax(1.0,fmax(b.tareNoise,noise));
  b.ratio=fabs(delta)/n;
  double f=delta/b.reference;
  Serial.printf("HX%d CAL | delta %.2f | noise %.2f | rasio %.2f\n",i+1,delta,n,b.ratio);
  if(b.ratio<MIN_CAL_RATIO || !isfinite(f) || fabs(f)<1e-6){
    cfg.scaleMask &= ~(1<<i);b.failed=true;
    b.message="CAL DITOLAK: sinyal terlalu kecil dibanding noise";
    Serial.printf("HX%d %s\n",i+1,b.message);return;
  }
  cfg.factor[i]=f;cfg.scaleMask|=(1<<i);b.message="KALIBRASI BERHASIL";
  Serial.printf("HX%d CAL OK | faktor %.8f | noise %.2f g\n",i+1,f,n/fabs(f));
  saveConfig();
}
void updateWeight(int i) {
  Bin &b=bins[i]; unsigned long now=millis();
  if(b.job!=W_IDLE && now-b.jobAt>CAL_TIMEOUT_MS)abortWeight(i,"Timeout kalibrasi");
  if(!b.hx.is_ready()){
    if(now-b.lastSample>HX_STALE_MS){
      b.online=false;abortWeight(i,"HX711 tidak merespons");resetFilter(b);
    }
    return;
  }
  long v=b.hx.read();b.raw=v;b.lastSample=millis();
  if(!adcValid(v)){
    b.online=false;abortWeight(i,"ADC saturasi");resetFilter(b);return;
  }
  b.online=true;
  if(b.job!=W_IDLE){
    if(millis()-b.jobAt<CAL_SETTLE_MS)return;
    b.cal[b.jobCount++]=v;
    if(b.jobCount>=HX_CAL_SAMPLES)finishWeightJob(i);
    return;
  }
  b.window[b.winPos]=v;b.winPos=(b.winPos+1)%WEIGHT_WINDOW;
  if(b.winCount<WEIGHT_WINDOW)b.winCount++;
  if(b.winCount<WEIGHT_WINDOW)return;
  long a[WEIGHT_WINDOW];
  for(int j=0;j<WEIGHT_WINDOW;j++)a[j]=b.window[j];
  trimmed(a,WEIGHT_WINDOW,b.adc,b.noise);
  if(!b.tareReady || !factorOK(i))return;
  b.rawWeight=(b.adc-b.offset)/cfg.factor[i];
  if(!b.filterReady){b.weight=b.rawWeight;b.filterReady=true;}
  else{
    double alpha=fabs(b.rawWeight-b.weight)>FAST_CHANGE?ALPHA_FAST:ALPHA_SLOW;
    b.weight+=alpha*(b.rawWeight-b.weight);
  }
  // Gunakan juga bobot terbaru agar proteksi overload tidak menunggu EMA.
  double instantaneous=(v-b.offset)/cfg.factor[i];
  if(instantaneous>=cfg.limit[i] || b.rawWeight>=cfg.limit[i] || b.weight>=cfg.limit[i]) b.full=true;
  else {
    double h=fmin(30.0,cfg.limit[i]*0.05);
    if(instantaneous<cfg.limit[i]-h && b.rawWeight<cfg.limit[i]-h &&
       b.weight<cfg.limit[i]-h)b.full=false;
  }
}

// ================================================================
// TCS3200: KALIBRASI KOSONG + R/G/B DAN KLASIFIKASI
// ================================================================
float sum3(const float *a){return a[0]+a[1]+a[2];}
float chroma(const float *a,const float *b) {
  float sa=sum3(a), sb=sum3(b);
  if(sa<=0||sb<=0)return 99;
  float d=0;
  for(int j=0;j<3;j++){float x=a[j]/sa-b[j]/sb;d+=x*x;}
  return sqrtf(d);
}
float levelDiff(const float *a,const float *b) {
  return fabsf(sum3(a)-sum3(b))/fmaxf(sum3(b),1.0f);
}
bool profilesOK(){
  if(cfg.colorMask!=15)return false;
  for(int i=1;i<=3;i++){
    if(chroma(cfg.profile[i],cfg.profile[0])<EMPTY_CHROMA &&
       levelDiff(cfg.profile[i],cfg.profile[0])<EMPTY_LEVEL)return false;
    for(int j=i+1;j<=3;j++)if(chroma(cfg.profile[i],cfg.profile[j])<MIN_PROFILE_DISTANCE)return false;
  }
  return true;
}
bool colorFresh(){return rgbOK && millis()-colorAt<COLOR_STALE_MS;}
int identify(){
  if(!colorFresh()||cfg.colorMask!=15)return -2;
  if(chroma(rgb,cfg.profile[0])<EMPTY_CHROMA && levelDiff(rgb,cfg.profile[0])<EMPTY_LEVEL)return -1;
  int best=-2;float d1=99,d2=99;
  for(int i=0;i<3;i++){
    float d=chroma(rgb,cfg.profile[i+1]);
    if(d<d1){d2=d1;d1=d;best=i;}else if(d<d2)d2=d;
  }
  return d1<=COLOR_MAX_DISTANCE && d2-d1>=COLOR_MARGIN ? best : -2;
}
void updateColor(){
  rgbNew=false;
  unsigned long now=millis();
  if(now-channelAt<COLOR_PERIOD_MS)return;
  channelAt=now;
  // S2/S3: merah 00, hijau 11, biru 01
  if(colorChannel==0)cycleOK=true;
  digitalWrite(COLOR_S2,colorChannel==1?HIGH:LOW);
  digitalWrite(COLOR_S3,colorChannel==0?LOW:HIGH);
  delayMicroseconds(300);
  unsigned long p=pulseIn(COLOR_OUT,LOW,COLOR_PULSE_TIMEOUT_US);
  if(!p)cycleOK=false;
  else pendingRGB[colorChannel]=500000.0f/p;
  colorChannel++;
  if(colorChannel==3){
    colorChannel=0;
    if(cycleOK){
      memcpy(rgb,pendingRGB,sizeof(rgb));rgbOK=true;rgbNew=true;colorAt=millis();
      detected=identify();
    }
  }
}
void startColorJob(int index){
  colorJob.index=index;colorJob.count=0;colorJob.at=millis();
  cfg.colorMask &= ~(1<<index);saveConfig();
  Serial.printf("COLOR %s: tahan objek/permukaan hingga selesai.\n",COLOR_NAME[index]);
}
void updateColorJob(){
  if(colorJob.index<0)return;
  unsigned long elapsed=millis()-colorJob.at;
  if(elapsed>10000){
    Serial.println("COLOR GAGAL: timeout, cek TCS3200.");colorJob.index=-1;return;
  }
  if(!rgbNew || elapsed<750)return;
  memcpy(colorJob.samples[colorJob.count++],rgb,sizeof(rgb));
  if(colorJob.count<COLOR_CAL_SAMPLES)return;
  int i=colorJob.index;
  float avg[3]={0,0,0};
  for(int k=0;k<COLOR_CAL_SAMPLES;k++)for(int j=0;j<3;j++)avg[j]+=colorJob.samples[k][j]/COLOR_CAL_SAMPLES;
  bool good=true;
  for(int k=0;k<COLOR_CAL_SAMPLES;k++)
    if(chroma(colorJob.samples[k],avg)>0.10f ||
       levelDiff(colorJob.samples[k],avg)>0.40f)good=false;
  colorJob.index=-1;
  if(!good){Serial.println("COLOR GAGAL: sampel bergerak/cahaya berubah. Ulangi.");return;}
  memcpy(cfg.profile[i],avg,sizeof(avg));cfg.colorMask|=(1<<i);
  Serial.printf("COLOR %s OK | R %.1f G %.1f B %.1f Hz\n",COLOR_NAME[i],avg[0],avg[1],avg[2]);
  saveConfig();
  if(cfg.colorMask==15 && !profilesOK())
    Serial.println("PERINGATAN: profil warna berdekatan dengan warna lain/background. Atur jarak/cahaya lalu kalibrasi ulang.");
}

// ================================================================
// FC51 + SORTIR OTOMATIS (SATU BARANG DI JALUR PADA SATU WAKTU)
// ================================================================
void arrival(int i){
  bins[i].count++;
  Serial.printf("FC%d barang masuk, total %lu\n",i+1,(unsigned long)bins[i].count);
  if((phase==MOVING||phase==HOLD_FULL) && target==i){
    motor(false);dropClearAt=0;setPhase(WAIT_DROP);
    systemMessage="Barang terdeteksi di keranjang tujuan";
    if(bins[i].full)gate(i,false);
  } else if(armed || (target>=0 && phase==WAIT_DROP)){
    fail("FC51 mendeteksi barang di luar jalur yang diharapkan");
  }
}
void updateFC(){
  unsigned long now=millis();
  for(int i=0;i<3;i++){
    Bin &b=bins[i];bool active=digitalRead(FC_PIN[i])==FC_ACTIVE;
    if(active!=b.fcRaw){b.fcRaw=active;b.fcChanged=now;}
    if(active!=b.fcStable && now-b.fcChanged>=FC_DEBOUNCE_MS){
      b.fcStable=active;
      if(active)arrival(i);
    }
  }
}
bool sensorsOK(){
  if(!colorFresh())return false;
  for(int i=0;i<3;i++)
    if(!bins[i].servo.attached() || !weightValid(i) ||
       bins[i].weight < -fmax(30.0,cfg.limit[i]*0.05))return false;
  return true;
}
void holdFull(const char* message){
  armed=false;safeStop();systemMessage=message;setPhase(HOLD_FULL);
  Serial.println(message);
}
void beginRoute(){
  safeStop();
  if(target<0||target>2){fail("Target tidak valid");return;}
  if(bins[target].full){holdFull("Keranjang tujuan OVERLOAD; kosongkan lalu START");return;}
  gate(target,true);systemMessage="Palang tujuan dibuka";setPhase(OPEN_GATE);
}
void control(){
  unsigned long now=millis();
  // Tes servo hanya ketika motor STOP; kembali tertutup otomatis.
  if(servoTest>=0){
    motor(false);
    if(now-servoTestAt>=1200){gate(servoTest,false);servoTest=-1;systemMessage="Tes servo selesai";}
    return;
  }
  if(phase==FAULT){safeStop();return;}
  if(anyCalibration()){safeStop();return;}
  // Tutup palang yang sudah penuh, walaupun barang masih bergerak.
  for(int i=0;i<3;i++)if(bins[i].full)gate(i,false);
  if(phase==WAIT_DROP){
    motor(false);
    if(target<0||target>2){fail("Target drop hilang");return;}
    if(armed && !sensorsOK()){fail("Sensor gagal saat barang masuk");return;}
    if(!bins[target].fcStable && !bins[target].fcRaw){
      gate(target,false);
      if(!dropClearAt)dropClearAt=now;
      if(now-dropClearAt>=DROP_SETTLE_MS && weightValid(target)){
        closeAll();target=-1;candidate=-2;confirmations=0;
        if(allFull()){holdFull("SEMUA KERANJANG OVERLOAD");}
        else if(armed){systemMessage="Menunggu barang berikutnya";setPhase(WAIT_ITEM);}
        else{systemMessage="STOP - siap START";setPhase(STOPPED);}
        return;
      }
    }else dropClearAt=0;
    if(now-phaseAt>DROP_TIMEOUT_MS){fail("FC51 terhalang atau berat belum valid setelah barang masuk");}
    return;
  }
  if(!armed){safeStop();return;}
  if(!profilesOK() || !sensorsOK()){fail("Sensor/kalibrasi tidak valid; conveyor dihentikan");return;}
  if(allFull()){holdFull("SEMUA KERANJANG OVERLOAD");return;}
  if(target>=0 && bins[target].full){
    holdFull("Keranjang tujuan OVERLOAD; kosongkan lalu START");return;
  }
  switch(phase){
    case WAIT_ITEM:
      closeAll();
      if(rgbNew){
        if(detected==-1)motor(true);
        else{
          motor(false);candidate=-2;confirmations=0;setPhase(CLASSIFY);
          systemMessage="Membaca warna barang";
        }
      }
      break;
    case CLASSIFY:
      motor(false);
      if(rgbNew){
        if(detected>=0 && detected==candidate)confirmations++;
        else {candidate=detected; confirmations=detected>=0?1:0;}
        if(confirmations>=COLOR_CONFIRM){target=candidate;beginRoute();break;}
      }
      if(now-phaseAt>CLASSIFY_TIMEOUT_MS)fail("Warna tidak dikenal atau barang melewati sensor");
      break;
    case OPEN_GATE:
      if(now-phaseAt>=GATE_WAIT_MS){motor(true);setPhase(MOVING);systemMessage="Barang menuju keranjang";}
      break;
    case MOVING:
      if(now-phaseAt>TRAVEL_TIMEOUT_MS)fail("Barang tidak mencapai FC51 tujuan");
      break;
    default: safeStop();break;
  }
}
void stopCommand(){
  for(int i=0;i<3;i++)abortWeight(i,"Dibatalkan oleh STOP");
  if(colorJob.index>=0){
    colorJob.index=-1;
    Serial.println("Kalibrasi warna dibatalkan.");
  }
  // Jika ada barang pada jalur, jangan melanjutkan secara buta.
  if(phase==CLASSIFY||phase==OPEN_GATE||phase==MOVING||phase==WAIT_DROP||
     (phase==HOLD_FULL&&target>=0)){
    needClear=true;faultText="STOP saat barang di jalur. Kosongkan jalur lalu CLEAR.";
  }
  armed=false;servoTest=-1;safeStop();target=-1;candidate=-2;confirmations=0;
  systemMessage=needClear?faultText:"STOP - tekan START jika siap";
  setPhase(needClear?FAULT:STOPPED);Serial.println(systemMessage);
}
void startCommand(){
  if(armed){Serial.println("Conveyor sudah aktif.");return;}
  if(needClear||phase==FAULT){Serial.println("Bersihkan jalur dan ketik CLEAR dahulu.");return;}
  if(anyCalibration()||servoTest>=0||phase==WAIT_DROP){Serial.println("Tunggu proses selesai.");return;}
  if(!profilesOK()||!sensorsOK()){Serial.println("START ditolak: kalibrasi warna, tare/faktor HX711, sensor dan servo harus valid.");return;}
  if(!allFCclear()){Serial.println("START ditolak: FC51 masih terhalang.");return;}
  if(allFull()){Serial.println("START ditolak: SEMUA KERANJANG OVERLOAD.");return;}
  if(target>=0&&bins[target].full){Serial.println("Keranjang target masih penuh.");return;}
  armed=true;candidate=-2;confirmations=0;faultText="";
  if(target>=0)beginRoute();
  else {setPhase(WAIT_ITEM);systemMessage="Menunggu barang"; }
  Serial.println("MODE OTOMATIS AKTIF");
}

// ================================================================
// KALIBRASI & PERINTAH SERIAL
// ================================================================
int binId(const char* s){
  if(!strcmp(s,"1")||!strcmp(s,"MERAH")||!strcmp(s,"RED"))return 0;
  if(!strcmp(s,"2")||!strcmp(s,"HIJAU")||!strcmp(s,"GREEN"))return 1;
  if(!strcmp(s,"3")||!strcmp(s,"BIRU")||!strcmp(s,"BLUE"))return 2;
  return -1;
}
int colorId(const char*s){
  if(!strcmp(s,"EMPTY")||!strcmp(s,"KOSONG")||!strcmp(s,"0"))return 0;
  int i=binId(s);return i<0?-1:i+1;
}
bool number(const char* s,double &v){
  char *end=nullptr;v=strtod(s,&end);
  return end!=s && *end=='\0' && isfinite(v);
}
bool allowedConfig(){
  if(armed||anyCalibration()||servoTest>=0||phase==WAIT_DROP){
    Serial.println("STOP dan tunggu proses yang sedang berjalan selesai.");return false;
  }
  return true;
}
const char* binStatus(int i){
  Bin &b=bins[i];
  if(!b.online)return "ERROR HX711";
  if(b.job==W_TARE)return "PROSES TARE";
  if(b.job==W_CAL)return "PROSES CAL";
  if(b.failed)return "KALIBRASI GAGAL";
  if(!b.tareReady)return "BELUM TARE";
  if(!factorOK(i))return "BELUM CAL";
  if(!weightValid(i))return "MENUNGGU";
  if(b.full)return "OVERLOAD";
  if(b.weight < -ZERO_BAND)return "CEK TARE";
  if(b.noise/fabs(cfg.factor[i])>NOISE_LIMIT)return "NOISE/GERAK";
  return "NORMAL";
}
const char* phaseText(){
  if(allFull())return "SEMUA KERANJANG OVERLOAD";
  switch(phase){
    case FAULT:return "GANGGUAN";
    case HOLD_FULL:return "OVERLOAD - STOP";
    case WAIT_DROP:return "MENUNGGU BARANG / BERAT";
    case CLASSIFY:return "DETEKSI WARNA";
    case OPEN_GATE:return "PALANG DIBUKA";
    case MOVING:return "SORTIR BERJALAN";
    case WAIT_ITEM:return "MENUNGGU BARANG";
    default:return anyCalibration()?"KALIBRASI":"STOP";
  }
}
void printMenu(){
  Serial.println("\n=== CONVEYOR RGB - ESP32-U ===");
  Serial.println("HELP / STATUS / MON 0 atau MON 1");
  Serial.println("TARE ALL | TARE 1 | TARE 2 | TARE 3");
  Serial.println("CAL 1 1000 | CAL ALL 1000 | CAL ALL 1000 1500 2000");
  Serial.println("COLOR EMPTY | COLOR RED | COLOR GREEN | COLOR BLUE");
  Serial.println("LIMIT ALL 1000 | LIMIT 1 1500   (gram net)");
  Serial.println("SERVO 1 10 90  (tertutup terbuka) | TEST 1");
  Serial.println("RESETCOUNT ALL | RESETCOUNT 1");
  Serial.println("START | STOP | CLEAR");
  Serial.println("1=merah  2=hijau  3=biru; kosongkan timbangan saat TARE.");
}
void printStatus(){
  Serial.printf("\n%s | Motor %s | target %s\n",phaseText(),motorOn?"ON":"OFF",target<0?"-":NAME[target]);
  for(int i=0;i<3;i++){
    Bin &b=bins[i];
    Serial.printf("%s HX%d | ADC %ld | %s",NAME[i],i+1,b.raw,binStatus(i));
    if(weightValid(i))Serial.printf(" | %.1f g / %.0f g",displayWeight(i),cfg.limit[i]);
    if(b.job!=W_IDLE)Serial.printf(" | %d/%d",b.jobCount,HX_CAL_SAMPLES);
    Serial.printf(" | FC %d | jumlah %lu | palang %s | faktor %.6f\n",
      b.fcStable?1:0,(unsigned long)b.count,b.gate?"BUKA":"TUTUP",cfg.factor[i]);
  }
  Serial.printf("TCS R %.1f G %.1f B %.1f Hz | deteksi %s | profil 0x%X\n",
    rgb[0],rgb[1],rgb[2],!colorFresh()?"ERROR":detected==-1?"KOSONG":detected<0?"UNKNOWN":NAME[detected],cfg.colorMask);
  if(colorJob.index>=0)Serial.printf("COLOR %s %d/%d\n",COLOR_NAME[colorJob.index],colorJob.count,COLOR_CAL_SAMPLES);
  if(faultText[0])Serial.println(faultText);
}
void handleLine(char* line){
  for(char* p=line;*p;p++)*p=toupper((unsigned char)*p);
  char* tok[8];int n=0;char* save=nullptr;
  for(char* p=strtok_r(line," \t",&save);p&&n<8;p=strtok_r(nullptr," \t",&save))tok[n++]=p;
  if(!n)return;
  const char* cmd=tok[0];
  if(!strcmp(cmd,"HELP")||!strcmp(cmd,"H")){printMenu();return;}
  if(!strcmp(cmd,"STATUS")||!strcmp(cmd,"F")){printStatus();return;}
  if(!strcmp(cmd,"STOP")){stopCommand();return;}
  if(!strcmp(cmd,"START")){startCommand();return;}
  if(!strcmp(cmd,"MON") && n==2){
    if(!strcmp(tok[1],"0"))monitorSerial=false;
    else if(!strcmp(tok[1],"1"))monitorSerial=true;
    else Serial.println("MON 0 atau MON 1");
    return;
  }
  if(!strcmp(cmd,"CLEAR")){
    if(armed||anyCalibration()||servoTest>=0||!allFCclear()){Serial.println("STOP, kosongkan FC51 dan tunggu proses.");return;}
    safeStop();needClear=false;faultText="";target=-1;candidate=-2;confirmations=0;
    setPhase(STOPPED);systemMessage="Gangguan direset; siap START";
    Serial.println(systemMessage);return;
  }
  if(!allowedConfig())return;
  if(target>=0 && strcmp(cmd,"RESETCOUNT")){Serial.println("Barang masih menunggu tujuan. STOP, kosongkan jalur, CLEAR sebelum konfigurasi.");return;}
  if(!strcmp(cmd,"COLOR")&&n==2){
    int k=colorId(tok[1]);
    if(k<0||!colorFresh()){Serial.println("Warna tidak valid atau TCS3200 belum siap.");return;}
    startColorJob(k);return;
  }
  if(!strcmp(cmd,"TARE")&&n==2){
    bool all=!strcmp(tok[1],"ALL");int k=binId(tok[1]);
    if(!all&&k<0){Serial.println("TARE 1/2/3/ALL");return;}
    for(int i=0;i<3;i++)if((all||i==k)&&!bins[i].online){Serial.println("HX711 belum siap.");return;}
    for(int i=0;i<3;i++)if(all||i==k)startWeightJob(i,W_TARE,0);
    Serial.println("TARE dimulai. Pastikan keranjang kosong.");return;
  }
  if(!strcmp(cmd,"CAL")&&(n==3||n==5)){
    bool all=!strcmp(tok[1],"ALL");int k=binId(tok[1]);double g[3]={};
    if(!all&&(k<0||n!=3)){Serial.println("CAL 1 1000 atau CAL ALL 1000 1500 2000");return;}
    for(int i=0;i<3;i++)if(all||i==k){
      if(!bins[i].online||!bins[i].tareReady){Serial.println("Lakukan TARE dahulu.");return;}
      if(!number(tok[n==5?2+i:2],g[i])||g[i]<=0||g[i]>CAPACITY){Serial.println("Berat referensi tidak valid.");return;}
    }
    for(int i=0;i<3;i++)if(all||i==k)startWeightJob(i,W_CAL,g[i]);
    saveConfig();Serial.println("CAL dimulai. Jangan gerakkan beban.");return;
  }
  if(!strcmp(cmd,"LIMIT")&&n==3){
    bool all=!strcmp(tok[1],"ALL");int k=binId(tok[1]);double g;
    if((!all&&k<0)||!number(tok[2],g)||g<10||g>CAPACITY){Serial.println("LIMIT 1 1000 atau LIMIT ALL 1000 (10-5000 g).");return;}
    for(int i=0;i<3;i++)if(all||i==k)cfg.limit[i]=g;
    saveConfig();return;
  }
  if(!strcmp(cmd,"SERVO")&&n==4){
    int k=binId(tok[1]);double a,b;
    if(k<0||!number(tok[2],a)||!number(tok[3],b)||a<0||a>180||b<0||b>180||
       a!=floor(a)||b!=floor(b)||a==b){Serial.println("SERVO 1 10 90 (tutup buka, 0-180)");return;}
    cfg.closeAngle[k]=a;cfg.openAngle[k]=b;
    bins[k].servo.write(cfg.closeAngle[k]);bins[k].gate=false;saveConfig();return;
  }
  if(!strcmp(cmd,"TEST")&&n==2){
    int k=binId(tok[1]);if(k<0||!bins[k].servo.attached()){Serial.println("TEST 1/2/3");return;}
    if(needClear || !allFCclear() || bins[k].full){Serial.println("Tes ditolak: bersihkan jalur dan kosongkan keranjang.");return;}
    safeStop();servoTest=k;servoTestAt=millis();gate(k,true);return;
  }
  if(!strcmp(cmd,"RESETCOUNT")&&n==2){
    bool all=!strcmp(tok[1],"ALL");int k=binId(tok[1]);
    if(!all&&k<0){Serial.println("RESETCOUNT ALL/1/2/3");return;}
    for(int i=0;i<3;i++)if(all||i==k)bins[i].count=0;
    Serial.println("Penghitung direset.");return;
  }
  Serial.println("Perintah tidak dikenal. Ketik HELP.");
}
void serialInput(){
  static char line[160];static int len=0;static bool overflow=false;
  int budget=160;
  while(Serial.available()&&budget--){
    char c=(char)Serial.read();
    if(c=='\r')continue;
    if(c=='\n'){
      if(overflow)Serial.println("Perintah terlalu panjang.");
      else{line[len]='\0';handleLine(line);}
      len=0;overflow=false;
    }else if(len<(int)sizeof(line)-1)line[len++]=c;else overflow=true;
  }
}

// ================================================================
// WEB MONITOR (READ ONLY) - HTML DITANAM DALAM SKETCH
// ================================================================
const char PAGE[] PROGMEM=R"WEB(
<!doctype html><html lang="id"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Conveyor RGB | UAS</title>
<style>
:root{--navy:#142238;--ink:#1b293e;--muted:#65758a;--border:#dce3eb;--bg:#f1f5f9}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px system-ui,-apple-system,Segoe UI,sans-serif}
header{background:var(--navy);color:white;padding:22px max(18px,calc((100% - 1160px)/2));display:flex;justify-content:space-between;align-items:center;gap:12px}
header h1{font-size:clamp(21px,3vw,30px);margin:0 0 5px;letter-spacing:-.6px}header p{font-size:12px;margin:0;color:#b5c4d8}
.conn{display:flex;align-items:center;gap:7px;white-space:nowrap;border:1px solid #526179;border-radius:20px;padding:8px 11px;font-size:12px}.dot{height:9px;width:9px;border-radius:50%;background:#eab308}.online .dot{background:#4ade80}.offline .dot{background:#f87171}
main{max-width:1200px;margin:auto;padding:18px}.alarm{padding:15px 18px;border-radius:10px;background:#dbeafe;color:#1e40af;font-weight:750;margin-bottom:14px}.alarm.danger{background:#fee2e2;color:#991b1b}.alarm.warn{background:#fef3c7;color:#92400e}
.summary{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:12px}.metric,.card,.panel{border:1px solid var(--border);border-radius:12px;background:#fff}.metric{padding:14px;min-width:0}.metric span,.small{font-size:12px;color:var(--muted)}.metric strong{display:block;font-size:clamp(19px,2.8vw,25px);margin:7px 0;overflow-wrap:anywhere}.metric small{display:block;color:var(--muted);font-size:11px}
h2{font-size:16px;margin:20px 0 10px}.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:14px}.card{border-top:4px solid var(--accent);padding:16px;overflow:hidden}.head{display:flex;gap:8px;justify-content:space-between;align-items:center}.head h3{margin:0;font-size:16px;color:var(--accent)}.badge{font-size:10px;font-weight:800;padding:5px 8px;background:#e8edf5;color:#41536b;border-radius:12px;white-space:nowrap}.badge.ok{background:#dcfce7;color:#166534}.badge.bad{background:#fee2e2;color:#991b1b}.badge.warn{background:#fef3c7;color:#92400e}
.weight{font-size:36px;font-weight:780;letter-spacing:-1.3px;font-variant-numeric:tabular-nums;margin:16px 0 0}.weight small{font-size:15px;font-weight:600;color:var(--muted)}.track{height:8px;background:#e8edf4;border-radius:9px;overflow:hidden;margin:12px 0 6px}.track i{display:block;width:0;height:100%;background:var(--accent);transition:width .18s}.barlabel{display:flex;justify-content:space-between;font-size:11px;color:var(--muted)}.details{display:grid;grid-template-columns:1fr 1fr;gap:13px;padding:15px 0;border-top:1px solid var(--border);margin-top:15px}.details span{display:block;font-size:11px;color:var(--muted);margin-bottom:4px}.details strong{font-size:14px;overflow-wrap:anywhere}.count{font-size:23px!important}.note{font-size:12px;color:var(--muted);min-height:36px;padding:10px;background:#f1f5f9;border-radius:8px;line-height:1.4}
.panel{padding:17px;margin-top:15px}.panel h2{margin:0 0 10px}.rgb{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:10px}.rgb div{background:#f1f5f9;border-radius:8px;padding:12px}.rgb strong{display:block;font-size:20px;margin-top:5px;font-variant-numeric:tabular-nums}.profiles{display:flex;flex-wrap:wrap;gap:7px;margin-top:12px}.profile{font-size:12px;border:1px solid var(--border);border-radius:8px;padding:7px}.profile.ok{color:#166534;background:#dcfce7}.profile.bad{color:#92400e;background:#fef3c7}footer{color:var(--muted);line-height:1.6;font-size:12px;margin-top:15px}
@media(max-width:870px){.grid{grid-template-columns:1fr}.summary{grid-template-columns:repeat(2,minmax(0,1fr))}.weight{font-size:34px}}@media(max-width:390px){main{padding:10px}header{padding:14px}.conn{padding:6px}.card{padding:13px}}
</style></head><body>
<header><div><h1>Conveyor RGB Otomatis</h1><p>Instrumentasi &amp; Sistem Kendali / ESP32-U</p></div><div id="connection" class="conn"><i class="dot"></i><span id="connectionText">Menghubungkan</span></div></header>
<main>
<div id="alarm" class="alarm">Menunggu ESP32...</div>
<div class="summary">
<div class="metric"><span>Motor conveyor</span><strong id="motor">--</strong><small id="phase">--</small></div>
<div class="metric"><span>Total barang</span><strong id="total">--</strong><small>3 keranjang</small></div>
<div class="metric"><span>Warna tujuan</span><strong id="target">--</strong><small id="detected">--</small></div>
<div class="metric"><span>Keranjang penuh</span><strong id="full">-- / 3</strong><small id="ready">--</small></div>
</div>
<h2>Monitoring berat dan jumlah barang</h2><div id="bins" class="grid"></div>
<section class="panel"><h2>Sensor warna TCS3200</h2><div class="rgb"><div><span style="color:#dc2626">MERAH (Hz)</span><strong id="r">--</strong></div><div><span style="color:#16a34a">HIJAU (Hz)</span><strong id="g">--</strong></div><div><span style="color:#2563eb">BIRU (Hz)</span><strong id="b">--</strong></div></div><div id="profiles" class="profiles"></div><p id="colorNote" class="small"></p></section>
<footer>Kalibrasi, START, STOP dan batas berat melalui Serial Monitor 115200 baud. Status palang merupakan perintah servo, bukan umpan balik posisi fisik. Penghitungan barang disimpan selama ESP32 menyala.</footer>
</main><script>
const names=['Merah','Hijau','Biru'], colors=['#dc2626','#16a34a','#2563eb'];
const el=id=>document.getElementById(id),fmt=(x,d=1)=>Number(x).toLocaleString('id-ID',{minimumFractionDigits:d,maximumFractionDigits:d});
for(let i=0;i<3;i++){const a=document.createElement('article');a.className='card';a.style.setProperty('--accent',colors[i]);a.innerHTML='<div class="head"><h3>'+names[i]+'</h3><span id="status'+i+'" class="badge">MENUNGGU</span></div><div class="weight"><span id="w'+i+'">--</span> <small>g</small></div><div class="track"><i id="bar'+i+'"></i></div><div class="barlabel"><span>0 g</span><span id="limit'+i+'">--</span></div><div class="details"><div><span>Barang masuk</span><strong class="count" id="cnt'+i+'">--</strong></div><div><span>FC51</span><strong id="fc'+i+'">--</strong></div><div><span>Palang servo</span><strong id="gate'+i+'">--</strong></div><div><span>ADC HX711</span><strong id="adc'+i+'">--</strong></div><div><span>Faktor CAL</span><strong id="factor'+i+'">--</strong></div><div><span>Noise</span><strong id="noise'+i+'">--</strong></div></div><div class="note" id="note'+i+'">Menunggu sensor.</div>';el('bins').appendChild(a)}
function set(id,v){el(id).textContent=v}
function offline(){el('connection').className='conn offline';set('connectionText','Terputus');set('alarm','KONEKSI TERPUTUS - data tidak tersedia');el('alarm').className='alarm danger';for(let id of ['motor','phase','total','target','detected','full','ready','r','g','b','colorNote'])set(id,'--');el('profiles').textContent='';for(let i=0;i<3;i++){for(let pre of ['w','cnt','fc','gate','adc','factor','noise','limit'])set(pre+i,'--');set('status'+i,'TERPUTUS');el('status'+i).className='badge bad';el('bar'+i).style.width='0%';set('note'+i,'Sambungkan ulang Wi-Fi ESP32.')} }
function render(d){el('connection').className='conn online';set('connectionText','Terhubung');
 const full=d.bins.filter(x=>x.valid&&x.full).length;let count=d.bins.reduce((a,b)=>a+b.count,0);
 set('alarm',d.allFull?'SEMUA KERANJANG OVERLOAD - CONVEYOR STOP':d.fault?'GANGGUAN: '+d.fault:d.message);
 el('alarm').className='alarm '+(d.fault||d.allFull?'danger':full||!d.ready?'warn':'');
 set('motor',d.motor?'BERJALAN':'STOP');set('phase',d.phase);set('total',count+' barang');
 set('target',d.target>=0?names[d.target]:'--');set('detected','Deteksi: '+(d.detected>=0?names[d.detected]:d.detected===-1?'KOSONG':'UNKNOWN'));
 set('full',full+' / 3');set('ready',d.ready?'Sistem siap':'Cek kalibrasi / sensor');
 for(let i=0;i<3;i++){const b=d.bins[i];set('status'+i,b.status);el('status'+i).className='badge '+(b.status==='NORMAL'?'ok':b.full||!b.online||b.failed?'bad':'warn');
 set('w'+i,b.valid?fmt(b.weight):'--');set('limit'+i,'Batas '+fmt(b.limit,0)+' g');set('cnt'+i,b.count+' barang');set('fc'+i,b.fc?'1 / TERHALANG':'0 / BEBAS');set('gate'+i,b.gate?'TERBUKA':'TERTUTUP');
 set('adc'+i,b.online?fmt(b.adc,0):'--');set('factor'+i,b.calibrated?fmt(b.factor,4):'--');set('noise'+i,b.valid?fmt(b.noise,1)+' g':'--');
 el('bar'+i).style.width=(b.valid?Math.max(0,Math.min(100,b.weight/b.limit*100)):0)+'%';
 set('note'+i,b.busy?b.message+' ('+b.progress+'%)':b.full&&b.valid?'OVERLOAD - palang ditutup':b.message);}
 set('r',d.colorOnline?fmt(d.rgb[0],0):'--');set('g',d.colorOnline?fmt(d.rgb[1],0):'--');set('b',d.colorOnline?fmt(d.rgb[2],0):'--');el('profiles').textContent='';
 ['Kosong','Merah','Hijau','Biru'].forEach((s,i)=>{let x=document.createElement('span');x.className='profile '+(d.colorMask&(1<<i)?'ok':'bad');x.textContent=s+': '+(d.colorMask&(1<<i)?'OK':'belum CAL');el('profiles').appendChild(x)});
 set('colorNote',d.colorCal>=0?'Kalibrasi '+['kosong','merah','hijau','biru'][d.colorCal]+': '+d.colorProgress+'%':d.colorProfilesOK?'Profil warna siap.':'Kalibrasi profil warna belum lengkap atau berdekatan.');
}
async function refresh(){let ctrl=new AbortController(),timer=setTimeout(()=>ctrl.abort(),3000);try{let res=await fetch('/api/status',{cache:'no-store',signal:ctrl.signal});if(!res.ok)throw Error('HTTP');render(await res.json())}catch(e){offline()}finally{clearTimeout(timer);setTimeout(refresh,450)}}refresh();
</script></body></html>
)WEB";

void jBool(String &s,bool b){s+=b?"true":"false";}
void jNum(String &s,double d,int n){if(isfinite(d))s+=String(d,n);else s+="null";}
void jText(String &s,const char* p) {
  s+='"';for(;*p;p++){if(*p=='"'||*p=='\\')s+='\\';if((unsigned char)*p>=32)s+=*p;}s+='"';
}
void sendStatus(){
  String s;s.reserve(3500);
  s="{\"motor\":";jBool(s,motorOn);
  s+=",\"armed\":";jBool(s,armed);
  s+=",\"allFull\":";jBool(s,allFull());
  s+=",\"ready\":";jBool(s,profilesOK()&&sensorsOK()&&!anyCalibration()&&!needClear&&!allFull());
  s+=",\"phase\":";jText(s,phaseText());s+=",\"message\":";
  const char* notice = anyCalibration() ? "Kalibrasi berjalan - conveyor STOP" : systemMessage;
  if(!anyCalibration() && phase==STOPPED && !needClear)
    notice=profilesOK()&&sensorsOK()?"STOP - siap START":"STOP - kalibrasi dan cek sensor";
  jText(s,notice);
  s+=",\"fault\":";jText(s,faultText);
  s+=",\"target\":";s+=String(target);
  s+=",\"detected\":";s+=String(colorFresh()?detected:-2);
  s+=",\"colorOnline\":";jBool(s,colorFresh());
  s+=",\"colorMask\":";s+=String((int)cfg.colorMask);
  s+=",\"colorProfilesOK\":";jBool(s,profilesOK());
  s+=",\"colorCal\":";s+=String(colorJob.index);
  s+=",\"colorProgress\":";s+=String(colorJob.index<0?0:colorJob.count*100/COLOR_CAL_SAMPLES);
  s+=",\"rgb\":[";for(int j=0;j<3;j++){if(j)s+=",";jNum(s,rgb[j],1);}s+="]";
  s+=",\"bins\":[";
  for(int i=0;i<3;i++){
    Bin &b=bins[i];bool valid=weightValid(i);
    if(i)s+=",";
    s+="{\"online\":";jBool(s,b.online);
    s+=",\"valid\":";jBool(s,valid);
    s+=",\"calibrated\":";jBool(s,factorOK(i));
    s+=",\"tare\":";jBool(s,b.tareReady);
    s+=",\"failed\":";jBool(s,b.failed);
    s+=",\"busy\":";jBool(s,b.job!=W_IDLE);
    s+=",\"progress\":";s+=String(b.job==W_IDLE?0:b.jobCount*100/HX_CAL_SAMPLES);
    s+=",\"weight\":";jNum(s,valid?displayWeight(i):0,1);
    s+=",\"limit\":";jNum(s,cfg.limit[i],1);
    s+=",\"adc\":";s+=String(b.raw);
    s+=",\"factor\":";jNum(s,cfg.factor[i],8);
    s+=",\"noise\":";jNum(s,valid?b.noise/fabs(cfg.factor[i]):0,2);
    s+=",\"count\":";s+=String((unsigned long)b.count);
    s+=",\"full\":";jBool(s,valid&&b.full);
    s+=",\"fc\":";jBool(s,b.fcStable);
    s+=",\"gate\":";jBool(s,b.gate);
    s+=",\"status\":";jText(s,binStatus(i));
    s+=",\"message\":";jText(s,!b.online?"Cek sambungan HX711":b.message);s+="}";
  }
  s+="]}";server.sendHeader("Cache-Control","no-store");
  server.send(200,"application/json",s);
}

// ================================================================
// SETUP DAN LOOP
// ================================================================
void setup(){
  Serial.begin(115200);
  pinMode(MOTOR_EN,OUTPUT);digitalWrite(MOTOR_EN,LOW);
  pinMode(MOTOR_IN1,OUTPUT);pinMode(MOTOR_IN2,OUTPUT);
  digitalWrite(MOTOR_IN1,LOW);digitalWrite(MOTOR_IN2,LOW);
  pinMode(COLOR_S2,OUTPUT);pinMode(COLOR_S3,OUTPUT);pinMode(COLOR_OUT,INPUT);
  loadConfig();
  for(int i=0;i<3;i++){
    Bin &b=bins[i];
    pinMode(FC_PIN[i],INPUT); // GPIO input-only: gunakan level 3.3V dan pull-up eksternal jika dibutuhkan.
    b.fcRaw=b.fcStable=(digitalRead(FC_PIN[i])==FC_ACTIVE);b.fcChanged=millis();
    b.hx.begin(HX_DT[i],HX_SCK[i]);b.lastSample=millis();
    b.servo.setPeriodHertz(50);b.servo.attach(SERVO_PIN[i],1000,2000);
    if(b.servo.attached())b.servo.write(cfg.closeAngle[i]);
    else fail("Servo gagal diinisialisasi");
    if(factorOK(i))b.message="Faktor tersimpan; kosongkan keranjang dan TARE";
    // Offset tidak disimpan: TARE manual setiap boot.
  }
  WiFi.mode(WIFI_AP);
  if(!WiFi.softAP(AP_NAME,AP_PASSWORD))Serial.println("Wi-Fi AP gagal.");
  server.on("/",HTTP_GET,[](){server.send_P(200,"text/html; charset=utf-8",PAGE);});
  server.on("/api/status",HTTP_GET,sendStatus);
  server.onNotFound([](){server.send(404,"text/plain","Not found");});
  server.begin();
  Serial.println("\nESP32-U CONVEYOR RGB READY");
  Serial.print("Wi-Fi: ");Serial.println(AP_NAME);
  Serial.print("Web: http://");Serial.println(WiFi.softAPIP());
  printMenu();
}
void loop(){
  serialInput();
  updateFC();
  for(int i=0;i<3;i++){updateWeight(i);updateFC();}
  updateColor();updateFC();updateColorJob();
  control();
  server.handleClient();
  updateFC();
  if(monitorSerial && millis()-lastPrint>=1800){lastPrint=millis();printStatus();}
  delay(1);
}
