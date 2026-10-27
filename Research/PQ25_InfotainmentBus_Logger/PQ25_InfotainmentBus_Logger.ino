#include <Arduino.h>
#include <driver/twai.h>
#include <ctype.h>
#include <string.h>

// VAGbit PQ Event Logger 1.5.0. GPIO17 TX / GPIO18 RX, TWAI LISTEN ONLY 100 kbps.
// Every complete received serial line is echoed as # INPUT, even unknown commands.
// All runtime serial output uses a bounded, non-blocking ring. CAN reception has priority.
static constexpr uint32_t BAUD = 921600;
static constexpr size_t RX_FRAMES = 512;
static constexpr size_t TX_RING = 32768;
static constexpr uint32_t STATS_MS = 10000;
struct Frame { twai_message_t data; uint32_t ms; };
static Frame frames[RX_FRAMES];
static size_t fhead=0, ftail=0, fcount=0;
static uint8_t tx[TX_RING];
static size_t txhead=0, txtail=0, txcount=0;
static uint32_t received=0, emitted=0, droppedFrame=0, droppedOutput=0, droppedMeta=0, events=0, commands=0;
static bool ready=false, outputFrames=true;
static uint32_t lastStats=0, lastCheck=0;
static char input[192]; static size_t inputLen=0; static bool overflow=false, skipLF=false;

static size_t freeTx(){return TX_RING-txcount;}
static bool enqueue(const char* s,size_t n){
  if(n>freeTx()){++droppedOutput;return false;}
  for(size_t i=0;i<n;i++){tx[txhead]=(uint8_t)s[i];txhead=(txhead+1)%TX_RING;}
  txcount+=n;return true;
}
static bool emitLine(const char* s){return enqueue(s,strlen(s));}
static void pumpTX(){
  if(!txcount)return;
  int available=Serial.availableForWrite();
  if(available<=0)return;
  size_t amount=(size_t)available;
  if(amount>txcount) amount=txcount;
  const size_t contiguous=TX_RING-txtail;
  if(amount>contiguous)amount=contiguous;
  if(amount>512)amount=512; // never monopolize loop
  size_t written=Serial.write(tx+txtail,amount);
  txtail=(txtail+written)%TX_RING;
  txcount-=written;
}
static void report(const char* s){if(!emitLine(s))++droppedMeta;}
static bool startCAN(){
  twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_17,GPIO_NUM_18,TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len=512;g.tx_queue_len=0;
  twai_timing_config_t t=TWAI_TIMING_CONFIG_100KBITS();
  twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if(twai_driver_install(&g,&t,&f)!=ESP_OK){report("# ERROR,TWAI_INSTALL\n");return false;}
  if(twai_start()!=ESP_OK){report("# ERROR,TWAI_START\n");twai_driver_uninstall();return false;}
  report("# CAN,STARTED,100kbps,LISTEN_ONLY\n");return true;
}
static void receiveFrames(){
  if(!ready)return;
  twai_message_t m;
  for(unsigned k=0;k<512;k++){
    if(twai_receive(&m,0)!=ESP_OK)break;
    ++received;
    if(!outputFrames)continue;
    if(fcount==RX_FRAMES){++droppedFrame;continue;}
    frames[fhead].data=m; frames[fhead].ms=millis();
    fhead=(fhead+1)%RX_FRAMES;++fcount;
  }
}
static size_t renderFrame(const Frame &f,char* out,size_t cap){
  auto &m=f.data;
  int n=snprintf(out,cap,"%lu,%0*lX,%u,%u,",(unsigned long)f.ms,m.extd?8:3,(unsigned long)m.identifier,(unsigned)m.extd,(unsigned)m.data_length_code);
  if(n<0||(size_t)n>=cap)return 0;
  size_t x=(size_t)n;
  if(!m.rtr){
    for(uint8_t i=0;i<m.data_length_code&&i<8;i++){
      n=snprintf(out+x,cap-x,"%s%02X",i?" ":"",m.data[i]);
      if(n<0||(size_t)n>=cap-x)return 0;
      x+=(size_t)n;
    }
  }
  if(x+1>=cap)return 0;
  out[x++]='\n';out[x]=0;return x;
}
static void transferFrames(){
  char line[108];
  for(unsigned i=0;i<80&&fcount;i++){
    size_t n=renderFrame(frames[ftail],line,sizeof(line));
    if(!n){++droppedFrame; ftail=(ftail+1)%RX_FRAMES;--fcount;continue;}
    // Reserve bytes for INPUT/EVENT/STATS even under heavy CAN traffic.
    if(freeTx()<n+1024)break;
    enqueue(line,n); ++emitted;ftail=(ftail+1)%RX_FRAMES;--fcount;
  }
}
static void stats(){
  twai_status_info_t s={}; bool valid=ready&&twai_get_status_info(&s)==ESP_OK;
  char line[320];
  snprintf(line,sizeof(line),"# STATS uptime=%lu received=%lu queued_lines=%lu events=%lu commands=%lu frame_queue=%u tx_bytes=%u dropped_frames=%lu dropped_tx=%lu dropped_meta=%lu hw_missed=%lu hw_overrun=%lu bus_errors=%lu state=%d heap=%lu\n",
    (unsigned long)(millis()/1000),(unsigned long)received,(unsigned long)emitted,(unsigned long)events,(unsigned long)commands,
    (unsigned)fcount,(unsigned)txcount,(unsigned long)droppedFrame,(unsigned long)droppedOutput,(unsigned long)droppedMeta,
    valid?(unsigned long)s.rx_missed_count:0UL,valid?(unsigned long)s.rx_overrun_count:0UL,valid?(unsigned long)s.bus_error_count:0UL,
    valid?(int)s.state:-1,(unsigned long)ESP.getFreeHeap());
  report(line);
}
static void logInput(const char* raw,uint32_t now){
  // Escape delimiter/control characters, retaining exact case, spaces and arbitrary comments.
  char line[440];size_t n=(size_t)snprintf(line,sizeof(line),"# INPUT,%lu,",(unsigned long)now);
  for(const unsigned char* p=(const unsigned char*)raw;*p&&n+5<sizeof(line);++p){
    unsigned char c=*p;
    if(c=='\\'||c==','||c=='\n'||c=='\r'){line[n++]='\\';line[n++]=c==','?'c':c=='\\'?'\\':c=='\r'?'r':'n';}
    else if(c>=32&&c<127)line[n++]=(char)c;
    else{static const char* H="0123456789ABCDEF";line[n++]='\\';line[n++]='x';line[n++]=H[c>>4];line[n++]=H[c&15];}
  }
  line[n++]='\n';line[n]=0;report(line);
}
static void event(const char* tag,uint32_t now){
  char line[245];snprintf(line,sizeof(line),"# EVENT,%lu,%s\n",(unsigned long)now,tag);
  ++events;report(line);
}
static void command(const char* original){
  uint32_t now=millis();++commands;
  logInput(original,now); // logged BEFORE interpretation; unknown/free text never discarded
  char cmd[192];strncpy(cmd,original,sizeof(cmd)-1);cmd[sizeof(cmd)-1]=0;
  char* c=cmd;while(*c==' '||*c=='\t')c++;
  size_t n=strlen(c);while(n&&(c[n-1]==' '||c[n-1]=='\t'))c[--n]=0;
  for(size_t i=0;i<n;i++)if(c[i]>='a'&&c[i]<='z')c[i]-=32;
  if(!n)return;
  if(!strcmp(c,"S")||!strcmp(c,"STATS")){stats();return;}
  if(!strcmp(c,"H")||!strcmp(c,"HELP")){
    report("# HELP,ON OFF VOLUP VOLDOWN NEXT PREV VOICE MFSW NEXT MARK comment S P H\n");return;
  }
  if(!strcmp(c,"P")){
    outputFrames=!outputFrames;fcount=fhead=ftail=0;
    report(outputFrames?"# INFO,FRAME_OUTPUT_ON\n":"# INFO,FRAME_OUTPUT_OFF\n");return;
  }
  if(!strncmp(c,"MARK ",5)){
    char tag[180];size_t j=0;
    for(const char* p=c+5;*p&&j<sizeof(tag)-1;p++){unsigned char ch=*p;tag[j++]=(isalnum(ch)||ch=='_'||ch=='-')?ch:'_';}
    tag[j]=0;if(j)event(tag,now);return;
  }
  struct Preset{const char* cmd;const char* tag;};
  static const Preset presets[]={
    {"ON","CONTACT_ON"},{"OFF","CONTACT_OFF"},{"IGN_ON","CONTACT_ON"},{"IGN_OFF","CONTACT_OFF"},
    {"VOLUP","MFSW_VOL_UP"},{"VOLDOWN","MFSW_VOL_DOWN"},{"NEXT","MFSW_NEXT"},{"PREV","MFSW_PREV"},{"VOICE","MFSW_VOICE"},
    {"MFSW VOLUP","MFSW_VOL_UP"},{"MFSW VOLDOWN","MFSW_VOL_DOWN"},{"MFSW NEXT","MFSW_NEXT"},{"MFSW PREV","MFSW_PREV"},{"MFSW VOICE","MFSW_VOICE"},
    {"MFSW VOLUP DOWN","MFSW_VOL_UP_PRESS"},{"MFSW VOLUP UP","MFSW_VOL_UP_RELEASE"},
    {"MFSW VOLDOWN DOWN","MFSW_VOL_DOWN_PRESS"},{"MFSW VOLDOWN UP","MFSW_VOL_DOWN_RELEASE"},
    {"MFSW NEXT DOWN","MFSW_NEXT_PRESS"},{"MFSW NEXT UP","MFSW_NEXT_RELEASE"},
    {"MFSW PREV DOWN","MFSW_PREV_PRESS"},{"MFSW PREV UP","MFSW_PREV_RELEASE"},
    {"MFSW VOICE DOWN","MFSW_VOICE_PRESS"},{"MFSW VOICE UP","MFSW_VOICE_RELEASE"},
    {"REVERSE_ON","REVERSE_ON"},{"REVERSE_OFF","REVERSE_OFF"},
    {"LIGHT_ON","LIGHT_ON"},{"LIGHT_OFF","LIGHT_OFF"},{"MEDIA","MEDIA_SOURCE_CHANGE"},
    {"NAVI","NAVI_ACTION"},{"RADIO_ON","RADIO_ON"},{"RADIO_OFF","RADIO_OFF"}
  };
  for(const auto &p:presets)if(!strcmp(c,p.cmd)){event(p.tag,now);return;}
  // Arbitrary text remains as # INPUT, with optional corresponding manual event.
}
static void readCommands(){
  for(int i=0;i<256&&Serial.available();i++){
    char c=(char)Serial.read();
    if(c=='\r'||c=='\n'){
      if(c=='\n'&&skipLF){skipLF=false;continue;}skipLF=(c=='\r');
      if(overflow){report("# ERROR,INPUT_TOO_LONG\n");overflow=false;inputLen=0;}
      else{input[inputLen]=0;command(input);inputLen=0;}
    }else{skipLF=false;if(!overflow){if(inputLen<sizeof(input)-1)input[inputLen++]=c;else overflow=true;}}
  }
}
static void health(){
  if(millis()-lastCheck<3000)return;lastCheck=millis();
  if(!ready){ready=startCAN();return;}
  twai_status_info_t s={};if(twai_get_status_info(&s)!=ESP_OK)return;
  if(s.state!=TWAI_STATE_RUNNING){report("# WARNING,TWAI_RESTART\n");twai_stop();if(twai_start()!=ESP_OK)report("# ERROR,TWAI_RESTART_FAILED\n");}
}
void setup(){
  Serial.setTxBufferSize(16384);Serial.begin(BAUD);
  // No startup delay or blocking print: capture immediately.
  report("# VAGbit PQ Event Logger v1.5.0 nonblocking\n");
  report("# CAN,100kbps,LISTEN_ONLY,GPIO17,GPIO18\n");
  report("# FORMAT,timestamp_ms,can_id,extended,dlc,data\n");
  report("# INPUT is logged verbatim (escaped); # EVENT marks recognized commands\n");
  ready=startCAN();lastCheck=lastStats=millis();
}
void loop(){
  receiveFrames();readCommands();transferFrames();pumpTX();receiveFrames();
  if((uint32_t)(millis()-lastStats)>=STATS_MS){lastStats=millis();stats();}
  health();delay(1);
}
