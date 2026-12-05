#include <Arduino.h>
#include "driver/twai.h"
#include "esp_system.h"
#include <SPI.h>
#include <mcp2515.h>

#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <ArduinoOTA.h>

#define VAGBIT_FIRMWARE_VERSION "1.1.14-mibridge-t2can-0.5.9.38"
#define VAGBIT_UPDATE_CHANNEL "development"
// This must remain 0 for beta and customer builds.
#define VAGBIT_ALLOW_UNAUTHENTICATED_PROVISIONING 0
#define VAGBIT_ALLOW_DEVELOPMENT_USB_UPLOAD 1 // Only for unprotected development boards
// Developer COM build: no VAGbitDeviceProtocol dependency or handler.
#define MIBRIDGE_DEV_COM_ONLY 1
#define MIBRIDGE_SERIAL_BAUD 921600

/*
 * VAGbit MIBridge T-2CAN v0.5 (MQB 1.1.14 based)
 * ESP32-S3 + external CAN transceiver (e.g. SN65HVD230)
 *
 * This is a single-bus MQB Infotainment CAN emulator.
 * There is NO PQ bus and NO PQ<->MQB translation layer in this version.
 *
 * CAN:
 *   500 kbit/s
 *   Classic CAN / CAN 2.0
 *   ESP32-S3 internal TWAI controller
 *
 * Default pins:
 *   TWAI TX -> GPIO 5
 *   TWAI RX -> GPIO 4
 *
 * Change CAN_TX_PIN / CAN_RX_PIN below to match your wiring.
 *
 * Existing MQB emulator functions are ported from the Uno project,
 * including MFSW, vehicle state, media/phone feedback decoding,
 * status watch and the experimental Bordcomputer LSG 0x0F probe.
 *
 * Network:
 *   Wi-Fi station mode if credentials are configured.
 *   Fallback access point otherwise.
 *
 * OTA:
 *   ArduinoOTA
 *   Browser firmware upload at /update
 *
 * Web UI:
 *   Dashboard and controls at /
 *   JSON state at /api/state
 *   Existing serial commands via /api/command?cmd=...
 */

// ============================================================
// ESP32-S3 TWAI PIN CONFIGURATION
// ============================================================

// T-2CAN V1.0: internal TWAI = CAN B, MCP2515 SPI = CAN A.
static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_7;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_6;
static constexpr int PQ_SPI_CS = 10;
static constexpr int PQ_SPI_SCK = 12;
static constexpr int PQ_SPI_MOSI = 11;
static constexpr int PQ_SPI_MISO = 13;
static constexpr int PQ_MCP_RESET = 9;
// 16 MHz MCP2515 oscillator on T-2CAN V1.0.
MCP2515 pqCan(PQ_SPI_CS);
bool pqReady = false;
bool pqTxEnabled = false; // Actual hardware mode; enabled automatically after MCP2515 init
bool pqAutoIgnition = true;
bool pqIgnitionKnown = false;
bool pqIgnitionState = false;
uint32_t pqLast470 = 0;
uint32_t pqLast531 = 0;
uint8_t pqLast531Raw = 0xFF; // wake diagnostics; retain most recent ignition signal
uint32_t pqLightWakeEvents = 0;
uint32_t pqLastClock = 0;
uint32_t pqLastMfsw = 0;
uint32_t pqRxCount = 0;
uint32_t pqTxCount = 0;
uint32_t pqTxErrors = 0;
uint8_t pqOnVotes = 0;
uint8_t pqOffVotes = 0;
// Starter/cranking guard: PQ 0x531[0] bit7 has been observed during terminal transitions.
uint32_t pqCrankHoldUntilMs = 0;
uint32_t pqOffCandidateSinceMs = 0;
// The 0xC1 light-only value can follow ignition OFF on PQ25.
uint32_t pqLightOnlySinceMs = 0;
static constexpr uint32_t PQ_LIGHT_ONLY_OFF_CONFIRM_MS = 4000UL;
static constexpr uint32_t PQ_TERMINAL_LOST_FAILSAFE_MS = 10000UL;
// Preserve OEM Phone operation without any Serial Monitor commands.
static bool pqPhoneOemAutoEnabled = true;

static constexpr uint32_t PQ_CRANK_HOLD_MS = 1500;
static constexpr uint32_t PQ_OFF_CONFIRM_MS = 750;
static constexpr uint32_t PQ_IGNITION_ON_CONFIRM_FRAMES = 3;
uint8_t pqLastButton = 0;
uint8_t pqLightRaw = 0;

// v0.3 tuning - DISPLAY brightness and BUTTON illumination are independent.
// MQB Dimmung_01 (0x5F0): 58xd raw 0..253, 58xs/58xt 0..100.
static constexpr uint8_t MIB_DISPLAY_DAY_RAW = 253;
static constexpr uint8_t MIB_DISPLAY_NIGHT_RAW = 85;
static constexpr uint8_t MIB_BUTTON_DAY_PCT = 0;
static constexpr uint8_t MIB_BUTTON_NIGHT_PCT = 60;
// Experimental graceful shutdown; adjust according to 5F CAN traces.
static constexpr uint32_t MIB_SHUTDOWN_GRACE_MS = 250UL;
static constexpr uint32_t MIB_SHUTDOWN_LIGHT_RETRY_MS = 60UL;
// Live configurable brightness values; defaults above are only startup presets.
uint8_t dayDisplayRaw = MIB_DISPLAY_DAY_RAW;
uint8_t nightDisplayRaw = MIB_DISPLAY_NIGHT_RAW;
uint8_t dayButtonPct = MIB_BUTTON_DAY_PCT;
uint8_t nightButtonPct = MIB_BUTTON_NIGHT_PCT;
// v0.5: PQ CAN-A receive-only capture (independent of MQB monitor).
// Mode 0=off, 1=all, 2=changes. No PQ transmission is enabled by this logger.
uint8_t pqMonitorMode = 0;
uint16_t pqMonitorFilterId = 0xFFFF; // 0xFFFF = every standard identifier
uint32_t pqMonitorPrinted = 0;
uint32_t pqMonitorUnchanged = 0;
uint32_t pqMonitorOverflow = 0;
struct PqMonitorPrevious { uint16_t id; uint8_t dlc; uint8_t data[8]; bool used; };
static PqMonitorPrevious pqMonitorPrevious[128] = {};
void resetPqMonitorHistory() {
    for (auto &entry : pqMonitorPrevious) entry.used = false;
    pqMonitorPrinted = pqMonitorUnchanged = pqMonitorOverflow = 0;
}
void logPqReceive(const struct can_frame &frame) {
    if (!pqMonitorMode || (frame.can_id & CAN_EFF_FLAG) || !Serial) return;
    const uint16_t id = frame.can_id & CAN_SFF_MASK;
    if (pqMonitorFilterId != 0xFFFF && id != pqMonitorFilterId) return;
    bool different = true;
    if (pqMonitorMode == 2) {
        PqMonitorPrevious *entry = nullptr;
        for (auto &item : pqMonitorPrevious) {
            if (item.used && item.id == id) { entry = &item; break; }
        }
        if (!entry) {
            for (auto &item : pqMonitorPrevious) {
                if (!item.used) { entry = &item; break; }
            }
        }
        if (entry) {
            if (entry->used && entry->dlc == frame.can_dlc &&
                memcmp(entry->data, frame.data, frame.can_dlc) == 0) different = false;
            entry->used = true;
            entry->id = id;
            entry->dlc = frame.can_dlc;
            memcpy(entry->data, frame.data, frame.can_dlc);
        } else {
            ++pqMonitorOverflow;
        }
    }
    if (!different) { ++pqMonitorUnchanged; return; }
    // CSV: timestamp_ms,can_id,dlc,hex_data (hex pairs separated by spaces)
    Serial.printf("PQCSV,%lu,%03X,%u,", (unsigned long)millis(), id, frame.can_dlc);
    for (uint8_t i = 0; i < frame.can_dlc; ++i)
        Serial.printf("%02X%s", frame.data[i], i + 1 == frame.can_dlc ? "" : " ");
    Serial.println();
    ++pqMonitorPrinted;
}
// v0.5 wheel calibration, verified raw endpoints from PQ 0x470 captures.
// Enabled automatically on every boot. `pqdim wheel off` remains available.
bool pqWheelDimmingEnabled = true;
static constexpr uint8_t PQ_DIM_WHEEL_MIN = 20;
static constexpr uint8_t PQ_DIM_WHEEL_MAX = 94;
uint8_t pqWheelDisplayMin = 35, pqWheelDisplayMax = 130;
uint8_t pqWheelButtonMin = 15, pqWheelButtonMax = 100;
bool pqDimLogEnabled = false;
uint8_t pqLast470Bytes[8] = {};
bool pqLast470Valid = false;
// Active probing is opt-in. PQ CAN remains listen-only on boot.
bool pqMediaEnabled = true; // Standalone default: MQB metadata -> PQ
uint32_t pqMediaDecodedCount = 0;
uint32_t pqMediaBlockedCount = 0;
uint32_t pqMediaTxCount = 0;
uint32_t pqMediaRejectCount = 0;
// PQ BAP tracing: diagnostics only; no guessed responses sent by default.
bool pqBapTraceEnabled = false; // High-volume diagnostics remain opt-in
// Compact diagnostic capture is ON at boot; detailed PQBAP stream stays opt-in.
bool autoDiagEnabled = false; // Enable via autodiag on when connected for troubleshooting.
uint32_t autoDiagLastSummaryMs = 0;
uint32_t autoDiagLastMusicSent = 0, autoDiagLastMusicFailed = 0;
uint32_t autoDiagLastMqbTempOk = 0, autoDiagLastMqbTempFail = 0;
uint32_t autoDiagMqbTempOk = 0, autoDiagMqbTempFail = 0;
uint32_t autoDiagMqbTempLastLogMs = 0;

uint32_t pqBapRxCounter = 0;
uint32_t pqBapTxCounter = 0;
uint32_t pqBapLastRequestMs = 0;
uint16_t pqBapLastRequestId = 0;
uint8_t pqBapLastRequestHeader = 0;

// BAP protocol-level analysis, based on Dietmann PQ notes (header: opcode bits 6..4).
// These are request observations, not guessed application-layer commands.
bool pqBapSmartTrace = false; // Keep verbose BAP request tracing off during standalone operation.
uint32_t pqBapSmartRequests = 0, pqBapSmartAudioRequests = 0;
uint32_t pqBapSmartLastPrintMs = 0;
// Navi recovery request detector: only arms a bounded OEM FunctionList replay.
bool pqNaviRecoveryEnabled = false; // obsolete replay; superseded by documented NAVI property test
bool pqNaviRecoveryPending = false;
uint32_t pqNaviRecoveryLastMs = 0;
uint32_t pqNaviRecoveryCount = 0;
uint8_t pqNaviRepeatedRequests = 0;
uint32_t pqNaviLastRequestMs = 0;
uint32_t pqNaviFct16Requests = 0; // Must be declared before pqBapDecodeRequest().
// Earlier reference: these globals are defined below the PQ decoder.
extern bool pqAudioLiveEnabled;
extern char pqAudioLiveStation[32];
extern char pqAudioLiveLastSent[32];
extern bool pqAudioLivePending;
extern uint32_t pqAudioLiveDueMs;
extern uint32_t pqAudioLiveLastTxMs;
void pqBapDecodeRequest(uint16_t canId, uint8_t n, const uint8_t *d) {
    if (!d || canId != 0x67C || n < 2) return;
    // BAP transport: 0x80..0xBF starts, 0xC0..0xFF fragments.
    const uint8_t top=d[0]&0xC0;
    const int pos=(top==0x80 && n>=4) ? 2 : (top==0xC0 ? -1 : 0);
    if(pos<0 || n < pos+2) return;
    const uint8_t a=d[pos], b=d[pos+1];
    const uint8_t op=(a>>4)&7;
    const uint8_t lsg=((a&15)<<2)|(b>>6);
    const uint8_t fn=b&63;
    ++pqBapSmartRequests;
    if(lsg==0x31) {
        ++pqBapSmartAudioRequests;
        if((fn==1 || fn==2) && op==1 && pqAudioLiveEnabled && pqAudioLiveStation[0] &&
           millis()-pqAudioLiveLastTxMs>1200UL) {
            pqAudioLivePending=true;
            pqAudioLiveLastSent[0]='\0';
            pqAudioLiveDueMs=millis()+100UL;
        }
    }
    if(lsg==0x32 && fn==0x16) {
        ++pqNaviFct16Requests;
        const uint32_t naviNow=millis();
        // On a sequence of repeated Get fct=0x16, trigger recovery no more than every 20s.
        // This does NOT claim to answer fct=0x16; it only replays captured OEM init.
        if (pqNaviLastRequestMs && (naviNow-pqNaviLastRequestMs)<2400UL) {
            if (pqNaviRepeatedRequests < 255) ++pqNaviRepeatedRequests;
        } else pqNaviRepeatedRequests=1;
        pqNaviLastRequestMs=naviNow;
        if (pqNaviRecoveryEnabled && pqNaviRepeatedRequests>=4 &&
            (!pqNaviRecoveryLastMs || (naviNow-pqNaviRecoveryLastMs)>=20000UL)) {
            pqNaviRecoveryPending=true;
            pqNaviRecoveryLastMs=naviNow;
            pqNaviRepeatedRequests=0;
            Serial.printf("[PQ NAVI RECOVERY] repeated fct16; OEM 67D replay requested t=%lu\n",(unsigned long)naviNow);
        }
        if (pqBapSmartTrace) {
            Serial.printf("[PQ NAVI REQUEST] t=%lu op=%u fct=16 bytes=",(unsigned long)millis(),op);
            for(uint8_t k=0;k<n;k++) Serial.printf("%02X%s",d[k],k+1<n?" ":"\n");
        }
    }
    if(!pqBapSmartTrace) return;
    // Rate limit unrelated BAP requests; always report GetAll/config/list/audio requests.
    const uint32_t now=millis();
    if(lsg!=0x31 && fn>4 && now-pqBapSmartLastPrintMs<1000UL) return;
    pqBapSmartLastPrintMs=now;
    Serial.printf("[PQ BAP RX] id=%03X lsg=%02X fct=%02X op=%u %s len=%u\n",
       canId,lsg,fn,op,(top==0x80?"LONG":"SHORT"),n);
}

// v0.5.9.0: isolated, once-per-ignition AUDIO text transport experiment.
// Uses the pre-existing (experimental) BAP 0x66C text encoder, not a guessed
// navigation heartbeat. Turn off with `pqtext off` to A/B test safely.
bool pqTextTestEnabled = false;
bool pqTextTestPending = false;
uint32_t pqTextTestDueMs = 0;
uint32_t pqTextTestAttempts = 0;
// Live radio -> confirmed KiSim BAP Audio fct=0x15 text path.
bool pqAudioLiveEnabled = true;
char pqAudioLiveStation[32] = {};
char pqAudioLiveFrequency[12] = {};
char pqAudioArtist[32] = {};
char pqAudioAlbum[32] = {};
bool pqAudioHasMetadata = false; // Only a VALID complete title/artist/album triplet sets this.
bool pqAudioHasValidTitle = false;
uint32_t pqAudioIgnitionOnMs = 0;
uint32_t pqAudioLastRecoveryMs = 0;
uint8_t pqAudioRecoveryAttempts = 0;
static constexpr uint32_t PQ_AUDIO_TITLE_GRACE_MS = 3000UL;
static constexpr uint32_t PQ_AUDIO_RECOVERY_FIRST_MS = 12000UL;
static constexpr uint32_t PQ_AUDIO_RECOVERY_INTERVAL_MS = 20000UL;
static constexpr uint8_t PQ_AUDIO_RECOVERY_MAX = 3;
// A radio/track title can arrive ahead of the full MQB title/artist/album triplet.
// Hold it briefly so an incoming complete metadata packet always wins.
char pqAudioTitleCandidate[32] = {};
uint32_t pqAudioCandidateDueMs = 0;
uint32_t pqAudioCandidateSeenMs = 0;
uint32_t pqAudioFullMetadataRxMs = 0;
uint32_t pqAudioCandidateApplied = 0;
uint32_t pqAudioTxCompleteCount = 0;
uint32_t pqAudioTxAbortCount = 0;

bool pqAudioLoadingQueued = false;
uint32_t pqAudioSourceIgnored = 0;
char pqAudioLiveLastSent[32] = {};
char pqAudioLastArtist[32] = {};
char pqAudioLastAlbum[32] = {};
bool pqAudioLivePending = false;
uint32_t pqAudioLiveDueMs = 0;
uint32_t pqAudioLiveLastTxMs = 0;
uint32_t pqAudioLiveUpdates = 0;
uint32_t pqAudioLiveFailed = 0;
// v0.5.9.0: fully reassembled MQB ASCII metadata fallback.
char pqMqbTextBuffer[64] = {};
uint8_t pqMqbTextLength = 0;
uint8_t pqMqbChannel=0, pqMqbIndex=0;
uint32_t pqAudioAsciiAccepted=0, pqAudioAsciiIgnored=0;
bool pqNaviPropertiesEnabled = true; // reversible documented BAP Navigation_SD lab test
uint32_t pqNaviPropertyNextMs = 0, pqNaviPropertyTx=0, pqNaviPropertyErrors=0;
uint8_t pqNaviPropertyStep = 0;
// v0.5.9.1: MQB navigation research capture. The existing decoder already
// identifies the road-text field, but no validated MQB heading signal exists.
char pqMqbCurrentStreet[64] = {}; // MQB 0x93: CURRENT street
char pqMqbNextStreet[64] = {}; // MQB 0x94: NEXT road
uint32_t pqMqbStreetLastRxMs = 0;
uint32_t pqMqbStreetUpdates = 0;
uint32_t pqMqbCompassProbeCount = 0;
// Experimental MQB -> PQ Navigation_SD live bridge, default ON for bench.
bool pqNaviLiveEnabled = true;
uint8_t pqNaviHeading[3] = {};
bool pqNaviHeadingValid = false;
uint32_t pqNaviHeadingLastRxMs = 0;
uint32_t pqNaviLiveNextMs = 0;
uint32_t pqNaviLiveStreetDueMs = 0;
uint32_t pqNaviLiveStreetSent = 0;
uint32_t pqNaviLiveHeadingSent = 0;
uint32_t pqNaviLiveErrors = 0;
uint8_t pqNaviLiveStreetFrame = 0;
uint8_t pqNaviLiveStreetFrameCount = 0;
uint8_t pqNaviLiveStreetData[16][8] = {};
uint8_t pqNaviLiveStreetLen[16] = {};



void pqAudioAcceptText(const char *txt, const char *source) {
    if (!txt || !*txt) return;
    char cleaned[24] = {};
    size_t w=0;
    for (size_t i=0;txt[i] && w<sizeof(cleaned)-1;i++) {
        const unsigned char c=(unsigned char)txt[i];
        if(c >= 0x20 && c <= 0x7e) cleaned[w++]=(char)c;
    }
    while(w && cleaned[w-1]==' ') cleaned[--w]='\0';
    if(w<2) {++pqAudioAsciiIgnored; return;}
    // Never replace a complete structured media title with an unrelated ASCII label.
    // Never block source-title reception merely because old metadata was received.
    // The structured triplet parser will take precedence when it arrives.
    if (pqAudioHasMetadata && strcmp(cleaned,pqAudioLiveStation)==0) {
        ++pqAudioSourceIgnored; return;
    }
    if (pqAudioLoadingQueued && millis()-pqAudioLiveLastTxMs < 1200UL) { ++pqAudioSourceIgnored; return; }
    // Existing structured radio station remains preferred whenever recently received;
    // otherwise use the MQB segmented text transport (radio/media).
    if(strcmp(cleaned,pqAudioLiveStation)!=0) {
        strncpy(pqAudioLiveStation,cleaned,sizeof(pqAudioLiveStation)-1);
        pqAudioLoadingQueued=false;
        pqAudioArtist[0]='\0'; pqAudioAlbum[0]='\0';
        pqAudioHasValidTitle=true; pqAudioHasMetadata=false;
        pqAudioLiveStation[sizeof(pqAudioLiveStation)-1]='\0';
        pqAudioLivePending=true;
        pqAudioLiveDueMs=millis()+400UL;
        ++pqAudioAsciiAccepted;
        Serial.printf("[PQ AUDIO SOURCE] %s='%s' pending=1\n",source,cleaned);
    }
}

void pqAudioCompleteAscii(uint32_t canId, uint8_t channel, uint8_t index) {
    if (pqMqbTextLength) {
        pqMqbTextBuffer[pqMqbTextLength]='\0';
        // Only the observed media title slot (channel 0x4C, index 0x55).
        // PHONE/TEXT and all other slots can contain paired Bluetooth device names.
        if ((canId==0x17333111UL || canId==0x17333110UL) &&
            channel==0x4C && index==0x55)
            pqAudioAcceptText(pqMqbTextBuffer,"MEDIA_TITLE_4C55");
        else ++pqAudioSourceIgnored;
    }
    pqMqbTextLength=0;
}



// PQ 0x527, index 5: (raw-100)/2 Celsius, confirmed in MFA logs.
bool pqOutsideFollow = true;
uint32_t pqOutsideLastMs = 0;
uint8_t pqOutsideLastRaw = 0;
uint32_t pqOutsideCount = 0;
const uint32_t PQ_OUTSIDE_TIMEOUT_MS = 5000UL;

void tracePqBap(uint16_t id, uint8_t dlc, const uint8_t *b, bool tx) {
    if (!b || !dlc) return;
    if (id != 0x66C && id != 0x66F && id != 0x67C && id != 0x67D) return;
    if (tx) ++pqBapTxCounter; else ++pqBapRxCounter;
    if (!pqBapTraceEnabled) return;
    uint8_t h=b[0];
    const bool segmentedStart = ((h & 0xF0)==0x80 || (h & 0xF0)==0x90 ||
                                 (h & 0xF0)==0xA0 || (h & 0xF0)==0xB0);
    const bool segmentedPart = ((h & 0xF0)==0xC0 || (h & 0xF0)==0xD0);
    // The first transport byte is NOT itself the BAP opcode for segmented packets.
    int hdr = segmentedStart && dlc>=4 ? 2 : segmentedPart ? -1 : 0;
    const int bapHeader = hdr >= 0 && dlc > hdr ? b[hdr] : -1;
    const int functionByte = hdr >= 0 && dlc > hdr+1 ? b[hdr+1] : -1;
    Serial.printf("PQBAP,%lu,%s,%03X,%u,",(unsigned long)millis(),tx?"TX":"RX",id,dlc);
    for (uint8_t i=0;i<dlc;++i) Serial.printf("%02X%s",b[i],i+1==dlc?"": " ");
    Serial.printf(",%s,bap=%02X,fn=%02X\n",segmentedStart?"START":segmentedPart?"FRAG":"SHORT",bapHeader<0?0xFF:bapHeader,functionByte<0?0xFF:functionByte);
    if(!tx && (id==0x67C || id==0x67D)) {
        pqBapLastRequestMs=millis(); pqBapLastRequestId=id; pqBapLastRequestHeader=h;
    }
}

// Exact captured PQ 0x66C setup frames; replay is opt-in only.
bool pqRadioReplayEnabled = true; // Standalone BAP lab replay (requires OEM radio absent)
uint32_t pqRadioLastConfigMs = 0;
uint32_t pqRadioLastHeartbeatMs = 0;
uint32_t pqRadioReplayFrames = 0;
uint32_t pqRadioReplayFails = 0;
// Queued PQ media TX state (must be declared before updatePqRadioReplay).
uint8_t pqMediaQueued[108]={};
uint8_t pqMediaQueuedLength=0, pqMediaQueuedOffset=0, pqMediaQueuedSequence=0;
uint32_t pqMediaNextMs=0;
bool pqMediaPending=false;
// Experimental BAP Config request replies from original PQ radio captures.
// 0x67C 1A C2 -> 0x66F 0A C2, 1C 42 -> 0x66C 0C 42,
// 1C 82 -> 0x67D 0C 82. TX off with `pqbapreply off`.
bool pqBapReplyEnabled = true;
uint32_t pqBapReplyQueued = 0, pqBapReplySent = 0, pqBapReplyErrors = 0;
uint32_t pqBapReplyLastRequestMs[3] = {};
static constexpr uint8_t PQ_BAP_REPLY_CAPACITY=12;
struct PqBapReply { uint16_t id; uint8_t dlc; uint8_t d[8]; uint32_t due; };
PqBapReply pqBapReplyQueue[PQ_BAP_REPLY_CAPACITY];
uint8_t pqBapReplyHead=0, pqBapReplyTail=0, pqBapReplyCount=0;
void queuePqBapConfigReply(uint16_t id,uint8_t dlc,const uint8_t *b);
void updatePqBapReplies();
void sendPqRadioSetup(bool verbose);
void updatePqMediaTx();
void updatePqRadioReplay();
void sendPqMediaText(const byte *title, byte titleLen, const byte *artist, byte artistLen,
                     const byte *album, byte albumLen);
bool mibShutdownPending = false;
uint32_t mibShutdownStartedMs = 0;
uint32_t mibShutdownLightLastTxMs = 0;
uint8_t mibShutdownLightRetries = 0;
uint32_t mibShutdownLightTxErrors = 0;
void applyPqLighting();
void updateMibShutdown();



// ============================================================
// NETWORK / OTA SETTINGS
// ============================================================

// Leave empty to start the fallback access point immediately.
static const char *WIFI_SSID = "";
static const char *WIFI_PASSWORD = "";

static const char *AP_SSID = "MQB-Emulator";
static const char *AP_PASSWORD = "change-me-123";

static const char *OTA_HOSTNAME = "mqb-emulator";
static const char *OTA_PASSWORD = "change-me-ota";

// ============================================================
// CAN / WEB STATE
// ============================================================

bool canReady = false;

uint32_t canRxCount = 0;
uint32_t canTxCount = 0;
uint32_t canTxErrorCount = 0;

WebServer webServer(80);
bool webReady = false;
bool otaReady = false;

String networkMode = "OFF";
IPAddress networkIp;

// Master switch for the bench gateway replacement.
// Default ON so the MIB can wake and see the captured vehicle-state traffic
// immediately after power-up.
bool simulateGatewayEnabled = true;

// State restored when gateway simulation is switched back on.
// Stored dimming values remain untouched; only enable/night state is forced
// OFF while the simulated vehicle network is shut down.
bool gatewaySavedLightingEnabled = true;
bool gatewaySavedNightDesign = false;


// ============================================================
// VEHICLE STATE
// ============================================================

struct VehicleState
{
    bool terminalS;
    bool terminal15;
    bool terminalX;
    bool terminal50;
    bool terminal75;

    bool engineRunning;

    byte startStopStatus;
    byte startStopDriverRequest;

    uint16_t engineRpm;
};

VehicleState vehicle =
{
    true,
    true,
    false,
    false,
    true,
    true,
    0,
    0,
    850
};


// ============================================================
// LIGHTING STATE
// ============================================================

struct LightingState
{
    bool lightsEnabled;

    // DBC: DI_KL_58xd is raw 0..253, not percent.
    byte dimming58xd;

    // DBC: DI_KL_58xs and DI_KL_58xt are 0..100 percent.
    byte dimming58xs;
    byte dimming58xt;

    bool nightDesign;
    uint16_t photoSensor;
};

LightingState lighting =
{
    true,
    MIB_DISPLAY_DAY_RAW,
    MIB_BUTTON_DAY_PCT,
    MIB_BUTTON_DAY_PCT,
    false,
    0
};


// ============================================================
// CLOCK STATE
// ============================================================

struct ClockState
{
    uint16_t year;
    byte month;
    byte day;
    byte hour;
    byte minute;
    byte second;

    bool running;
    unsigned long lastTick;
};

ClockState clockState =
{
    2026,
    9,
    29,
    20,
    0,
    0,
    true,
    0
};


// ============================================================
// UNITS STATE
// ============================================================

struct UnitsState
{
    byte dateFormat;          // KBI_Einheit_Datum, bits 0..1
    byte pressureUnit;        // KBI_Einheit_Druck, bits 2..3
    bool distanceMiles;       // KBI_Einheit_Streckenanz, bit 4
    bool mfaSpeedMph;         // KBI_MFA_v_Einheit_02, bit 5
    bool temperatureF;        // KBI_Einheit_Temp, bit 6
    bool clock12h;            // KBI_Einheit_Uhrzeit, bit 7
    byte consumptionUnit;     // KBI_Einheit_Verbrauch, bits 8..9
    byte volumeUnit;          // KBI_Einheit_Volumen, bits 10..11
    byte language;            // KBI_Einheit_Sprache, bits 16..23
};

UnitsState units =
{
    0,
    0,
    false,
    false,
    false,
    false,
    0,
    0,
    0
};


// ============================================================
// ADDITIONAL BENCH VEHICLE DATA
// ============================================================

struct BenchVehicleData
{
    bool reverse;
    bool parkingBrake;
    float speedKph;
    float outsideTemperatureC;
    byte fuelLiters;
};

BenchVehicleData benchData =
{
    false,
    false,
    0.0,
    20.0,
    30
};

byte kombi01Counter = 0;
// ============================================================
// EXTENDED DBC VEHICLE DATA - LOW SRAM
// ============================================================

struct ExtendedVehicleData
{
    int16_t oilTempC10;
    int16_t coolantTempC10;
    int16_t intakeTempC10;
    uint16_t oilPressureCentiBar;
    uint16_t boostCentiBar;
    byte throttlePercent;
    byte oilLevelPercent;
    bool clutch;
    bool kickdown;
    bool mil;
    bool engineWarning;
    bool oilWarning;
    bool absLamp;
    bool espLamp;
    bool airbagLamp;
    bool steeringLamp;
};

ExtendedVehicleData extData =
{
    900, 900, 250,
    300, 100,
    0, 100,
    false, false, false, false, false,
    false, false, false, false
};

unsigned long lastMotor04 = 0;
unsigned long lastMotor07 = 0;
unsigned long lastMotor20 = 0;
unsigned long lastMotor26 = 0;

void sendExtendedVehicleMessages();
void sendMotor04();
void sendMotor07();
void sendMotor20();
void sendMotor26();

// ============================================================
// MFSW STATE - 0x5BF, GOLF MK7 INFOTAINMENT CAN CAPTURE FORMAT
// ============================================================

struct MfswState
{
    byte buttonCode;
    unsigned long releaseAt;
    bool active;
    bool releasePending;
};

MfswState mfsw =
{
    0x00,
    0,
    false,
    false
};

// Captured Golf Mk7 / MQB infotainment CAN button codes.
const byte MFSW_RIGHT_MENU = 0x02;
const byte MFSW_LEFT_MENU  = 0x03;
const byte MFSW_UP         = 0x04;
const byte MFSW_DOWN       = 0x05;
const byte MFSW_OK         = 0x07;
const byte MFSW_VOLUME_UP  = 0x10;
const byte MFSW_VOLUME_DOWN= 0x11;
const byte MFSW_NEXT       = 0x15;
const byte MFSW_PREVIOUS   = 0x16;
const byte MFSW_VOICE      = 0x19;
const byte MFSW_PHONE      = 0x1C;

const unsigned long MFSW_PRESS_TIME_MS = 150;
const unsigned long MFSW_PERIOD_MS = 50;

unsigned long mfswLastSend = 0;


// ============================================================
// INFOTAINMENT FEEDBACK / ASCII DECODER
// ============================================================

// Volume feedback seen on extended infotainment CAN.
// 0x17333110:
//   3C 52 XX ... = periodic volume state
//   4C 52 XX ... = volume event/update
//   4C 6F .. .. .. XX = volume acknowledgement
bool volumeFeedbackEnabled = true;
bool asciiDecoderEnabled = true;

bool volumeKnown = false;
byte lastVolume = 0;

// Lightweight segmented ASCII decoder.
//
// Observed on 0x17332810:
//   B0 0B 4A 11 0A 47 61 6C
//   F0 61 78 79 20 41 35 31
//
// which reconstructs:
//   "Galaxy A51"
//
// The decoder is deliberately generic for the 0x1733xxxx family,
// because track/artist/phone-book text may use nearby logical channels.
bool asciiMessageActive = false;
unsigned long asciiActiveId = 0;
byte asciiExpectedLength = 0;
byte asciiPrintedLength = 0;

// Media metadata transport observed on EXT 0x17333111.
//
// Example captured after MFSW Next:
//   90 32 4C 55 04 46 61 79
//   D0 65 48 00 00 14 43 6F
//   D1 6F 6E 65 2C 20 44 61
//   D2 76 69 64 20 53 70 65
//   D3 6B 74 65 72 49 0C 4C
//   D4 65 73 73 20 49 73 20
//   D5 4D 6F 72 65 4A 00 00
//
// Reassembled payload:
//   04 "Faye"
//   48 00 00
//   14 "Coone, David Spekter"
//   49
//   0C "Less Is More"
//   4A 00 00
//
// For this capture that maps cleanly to Title / Artist / Album.
bool mediaMetadataEnabled = true;
bool mediaMessageActive = false;
byte mediaBuffer[224];
uint16_t mediaBufferLength = 0;
byte mediaExpectedSequence = 0;
unsigned long mediaLastFrameMs = 0;

// Vehicle-status discovery window.
// A warning/status command can arm a short capture window so only the
// interesting Infotainment/BAP traffic after that change is printed.
bool vehicleStatusProbeEnabled = true;
bool vehicleStatusProbeActive = false;
unsigned long vehicleStatusProbeUntil = 0;
const unsigned long VEHICLE_STATUS_PROBE_MS = 3000UL;

// Minimal experimental BC_MFA provider on BAP logical channel 0x27.
// Enabled by default because the MIB discovers this provider during boot.
bool bcProviderEnabled = true;

// BC_MFA 0x27 provider management timing.
// The real provider emits management frames cyclically, not only as replies.
unsigned long bcLastConfigMs = 0;
unsigned long bcLastFunctionListMs = 0;
unsigned long bcLastHeartbeatMs = 0;
bool bcStartupSequencePending = true;

static const unsigned long BC_CONFIG_INTERVAL_MS = 8000UL;
static const unsigned long BC_FUNCTION_LIST_INTERVAL_MS = 16000UL;
static const unsigned long BC_HEARTBEAT_INTERVAL_MS = 8000UL;

// Bordcomputer / trip-data laboratory.
// Provider channel: request 0x17332700, response 0x17332710.
// Trip-function semantics are still under reverse engineering.
// Independent BC_MFA LSG 0x0F bench-lab service, sourced from Polo 6C capture.
// The older 0x27 provider remains untouched; do not conflate both protocols.
// Disabled on boot to preserve earlier working behavior.
bool bcMfa0fEnabled = false;
unsigned long bcMfa0fLastSendMs = 0;
static const unsigned long BC_MFA_0F_PERIOD_MS = 1500UL;
unsigned long bcMfa0fFrameCount = 0;
void updateBcMfa0f();
void sendBcMfa0fSnapshot();

bool bcTripTestEnabled = false;
float bcTripDistanceKm = 123.40f;
unsigned long bcTripLastSend = 0;
static const unsigned long BC_TRIP_INTERVAL_MS = 1000UL;

// Suppress repeated identical ACK lines.
bool volumeAckKnown = false;
byte lastVolumeAck = 0;


// ============================================================
// VCDS / UDS COMPONENT IDENTITY SPOOF - BENCH SUPPORT
// ============================================================
//
// Captured 5F diagnostic pair:
//   Tester -> 5F : 0x773
//   5F -> Tester : 0x7DD
//
// VCDS reads the component text with:
//   22 F1 97
//
// The real MIB returns:
//   "MU-S-N-ER    "
//
// This bench implementation can answer with:
//   "MQB-PQ-BRIDGE"
//
// Current dual-CAN setup: spoof DID F197 only on the PQ-facing MCP2515.
// The F197 request is NOT forwarded to the real MIB, preventing duplicate
// replies. All other standard 0x700..0x7FF diagnostic CAN frames pass through.
// This is CAN-frame transparency, NOT gateway address translation for all ECUs.
//

static constexpr unsigned long VCDS_5F_REQUEST_ID  = 0x773UL;
static constexpr unsigned long VCDS_5F_RESPONSE_ID = 0x7DDUL;

bool diagIdentitySpoofEnabled = true; // Enabled by default for PQ-side DID F197 only
bool diagF197AwaitingFlowControl = false;
// Diagnostic-only CAN forwarding; ordinary PQ/MQB vehicle traffic is NOT bridged.
bool diagBridgeEnabled = true;
uint32_t diagBridgePqToMqb = 0, diagBridgeMqbToPq = 0;
uint32_t diagBridgeTxErrors = 0, diagBridgeSuppressed = 0;
uint32_t diagF197SuppressUntilMs = 0;
// Standard 11-bit UDS/ISO-TP diagnostic range. 29-bit normal-fixed UDS
// ID handling can be added after its routing is validated on both buses.
static bool isDiagCanId(uint32_t id, bool extended) {
    return !extended && id >= 0x700UL && id <= 0x7FFUL;
}
static bool isF197Read(const uint8_t *p, uint8_t n) {
    return n >= 4 && p[0] == 0x03 && p[1] == 0x22 && p[2] == 0xF1 && p[3] == 0x97;
}
static bool isIsoTpFlowControl(const uint8_t *p, uint8_t n) {
    return n > 0 && (p[0] & 0xF0) == 0x30;
}


// F197 contains 13 ASCII characters in this test response.
static const char DIAG_COMPONENT_NAME[14] = "MQB-PQ-BRIDGE";


void decodeInfotainmentFeedback(
    unsigned long id,
    bool extended,
    byte dlc,
    const byte *data
);

void decodeVolumeFeedback(byte dlc, const byte *data);
void decodeAsciiTransport(unsigned long id, byte dlc, const byte *data);
void printAsciiPayload(const byte *data, byte startIndex, byte dlc);

// Capture-derived Phone (0x28) and Navigation (0x32) BAP decoder.
void decodePhoneNaviBap(unsigned long id, byte dlc, const byte *data);
void handlePhoneBap(unsigned long id, byte dlc, const byte *data);
void handleNaviBap(unsigned long id, byte dlc, const byte *data);

// Capture-derived FM/RDS radio decoder on BAP channel 0x31.
void decodeRadioBap(unsigned long id, byte dlc, const byte *data);

void decodeMediaMetadata(unsigned long id, byte dlc, const byte *data);
void resetMediaMetadata();
void appendMediaBytes(const byte *data, byte startIndex, byte dlc);
void tryPrintMediaMetadata();
void printMediaField(const __FlashStringHelper *label, const byte *data, byte len);

const __FlashStringHelper *mfswButtonName(byte code);
void armVehicleStatusProbe(const __FlashStringHelper *reason);
void decodeVehicleStatusProbe(unsigned long id, byte dlc, const byte *data);
void processBcProvider(unsigned long id, bool extended, byte dlc, const byte *data);
void updateBcProviderManagement();
void printCompactExtFrame(
    const __FlashStringHelper *prefix,
    unsigned long id,
    byte dlc,
    const byte *data
);


// ============================================================
// PHONE / NAVIGATION BAP DECODER STATE
// ============================================================

struct BapLongMessageCapture
{
    bool active;
    unsigned long canId;
    byte functionClass;
    byte functionId;

    // BAP transport family derived from the segmented start frame:
    //   0x80/0x8x start -> 0xC0/0xCx continuation frames
    //   0x90/0x9x start -> 0xD0/0xDx continuation frames
    //
    // This matters because captures can contain Cx control/other frames while
    // a 0x9x/Dx transfer is in progress. Mixing both corrupts text payloads.
    byte continuationFamily;

    byte buffer[224];
    uint16_t length;
    unsigned long lastFrameMs;
};

BapLongMessageCapture phoneLongMessage = {};
BapLongMessageCapture naviLongMessage = {};
BapLongMessageCapture radioLongMessage = {};

byte lastPhoneCallState = 0xFF;
byte lastPhoneActiveFlag = 0xFF;
byte lastNaviRouteActive = 0xFF;
byte lastRadioPresetIndex = 0xFF;

static const unsigned long BAP_LONG_MESSAGE_TIMEOUT_MS = 300UL;


// ============================================================
// MONITOR CONFIGURATION
// ============================================================

enum MonitorMode
{
    MONITOR_OFF,
    MONITOR_ALL,
    MONITOR_RX,
    MONITOR_TX,
    MONITOR_DIAG
};

MonitorMode monitorMode = MONITOR_OFF;
unsigned int markerCounter = 0;


// ============================================================
// KLEMMEN_STATUS_01
// ============================================================

const byte klemmenChecksum[16] =
{
    0x74, 0xC1, 0x31, 0x84,
    0xFE, 0x4B, 0xBB, 0x0E,
    0x4F, 0xFA, 0x0A, 0xBF,
    0xC5, 0x70, 0x80, 0x35
};

byte klemmenCounter = 0;


// ============================================================
// CAN MESSAGE SYSTEM
// ============================================================

struct CanMessage;
typedef void (*MessageUpdateFunction)(CanMessage &message);

struct CanMessage
{
    const char *name;
    unsigned long id;
    bool extended;
    byte dlc;
    unsigned long interval;
    unsigned long lastSend;
    bool enabled;
    byte data[8];
    MessageUpdateFunction update;
};


// ============================================================
// DECLARATIONS
// ============================================================

void updateKlemmenStatus(CanMessage &message);
void updateMotor14(CanMessage &message);
void updateDimming01(CanMessage &message);
void updateDiagnose01(CanMessage &message);
void updateEinheiten01(CanMessage &message);
void updateBCM01(CanMessage &message);
void updateKombi01(CanMessage &message);
bool mqbTempQualityTestEnabled = true;

void updateKombi02(CanMessage &message);

void sendMessages();
bool sendCanMessage(CanMessage &message);
bool sendRawCan(unsigned long id, bool extended, byte dlc, const byte *data);

void processDiagnosticSpoof(
    unsigned long id,
    bool extended,
    byte dlc,
    const byte *data
);
void sendDiagF197FirstFrame();
void sendDiagF197ConsecutiveFrames();

void updateClock();
void incrementClockOneSecond();
bool isLeapYear(uint16_t year);
byte daysInMonth(uint16_t year, byte month);

void updateMfsw();
void startMfswEvent(byte buttonCode);
void sendMfswPressed(byte buttonCode);
void sendMfswRelease();
void sendMfswIdle();


// ============================================================
// MESSAGE TABLE
// ============================================================

CanMessage messages[] =
{
    // Captured Gateway Network Management / node-presence frame.
    // Bench use only with the physical MQB gateway disconnected.
    // Together with Klemmen_Status_01 below this is the first gateway-wake test.
    {
        "Gateway_NM",
        0x1B000010UL,
        true,
        8,
        200,
        0,
        true,
        {0x10, 0x00, 0x04, 0x02, 0x19, 0x00, 0x00, 0x00},
        NULL
    },

    // Capture-exact vehicle-state frames present with the real gateway/vehicle
    // network and absent during the first ESP32-only test.
    // Kept static in v1.1.5 so this test isolates the missing wake/status layer.
    {
        "GatewayCapture_3DA",
        0x3DA,
        false,
        8,
        100,
        0,
        true,
        {0x3F, 0x18, 0x00, 0xFE, 0xFF, 0xF1, 0xFF, 0x00},
        NULL
    },

    {
        "GatewayCapture_3DB",
        0x3DB,
        false,
        8,
        100,
        0,
        true,
        {0xFE, 0x03, 0x00, 0x00, 0x80, 0x00, 0x00, 0xFE},
        NULL
    },

    {
        "GatewayCapture_3DC",
        0x3DC,
        false,
        8,
        50,
        0,
        true,
        {0xFF, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00},
        NULL
    },

    {
        "GatewayCapture_3EA",
        0x3EA,
        false,
        8,
        200,
        0,
        true,
        {0x0F, 0x00, 0x00, 0x40, 0x86, 0xFF, 0x00, 0x00},
        NULL
    },

    {
        "GatewayCapture_585",
        0x585,
        false,
        8,
        1000,
        0,
        true,
        {0x02, 0x3C, 0xA0, 0x7F, 0x13, 0x00, 0x00, 0x00},
        NULL
    },

    {
        "GatewayCapture_663",
        0x663,
        false,
        8,
        100,
        0,
        true,
        {0x70, 0x28, 0x01, 0x0E, 0x5F, 0x87, 0x00, 0x04},
        NULL
    },

    // From the Polo 6C reverse capture: Licht_Anf_01 reverse-light request.
    // Preserve all non-reverse fields when the switch changes.
    {
        "Licht_Anf_01_ReverseLab",
        0x3D5,
        false,
        8,
        100,
        0,
        true,
        {0x59, 0x4D, 0x40, 0x02, 0x00, 0x00, 0x00, 0x00},
        NULL
    },

    {
        "Klemmen_Status_01",
        0x3C0,
        false,
        4,
        100,
        0,
        true,
        {0x74, 0x00, 0x03, 0x00, 0, 0, 0, 0},
        updateKlemmenStatus
    },

    {
        "Motor_14",
        0x3BE,
        false,
        8,
        100,
        0,
        true,
        {0, 0, 0x04, 0, 0x80, 0, 0, 0},
        updateMotor14
    },

    {
        "Dimmung_01",
        0x5F0,
        false,
        8,
        200,
        0,
        true,
        {0, 100, 100, 0, 0, 0, 0, 0},
        updateDimming01
    },

    {
        "Diagnose_01",
        0x6B2,
        false,
        8,
        1000,
        0,
        true,
        {0, 0, 0, 0, 0, 0, 0, 0},
        updateDiagnose01
    },

    {
        "Einheiten_01",
        0x643,
        false,
        8,
        1000,
        0,
        true,
        {0, 0, 0, 0, 0, 0, 0, 0},
        updateEinheiten01
    },

    // DBC-confirmed: BCM_01, decimal 1626 = 0x65A.
    // Includes the reverse-light switch at bit 30.
    {
        "BCM_01",
        0x65A,
        false,
        8,
        1000,
        0,
        true,
        {0, 0, 0, 0, 0, 0, 0, 0},
        updateBCM01
    },

    // DBC-confirmed: Kombi_01, decimal 779 = 0x30B.
    // Includes handbrake and displayed vehicle speed.
    {
        "Kombi_01",
        0x30B,
        false,
        8,
        50,
        0,
        true,
        {0, 0, 0, 0, 0, 0, 0, 0},
        updateKombi01
    },

    // DBC-confirmed: Kombi_02, decimal 1719 = 0x6B7.
    // Includes fuel content and filtered outside temperature.
    {
        "Kombi_02",
        0x6B7,
        false,
        8,
        1000,
        0,
        true,
        {0, 0, 0, 0, 0, 0, 0, 0},
        updateKombi02
    }
};

const byte MESSAGE_COUNT = sizeof(messages) / sizeof(messages[0]);



// ============================================================
// FORWARD DECLARATIONS
// ============================================================
//
// Arduino normally generates function prototypes for .ino files, but the
// combination of lambdas used by WebServer and functions declared later in
// the sketch can prevent the generated prototypes from being sufficient.
// Keep these explicit declarations so the ESP32-S3 build is deterministic.
//

void setBitsIntel(byte *data, byte startBit, byte length, uint32_t value);

void setIgnitionOn();
void setIgnitionOff();

void setGatewaySimulation(bool enabled);
bool isGatewaySimulationMessage(const CanMessage &message);
void sendGatewayShutdownBurst();

void monitorCan();

bool shouldPrintRxFrame(unsigned long id, bool extended);
void printCanFrame(
    const char *direction,
    unsigned long id,
    bool extended,
    byte dlc,
    const byte *data
);

void processSerial();
void processCommand(String command);

bool parseOnOff(String value, bool &result);

void printState();
void printLighting();
void printClock();
void printMfsw();
void printMessages();
void printHelp();
void sendBcConfig();
void sendBcFunctionList();
void sendBcHeartbeatConfig();
void sendBcTripDistance();
void updateBcProviderManagement();
void updateBcTripData();

// ============================================================
// ESP32-S3 CAN / WIFI / WEB / OTA INFRASTRUCTURE
// ============================================================

void initCan();
void initPqCan();
void pollPqCan();
void setPqTx(bool enabled);
void initNetwork();
void initWebUi();
void initOta();

String makeStateJson();

void initCan()
{
    Serial.print(F("Initializing TWAI 500 kbit/s... "));

    twai_general_config_t general =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);

    general.tx_queue_len = 32;
    general.rx_queue_len = 64;

    twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t result = twai_driver_install(&general, &timing, &filter);

    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE)
    {
        Serial.print(F("install failed: "));
        Serial.println((int)result);
        return;
    }

    result = twai_start();

    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE)
    {
        Serial.print(F("start failed: "));
        Serial.println((int)result);
        return;
    }

    canReady = true;
    Serial.println(F("OK"));

    Serial.print(F("TWAI TX GPIO: "));
    Serial.println((int)CAN_TX_PIN);
    Serial.print(F("TWAI RX GPIO: "));
    Serial.println((int)CAN_RX_PIN);
    Serial.println();
}



// ============================================================
// PQ 100 kbit/s bridge input/output (CAN A, MCP2515)
// All PQ TX actions are explicitly opt-in; no guessed BAP frames.
// ============================================================
void initPqCan()
{
    SPI.begin(PQ_SPI_SCK, PQ_SPI_MISO, PQ_SPI_MOSI, PQ_SPI_CS);
    pinMode(PQ_MCP_RESET, OUTPUT);
    digitalWrite(PQ_MCP_RESET, HIGH);
    delay(5);
    digitalWrite(PQ_MCP_RESET, LOW);
    delay(5);
    digitalWrite(PQ_MCP_RESET, HIGH);
    delay(10);
    pqCan.reset();
    auto error = pqCan.setBitrate(CAN_100KBPS, MCP_16MHZ);
    if (error != MCP2515::ERROR_OK) {
        Serial.println(F("[PQ] ERROR: MCP2515 100k init failed; inspect SPI and oscillator"));
        return;
    }
    // Standalone mode: enable normal CAN mode independently of USB/Serial.
    // Only connected on a dedicated PQ infotainment bus without original radio.
    pqReady = true;
    pqCan.setNormalMode();
    pqTxEnabled = true;
    Serial.println(F("[PQ] CAN A 100kbps NORMAL (PQ TX automatically enabled)"));
    Serial.println(F("[DIAG] Diagnostic bridge ON (11-bit 0x700..0x7FF); F197 spoof ON on PQ"));
}

void setPqTx(bool enabled)
{
    if (!pqReady) { Serial.println(F("[PQ] MCP2515 not ready")); return; }
    if (enabled) {
        pqCan.setNormalMode();
        pqTxEnabled = true;
        Serial.println(F("[PQ] TX ENABLED: normal CAN mode; only explicit mapped frames"));
    } else {
        pqTxEnabled = false;
        pqCan.setListenOnlyMode();
        Serial.println(F("[PQ] TX DISABLED: listen-only mode"));
    }
}

// Raw PQ transmit helper for future validated BAP mapper.
// NO universal MQB->PQ CAN forwarding: different IDs and encodings.
bool sendPqFrame(uint16_t id, uint8_t dlc, const uint8_t *bytes)
{
    if (!pqReady || !pqTxEnabled || !bytes || dlc > 8 || id > 0x7FF) return false;
    struct can_frame frame = {};
    frame.can_id = id;
    frame.can_dlc = dlc;
    for (uint8_t i=0; i<dlc; ++i) frame.data[i] = bytes[i];
    if (pqCan.sendMessage(&frame) != MCP2515::ERROR_OK) {
        ++pqTxErrors;
        return false;
    }
    ++pqTxCount;
    tracePqBap(id,dlc,bytes,true);
    return true;
}

// Recorded 0x66C PQ radio frames (no fabricated values):
// Capture: Geplakte tekst(20261026-131346).txt, original radio present.
// 3C 42 = BAP_Config; 80 08 3C 43 ... + C0 = segmented FunctionList;
// 3C 44 0A = HeartbeatConfig. Functions beyond those are not replayed.
bool sendPqRadioCaptured(uint8_t n, const uint8_t *data) {
    if (!pqRadioReplayEnabled || !pqMediaEnabled || !pqTxEnabled || !pqReady ||
        !simulateGatewayEnabled) return false;
    if (!sendPqFrame(0x66C,n,data)) { ++pqRadioReplayFails; return false; }
    ++pqRadioReplayFrames;
    return true;
}
// Original VW PQ radio trace, 2026-10-26, 0x66C.
// Only replay on explicit operator request, on a bench / no OEM radio.
// This is a captured state snapshot, not yet a full BAP request/response provider.
uint8_t pqRadioBootIndex = 0;
bool pqRadioBootActive = false;
uint32_t pqRadioBootNextMs = 0;
static uint8_t pqRadioBootRetryStreak = 0;
static uint32_t pqRadioBootAbortCount = 0;
static const struct { uint8_t n; uint8_t d[8]; } pqRadioBootFrames[] = {
        {8,{0x0C,0x42,0x03,0x00,0x31,0x00,0x03,0x01}},
        {8,{0x80,0x2D,0x4C,0x41,0x03,0x00,0x31,0x00}},
        {8,{0xC0,0x03,0x01,0x08,0x00,0x38,0x03,0xFF}},
        {8,{0xC1,0xBD,0x00,0x00,0x00,0x00,0x0A,0x1E}},
        {8,{0xC2,0x00,0x00,0x00,0x00,0x00,0x01,0x00}},
        {8,{0xC3,0x00,0x00,0x00,0x00,0x00,0x06,0x00}},
        {8,{0xC4,0x00,0x00,0x00,0x00,0xFF,0xFF,0x00}},
        {7,{0xC5,0x02,0x00,0x00,0x00,0x16,0x00}},
        {8,{0x3C,0x42,0x03,0x00,0x31,0x00,0x03,0x01}},
        {8,{0x80,0x08,0x3C,0x43,0x38,0x03,0xFF,0xBD}},
        {5,{0xC0,0x00,0x00,0x00,0x00}},
        {3,{0x3C,0x44,0x0A}},
        {3,{0x3C,0x4E,0x1E}},
        {3,{0x3C,0x4F,0x00}},
        {6,{0x3C,0x50,0x00,0x00,0x00,0x00}},
        {5,{0x80,0x01,0x3C,0x51,0x00}},
        {4,{0x3C,0x52,0x00,0x00}},
        {3,{0x4C,0x4E,0x1E}},
        {3,{0x4C,0x4F,0x00}},
        {6,{0x4C,0x50,0xFF,0x00,0x00,0x00}},
        {7,{0x80,0x04,0x4C,0x51,0x03,0xEF,0x9F,0xBE}},
        {4,{0x4C,0x52,0x00,0x00}},
        {3,{0x4C,0x53,0x00}},
        {3,{0x4C,0x54,0x00}},
        {8,{0x80,0x06,0x4C,0x55,0x00,0x00,0x00,0x00}},
        {8,{0x90,0x05,0x3C,0x56,0x80,0x00,0x00,0xFF}},
        {3,{0x4C,0x58,0x02}},
        {5,{0xA0,0x02,0x4C,0x5A,0x00,0x00}},
        {3,{0x4C,0x5C,0x16}},
        {3,{0x4C,0x5D,0x03}},
        {3,{0xC0,0x00,0x00}},
        {2,{0xD0,0xFF}}
    };
static constexpr uint8_t PQ_RADIO_BOOT_COUNT = sizeof(pqRadioBootFrames)/sizeof(pqRadioBootFrames[0]);
void sendPqRadioSetup(bool verbose) {
    pqRadioBootIndex = 0;
    pqRadioBootActive = true;
    pqRadioBootRetryStreak=0;
    pqRadioBootNextMs = millis();
    pqRadioLastConfigMs = millis(); // Armed; heartbeat deferred until boot complete.
    if (verbose) Serial.println(F("[PQ RADIO] Original 32-frame startup queued (non-blocking)"));
}
void updatePqRadioReplay() {
    if (!pqRadioReplayEnabled || !pqMediaEnabled || !pqTxEnabled || !pqReady ||
        !simulateGatewayEnabled) return;
    uint32_t now = millis();
    if (!pqRadioLastConfigMs && !pqRadioBootActive) sendPqRadioSetup(false);
    if (pqRadioBootActive) {
        if ((int32_t)(now - pqRadioBootNextMs) < 0) return;
        const auto &frame = pqRadioBootFrames[pqRadioBootIndex];
        if (!sendPqRadioCaptured(frame.n,frame.d)) {
            if(pqRadioBootRetryStreak<255) ++pqRadioBootRetryStreak;
            pqRadioBootNextMs=now+120UL;
            if(pqRadioBootRetryStreak>=12) {
                ++pqRadioBootAbortCount;
                pqRadioBootActive=false;
                pqRadioLastHeartbeatMs=now;
                Serial.printf("[PQ RADIO BOOT ABORT] frame=%u failed=12 aborts=%lu\n",
                    (unsigned)(pqRadioBootIndex+1),(unsigned long)pqRadioBootAbortCount);
            }
            return;
        }
        pqRadioBootRetryStreak=0;
        ++pqRadioBootIndex;
        pqRadioBootNextMs = now + 25;
        if (pqRadioBootIndex >= PQ_RADIO_BOOT_COUNT) {
            pqRadioBootActive = false;
            pqRadioLastHeartbeatMs = now;
        }
        return;
    }
    if (!pqMediaPending && now-pqRadioLastHeartbeatMs >= 2000UL) {
        const uint8_t hb[3]={0x3C,0x44,0x0A};
        if(sendPqRadioCaptured(3,hb)) pqRadioLastHeartbeatMs=now;
    }
}

// Experimental OEM function-list responses captured with the original PQ radio
// 2026-10-26, log 131346. Only one segmented transfer is sent at a time.
// Controlled independently from existing configuration replies and boot replay.
// Opt-in Passat cluster BAP session experiment. NOT a diagnosed telephone ECU.
// RX handler only queues a response; loop owns CAN writes.
// v0.5.9.26: Passive KiSim/Novero cluster-side BAP transaction inspector.
// By default OFF: no additional traffic is emitted. KiSim is the CONSUMER,
// so requests seen there must never be blindly transmitted as provider data.
bool pqPhoneTraceEnabled = false;
uint32_t pqPhoneTraceRx = 0, pqPhoneTraceLong = 0;
uint32_t pqPhoneTraceFunctionCount[64] = {};
uint32_t pqPhoneTraceLastMs = 0;
uint8_t pqPhoneTraceLastFn = 0xFF;
void tracePqPhoneConsumer(uint16_t id, uint8_t len, const uint8_t *d) {
  if(!pqPhoneTraceEnabled || id!=0x67C || !d || len<2) return;
  const uint8_t kind=d[0]&0xC0;
  if(kind==0xC0) {
    Serial.printf("[PQ PHONE KI RX CONT] t=%lu seq=%02X len=%u data=",(unsigned long)millis(),d[0],(unsigned)len);
    for(uint8_t i=1;i<len;i++) Serial.printf("%02X%s",d[i],i+1<len?" ":"\n");
    return;
  }
  const uint8_t off=(kind==0x80 && len>=4)?2:0;
  if(len<off+2) return;
  const uint8_t h0=d[off],h1=d[off+1];
  const uint8_t lsg=((h0&15)<<2)|(h1>>6);
  if(lsg!=0x2B) return;
  const uint8_t op=(h0>>4)&7, fn=h1&63;
  ++pqPhoneTraceRx;
  if(kind==0x80) ++pqPhoneTraceLong;
  ++pqPhoneTraceFunctionCount[fn];
  const uint32_t now=millis();
  Serial.printf("[PQ PHONE KI RX] t=%lu delta=%lu op=%u fct=%02X %s len=%u raw=",(unsigned long)now,
     (unsigned long)(pqPhoneTraceLastMs?now-pqPhoneTraceLastMs:0),op,fn,kind==0x80?"LONG":"SHORT",(unsigned)len);
  for(uint8_t i=0;i<len;i++) Serial.printf("%02X%s",d[i],i+1<len?" ":"\n");
  pqPhoneTraceLastFn=fn; pqPhoneTraceLastMs=now;
}
bool pqPhoneSessionEnabled = false;
uint8_t pqPhoneSessionPending = 0;
uint32_t pqPhoneSessionRequestCount=0, pqPhoneSessionResponseCount=0, pqPhoneSessionTxErrors=0;
uint32_t pqPhoneSessionNextMs=0, pqPhoneSessionLastHeartbeatMs=0;
uint8_t pqPhoneSessionListStep=0;
uint8_t pqPhoneSessionC1Step=0; // 0=idle, 1..7=OEM C1 segments
void queuePqPhoneSessionRequest(uint16_t id,uint8_t len,const uint8_t *d) {
  if(!pqPhoneSessionEnabled || id!=0x67C || len<2) return;
  // PQ secondary display LSG 0x2B: 1A C2 config, 1A C3 function list,
  // 1A C4 heartbeat, 0A D7 01 request observed in Passat trace.
  if(d[0]==0x1A && (d[1]==0xC2 || d[1]==0xC3 || d[1]==0xC4)) {
    pqPhoneSessionPending |= (d[1]==0xC2 ? 1 : (d[1]==0xC3 ? 2 : 4));
    ++pqPhoneSessionRequestCount;
  } else if(d[0]==0x0A && d[1]==0xD7) {
    pqPhoneSessionPending |= 8;
    ++pqPhoneSessionRequestCount;
  } else if(d[0]==0x1A && d[1]==0xC1) {
    // OEM ignition capture: GetAll request 1A C1 -> 4A C1 segmented response.
    pqPhoneSessionPending |= 0x10;
    ++pqPhoneSessionRequestCount;
    Serial.printf("[PQ PHONE KI GETALL] C1 requested t=%lu; queued OEM 7-frame reply\n",(unsigned long)millis());
    return;
  }
  if(pqPhoneSessionPending && (pqPhoneSessionRequestCount<=12 || pqPhoneSessionRequestCount%30==0))
    Serial.printf("[PQ PHONE SESSION RX] id=67C b=%02X %02X pending=%02X count=%lu\n",d[0],d[1],pqPhoneSessionPending,(unsigned long)pqPhoneSessionRequestCount);
}
// VAGBIT_PHONE_PERSISTENCE_V05935
// A distinct persistent OEM Phone state, independent of the one-shot replay.
static bool pqPhoneOemKeepaliveEnabled = false;
static uint8_t pqPhoneOemKeepaliveStep = 0;
static uint32_t pqPhoneOemKeepaliveDue = 0;
static uint32_t pqPhoneOemKeepaliveTx = 0;
static uint32_t pqPhoneOemKeepaliveErr = 0;
static uint32_t pqPhoneOemD7Tx = 0;
static bool pqPhoneOemD7Pending = false;
static bool pqPhoneOemSegmentPending = false;
static uint32_t pqPhoneOemD7LastTx = 0;
// Interactive Phone page experiment. Disable with "pqphone uifix off".
static bool pqPhoneUiFixEnabled = true;
static bool pqPhoneD3ReplyPending = false;
static uint8_t pqPhoneD3Reply[8] = {};
static bool pqPhonePageRequested = false;
static bool pqPhonePageTransferActive = false;
static uint8_t pqPhonePageTransferStep = 0;
static uint8_t pqPhoneCurrentPage = 1;
static uint32_t pqPhoneLastPageRequestMs = 0;
static uint32_t pqPhoneD3ReplyCount = 0;
static uint32_t pqPhonePageTransferCount = 0;
static uint32_t pqPhonePageRequestCount = 0;
static uint32_t pqPhonePageLastSentMs = 0;
bool pqMusicFunctionReplayEnabled = true;
uint8_t pqMusicPendingMask = 0;
int8_t pqMusicActiveGroup = -1;
uint8_t pqMusicFrameIndex = 0;
uint32_t pqMusicNextMs = 0;
uint32_t pqMusicLastReqMs[3] = {};
uint32_t pqMusicSent = 0, pqMusicFailed = 0;
static uint8_t pqMusicRetryStreak = 0;
static uint32_t pqMusicAbortedTransfers = 0;
static uint32_t pqMusicLastErrorLogMs = 0;
// Auto replay once per real ignition ON, after the original 32-frame radio boot.
bool pqMusicAutoReplayEnabled = true;
bool pqMusicAutoPending = false;
uint32_t pqMusicAutoDueMs = 0;
uint32_t pqMusicAutoRuns = 0;
struct PqMusicFrame { uint8_t len; uint8_t bytes[8]; };
// Groups: 0=Audio 0x66F (1A C1), 1=Radio 0x66C (1C 41),
// 2=Navigation 0x67D (1C 81). Every frame is verbatim from the original capture.
static const PqMusicFrame pqMusicAudio[] = {
 {8,{0x80,0x2C,0x4A,0xC1,0x03,0x00,0x2B,0x00}},
 {8,{0xC0,0x03,0x01,0x08,0x00,0x78,0x01,0xFF}},
 {8,{0xC1,0x00,0x00,0x00,0x00,0x00,0x0A,0x00}},
 {8,{0xC2,0x00,0x01,0x01,0x00,0x08,0x00,0x00}},
 {8,{0xC3,0x00,0x00,0x00,0x00,0x00,0x00,0x00}},
 {8,{0xC4,0x00,0x00,0x00,0x00,0xFF,0xFF,0x01}},
 {6,{0xC5,0x01,0x00,0x00,0x00,0x01}}
};
// The seven-frame 66F GetAll reply associated with the OEM Phone menu.
// This differs from the other captured variant at C2/C3/C4.
static const PqMusicFrame pqPhoneOemFunctionList[] = {
 {8,{0x80,0x2C,0x4A,0xC1,0x03,0x00,0x2B,0x00}},
 {8,{0xC0,0x03,0x01,0x08,0x00,0x78,0x01,0xFF}},
 {8,{0xC1,0x00,0x00,0x00,0x00,0x00,0x0A,0x00}},
 {8,{0xC2,0x00,0x03,0x01,0x00,0x08,0x00,0x02}},
 {8,{0xC3,0x07,0x08,0x00,0x00,0x00,0x00,0x00}},
 {8,{0xC4,0xFF,0x00,0x00,0x00,0xFF,0x00,0x01}},
 {6,{0xC5,0x01,0x00,0x00,0x00,0x01}}
};
static const PqMusicFrame pqMusicRadio[] = {
 {8,{0x80,0x2D,0x4C,0x41,0x03,0x00,0x31,0x00}},
 {8,{0xC0,0x03,0x01,0x08,0x00,0x38,0x03,0xFF}},
 {8,{0xC1,0xBD,0x00,0x00,0x00,0x00,0x0A,0x1E}},
 {8,{0xC2,0x00,0x00,0x00,0x00,0x00,0x01,0x00}},
 {8,{0xC3,0x00,0x00,0x00,0x00,0x00,0x06,0x00}},
 {8,{0xC4,0x00,0x00,0x00,0x00,0xFF,0xFF,0x00}},
 {7,{0xC5,0x02,0x00,0x00,0x00,0x16,0x00}}
};
static const PqMusicFrame pqMusicNavi[] = {
 {8,{0x80,0x32,0x4C,0x81,0x03,0x00,0x32,0x00}},
 {8,{0xC0,0x03,0x00,0x08,0x00,0x38,0x01,0xFE}},
 {8,{0xC1,0x00,0x00,0x00,0x00,0x00,0x0A,0x03}},
 {8,{0xC2,0x00,0x00,0x00,0x00,0x07,0x00,0xFF}},
 {8,{0xC3,0xFF,0xFF,0xFF,0xFF,0x00,0x00,0x01}},
 {8,{0xC4,0x00,0x00,0x01,0x00,0x00,0x0B,0x00}},
 {8,{0xC5,0xFF,0xFF,0xFF,0xFF,0xFF,0xF0,0x00}},
 {5,{0xC6,0x00,0x00,0x00,0x00}}
};
void queuePqMusicFunctionReplay(uint16_t id,uint8_t len,const uint8_t *d) {
 if (!pqMusicFunctionReplayEnabled || !pqTxEnabled || !pqMediaEnabled ||
     !pqRadioReplayEnabled || !simulateGatewayEnabled || id!=0x67C || len!=2) return;
 int8_t group = -1;
 if(d[0]==0x1A && d[1]==0xC1) group=0;
 if(d[0]==0x1C && d[1]==0x41) group=1;
 if(d[0]==0x1C && d[1]==0x81) group=2;
 if(group<0 || (pqPhoneSessionEnabled && group==0)) return;
 uint32_t now=millis();
 if(pqMusicLastReqMs[group] && now-pqMusicLastReqMs[group]<700UL) return;
 pqMusicLastReqMs[group]=now;
 pqMusicPendingMask |= (1U << group);
 if(pqBapTraceEnabled) Serial.printf("[PQ MUSIC] queued FunctionList group=%d\n",group);
}
void updatePqMusicFunctionReplay() {
 // Wait for the radio's OEM boot frames; schedule all three LSG function lists
 // exactly once per ignition cycle without depending on the cluster's requests.
 if (pqMusicAutoPending && pqMusicAutoReplayEnabled &&
     simulateGatewayEnabled && !pqRadioBootActive &&
     !pqMediaPending && (int32_t)(millis()-pqMusicAutoDueMs)>=0) {
   pqMusicPendingMask |= (pqPhoneSessionEnabled ? 0x06 : 0x07);
   pqMusicAutoPending=false;
   ++pqMusicAutoRuns;
   Serial.printf("[PQ MUSIC AUTO] boot complete: queued 66F/66C/67D lists run=%lu\n",(unsigned long)pqMusicAutoRuns);
 }
 if (!pqMusicFunctionReplayEnabled || !pqTxEnabled || !pqMediaEnabled ||
     !pqRadioReplayEnabled || !simulateGatewayEnabled) {
   pqMusicPendingMask=0; pqMusicActiveGroup=-1; return;
 }
 if(pqPhoneSessionEnabled) pqMusicPendingMask &= ~0x01; // preserve Radio+Navi initialization
 if(pqRadioBootActive || pqMediaPending || pqBapReplyCount) return;
 uint32_t now=millis();
 if(pqMusicActiveGroup<0) {
   if(!pqMusicPendingMask) return;
   for(uint8_t i=0;i<3;i++) if(pqMusicPendingMask&(1U<<i)) {
     pqMusicActiveGroup=i; pqMusicPendingMask &= ~(1U<<i);
     pqMusicFrameIndex=0; pqMusicRetryStreak=0; pqMusicNextMs=now; break;
   }
 }
 if((int32_t)(now-pqMusicNextMs)<0) return;
 const PqMusicFrame *frames;
 uint8_t count; uint16_t txId;
 if(pqMusicActiveGroup==0) { frames=pqPhoneOemKeepaliveEnabled ? pqPhoneOemFunctionList : pqMusicAudio; count=sizeof(pqMusicAudio)/sizeof(pqMusicAudio[0]);txId=0x66F; }
 else if(pqMusicActiveGroup==1) { frames=pqMusicRadio; count=sizeof(pqMusicRadio)/sizeof(pqMusicRadio[0]);txId=0x66C; }
 else { frames=pqMusicNavi; count=sizeof(pqMusicNavi)/sizeof(pqMusicNavi[0]);txId=0x67D; }
 const PqMusicFrame &f=frames[pqMusicFrameIndex];
 if(!sendPqFrame(txId,f.len,f.bytes)) {
   ++pqMusicFailed;
   if(pqMusicRetryStreak<255) ++pqMusicRetryStreak;
   if(pqMusicRetryStreak>=12) {
     ++pqMusicAbortedTransfers;
     Serial.printf("[PQ BAP ABORT] id=%03X group=%d segment=%u attempts=%u aborted=%lu\n",
         txId,(int)pqMusicActiveGroup,(unsigned)(pqMusicFrameIndex+1),
         (unsigned)pqMusicRetryStreak,(unsigned long)pqMusicAbortedTransfers);
     pqMusicActiveGroup=-1;
     pqMusicFrameIndex=0;
     pqMusicRetryStreak=0;
     pqMusicNextMs=now+600UL;
     return;
   }
   if(now-pqMusicLastErrorLogMs>=1000UL) {
     pqMusicLastErrorLogMs=now;
     Serial.printf("[PQ BAP RETRY] id=%03X group=%d segment=%u attempt=%u pqTxErrors=%lu\n",
         txId,(int)pqMusicActiveGroup,(unsigned)(pqMusicFrameIndex+1),
         (unsigned)pqMusicRetryStreak,(unsigned long)pqTxErrors);
   }
   pqMusicNextMs=now+120UL;
   return;
 }
 pqMusicRetryStreak=0;
 ++pqMusicSent;
 if(pqBapTraceEnabled || autoDiagEnabled) Serial.printf("[PQ MUSIC TX] t=%lu id=%03X group=%d segment=%u/%u\n",(unsigned long)now,txId,pqMusicActiveGroup,pqMusicFrameIndex+1,count);
 ++pqMusicFrameIndex; pqMusicNextMs=now+20;
 if(pqMusicFrameIndex>=count) pqMusicActiveGroup=-1;
}

void updateAutoDiagnostics() {
 if(!autoDiagEnabled) return;
 uint32_t now=millis();
 if(now-autoDiagLastSummaryMs<10000UL) return;
 autoDiagLastSummaryMs=now;
 Serial.printf("[AUTO DIAG] t=%lu gateway=%u musicRuns=%lu musicActive=%d pending=%02X musicTX=%lu (+%lu) musicErr=%lu (+%lu) temp6B7TXok=%lu (+%lu) temp6B7TXfail=%lu (+%lu) pqBapRX=%lu pqBapTX=%lu\n",
  (unsigned long)now,(unsigned)simulateGatewayEnabled,(unsigned long)pqMusicAutoRuns,(int)pqMusicActiveGroup,
  (unsigned)pqMusicPendingMask,(unsigned long)pqMusicSent,(unsigned long)(pqMusicSent-autoDiagLastMusicSent),
  (unsigned long)pqMusicFailed,(unsigned long)(pqMusicFailed-autoDiagLastMusicFailed),
  (unsigned long)autoDiagMqbTempOk,(unsigned long)(autoDiagMqbTempOk-autoDiagLastMqbTempOk),
  (unsigned long)autoDiagMqbTempFail,(unsigned long)(autoDiagMqbTempFail-autoDiagLastMqbTempFail),
  (unsigned long)pqBapRxCounter,(unsigned long)pqBapTxCounter);
 autoDiagLastMusicSent=pqMusicSent;
 autoDiagLastMusicFailed=pqMusicFailed;
 autoDiagLastMqbTempOk=autoDiagMqbTempOk;
 autoDiagLastMqbTempFail=autoDiagMqbTempFail;
}

// No CAN writes in MCP2515 RX callback. Each queued packet is sent by loop().
void queuePqBapConfigReply(uint16_t id,uint8_t dlc,const uint8_t *b) {
    if (!pqBapReplyEnabled || !pqRadioReplayEnabled || !pqTxEnabled ||
        !pqMediaEnabled || !simulateGatewayEnabled || id!=0x67C || dlc!=2) return;
    int kind=-1;
    if (b[0]==0x1A && b[1]==0xC2) kind=0;
    if (b[0]==0x1C && b[1]==0x42) kind=1;
    if (b[0]==0x1C && b[1]==0x82) kind=2;
    if (kind<0) return;
    uint32_t now=millis();
    // Duplicate suppression shorter than the observed ~500 ms MFA request period.
    if (pqBapReplyLastRequestMs[kind] && now-pqBapReplyLastRequestMs[kind]<250UL) return;
    pqBapReplyLastRequestMs[kind]=now;
    if (pqBapReplyCount>=PQ_BAP_REPLY_CAPACITY) { ++pqBapReplyErrors; return; }
    static const uint16_t ids[3]={0x66F,0x66C,0x67D};
    static const uint8_t payloads[3][8]={
      {0x0A,0xC2,0x03,0x00,0x2B,0x00,0x03,0x01},
      {0x0C,0x42,0x03,0x00,0x31,0x00,0x03,0x01},
      {0x0C,0x82,0x03,0x00,0x32,0x00,0x03,0x00}
    };
    PqBapReply &r=pqBapReplyQueue[pqBapReplyTail];
    r.id=ids[kind];r.dlc=8;memcpy(r.d,payloads[kind],8);r.due=now+12;
    pqBapReplyTail=(pqBapReplyTail+1)%PQ_BAP_REPLY_CAPACITY;
    ++pqBapReplyCount; ++pqBapReplyQueued;
}
static uint32_t pqBapReplyNextRetryMs=0;
static uint8_t pqBapReplyRetryStreak=0;
static uint32_t pqBapReplyDropped=0;
void updatePqBapReplies() {
    if (!pqBapReplyCount) return;
    if (!pqBapReplyEnabled || !pqRadioReplayEnabled || !pqTxEnabled ||
        !pqMediaEnabled || !simulateGatewayEnabled) {
        pqBapReplyCount=0;pqBapReplyHead=pqBapReplyTail=0;return;
    }
    // Preserve uninterrupted segmented boot and media sequences.
    if (pqRadioBootActive || pqMediaPending) return;
    uint32_t now=millis();
    PqBapReply &r=pqBapReplyQueue[pqBapReplyHead];
    if ((int32_t)(now-r.due)<0) return;
    if ((int32_t)(now-pqBapReplyNextRetryMs)<0) return;
    if (!sendPqFrame(r.id,r.dlc,r.d)) {
        ++pqBapReplyErrors;
        if(pqBapReplyRetryStreak<255) ++pqBapReplyRetryStreak;
        pqBapReplyNextRetryMs=now+120UL;
        if(pqBapReplyRetryStreak>=6) {
            ++pqBapReplyDropped;
            pqBapReplyRetryStreak=0;
            pqBapReplyHead=(pqBapReplyHead+1)%PQ_BAP_REPLY_CAPACITY;
            --pqBapReplyCount;
            Serial.printf("[PQ BAP REPLY DROP] total=%lu pqErrors=%lu\n",
                (unsigned long)pqBapReplyDropped,(unsigned long)pqTxErrors);
        }
        return;
    }
    pqBapReplyRetryStreak=0;
    ++pqBapReplySent;
    if (pqBapTraceEnabled) Serial.printf("[PQ REPLY] t=%lu id=%03X queued=%lu sent=%lu\n",
       (unsigned long)now,r.id,(unsigned long)pqBapReplyQueued,(unsigned long)pqBapReplySent);
    pqBapReplyHead=(pqBapReplyHead+1)%PQ_BAP_REPLY_CAPACITY;--pqBapReplyCount;
}

extern bool pqPhoneProbeEnabled;
extern bool pqPhoneOemMenuEnabled;
extern bool pqPhoneOemMenuActive;
extern uint8_t pqPhoneOemMenuStep;
extern uint32_t pqPhoneOemMenuDue;
void applyPqIgnition(bool on)
{
    if (pqIgnitionKnown && pqIgnitionState == on) return;
    pqIgnitionKnown = true;
    pqIgnitionState = on;
    if (!on) {
        pqCrankHoldUntilMs = 0;
        pqOffCandidateSinceMs = 0;
        pqLightOnlySinceMs = 0;
        pqPhoneOemMenuEnabled = false;
        pqPhoneOemMenuActive = false;
        pqPhoneOemKeepaliveEnabled = false;
        pqPhoneOemD7Pending = false;
        pqPhoneOemSegmentPending = false;
        pqPhoneD3ReplyPending = false;
        pqPhonePageRequested = false;
        pqPhonePageTransferActive = false;
    }
    Serial.printf("[PQ] IGNITION %s -> MQB gateway %s\n", on ? "ON" : "OFF", on ? "START" : "SHUTDOWN");
    if (!on) {
        pqBapReplyCount=0; pqBapReplyHead=pqBapReplyTail=0;
        // Discard incomplete BAP transactions when Terminal 15 switches OFF.
        // Otherwise they can block Phone, Audio and NAVI on the next ignition cycle.
        pqMediaPending=false;
        pqMediaQueuedLength=0;
        pqMediaQueuedOffset=0;
        pqMediaQueuedSequence=0;
        pqMusicAutoPending=false;
        pqMusicPendingMask=0; pqMusicActiveGroup=-1;
        pqMusicFrameIndex=0;
        pqRadioBootActive=false;
        pqRadioBootIndex=0;
        pqRadioLastConfigMs=0;
        pqRadioLastHeartbeatMs=0;
        pqTextTestPending=false;
        pqAudioLivePending=false;
        pqAudioLiveLastSent[0]='\0';
        pqAudioLastArtist[0]='\0'; pqAudioLastAlbum[0]='\0';
        pqAudioLiveStation[0]='\0';
        pqAudioArtist[0]='\0'; pqAudioAlbum[0]='\0';
        pqAudioHasMetadata=false; pqAudioHasValidTitle=false; pqAudioLoadingQueued=false; pqAudioTitleCandidate[0]='\0'; pqAudioCandidateDueMs=0; pqAudioFullMetadataRxMs=0; pqAudioIgnitionOnMs=0; pqAudioLastRecoveryMs=0; pqAudioRecoveryAttempts=0;
        pqMqbTextLength=0;
        pqNaviLiveStreetFrameCount=0;
        pqNaviLiveStreetDueMs=0;
        pqMqbCurrentStreet[0]='\0'; pqMqbNextStreet[0]='\0';
        pqNaviHeadingValid=false;
        pqNaviRecoveryPending=false;
        pqNaviRepeatedRequests=0;
    } else {
        // Explicitly replay the radio BAP boot after every real ignition cycle.
        pqRadioLastConfigMs=0;
        pqRadioBootActive=false;
        pqRadioBootIndex=0;
        pqMusicFrameIndex=0;
        pqAudioIgnitionOnMs=millis();
        pqAudioLastRecoveryMs=0;
        pqAudioRecoveryAttempts=0;
    }
    if(on && pqMusicAutoReplayEnabled) {
        pqMusicAutoPending=true;
        // The boot replay lasts ~800 ms, and the MFA may need time to initialise.
        // Leave the early window to radio boot + persistent OEM Phone replay.
        pqMusicAutoDueMs=millis()+4200UL;
        Serial.println(F("[PQ MUSIC AUTO] scheduled for after PQ radio boot"));
    }
    if(on && pqAudioLiveEnabled && !pqAudioHasMetadata) {
        strncpy(pqAudioLiveStation,"LOADING MEDIA",sizeof(pqAudioLiveStation)-1);
        strncpy(pqAudioArtist,"MIBridge",sizeof(pqAudioArtist)-1);
        pqAudioAlbum[0]='\0';
        pqAudioLiveLastSent[0]='\0';
        pqAudioLivePending=true; pqAudioLoadingQueued=true;
        pqAudioLiveDueMs=millis()+250UL;
        Serial.println(F("[PQ AUDIO BOOT] LOADING MEDIA / MIBridge queued"));
    }
    if(on && pqTextTestEnabled) { pqTextTestPending=true; pqTextTestDueMs=millis()+3500UL; }
    if (pqAutoIgnition) setGatewaySimulation(on);
    if(on && pqPhoneOemAutoEnabled && pqAutoIgnition) {
        pqPhoneSessionEnabled = false;
        pqPhoneProbeEnabled = false;
        pqPhoneOemKeepaliveEnabled = false;
        pqPhoneOemMenuActive = false;
        pqPhoneOemMenuEnabled = true;
        pqPhoneOemMenuStep = 0;
        pqPhoneOemMenuDue = millis() + 650UL;
        Serial.println(F("[PQ PHONE AUTO] OEM replay scheduled after ignition ON"));
    }
}

// PQ tester -> MQB headunit, preserving ID, DLC, and ISO-TP bytes.
// Intentional narrow filtering avoids replaying ordinary platform traffic.
void forwardPqDiagnostic(const struct can_frame &f) {
    if (!diagBridgeEnabled) return;
    const bool ext = (f.can_id & CAN_EFF_FLAG) != 0;
    const uint32_t id = f.can_id & (ext ? CAN_EFF_MASK : CAN_SFF_MASK);
    if (!isDiagCanId(id, ext) || f.can_dlc > 8) return;
    if (diagIdentitySpoofEnabled && id == VCDS_5F_REQUEST_ID) {
        if (isF197Read(f.data, f.can_dlc)) {
            processDiagnosticSpoof(id, false, f.can_dlc, f.data);
            diagF197SuppressUntilMs = millis() + 1500UL;
            ++diagBridgeSuppressed;
            return; // F197 answered on PQ; do not also ask real 5F.
        }
        if (diagF197AwaitingFlowControl && isIsoTpFlowControl(f.data, f.can_dlc)) {
            processDiagnosticSpoof(id, false, f.can_dlc, f.data);
            ++diagBridgeSuppressed;
            return;
        }
    }
    if (sendRawCan(id, false, f.can_dlc, f.data)) ++diagBridgePqToMqb;
    else ++diagBridgeTxErrors;
}

// MQB ECU -> PQ tester; never loop the bridge's own locally generated MQB TX.
void forwardMqbDiagnostic(uint32_t id, bool extended, uint8_t n, const uint8_t *p) {
    if (!diagBridgeEnabled || !isDiagCanId(id, extended) || n > 8) return;
    if (diagIdentitySpoofEnabled && id == VCDS_5F_RESPONSE_ID &&
        (int32_t)(millis() - diagF197SuppressUntilMs) < 0) {
        ++diagBridgeSuppressed;
        return; // Avoid conflicting real 5F response during local spoof.
    }
    if (sendPqFrame((uint16_t)id, n, p)) ++diagBridgeMqbToPq;
    else ++diagBridgeTxErrors;
}

void queuePqPhoneOemRequest(uint16_t id, uint8_t len, const uint8_t *data);

void onPqFrame(const struct can_frame &f)
{
    if (f.can_id & CAN_EFF_FLAG) return; // Extended diagnostics not yet routed.
    const uint16_t id = f.can_id & CAN_SFF_MASK;
    const uint8_t *b = f.data;
    const unsigned long now = millis();
    ++pqRxCount;
    forwardPqDiagnostic(f);
    tracePqBap(id, f.can_dlc, b, false);
    pqBapDecodeRequest(id, f.can_dlc, b);
    tracePqPhoneConsumer(id,f.can_dlc,b);
    queuePqPhoneOemRequest(id,f.can_dlc,b);
    queuePqPhoneSessionRequest(id,f.can_dlc,b);
    if(!pqPhoneSessionEnabled) queuePqBapConfigReply(id,f.can_dlc,b);
    queuePqMusicFunctionReplay(id,f.can_dlc,b);
    if (id == 0x527 && f.can_dlc >= 6 && pqOutsideFollow) {
        // Validated PQ -> MQB: both use scale 0.5C and offset -50C in the
        // target 0x6B7 field. Therefore raw 0x527[5] can be decoded directly.
        const uint8_t raw=b[5];
        const float t=(float(raw)-100.0f)*0.5f;
        if (raw != 0xFF && t >= -50.0f && t <= 75.0f) {
            pqOutsideLastMs=now;
            ++pqOutsideCount;
            if (raw != pqOutsideLastRaw) {
                pqOutsideLastRaw=raw;
                benchData.outsideTemperatureC=t;
                Serial.printf("[PQ TEMP] 527[5]=0x%02X => %.1f C => MQB 6B7[7]\n",raw,t);
            }
        }
    }

    // PQ terminal source 0x531: verified in user's Polo logs, lighting only
    // produces 0xC1 while real ignition produces 0x01/0x03. Actual cranking
    // has NOT yet been captured. Hold accepted ON during short transitions.
    // PQ 0x470 is lighting/dimming only, never an ignition source.
    if (id == 0x531 && f.can_dlc >= 1) {
        pqLast531 = now;
        pqLast531Raw = b[0];
        // Measured PQ25 0x531: 0x00=ignition off, 0xC1=lighting/wake
        // WITHOUT ignition, 0x01/0x03=genuine ignition on.  Bit 0 alone
        // incorrectly turns on the MIB2 when the light switch is operated.
        const bool onCandidate = ((b[0] & 0x01) != 0) && ((b[0] & 0x80) == 0);
        const bool offCandidate = b[0] == 0x00;
        const bool lightOrTransition = ((b[0] & 0x80) != 0);
        static uint8_t last531Byte = 0xFF;
        if (b[0] != last531Byte) {
            Serial.printf("[PQ TERM] 531[0]=0x%02X onCandidate=%u offCandidate=%u lightingOrTransition=%u acceptedIgnition=%u\n",
                b[0], (unsigned)onCandidate, (unsigned)offCandidate,
                (unsigned)lightOrTransition, (unsigned)pqIgnitionState);
            last531Byte = b[0];
        }
        if (onCandidate) {
            pqOnVotes = min((int)pqOnVotes+1, 5);
            pqOffVotes = 0;
            pqOffCandidateSinceMs = 0;
            pqLightOnlySinceMs = 0;
            pqCrankHoldUntilMs = 0;
            if (pqOnVotes >= PQ_IGNITION_ON_CONFIRM_FRAMES) applyPqIgnition(true);
        } else if (offCandidate) {
            pqOnVotes = 0;
            pqLightOnlySinceMs = 0;
            pqOffVotes = min((int)pqOffVotes+1, 5);
            if (!pqOffCandidateSinceMs) pqOffCandidateSinceMs = now;
            const bool crankGuard = pqCrankHoldUntilMs &&
                ((int32_t)(now - pqCrankHoldUntilMs) < 0);
            if (pqOffVotes >= 3 && now - pqOffCandidateSinceMs >= PQ_OFF_CONFIRM_MS && !crankGuard)
                applyPqIgnition(false);
        } else {
            // C1 lighting-only MUST NOT generate ignition votes. While already
            // running, treat bit7 as a terminal transition and keep the 5F
            // awake through short crank-related or switch-related interruptions.
            pqOnVotes = 0;
            pqOffVotes = 0;
            pqOffCandidateSinceMs = 0;
            // If a prior 0x531 timeout cleared pqIgnitionKnown, a sustained C1
            // must still terminate the last accepted ON state.
            if (lightOrTransition && pqIgnitionState) {
                if (!pqLightOnlySinceMs) pqLightOnlySinceMs = now;
                if (now - pqLightOnlySinceMs >= PQ_LIGHT_ONLY_OFF_CONFIRM_MS) {
                    Serial.printf("[PQ FAILSAFE] 0x531 held 0x%02X for %lu ms; ignition OFF\n",
                                  (unsigned)b[0], (unsigned long)(now-pqLightOnlySinceMs));
                    applyPqIgnition(false);
                }
            } else pqLightOnlySinceMs = 0;
        }
        return;
    }
    if (id == 0x470 && f.can_dlc >= 3) {
        pqLast470 = now;
        // This message remains present (sometimes 0x40/0x43) even while
        // ignition is OFF. Use only for dimming, never as terminal status.
        if (pqDimLogEnabled) {
            bool changed = !pqLast470Valid;
            for (uint8_t i = 0; i < 8 && i < f.can_dlc; i++)
                if (!pqLast470Valid || pqLast470Bytes[i] != b[i]) changed = true;
            if (changed) {
                Serial.printf("[PQ DIM RAW] t=%lu id=470 dlc=%u data=", (unsigned long)now, f.can_dlc);
                for (uint8_t i = 0; i < f.can_dlc && i < 8; ++i)
                    Serial.printf("%02X%s", b[i], (i + 1 < f.can_dlc) ? " " : "");
                Serial.println();
                memcpy(pqLast470Bytes, b, min((int)f.can_dlc,8));
                pqLast470Valid = true;
            }
        }
        // Illumination from measured byte2; raw value, not percentages.
        if (b[2] != pqLightRaw) {
            pqLightRaw = b[2];
            // Diagnostic only: correlate lighting with real terminal signal.
            // Do NOT infer terminal 15 from 0x470 and do NOT create a gateway wake here.
            if (!pqIgnitionState || !pqIgnitionKnown) {
                ++pqLightWakeEvents;
                Serial.printf("[PQ WAKE DIAG] light changed while ignition %s: 470[2]=%02X last531=%02X age531=%lu gateway=%u count=%lu\n",
                    pqIgnitionKnown ? "OFF" : "UNKNOWN", (unsigned)pqLightRaw, (unsigned)pqLast531Raw,
                    (unsigned long)(pqLast531 ? now-pqLast531 : 0), (unsigned)simulateGatewayEnabled,
                    (unsigned long)pqLightWakeEvents);
            }
            // Do not let late 0x470 lighting frames reactivate 58xs/58xt
            // during the shutdown grace window.
            if (!mibShutdownPending && simulateGatewayEnabled && pqIgnitionKnown && pqIgnitionState) applyPqLighting();
            Serial.printf("[PQ] ILLUM raw=0x%02X night=%d display=%u buttons=%u\n",
                          pqLightRaw, lighting.nightDesign,
                          lighting.dimming58xd, lighting.dimming58xs);
        }
        return;
    }
    if (id == 0x5C1 && f.can_dlc >= 4) {
        pqLastMfsw = now;
        const uint8_t button = b[0];
        const bool pressed = b[2] == 1 && button != 0;
        if (!pressed) { pqLastButton = 0; return; }
        if (button == pqLastButton) return; // suppress 100ms hold repeats
        pqLastButton = button;
        uint8_t mapped = 0;
        switch (button) {
          case 0x06: mapped = MFSW_VOLUME_UP; break;
          case 0x07: mapped = MFSW_VOLUME_DOWN; break;
          case 0x02: mapped = MFSW_NEXT; break;
          case 0x03: mapped = MFSW_PREVIOUS; break;
          case 0x2A: mapped = MFSW_VOICE; break;
        }
        if (mapped && simulateGatewayEnabled) startMfswEvent(mapped);
        if (mapped) Serial.printf("[PQ] MFSW 0x%02X -> MQB 0x%02X\n", button, mapped);
        return;
    }
    if (id == 0x65D && f.can_dlc == 8) {
        pqLastClock = now;
        uint64_t v=0;
        for (int i=0;i<8;++i) v |= (uint64_t)b[i] << (i*8);
        const uint8_t hour=(v>>44)&0x1F, minute=(v>>49)&0x3F, sec=(v>>55)&0x3F;
        const bool stale=(v>>63)&1;
        if (hour<24 && minute<60 && sec<60 && !stale) {
            const bool changed = (clockState.hour != hour || clockState.minute != minute);
            clockState.hour=hour; clockState.minute=minute; clockState.second=sec;
            clockState.lastTick=now;
            clockState.running=true;
            if (changed) Serial.printf("[PQ] CLOCK %02u:%02u:%02u\n", hour,minute,sec);
        }
        return;
    }
}

void pollPqCan()
{
    if (!pqReady) return;
    for (int i=0; i<32; ++i) {
        struct can_frame frame = {};
        if (pqCan.readMessage(&frame) != MCP2515::ERROR_OK) break;
        logPqReceive(frame);
        onPqFrame(frame);
    }
    if (pqLast531 && (millis()-pqLast531)>1500UL) {
        if (pqIgnitionKnown) {
            pqIgnitionKnown = false;
            pqOnVotes=pqOffVotes=0;
            pqOffCandidateSinceMs=0;
            pqLightOnlySinceMs=0;
            Serial.println(F("[PQ] WARNING: 0x531 timeout; waiting for recovery, last state retained"));
        }
        // 0x531 is not guaranteed to repeat continuously on this PQ installation.
        // Do not force Terminal 15 OFF merely because its last event is old.
        // The previous 10-second timeout incorrectly shut down the MIB mid-session.
        // Genuine 0x531 OFF (0x00) and sustained lighting-only (0xC1) remain handled above.
    }
    if (pqLastMfsw && (millis()-pqLastMfsw)>300) pqLastButton=0;
}

// ============================================================
// NETWORK
// ============================================================

void initNetwork()
{
    WiFi.mode(WIFI_MODE_NULL);
    delay(100);

    bool connected = false;

    if (strlen(WIFI_SSID) > 0)
    {
        Serial.print(F("Connecting WiFi: "));
        Serial.println(WIFI_SSID);

        WiFi.mode(WIFI_STA);
        WiFi.setHostname(OTA_HOSTNAME);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

        unsigned long start = millis();

        while (WiFi.status() != WL_CONNECTED && (millis() - start) < 12000UL)
        {
            delay(250);
            Serial.print('.');
        }

        Serial.println();

        if (WiFi.status() == WL_CONNECTED)
        {
            connected = true;
            networkMode = "STA";
            networkIp = WiFi.localIP();

            Serial.print(F("WiFi connected: "));
            Serial.println(networkIp);
        }
    }

    if (!connected)
    {
        Serial.println(F("Starting fallback access point..."));

        WiFi.mode(WIFI_AP);
        WiFi.softAP(AP_SSID, AP_PASSWORD);

        networkMode = "AP";
        networkIp = WiFi.softAPIP();

        Serial.print(F("AP SSID: "));
        Serial.println(AP_SSID);
        Serial.print(F("AP IP  : "));
        Serial.println(networkIp);
    }
}


// ============================================================
// WEB UI
// ============================================================

static const char WEB_PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MQB CAN Emulator</title>
<style>
body{font-family:system-ui,Arial,sans-serif;margin:0;background:#111827;color:#e5e7eb}
main{max-width:1050px;margin:auto;padding:18px}
h1{font-size:24px;margin:0 0 6px}
small{color:#9ca3af}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:12px;margin-top:16px}
.card{background:#1f2937;border:1px solid #374151;border-radius:12px;padding:14px}
.row{display:flex;justify-content:space-between;gap:10px;margin:7px 0}
button{border:0;border-radius:8px;padding:9px 12px;margin:4px;background:#374151;color:#fff;cursor:pointer}
button:hover{background:#4b5563}
input{background:#111827;color:#fff;border:1px solid #4b5563;border-radius:7px;padding:8px}
pre{white-space:pre-wrap;word-break:break-word;background:#0b1220;padding:10px;border-radius:8px}
a{color:#93c5fd}
</style>
</head>
<body>
<main>
<h1>MQB CAN Emulator</h1>
<small>ESP32-S3 · internal TWAI · Infotainment CAN</small>

<div class="grid">
<div class="card">
<h3>Vehicle</h3>
<div class="row"><span>Terminal 15</span><b id="t15">-</b></div>
<div class="row"><span>Engine</span><b id="eng">-</b></div>
<div class="row"><span>RPM</span><b id="rpm">-</b></div>
<div class="row"><span>Speed</span><b id="speed">-</b></div>
<div class="row"><span>Reverse</span><b id="rev">-</b></div>
<div class="row"><span>Handbrake</span><b id="hb">-</b></div>
<button onclick="cmd('on')">Ignition ON</button>
<button onclick="cmd('off')">Ignition OFF</button>
<button onclick="cmd('engine on')">Engine ON</button>
<button onclick="cmd('engine off')">Engine OFF</button>
</div>

<div class="card">
<h3>CAN</h3>
<div class="row"><span>Ready</span><b id="canready">-</b></div>
<div class="row"><span>RX</span><b id="rx">-</b></div>
<div class="row"><span>TX</span><b id="tx">-</b></div>
<div class="row"><span>TX errors</span><b id="txe">-</b></div>
<button onclick="cmd('simulategateway on')">Simulate Gateway ON</button>
<button onclick="cmd('simulategateway off')">Simulate Gateway OFF</button>
</div>

<div class="card">
<h3>MFSW</h3>
<button onclick="cmd('mfsw volup')">Volume +</button>
<button onclick="cmd('mfsw voldown')">Volume -</button>
<button onclick="cmd('mfsw previous')">Previous</button>
<button onclick="cmd('mfsw next')">Next</button>
<button onclick="cmd('mfsw phone')">Phone</button>
<button onclick="cmd('mfsw voice')">Voice</button>
<button onclick="cmd('mfsw left')">Left</button>
<button onclick="cmd('mfsw right')">Right</button>
<button onclick="cmd('mfsw up')">Up</button>
<button onclick="cmd('mfsw down')">Down</button>
<button onclick="cmd('mfsw ok')">OK</button>
</div>

<div class="card">
<h3>Bench functions</h3>
<button onclick="cmd('lights on')">Lights ON</button>
<button onclick="cmd('lights off')">Lights OFF</button>
<button onclick="cmd('reverse on')">Reverse ON</button>
<button onclick="cmd('reverse off')">Reverse OFF</button>
<button onclick="cmd('handbrake on')">Handbrake ON</button>
<button onclick="cmd('handbrake off')">Handbrake OFF</button>
<button onclick="cmd('bcprov on')">BC_MFA 0x27 ON</button>
<button onclick="cmd('bcprov off')">BC_MFA 0x27 OFF</button>
<button onclick="cmd('bap0f on')">BC_MFA 0x0F ON</button>
<button onclick="cmd('bap0f off')">BC_MFA 0x0F OFF</button>
</div>

<div class="card">
<h3>Trip data lab</h3>
<div class="row"><span>Provider</span><b>BC_MFA 0x27</b></div>
<div class="row"><span>Trip mapping</span><b>Not confirmed yet</b></div>
<input id="tripkm" type="number" step="0.01" value="123.40" style="width:45%">
<button onclick="sendTrip()">Send km</button>
<button onclick="cmd('bctrip on')">Periodic ON</button>
<button onclick="cmd('bctrip off')">Periodic OFF</button>
<p><small>Trip-data TX is intentionally disabled until the 0x27 function mapping is confirmed.</small></p>
</div>

<div class="card">
<h3>VCDS identity</h3>
<div class="row"><span>DID</span><b>F197</b></div>
<div class="row"><span>Component</span><b>MQB-PQ-BRIDGE</b></div>
<button onclick="cmd('diagspoof on')">Spoof ON</button>
<button onclick="cmd('diagspoof off')">Spoof OFF</button>
<p><small>Single-CAN bench test only. Do not enable while the real MIB is also replying on the same bus.</small></p>
</div>

<div class="card">
<h3>Raw command</h3>
<input id="raw" style="width:70%" placeholder="e.g. rpm 1200">
<button onclick="sendRaw()">Send</button>
<pre id="result">Ready</pre>
</div>

<div class="card">
<h3>Firmware</h3>
<div class="row"><span>Network</span><b id="net">-</b></div>
<div class="row"><span>IP</span><b id="ip">-</b></div>
<p><a href="/update">Open firmware update page</a></p>
<p><small>ArduinoOTA is also active.</small></p>
</div>
</div>
</main>

<script>
async function cmd(c){
  const r=await fetch('/api/command?cmd='+encodeURIComponent(c));
  result.textContent=await r.text();
  setTimeout(refresh,120);
}
function sendRaw(){cmd(document.getElementById('raw').value)}
function sendTrip(){cmd('bctrip '+document.getElementById('tripkm').value)}
async function refresh(){
  try{
    const s=await (await fetch('/api/state')).json();
    const yn=v=>v?'ON':'OFF';
    t15.textContent=yn(s.terminal15);
    eng.textContent=yn(s.engineRunning);
    rpm.textContent=s.rpm;
    speed.textContent=s.speedKph.toFixed(1)+' km/h';
    rev.textContent=yn(s.reverse);
    hb.textContent=yn(s.handbrake);
    canready.textContent=yn(s.canReady);
    rx.textContent=s.canRx;
    tx.textContent=s.canTx;
    txe.textContent=s.canTxErrors;
    net.textContent=s.networkMode;
    ip.textContent=s.ip;
  }catch(e){}
}
setInterval(refresh,1000); refresh();
</script>
</body>
</html>
)HTML";

String makeStateJson()
{
    String json;
    json.reserve(420);

    json += '{';

    json += F("\"terminal15\":");
    json += vehicle.terminal15 ? F("true") : F("false");

    json += F(",\"engineRunning\":");
    json += vehicle.engineRunning ? F("true") : F("false");

    json += F(",\"rpm\":");
    json += vehicle.engineRpm;

    json += F(",\"speedKph\":");
    json += String(benchData.speedKph, 1);

    json += F(",\"reverse\":");
    json += benchData.reverse ? F("true") : F("false");

    json += F(",\"handbrake\":");
    json += benchData.parkingBrake ? F("true") : F("false");

    json += F(",\"bap0fEnabled\":");
    json += bcMfa0fEnabled ? F("true") : F("false");

    json += F(",\"canReady\":");
    json += canReady ? F("true") : F("false");

    json += F(",\"canRx\":");
    json += canRxCount;

    json += F(",\"canTx\":");
    json += canTxCount;

    json += F(",\"canTxErrors\":");
    json += canTxErrorCount;

    json += F(",\"networkMode\":\"");
    json += networkMode;
    json += '"';

    json += F(",\"ip\":\"");
    json += networkIp.toString();
    json += '"';

    json += '}';
    return json;
}

void initWebUi()
{
    if (WiFi.getMode() == WIFI_MODE_NULL)
    {
        return;
    }

    webServer.on("/", HTTP_GET, []()
    {
        webServer.send_P(200, "text/html", WEB_PAGE);
    });

    webServer.on("/api/state", HTTP_GET, []()
    {
        webServer.send(200, "application/json", makeStateJson());
    });

    webServer.on("/api/command", HTTP_GET, []()
    {
        if (!webServer.hasArg("cmd"))
        {
            webServer.send(400, "text/plain", "Missing cmd");
            return;
        }

        String command = webServer.arg("cmd");
        command.trim();

        if (command.length() == 0)
        {
            webServer.send(400, "text/plain", "Empty command");
            return;
        }

        processCommand(command);

        webServer.send(
            200,
            "text/plain",
            String("Command accepted: ") + command
        );
    });

    webServer.on("/update", HTTP_GET, []()
    {
        static const char UPDATE_PAGE[] PROGMEM = R"UPD(
<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Firmware Update</title></head>
<body style="font-family:system-ui;max-width:700px;margin:40px auto;padding:0 15px">
<h2>MQB Emulator firmware update</h2>
<p>Select a compiled ESP32-S3 firmware <code>.bin</code>.</p>
<form method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="update" accept=".bin" required>
<input type="submit" value="Upload firmware">
</form>
<p><a href="/">Back</a></p>
</body></html>
)UPD";

        webServer.send_P(200, "text/html", UPDATE_PAGE);
    });

    webServer.on(
        "/update",
        HTTP_POST,
        []()
        {
            bool ok = !Update.hasError();

            webServer.send(
                ok ? 200 : 500,
                "text/plain",
                ok ? "Update complete. Rebooting..." : "Update failed."
            );

            if (ok)
            {
                delay(500);
                ESP.restart();
            }
        },
        []()
        {
            HTTPUpload &upload = webServer.upload();

            if (upload.status == UPLOAD_FILE_START)
            {
                Serial.printf("Web OTA start: %s\n", upload.filename.c_str());

                if (!Update.begin(UPDATE_SIZE_UNKNOWN))
                {
                    Update.printError(Serial);
                }
            }
            else if (upload.status == UPLOAD_FILE_WRITE)
            {
                if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
                {
                    Update.printError(Serial);
                }
            }
            else if (upload.status == UPLOAD_FILE_END)
            {
                if (Update.end(true))
                {
                    Serial.printf("Web OTA complete: %u bytes\n", upload.totalSize);
                }
                else
                {
                    Update.printError(Serial);
                }
            }
        }
    );

    webServer.onNotFound([]()
    {
        webServer.send(404, "text/plain", "Not found");
    });

    webServer.begin();
    webReady = true;

    Serial.println(F("Web UI started"));
}


// ============================================================
// ARDUINO OTA
// ============================================================

void initOta()
{
    if (WiFi.getMode() == WIFI_MODE_NULL)
    {
        return;
    }

    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);

    ArduinoOTA.onStart([]()
    {
        Serial.println(F("ArduinoOTA start"));
    });

    ArduinoOTA.onEnd([]()
    {
        Serial.println(F("ArduinoOTA complete"));
    });

    ArduinoOTA.onError([](ota_error_t error)
    {
        Serial.print(F("ArduinoOTA error: "));
        Serial.println((unsigned int)error);
    });

    ArduinoOTA.begin();
    otaReady = true;

    Serial.println(F("ArduinoOTA started"));
}


// ============================================================
// GATEWAY SIMULATION MASTER SWITCH
// ============================================================

bool isGatewaySimulationMessage(const CanMessage &message)
{
    if (message.extended && message.id == 0x1B000010UL)
    {
        return true;
    }

    if (!message.extended)
    {
        switch (message.id)
        {
            case 0x3DA:
            case 0x3DB:
            case 0x3DC:
            case 0x3EA:
            case 0x585:
            case 0x663:
                return true;
        }
    }

    return false;
}

void sendGatewayShutdownBurst()
{
    // Tell the MIB explicitly that the vehicle terminals and illumination
    // disappeared before the emulator becomes completely silent.
    //
    // Send a few copies so the state survives normal CAN timing/jitter.
    for (byte repeat = 0; repeat < 3; repeat++)
    {
        byte terminalOff[4] =
        {
            klemmenChecksum[klemmenCounter],
            (byte)(klemmenCounter & 0x0F),
            0x00,   // Terminal S/15/X/50 all OFF
            0x00
        };

        klemmenCounter = (klemmenCounter + 1) & 0x0F;

        // Engine / Terminal 75 state to zero as an additional clean shutdown.
        const byte motor14Off[8] =
        {
            0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00
        };

        sendRawCan(0x3C0, false, 4, terminalOff);
        // Do not force dimming to zero at key-off: display must remain at
        // its prior brightness until the MIB handles terminal shutdown.
        sendRawCan(0x3BE, false, 8, motor14Off);

        delay(20);
    }
}

void applyPqLighting()
{
    if (mibShutdownPending) return; // keep key illumination at zero during NM grace
    // Daytime display must remain bright even when vehicle exterior lights are OFF.
    // 58xs/58xt control button illumination independently from display brightness.
    const bool night = (pqIgnitionKnown && pqIgnitionState && simulateGatewayEnabled && !mibShutdownPending && pqLightRaw != 0);
    lighting.lightsEnabled = true; // Dimmung_01 must be populated in BOTH modes.
    lighting.nightDesign = night;
    uint8_t display = night ? nightDisplayRaw : dayDisplayRaw;
    uint8_t buttons = night ? nightButtonPct : dayButtonPct;
    if (night && pqWheelDimmingEnabled) {
        const int clamped = constrain((int)pqLightRaw, (int)PQ_DIM_WHEEL_MIN, (int)PQ_DIM_WHEEL_MAX);
        const int steps = clamped - PQ_DIM_WHEEL_MIN;
        display = (uint8_t)(pqWheelDisplayMin + (steps * ((int)pqWheelDisplayMax - pqWheelDisplayMin) + 37) / 74);
        buttons = (uint8_t)(pqWheelButtonMin + (steps * ((int)pqWheelButtonMax - pqWheelButtonMin) + 37) / 74);
    }
    lighting.dimming58xd = display;
    lighting.dimming58xs = night ? buttons : 0;
    lighting.dimming58xt = night ? buttons : 0;
}

// Nonblocking completion: a short grace period lets terminal-off and
// illumination-off frames reach the MIB before gateway NM goes silent.
void updateMibShutdown()
{
    if (!mibShutdownPending) return;
    // Reassert button-off during the short shutdown grace; one failed CAN
    // transmission must not leave the MIB button illumination active.
    const uint32_t now = millis();
    if (mibShutdownLightRetries < 4 &&
        (uint32_t)(now - mibShutdownLightLastTxMs) >= MIB_SHUTDOWN_LIGHT_RETRY_MS) {
        uint8_t dimmingOff[8] = {};
        dimmingOff[0] = lighting.dimming58xd;
        dimmingOff[3] = lighting.photoSensor & 0xFF;
        dimmingOff[4] = (lighting.photoSensor >> 8) & 0xFF;
        if (!sendRawCan(0x5F0, false, 8, dimmingOff)) ++mibShutdownLightTxErrors;
        mibShutdownLightLastTxMs = now;
        ++mibShutdownLightRetries;
    }
    if ((uint32_t)(now - mibShutdownStartedMs) < MIB_SHUTDOWN_GRACE_MS) return;
    mibShutdownPending = false;
    setIgnitionOff(); // All terminals were already set OFF on key-off
    // Keep display brightness unchanged on the final OFF transmission.
    // Only button illumination (58xs/58xt) must be zero. Sending an all-zero
    // 0x5F0 caused the MIB2 panel to dim on ignition OFF in v0.5.9.13.
    lighting.dimming58xs = 0;
    lighting.dimming58xt = 0;
    lighting.nightDesign = false;
    uint8_t finalDimming[8] = {};
    finalDimming[0] = lighting.dimming58xd;  // Preserve last day/night brightness
    finalDimming[3] = lighting.photoSensor & 0xFF;
    finalDimming[4] = (lighting.photoSensor >> 8) & 0xFF;
    const bool finalDimmingOk = sendRawCan(0x5F0, false, 8, finalDimming);
    Serial.printf("[MQB] Final 0x5F0 display-preserved 58xd=%u 58xs=0 58xt=0 TX=%s\n",
                  (unsigned)lighting.dimming58xd, finalDimmingOk ? "OK" : "FAILED");
    // Send the final OFF frames before ending the traffic scheduler.
    sendGatewayShutdownBurst();
    simulateGatewayEnabled = false;
    pqRadioBootActive = false;
    pqRadioLastConfigMs = 0;
    bcProviderEnabled = false;
    bcMfa0fEnabled = false;
    bcStartupSequencePending = false;
    mfsw.active = false;
    mfsw.releasePending = false;
    Serial.println(F("[MQB] Shutdown complete: NM and periodic TX stopped"));
}

void setGatewaySimulation(bool enabled)
{
    if (enabled)
    {
        if (mibShutdownPending) {
            mibShutdownPending = false;
            Serial.println(F("[MQB] Graceful shutdown cancelled: ignition returned"));
        } else if (simulateGatewayEnabled) {
            Serial.println(F("SIMULATE GATEWAY already ON"));
            return;
        }
        simulateGatewayEnabled = true;
        pqRadioLastConfigMs = 0;
        pqRadioBootActive = false;
        bcProviderEnabled = true;
        bcStartupSequencePending = true;
        bcLastConfigMs = 0;
        bcLastFunctionListMs = 0;
        bcLastHeartbeatMs = 0;
        setIgnitionOn();
        applyPqLighting(); // Prefer CURRENT vehicle light switch over saved stale state.
        unsigned long now = millis();
        for (byte i = 0; i < MESSAGE_COUNT; i++)
            messages[i].lastSend = now + ((unsigned long)i * 3UL);
        lastMotor04 = now + 7UL;
        lastMotor07 = now + 17UL;
        lastMotor20 = now + 27UL;
        lastMotor26 = now + 37UL;
        mfswLastSend = now;
        Serial.println(F("[MQB] Gateway ON; current PQ lighting applied"));
        return;
    }

    if (!simulateGatewayEnabled) {
        Serial.println(F("SIMULATE GATEWAY already OFF"));
        return;
    }
    if (mibShutdownPending) return;

    // Fast shutdown: terminal S and 15 drop together on confirmed PQ ignition OFF.
    // Keep DISPLAY brightness during the shutdown grace period, but switch
    // button illumination 58xs/58xt OFF immediately on Terminal 15 falling.
    // Keep gateway NM briefly for reliable terminal-off delivery.
    vehicle.terminal15 = false;
    vehicle.terminalX = false;
    vehicle.terminal50 = false;
    vehicle.terminal75 = false;
    vehicle.engineRunning = false;
    vehicle.engineRpm = 0;
    vehicle.startStopStatus = 0;
    vehicle.startStopDriverRequest = 0;
    vehicle.terminalS = false;
    mfsw.active = false;
    mfsw.releasePending = false;
    mibShutdownStartedMs = millis();
    mibShutdownLightLastTxMs = mibShutdownStartedMs;
    mibShutdownLightRetries = 0;
    mibShutdownPending = true;

    // Dimmung_01 0x5F0: DI_KL_58xs and DI_KL_58xt control the
    // illuminated keys. They must not remain ON during the NM grace window.
    // Preserve 58xd (display brightness) until MIB shutdown is complete.
    lighting.dimming58xs = 0;
    lighting.dimming58xt = 0;
    lighting.nightDesign = false;
    byte dimmingOff[8] = {};
    dimmingOff[0] = lighting.dimming58xd;
    dimmingOff[3] = lighting.photoSensor & 0xFF;
    dimmingOff[4] = (lighting.photoSensor >> 8) & 0xFF;
    const bool dimmingOffSent = sendRawCan(0x5F0, false, 8, dimmingOff);
    if (!dimmingOffSent) ++mibShutdownLightTxErrors;
    // Do not wait for the scheduler's next 100 ms Klemmen_Status_01 frame.
    // A CAN failure is still retried by the normal scheduler during grace.
    const uint8_t terminalOff[4] = {
        klemmenChecksum[klemmenCounter],
        (uint8_t)(klemmenCounter & 0x0F), 0x00, 0x00
    };
    klemmenCounter = (klemmenCounter + 1) & 0x0F;
    const bool terminalOffSent = sendRawCan(0x3C0, false, 4, terminalOff);
    Serial.printf("[MQB] Fast shutdown: terminal S/15 OFF 3C0=%s, buttons 5F0=%s, grace=%lu ms\n",
                  terminalOffSent ? "OK" : "FAILED", dimmingOffSent ? "OK" : "FAILED",
                  (unsigned long)MIB_SHUTDOWN_GRACE_MS);
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.setTxBufferSize(8192);
    Serial.begin(MIBRIDGE_SERIAL_BAUD);
    delay(80);

    Serial.println();
    Serial.println(F("======================================"));
    Serial.println(F("VAGbit MIBridge v0.5.9.38 MFA Boot Recovery"));
    Serial.println(F("ESP32-S3 / internal TWAI"));
    Serial.println(F("======================================"));
    Serial.println();

    initCan();
    initPqCan();
    Serial.println(F("[AUTO DIAG] Compact mode. Detailed logs enabled with autodiag on."));
    Serial.printf("[BOOT HEALTH] reset=%d freeHeap=%lu minHeap=%lu\n", (int)esp_reset_reason(),
                 (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap());
#if !MIBRIDGE_DEV_COM_ONLY
    initNetwork();
    initWebUi();
    initOta();
#else
    WiFi.mode(WIFI_OFF);
    Serial.println(F("[DEV] USB COM only; WiFi/WebUI/OTA disabled"));
#endif

    // Default bench behavior: emulate the gateway/vehicle-network presence
    // immediately after boot. This is intentionally ON by default.
    //
    // IMPORTANT: use this only with the physical MQB gateway disconnected.
    // Force a real OFF->ON transition so all startup timers/state are initialized.
    simulateGatewayEnabled = false;
    // In bridge mode, wait for live PQ ignition instead of waking the MIB on power up.
    // Boot with MQB silent, then map PQ ignition ON to existing gateway startup.
    if (!pqAutoIgnition) setGatewaySimulation(true);

    unsigned long now = millis();

    // Stagger startup traffic.
    for (byte i = 0; i < MESSAGE_COUNT; i++)
    {
        messages[i].lastSend = now + ((unsigned long)i * 3UL);
    }

    lastMotor04 = now + 7UL;
    lastMotor07 = now + 17UL;
    lastMotor20 = now + 27UL;
    lastMotor26 = now + 37UL;

    clockState.lastTick = now;
    mfswLastSend = now;

    printState();
    printHelp();
    Serial.println(F("[MFA 0.5.9.17] pqstate ON; Audio live ON; Navi props ON; pqaudio test manual"));

    Serial.println();

    if (webReady)
    {
        Serial.print(F("Web UI: http://"));
        Serial.print(networkIp);
        Serial.println(F("/"));
    }
}

// v0.5.8.1: live PQ BAP state messages from the original Discover Media.
// Unlike FunctionList startup replays these run periodically while the radio is active.
// Experimental; disable with `pqstate off`. Never use with the original radio attached.
struct PqOemStateFrame { uint16_t id; uint8_t dlc; uint8_t d[8]; };
static const PqOemStateFrame pqOemStateFrames[] = {
  {0x66F,4,{0x3A,0xD0,0x00,0x03}},
  {0x66F,4,{0x3A,0xD1,0x01,0x00}},
  {0x66F,8,{0x3A,0xD3,0xFF,0x00,0x00,0x00,0x00,0x00}},
  {0x66F,3,{0x3A,0xD5,0x01}},
  {0x66F,6,{0x3A,0xD6,0x01,0x00,0x00,0x00}},
  {0x66F,3,{0x3A,0xD7,0x01}},
  {0x66C,3,{0x3C,0x4E,0x1E}},
  {0x66C,3,{0x3C,0x4F,0x00}},
  {0x66C,6,{0x3C,0x50,0xFF,0x00,0x00,0x00}},
  {0x66C,4,{0x3C,0x52,0x06,0x00}},
  {0x66C,3,{0x3C,0x53,0x00}},
  {0x66C,3,{0x3C,0x54,0x00}},
  {0x66C,3,{0x3C,0x58,0x0A}},
  {0x66C,3,{0x3C,0x5C,0x00}},
  {0x66C,3,{0x3C,0x5D,0x03}},
  {0x67D,3,{0x3C,0x8F,0x00}},
  {0x67D,5,{0x3C,0x90,0x0A,0xD6,0x00}},
  {0x67D,3,{0x3C,0x91,0x00}}
};
bool pqOemStateReplayEnabled = true; // recovered working MFA baseline: pqtext off + pqstate on
uint32_t pqOemStateNextMs=0, pqOemStateSent=0, pqOemStateErrors=0;
uint8_t pqOemStateIndex=0;
void updatePqOemStateReplay() {
  if (!pqOemStateReplayEnabled || !pqReady || !pqTxEnabled || !pqMediaEnabled ||
      !pqRadioReplayEnabled || !simulateGatewayEnabled) return;
  // Do not interleave segmented BAP transfers with the periodic state frames.
  if (pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
      pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
  const uint32_t now=millis();
  if ((int32_t)(now-pqOemStateNextMs)<0) return;
  const PqOemStateFrame &f=pqOemStateFrames[pqOemStateIndex];
  if ((pqPhoneSessionEnabled || pqPhoneOemKeepaliveEnabled) && f.id == 0x66F) {
    // The persistent Phone provider owns 0x66F. Prevent contradictory D3 status.
    pqOemStateIndex=(pqOemStateIndex+1)%(sizeof(pqOemStateFrames)/sizeof(pqOemStateFrames[0]));
    pqOemStateNextMs=now+550;
    return;
  }
  if (sendPqFrame(f.id,f.dlc,f.d)) {
    ++pqOemStateSent;
    if (autoDiagEnabled && (pqOemStateSent<=5 || pqOemStateSent%60==0))
      Serial.printf("[PQ STATE TX] id=%03X function=%02X sent=%lu\n",f.id,f.d[1],(unsigned long)pqOemStateSent);
    pqOemStateIndex=(pqOemStateIndex+1)%(sizeof(pqOemStateFrames)/sizeof(pqOemStateFrames[0]));
    pqOemStateNextMs=now+550;
  } else { ++pqOemStateErrors; pqOemStateNextMs=now+250; }
}

void updatePqTextTest() {
    if(!pqTextTestPending || !pqTextTestEnabled || !pqReady || !pqTxEnabled || !pqMediaEnabled || !simulateGatewayEnabled) return;
    const uint32_t now=millis();
    if((int32_t)(now-pqTextTestDueMs)<0 || pqRadioBootActive || pqMediaPending ||
       pqBapReplyCount || pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
    static const byte test[]="VAGbit TEST";
    static const byte artist[]="MIBridge";
    static const byte album[]="AUDIO";
    const uint32_t before=pqMediaRejectCount;
    sendPqMediaText(test,sizeof(test)-1,artist,sizeof(artist)-1,album,sizeof(album)-1);
    if(pqMediaPending && before==pqMediaRejectCount) {
        pqTextTestPending=false;
        ++pqTextTestAttempts;
        Serial.printf("[PQ AUDIO KISIM] 0x66C Status fct=0x15 queued attempt=%lu (text payload experimental)\n",(unsigned long)pqTextTestAttempts);
    } else pqTextTestDueMs=now+1000;
}

// Audio progressive display: title first (350 ms), later upgrade when MQB
// full metadata arrives. Refresh currently displayed fields every 1800 ms
// even if the song does not change. This is PQ retransmission, not an MQB poll.
static constexpr uint32_t PQ_AUDIO_REFRESH_PERIOD_MS = 1800UL;
static uint32_t pqAudioPeriodicRefreshCount = 0;
// Called before the PQ Audio sender; give structured metadata 350ms to arrive.
// Later valid title/artist/album updates always supersede the title-only fallback.
void updatePqAudioTitleCandidate() {
    if (!pqAudioTitleCandidate[0] || !pqAudioCandidateDueMs ||
        (int32_t)(millis()-pqAudioCandidateDueMs)<0) return;
    pqAudioCandidateDueMs=0;
    if (!strcmp(pqAudioTitleCandidate,pqAudioLiveStation)) {
        pqAudioTitleCandidate[0]='\0'; return;
    }
    strncpy(pqAudioLiveStation,pqAudioTitleCandidate,sizeof(pqAudioLiveStation)-1);
    pqAudioLiveStation[sizeof(pqAudioLiveStation)-1]='\0';
    // Discard artist/album from the PREVIOUS track rather than mislabel this one.
    pqAudioArtist[0]='\0';
    pqAudioAlbum[0]='\0';
    pqAudioLoadingQueued=false;
    pqAudioHasValidTitle=true; // A standalone title is not a full triplet.
    pqAudioHasMetadata=false;
    pqAudioLivePending=true;
    pqAudioLiveDueMs=millis();
    pqAudioTitleCandidate[0]='\0';
    ++pqAudioCandidateApplied;
    Serial.printf("[PQ AUDIO FALLBACK] title='%s' source=0x55 only; artist/album unavailable; update pending\n",pqAudioLiveStation);
}

void updatePqAudioLive() {
    if(!pqAudioLiveEnabled || !pqAudioLiveStation[0] ||
       !pqReady || !pqTxEnabled || !pqMediaEnabled || !simulateGatewayEnabled) return;
    const uint32_t now=millis();
    // Periodic retransmission must not mutate artist/album or trigger boot
    // placeholder repeats. If a new title is waiting, let it mature first.
    const bool refreshDue = !pqAudioLivePending && pqAudioHasValidTitle &&
        !pqAudioTitleCandidate[0] && strcmp(pqAudioLiveStation,"LOADING MEDIA")!=0 &&
        pqAudioLiveLastTxMs && (now-pqAudioLiveLastTxMs >= PQ_AUDIO_REFRESH_PERIOD_MS);
    if (!pqAudioLivePending && !refreshDue) return;
    // A pending loading placeholder must never overwrite already decoded metadata.
    if (pqAudioHasValidTitle && pqAudioLoadingQueued) {
        pqAudioLoadingQueued=false;
        pqAudioLivePending=true;
        pqAudioLiveDueMs=now;
    }
    // Ignore old loading content if actual metadata is already available.
    if (pqAudioHasValidTitle && !strcmp(pqAudioLiveStation,"LOADING MEDIA")) {
        pqAudioLivePending=false;
        return;
    }
    if((int32_t)(now-pqAudioLiveDueMs)<0 || (pqAudioLiveLastTxMs && now-pqAudioLiveLastTxMs<160UL) ||
       pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
       pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
    if (!refreshDue && !strcmp(pqAudioLiveStation,pqAudioLiveLastSent) &&
        !strcmp(pqAudioArtist,pqAudioLastArtist) &&
        !strcmp(pqAudioAlbum,pqAudioLastAlbum)) {pqAudioLivePending=false;return;}
    // Keep the exact three-string format proven by the v0.5.8.4 manual test.
    // Original test maps title, artist, album to three displayed lines.
    // Target physical MFA lines from the real cluster photo:
    //     ARTIST / ALBUM / TRACK TITLE.
    // The existing sendPqMediaText() internally serializes its second argument
    // first, then its first, then its third. Do NOT change that proven encoder.
    // Preserve the existing two-line loading screen independently.
    const bool isLoading = !pqAudioHasValidTitle &&
                           !strcmp(pqAudioLiveStation,"LOADING MEDIA");
    // Keep the known three-field wire grammar even for delayed title-only fallback.
    // Never mistake these fallback labels for actual MQB artist/album metadata.
    const char *arg1 = isLoading ? pqAudioArtist : (pqAudioAlbum[0] ? pqAudioAlbum : " ");
    const char *arg2 = isLoading ? pqAudioLiveStation : (pqAudioArtist[0] ? pqAudioArtist : " ");
    const char *arg3 = isLoading ? "" : pqAudioLiveStation;
    const uint32_t rejectedBefore=pqMediaRejectCount;
    sendPqMediaText((const byte*)arg1,(byte)strlen(arg1),
                    (const byte*)arg2,(byte)strlen(arg2),
                    (const byte*)arg3,(byte)strlen(arg3));
    if(pqMediaPending && pqMediaRejectCount==rejectedBefore) {
        strncpy(pqAudioLiveLastSent,pqAudioLiveStation,sizeof(pqAudioLiveLastSent)-1);
        pqAudioLiveLastSent[sizeof(pqAudioLiveLastSent)-1]='\0';
        strncpy(pqAudioLastArtist,pqAudioArtist,sizeof(pqAudioLastArtist)-1);
        pqAudioLastArtist[sizeof(pqAudioLastArtist)-1]='\0';
        strncpy(pqAudioLastAlbum,pqAudioAlbum,sizeof(pqAudioLastAlbum)-1);
        pqAudioLastAlbum[sizeof(pqAudioLastAlbum)-1]='\0';
        pqAudioLivePending=false;
        pqAudioLiveLastTxMs=now;
        ++pqAudioLiveUpdates;
        if (refreshDue) {
            ++pqAudioPeriodicRefreshCount;
            Serial.printf("[PQ AUDIO REFRESH] repeat=%lu title='%s' artist='%s' album='%s'\n",
                (unsigned long)pqAudioPeriodicRefreshCount, pqAudioLiveStation, pqAudioArtist, pqAudioAlbum);
        }
        Serial.printf("[PQ AUDIO LIVE] 66C fct15 queued title='%s' artist='%s' album='%s' count=%lu\n",
             pqAudioLiveStation,pqAudioArtist,pqAudioAlbum,(unsigned long)pqAudioLiveUpdates);
    } else { ++pqAudioLiveFailed; pqAudioLiveDueMs=now+250UL; }
}

// The PQ receiver cannot ask the MQB MIB2 for missing metadata by replaying
// PQ FunctionLists. This recovery retries the PQ *display session* only; it
// also keeps waiting for full structured MQB metadata and never resets the ESP32.
void updatePqAudioRecovery() {
    if (!pqIgnitionKnown || !pqIgnitionState || !simulateGatewayEnabled ||
        !pqReady || !pqTxEnabled || !pqMediaEnabled || !pqRadioReplayEnabled ||
        !pqAudioIgnitionOnMs || pqAudioHasMetadata ||
        pqAudioRecoveryAttempts>=PQ_AUDIO_RECOVERY_MAX) return;
    const uint32_t now=millis();
    if (now-pqAudioIgnitionOnMs < PQ_AUDIO_RECOVERY_FIRST_MS) return;
    if (pqAudioLastRecoveryMs && now-pqAudioLastRecoveryMs < PQ_AUDIO_RECOVERY_INTERVAL_MS) return;
    if (pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
        pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
    pqAudioLastRecoveryMs=now;
    ++pqAudioRecoveryAttempts;
    // Re-advertise verified OEM Audio+Radio function lists without power cycling.
    pqMusicPendingMask |= 0x03;
    if (pqAudioHasValidTitle && pqAudioLiveStation[0]) {
        pqAudioLiveLastSent[0]='\0';
        pqAudioLivePending=true;
        pqAudioLiveDueMs=now+500UL;
    }
    Serial.printf("[PQ AUDIO RECOVERY] attempt=%u/%u full=0 title=%u; queued Audio+Radio lists\n",
        (unsigned)pqAudioRecoveryAttempts,(unsigned)PQ_AUDIO_RECOVERY_MAX,(unsigned)pqAudioHasValidTitle);
}

// VW Navigation_SD v2.80: HeartBeat fct 0x04, OperationState 0x0F,
// CompassInfo 0x10.  Short frames: BAP Status header = 0x4C80|fct;
// this is a diagnostic lab mode, not a verified cluster-specific fix.
void updatePqNaviProperties() {
    if(!pqNaviPropertiesEnabled || !pqReady || !pqTxEnabled || !pqMediaEnabled ||
       !pqRadioReplayEnabled || !simulateGatewayEnabled) return;
    if(pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
       pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
    uint32_t now=millis();
    if((int32_t)(now-pqNaviPropertyNextMs)<0) return;
    uint8_t d[5]={}; uint8_t len=0;
    switch(pqNaviPropertyStep) {
      case 0: d[0]=0x4C;d[1]=0x84;d[2]=0x0A;len=3;break; // HeartBeatTime 1.0 s
      case 1: d[0]=0x4C;d[1]=0x8F;d[2]=0x00;len=3;break; // normal operation
      default: // No verified MQB heading source yet. Never advertise fake North.
          pqNaviPropertyStep=0;
          pqNaviPropertyNextMs=now+350UL;
          return;
    }
    if(sendPqFrame(0x67D,len,d)) {
      ++pqNaviPropertyTx;
      if(pqNaviPropertyTx<=9 || pqNaviPropertyTx%30==0)
          Serial.printf("[PQ NAVI PROP] id=67D fct=%02X sent=%lu\n",d[1]&0x3f,(unsigned long)pqNaviPropertyTx);
      pqNaviPropertyStep=(pqNaviPropertyStep+1)%3;
      pqNaviPropertyNextMs=now+350UL;
    } else {++pqNaviPropertyErrors; pqNaviPropertyNextMs=now+500UL;}
}

// PQ street encoder uses the exact segmented format proven by the manual demo.
void preparePqNaviLiveStreet() {
    pqNaviLiveStreetFrame=0;
    pqNaviLiveStreetFrameCount=0;
    if(!pqMqbCurrentStreet[0]) return;
    uint8_t n=(uint8_t)strlen(pqMqbCurrentStreet);
    if(n>60) n=60;
    uint8_t payload[64]={};
    payload[0]=n;
    memcpy(payload+1,pqMqbCurrentStreet,n);
    uint8_t total=n+1;
    uint8_t *first=pqNaviLiveStreetData[0];
    first[0]=0x80; first[1]=total;first[2]=0x4C;first[3]=0x93;
    uint8_t chunk=total<4?total:4;
    memcpy(first+4,payload,chunk);
    pqNaviLiveStreetLen[0]=4+chunk;
    pqNaviLiveStreetFrameCount=1;
    uint8_t offset=chunk,seq=0;
    while(offset<total && pqNaviLiveStreetFrameCount<16) {
        uint8_t i=pqNaviLiveStreetFrameCount++;
        uint8_t *d=pqNaviLiveStreetData[i];
        d[0]=(uint8_t)(0xC0|seq++);
        chunk=(total-offset)<7?(total-offset):7;
        memcpy(d+1,payload+offset,chunk);
        pqNaviLiveStreetLen[i]=1+chunk;
        offset+=chunk;
    }
}
void updatePqNaviLive() {
    if(!pqNaviLiveEnabled || !pqReady || !pqTxEnabled || !simulateGatewayEnabled ||
       pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
       pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
    uint32_t now=millis();
    if((int32_t)(now-pqNaviLiveNextMs)<0) return;
    // Do not interleave segmented street frames with other NAVI messages.
    if(pqNaviLiveStreetFrameCount && pqNaviLiveStreetFrame<pqNaviLiveStreetFrameCount) {
        uint8_t i=pqNaviLiveStreetFrame;
        if(sendPqFrame(0x67D,pqNaviLiveStreetLen[i],pqNaviLiveStreetData[i])) {
            ++pqNaviLiveStreetFrame;
            pqNaviLiveNextMs=now+25;
            if(pqNaviLiveStreetFrame==pqNaviLiveStreetFrameCount) {
                ++pqNaviLiveStreetSent;
                pqNaviLiveStreetDueMs=now+3000;
                pqNaviLiveStreetFrameCount=0;
                Serial.printf("[PQ NAVI LIVE] street='%s' delivered count=%lu\n",pqMqbCurrentStreet,(unsigned long)pqNaviLiveStreetSent);
            }
        } else { ++pqNaviLiveErrors; pqNaviLiveNextMs=now+100; }
        return;
    }
    // Refresh street every 3s, as well as on a newly decoded street.
    if(pqMqbCurrentStreet[0] && (!pqNaviLiveStreetDueMs || (int32_t)(now-pqNaviLiveStreetDueMs)>=0)) {
        preparePqNaviLiveStreet();
        pqNaviLiveNextMs=now;
        return;
    }
    // Replay MQB function 0x90's *raw* 3-byte payload in PQ CompassInfo 0x10.
    // No scaling assumed: user compares MFA compass to MIB compass.
    if(pqNaviHeadingValid && now-pqNaviHeadingLastRxMs<10000UL) {
        const uint8_t d[5]={0x4C,0x90,pqNaviHeading[0],pqNaviHeading[1],pqNaviHeading[2]};
        if(sendPqFrame(0x67D,5,d)) {
            ++pqNaviLiveHeadingSent;
            if(pqNaviLiveHeadingSent<15 || pqNaviLiveHeadingSent%30==0)
                Serial.printf("[PQ NAVI LIVE] compass MQB90 raw=%02X %02X %02X -> PQ10 count=%lu\n",d[2],d[3],d[4],(unsigned long)pqNaviLiveHeadingSent);
            pqNaviLiveNextMs=now+700;
        } else {++pqNaviLiveErrors;pqNaviLiveNextMs=now+150;}
    } else pqNaviLiveNextMs=now+150;
}

void updatePqNaviRecovery() {
    if(!pqNaviRecoveryPending || !pqNaviRecoveryEnabled || !pqReady || !pqTxEnabled ||
       !pqMediaEnabled || !simulateGatewayEnabled || !pqMusicFunctionReplayEnabled) return;
    if(pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
       pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
    pqMusicPendingMask |= (1U << 2); // Reuse OEM 0x67D 8-frame FunctionList, no invented payload.
    pqNaviRecoveryPending=false;
    ++pqNaviRecoveryCount;
    Serial.printf("[PQ NAVI RECOVERY] queued OEM FunctionList 0x67D count=%lu\n",(unsigned long)pqNaviRecoveryCount);
}

// v0.5.9.22: OEM PQ25 telephone menu bootstrap captured on 2026-10-26.
// 0x66F = BAP_Telefon_04, LSG 0x2B (secondary display). Experimental on isolated
// PQ CAN only: don't transmit alongside an original radio/telephone provider.
// Exactly one segmented transfer at a time; guard against audio BAP interleaving.
bool pqPhoneProbeEnabled=false;
bool pqPhoneTransferActive=false;
uint32_t pqPhoneProbeNextMs=0, pqPhoneProbeSent=0, pqPhoneProbeErrors=0;
uint8_t pqPhoneProbeStep=0;
uint32_t pqPhoneProbeRuns=0;
struct PqPhoneCaptureFrame {uint8_t len;uint8_t bytes[8];};
// OEM capture: config-status, separate segmented function-list, D2 status,
// then segmented D4 display text "Please switch on Bluetooth."
static const PqPhoneCaptureFrame pqPhoneBootFrames[]={
 {8,{0x0A,0xC2,0x03,0x00,0x2B,0x00,0x03,0x01}},
 {8,{0x80,0x08,0x3A,0xC3,0x78,0x01,0xFF,0x00}},
 {5,{0xC0,0x00,0x00,0x00,0x00}},
 {8,{0x80,0x08,0x4A,0xD2,0x02,0x07,0x08,0x00}},
 {5,{0xC0,0x00,0x00,0x00,0x00}},
 {8,{0x90,0x30,0x4A,0xD4,0x01,0x00,0x00,0x47}},
 {8,{0xD0,0x00,0x04,0x00,0x00,0x80,0x0D,0x50}},
 {8,{0xD1,0x6C,0x65,0x61,0x73,0x65,0x20,0x73}},
 {8,{0xD2,0x77,0x69,0x74,0x63,0x68,0x01,0x00}},
 {8,{0xD3,0x80,0x0D,0x6F,0x6E,0x20,0x42,0x6C}},
 {8,{0xD4,0x75,0x65,0x74,0x6F,0x6F,0x74,0x68}},
 {8,{0xD5,0x2E,0x02,0x00,0x80,0x00,0x03,0x00}},
 {3,{0xD6,0x80,0x00}}
};
static const uint8_t pqPhoneBootCount=sizeof(pqPhoneBootFrames)/sizeof(pqPhoneBootFrames[0]);
void updatePqPhoneProbe(){
 if(!pqPhoneProbeEnabled || !pqReady || !pqTxEnabled || !pqMediaEnabled ||
    !simulateGatewayEnabled || !pqRadioReplayEnabled) {
    pqPhoneTransferActive=false;return;
 }
 const uint32_t now=millis();
 if((int32_t)(now-pqPhoneProbeNextMs)<0) return;
 // Allow a complete audio/menu boot and any outstanding segmented BAP replies
 // before starting phone test; once started, don't interleave music transfers.
 if(!pqPhoneTransferActive){
   if(pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
      pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
   pqPhoneTransferActive=true;
   pqPhoneProbeStep=0;
   Serial.println(F("[PQ PHONE INIT] OEM 66F phone bootstrap starting"));
 }
 const PqPhoneCaptureFrame &f=pqPhoneBootFrames[pqPhoneProbeStep];
 if(!sendPqFrame(0x66F,f.len,f.bytes)){
    ++pqPhoneProbeErrors;pqPhoneProbeNextMs=now+100UL;return;
 }
 ++pqPhoneProbeSent;
 Serial.printf("[PQ PHONE INIT] 66F segment=%u/%u sent=%lu\n",
   (unsigned)(pqPhoneProbeStep+1),(unsigned)pqPhoneBootCount,(unsigned long)pqPhoneProbeSent);
 pqPhoneProbeStep++;
 pqPhoneProbeNextMs=now+25UL;
 if(pqPhoneProbeStep>=pqPhoneBootCount){
   pqPhoneTransferActive=false;
   pqPhoneProbeEnabled=false; // One-shot, no periodic synthetic phone status.
   ++pqPhoneProbeRuns;
   Serial.println(F("[PQ PHONE INIT] OEM transfer complete. Check MFA Phone menu."));
 }
}



// v0.5.9.27 — additive phone OEM display replay, sourced from recorded PQ25 0x66F.
// Does not replace BAP FunctionLists; legacy pqphone session is intentionally blocked.
static const PqPhoneCaptureFrame pqPhoneOemMenuFrames[] = {
 { 8, { 0x0A, 0xC2, 0x03, 0x00, 0x2B, 0x00, 0x03, 0x01 } }, // OEM t=20304
 { 8, { 0x4A, 0xD3, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00 } }, // OEM t=20326
 { 8, { 0x80, 0x2C, 0x4A, 0xC1, 0x03, 0x00, 0x2B, 0x00 } }, // OEM t=20345
 { 8, { 0xC0, 0x03, 0x01, 0x08, 0x00, 0x78, 0x01, 0xFF } }, // OEM t=20364
 { 8, { 0xC1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0x00 } }, // OEM t=20393
 { 8, { 0xC2, 0x00, 0x03, 0x01, 0x00, 0x08, 0x00, 0x02 } }, // OEM t=20406
 { 8, { 0xC3, 0x07, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00 } }, // OEM t=20425
 { 8, { 0xC4, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x01 } }, // OEM t=20446
 { 3, { 0x4A, 0xCF, 0x02 } }, // OEM t=20465
 { 8, { 0x4A, 0xD3, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00 } }, // OEM t=20484
 { 6, { 0xC5, 0x01, 0x00, 0x00, 0x00, 0x01 } }, // OEM t=20505
 { 4, { 0x4A, 0xD0, 0x00, 0x03 } }, // OEM t=20535
 { 4, { 0x4A, 0xD1, 0x01, 0x00 } }, // OEM t=20585
 { 3, { 0x4A, 0xCF, 0x00 } }, // OEM t=20754
 { 8, { 0x80, 0x08, 0x4A, 0xD2, 0x02, 0x07, 0x08, 0x00 } }, // OEM t=20794
 { 8, { 0x90, 0x30, 0x4A, 0xD4, 0x01, 0x00, 0x00, 0x47 } }, // OEM t=20821
 { 5, { 0xC0, 0x00, 0x00, 0x00, 0x00 } }, // OEM t=20836
 { 8, { 0xD0, 0x00, 0x04, 0x00, 0x00, 0x80, 0x0D, 0x50 } }, // OEM t=20855
 { 8, { 0xD1, 0x6C, 0x65, 0x61, 0x73, 0x65, 0x20, 0x73 } }, // OEM t=20875
 { 8, { 0xD2, 0x77, 0x69, 0x74, 0x63, 0x68, 0x01, 0x00 } }, // OEM t=20894
 { 8, { 0xD3, 0x80, 0x0D, 0x6F, 0x6E, 0x20, 0x42, 0x6C } }, // OEM t=20916
 { 8, { 0xD4, 0x75, 0x65, 0x74, 0x6F, 0x6F, 0x74, 0x68 } }, // OEM t=20934
 { 8, { 0xD5, 0x2E, 0x02, 0x00, 0x80, 0x00, 0x03, 0x00 } }, // OEM t=20954
 { 3, { 0xD6, 0x80, 0x00 } }, // OEM t=20982
};
static const uint8_t pqPhoneOemMenuCount = sizeof(pqPhoneOemMenuFrames)/sizeof(pqPhoneOemMenuFrames[0]);
bool pqPhoneOemMenuEnabled=false, pqPhoneOemMenuActive=false;
uint8_t pqPhoneOemMenuStep=0;
uint32_t pqPhoneOemMenuDue=0, pqPhoneOemMenuSent=0, pqPhoneOemMenuErrors=0, pqPhoneOemMenuRuns=0;
void updatePqPhoneOemMenu() {
  if(!pqPhoneOemMenuEnabled || !pqReady || !pqTxEnabled || !pqMediaEnabled ||
     !pqRadioReplayEnabled || !simulateGatewayEnabled || pqPhoneSessionEnabled) {
    pqPhoneOemMenuActive=false;return;
  }
  const uint32_t now=millis();
  if((int32_t)(now-pqPhoneOemMenuDue)<0) return;
  if(!pqPhoneOemMenuActive) {
    // Preserve ALL three original OEM FunctionLists and allow any pending BAP transfer to finish.
    // Only currently transmitting segmented transfers block Phone startup.
    // Future/pending BAP jobs are deferred while the OEM Phone sequence runs.
    if(pqRadioBootActive || pqMediaPending ||
       pqMusicActiveGroup>=0 || pqPhoneTransferActive) return;
    pqPhoneOemMenuActive=true;
    pqPhoneOemMenuStep=0;
    Serial.println(F("[PQ PHONE OEM] Replay begins; native 66F/66C/67D FunctionLists preserved"));
  }
  const PqPhoneCaptureFrame &f=pqPhoneOemMenuFrames[pqPhoneOemMenuStep];
  if(!sendPqFrame(0x66F,f.len,f.bytes)) {
    ++pqPhoneOemMenuErrors; pqPhoneOemMenuDue=now+100; return;
  }
  ++pqPhoneOemMenuSent;
  if(pqPhoneOemMenuStep<5 || pqPhoneOemMenuStep+1==pqPhoneOemMenuCount || f.bytes[0]==0x90)
    Serial.printf("[PQ PHONE OEM] %u/%u id=66F first=%02X %02X tx=%lu\n",
      (unsigned)(pqPhoneOemMenuStep+1),(unsigned)pqPhoneOemMenuCount,
      f.bytes[0],f.bytes[1],(unsigned long)pqPhoneOemMenuSent);
  ++pqPhoneOemMenuStep;
  pqPhoneOemMenuDue=now+30;
  if(pqPhoneOemMenuStep>=pqPhoneOemMenuCount) {
    ++pqPhoneOemMenuRuns;
    pqPhoneOemMenuActive=false;
    pqPhoneOemMenuEnabled=false; // The initial OEM capture remains one-shot.
    pqPhoneOemKeepaliveEnabled=true;
    pqPhoneOemKeepaliveStep=0;
    pqPhoneOemKeepaliveDue=now+250UL;
    pqPhoneOemD7Pending=false;
    pqPhoneOemSegmentPending=false;
    pqPhoneD3ReplyPending=false;
    pqPhonePageRequested=pqPhoneUiFixEnabled;
    pqPhonePageTransferActive=false;
    pqPhonePageTransferStep=0;
    pqPhoneCurrentPage=1;
    pqPhoneLastPageRequestMs=0;
    Serial.println(F("[PQ PHONE OEM] Persistent OEM provider status activated"));
    Serial.println(F("[PQ PHONE OEM] Replay complete. Inspect MFA phone menu; NAVI remains native."));
  }
}

// Keep the LSG 0x2B Phone provider alive after the successful OEM replay.
// Status frames and their order are sourced from the supplied OEM trace.
struct PqPhoneKeepaliveFrame {
  uint8_t len;
  uint8_t bytes[8];
  uint16_t gapAfterMs;
};
static const PqPhoneKeepaliveFrame pqPhoneKeepaliveFrames[] = {
 {3,{0x3A,0xCF,0x00},900},                      // Normal operation
 {3,{0x3A,0xC4,0x0A},900},                      // BAP HeartbeatConfig
 {4,{0x3A,0xD0,0x00,0x03},900},                 // Phone status
 {4,{0x3A,0xD1,0x01,0x00},900},                 // Phone connection state
 {8,{0x80,0x08,0x3A,0xD2,0x02,0x07,0x08,0x00},25},
 {5,{0xC0,0x00,0x00,0x00,0x00},900},            // End of D2 status
 {8,{0x3A,0xD3,0xFF,0x00,0x00,0x00,0x00,0x00},900},
 {3,{0x3A,0xD5,0x01},900},
 {6,{0x3A,0xD6,0x01,0x00,0x00,0x00},900},
 {3,{0x3A,0xD7,0x01},900},
 {8,{0x3A,0xC2,0x03,0x00,0x2B,0x00,0x03,0x01},900},
 {8,{0x80,0x08,0x3A,0xC3,0x78,0x01,0xFF,0x00},25},
 {5,{0xC0,0x00,0x00,0x00,0x00},900}
};
static const uint8_t pqPhoneKeepaliveFrameCount =
    sizeof(pqPhoneKeepaliveFrames) / sizeof(pqPhoneKeepaliveFrames[0]);

// Phone page 1 transport from the captured OEM 4A D4 structure.
// The two 13-byte display fields contain a test label, not live call data.
// The BAP long-frame length, header and continuation sequence are unchanged.
static const PqPhoneKeepaliveFrame pqPhoneTestPageFrames[] = {
 {8,{0x90,0x30,0x4A,0xD4,0x01,0x00,0x00,0x47},20},
 {8,{0xD0,0x00,0x04,0x00,0x00,0x80,0x0D,0x56},20},
 {8,{0xD1,0x41,0x47,0x62,0x69,0x74,0x20,0x42},20},
 {8,{0xD2,0x72,0x69,0x64,0x67,0x65,0x01,0x00},20},
 {8,{0xD3,0x80,0x0D,0x50,0x68,0x6F,0x6E,0x65},20},
 {8,{0xD4,0x20,0x73,0x74,0x61,0x6E,0x64,0x62},20},
 {8,{0xD5,0x79,0x02,0x00,0x80,0x00,0x03,0x00},20},
 {3,{0xD6,0x80,0x00},35}
};
static const uint8_t pqPhoneTestPageFrameCount =
    sizeof(pqPhoneTestPageFrames) / sizeof(pqPhoneTestPageFrames[0]);

void queuePqPhoneOemRequest(uint16_t id, uint8_t len, const uint8_t *data) {
  if(!pqPhoneOemKeepaliveEnabled || id!=0x67C || len<2 || !data) return;
  if(len>=3 && data[0]==0x0A && data[1]==0xD7 && data[2]==0x01) {
    pqPhoneOemD7Pending=true;
    if(!pqPhoneOemSegmentPending && !pqPhonePageTransferActive)
      pqPhoneOemKeepaliveDue=millis()+10UL;
    return;
  }
  if(!pqPhoneUiFixEnabled) return;
  if(len>=8 && data[0]==0x2A && data[1]==0xD3) {
    // OEM 2A D3 SetGet. Status describes the active Phone display page.
    const uint8_t requested=data[2];
    const uint8_t page=(requested>=1 && requested<=3) ? requested : 1;
    pqPhoneCurrentPage=page;
    pqPhoneLastPageRequestMs=millis();
    const uint8_t reply[8]={0x4A,0xD3,page,0x00,page,0x07,0x01,0x01};
    memcpy(pqPhoneD3Reply,reply,sizeof(reply));
    pqPhoneD3ReplyPending=true;
    if(page==1 && (!pqPhonePageLastSentMs || millis()-pqPhonePageLastSentMs>=2500UL))
      pqPhonePageRequested=true;
    if(!pqPhoneOemSegmentPending && !pqPhonePageTransferActive)
      pqPhoneOemKeepaliveDue=millis()+10UL;
    if(pqPhoneD3ReplyCount<12)
      Serial.printf("[PQ PHONE UI RX] D3 request page=%u raw=%02X %02X %02X %02X %02X %02X\n",
                    (unsigned)page,data[2],data[3],data[4],data[5],data[6],data[7]);
    return;
  }
  if(len>=3 && data[0]==0x0A && data[1]==0xD5) {
    // An OEM page display request. Page 1 is the only tested D4 payload.
    ++pqPhonePageRequestCount;
    if(data[2]==1) {
      pqPhoneCurrentPage=1;
      pqPhonePageRequested=true;
      pqPhoneLastPageRequestMs=millis();
      if(!pqPhoneOemSegmentPending && !pqPhonePageTransferActive)
        pqPhoneOemKeepaliveDue=millis()+10UL;
    }
    if(pqPhonePageRequestCount<=10)
      Serial.printf("[PQ PHONE UI RX] D5 page=%u requests=%lu\n",
                   (unsigned)data[2],(unsigned long)pqPhonePageRequestCount);
  }
}

void updatePqPhoneOemKeepalive() {
  if(!pqPhoneOemKeepaliveEnabled) return;
  if(!pqIgnitionState || !simulateGatewayEnabled || !pqReady || !pqTxEnabled ||
     !pqMediaEnabled || !pqRadioReplayEnabled) {
    pqPhoneOemKeepaliveEnabled=false;
    pqPhoneOemD7Pending=false;
    pqPhoneOemSegmentPending=false;
    pqPhonePageTransferActive=false;
    pqPhonePageRequested=false;
    pqPhoneD3ReplyPending=false;
    Serial.println(F("[PQ PHONE KEEPALIVE] stopped; gateway or ignition inactive"));
    return;
  }
  // A two-frame BAP response must finish before other providers can send.
  if(!pqPhoneOemSegmentPending && !pqPhonePageTransferActive &&
     (pqPhoneOemMenuActive || pqPhoneTransferActive || pqRadioBootActive ||
      pqMediaPending || pqBapReplyCount || pqMusicActiveGroup>=0 ||
      pqMusicPendingMask || pqMusicAutoPending)) return;

  const uint32_t now=millis();
  if((int32_t)(now-pqPhoneOemKeepaliveDue)<0) return;

  if(pqPhoneUiFixEnabled && pqPhonePageTransferActive) {
    const PqPhoneKeepaliveFrame &f=pqPhoneTestPageFrames[pqPhonePageTransferStep];
    if(!sendPqFrame(0x66F,f.len,f.bytes)) {
      ++pqPhoneOemKeepaliveErr;
      pqPhoneOemKeepaliveDue=now+100UL;
      return;
    }
    ++pqPhonePageTransferStep;
    if(pqPhonePageTransferStep==pqPhoneTestPageFrameCount) {
      pqPhonePageTransferActive=false;
      pqPhonePageTransferStep=0;
      ++pqPhonePageTransferCount;
      pqPhonePageLastSentMs=now;
      Serial.printf("[PQ PHONE UI] D4 display page complete count=%lu\n",
                    (unsigned long)pqPhonePageTransferCount);
    }
    pqPhoneOemKeepaliveDue=now+f.gapAfterMs;
    return;
  }

  if(pqPhoneUiFixEnabled && pqPhoneD3ReplyPending && !pqPhoneOemSegmentPending) {
    if(!sendPqFrame(0x66F,8,pqPhoneD3Reply)) {
      ++pqPhoneOemKeepaliveErr;
      pqPhoneOemKeepaliveDue=now+100UL;
      return;
    }
    pqPhoneD3ReplyPending=false;
    ++pqPhoneD3ReplyCount;
    pqPhoneOemKeepaliveDue=now+35UL;
    if(pqPhoneD3ReplyCount<=10 || pqPhoneD3ReplyCount%25==0)
      Serial.printf("[PQ PHONE UI] D3 active page=%u responses=%lu\n",
                    (unsigned)pqPhoneCurrentPage,(unsigned long)pqPhoneD3ReplyCount);
    return;
  }

  if(pqPhoneUiFixEnabled && pqPhonePageRequested && !pqPhoneOemSegmentPending) {
    pqPhonePageRequested=false;
    pqPhonePageTransferActive=true;
    pqPhonePageTransferStep=0;
    pqPhoneOemKeepaliveDue=now+1UL;
    return;
  }

  // The original radio replies with 4A D7 01 to the MFA's 0A D7 01.
  if(pqPhoneOemD7Pending && !pqPhoneOemSegmentPending &&
     (!pqPhoneOemD7LastTx || now-pqPhoneOemD7LastTx>=250UL)) {
    const uint8_t response[3]={0x4A,0xD7,0x01};
    if(!sendPqFrame(0x66F,3,response)) { ++pqPhoneOemKeepaliveErr; return; }
    pqPhoneOemD7Pending=false;
    pqPhoneOemD7LastTx=now;
    ++pqPhoneOemD7Tx;
    pqPhoneOemKeepaliveDue=now+35UL;
    if(pqPhoneOemD7Tx<=5 || pqPhoneOemD7Tx%25==0)
      Serial.printf("[PQ PHONE D7] request acknowledged count=%lu\n",
                    (unsigned long)pqPhoneOemD7Tx);
    return;
  }

  const PqPhoneKeepaliveFrame &frame=pqPhoneKeepaliveFrames[pqPhoneOemKeepaliveStep];
  if(pqPhoneUiFixEnabled && frame.bytes[1]==0xD3) {
    if(pqPhoneLastPageRequestMs && now-pqPhoneLastPageRequestMs<=8000UL) {
      const uint8_t active[8]={0x3A,0xD3,pqPhoneCurrentPage,0x00,pqPhoneCurrentPage,0x07,0x01,0x01};
      if(!sendPqFrame(0x66F,8,active)) {
        ++pqPhoneOemKeepaliveErr;
        pqPhoneOemKeepaliveDue=now+100UL;
        return;
      }
      ++pqPhoneOemKeepaliveTx;
    }
    // Do not broadcast an "inactive page" while Phone UI is selected.
    pqPhoneOemKeepaliveStep=(pqPhoneOemKeepaliveStep+1)%pqPhoneKeepaliveFrameCount;
    pqPhoneOemKeepaliveDue=now+frame.gapAfterMs;
    return;
  }
  if(!sendPqFrame(0x66F,frame.len,frame.bytes)) {
    ++pqPhoneOemKeepaliveErr;
    pqPhoneOemKeepaliveDue=now+100UL;
    return;
  }
  ++pqPhoneOemKeepaliveTx;
  pqPhoneOemSegmentPending = (pqPhoneOemKeepaliveStep==4 || pqPhoneOemKeepaliveStep==11);
  ++pqPhoneOemKeepaliveStep;
  if(pqPhoneOemKeepaliveStep>=pqPhoneKeepaliveFrameCount) {
    pqPhoneOemKeepaliveStep=0;
    Serial.printf("[PQ PHONE KEEPALIVE] completed cycle tx=%lu errors=%lu d7=%lu\n",
       (unsigned long)pqPhoneOemKeepaliveTx,
       (unsigned long)pqPhoneOemKeepaliveErr,
       (unsigned long)pqPhoneOemD7Tx);
  }
  pqPhoneOemKeepaliveDue=now+(uint32_t)frame.gapAfterMs;
}

// Passat 0x66F observations: config, FunctionList, heartbeat and D7 ack.
// All TX stays on the isolated PQ bus. No fake UDS/diagnostic module identity.
void updatePqPhoneSession() {
  if(!pqPhoneSessionEnabled || !pqReady || !pqTxEnabled || !pqMediaEnabled ||
     !pqRadioReplayEnabled || !simulateGatewayEnabled || pqPhoneTransferActive ||
     pqRadioBootActive || pqMediaPending || pqBapReplyCount ||
     pqMusicActiveGroup>=0 || pqMusicPendingMask || pqMusicAutoPending) return;
  const uint32_t now=millis();
  if((int32_t)(now-pqPhoneSessionNextMs)<0) return;
  // Publish periodic provider liveness; individual requests take priority.
  if(!pqPhoneSessionPending && now-pqPhoneSessionLastHeartbeatMs>=900UL) pqPhoneSessionPending|=4;
  if(!pqPhoneSessionPending) return;
  // EXACT 7-frame 4A C1 response from original PQ25 ignition session (10.442-10.556s).
  // No guessed network-management or diagnostic frames are transmitted.
  static const PqPhoneCaptureFrame c1Frames[]={
    {8,{0x80,0x2C,0x4A,0xC1,0x03,0x00,0x2B,0x00}},
    {8,{0xC0,0x03,0x01,0x08,0x00,0x78,0x01,0xFF}},
    {8,{0xC1,0x00,0x00,0x00,0x00,0x00,0x0A,0x00}},
    {8,{0xC2,0x00,0x01,0x01,0x00,0x08,0x00,0x00}},
    {8,{0xC3,0x00,0x00,0x00,0x00,0x00,0x00,0x00}},
    {8,{0xC4,0x00,0x00,0x00,0x00,0xFF,0xFF,0x01}},
    {6,{0xC5,0x01,0x00,0x00,0x00,0x01}}
  };
  if(pqPhoneSessionC1Step || (pqPhoneSessionPending & 0x10)) {
    if(!pqPhoneSessionC1Step) pqPhoneSessionC1Step=1;
    const PqPhoneCaptureFrame &f=c1Frames[pqPhoneSessionC1Step-1];
    if(!sendPqFrame(0x66F,f.len,f.bytes)) {
      ++pqPhoneSessionTxErrors; pqPhoneSessionNextMs=now+60;return;
    }
    ++pqPhoneSessionResponseCount;
    Serial.printf("[PQ PHONE C1 TX] %u/7 sent=%lu\n",(unsigned)pqPhoneSessionC1Step,(unsigned long)pqPhoneSessionResponseCount);
    if(++pqPhoneSessionC1Step>7) {pqPhoneSessionC1Step=0;pqPhoneSessionPending&=~0x10;}
    pqPhoneSessionNextMs=now+30;
    return;
  }
  static const uint8_t config[]={0x3A,0xC2,0x03,0x00,0x2B,0x00,0x03,0x01};
  static const uint8_t flStart[]={0x80,0x08,0x3A,0xC3,0x78,0x01,0xFF,0x00};
  static const uint8_t flEnd[]={0xC0,0x00,0x00,0x00,0x00};
  static const uint8_t heartbeat[]={0x3A,0xC4,0x0A};
  static const uint8_t d7[]={0x4A,0xD7,0x01};
  const uint8_t *data=nullptr;uint8_t dlc=0;const char *tag="";
  if(pqPhoneSessionListStep) {
    data=flEnd;dlc=5;tag="C3-final";
  } else if(pqPhoneSessionPending&1) {data=config;dlc=8;tag="C2";}
  else if(pqPhoneSessionPending&2) {data=flStart;dlc=8;tag="C3-start";}
  else if(pqPhoneSessionPending&8) {data=d7;dlc=3;tag="D7";}
  else if(pqPhoneSessionPending&4) {data=heartbeat;dlc=3;tag="C4";}
  if(!data) return;
  if(!sendPqFrame(0x66F,dlc,data)) {++pqPhoneSessionTxErrors;pqPhoneSessionNextMs=now+60;return;}
  ++pqPhoneSessionResponseCount;
  if(pqPhoneSessionListStep) {pqPhoneSessionListStep=0;pqPhoneSessionPending&=~2;}
  else if(data==config) pqPhoneSessionPending&=~1;
  else if(data==flStart) pqPhoneSessionListStep=1;
  else if(data==d7) pqPhoneSessionPending&=~8;
  else {pqPhoneSessionPending&=~4;pqPhoneSessionLastHeartbeatMs=now;}
  pqPhoneSessionNextMs=now+35;
  if(pqPhoneSessionResponseCount<=20 || pqPhoneSessionResponseCount%100==0)
     Serial.printf("[PQ PHONE SESSION TX] 66F %s sent=%lu failures=%lu\n",tag,(unsigned long)pqPhoneSessionResponseCount,(unsigned long)pqPhoneSessionTxErrors);
}


// TWAI bus-off state and queue health; recovery is non-blocking.
uint32_t mqbRxBudgetFullCount = 0;
static uint32_t mqbCanHealthLastMs = 0;
static uint32_t mqbCanLastRecoveryTryMs = 0;
static uint32_t mqbCanBusOffEvents = 0;
static uint32_t mqbCanRecoveryStarts = 0;
static bool mqbCanRecoveryInProgress = false;
static uint32_t mqbCanLastState = 0xFFFFFFFFUL;

void updateMqbCanHealth() {
    if (!canReady) return;
    const uint32_t now=millis();
    if (now-mqbCanHealthLastMs < 500UL) return;
    mqbCanHealthLastMs=now;
    twai_status_info_t st = {};
    if(twai_get_status_info(&st) != ESP_OK) return;
    if((uint32_t)st.state != mqbCanLastState) {
        mqbCanLastState=(uint32_t)st.state;
        Serial.printf("[MQB CAN STATE] state=%u txQ=%lu rxQ=%lu txErr=%lu rxErr=%lu\n",
                     (unsigned)st.state,(unsigned long)st.msgs_to_tx,
                     (unsigned long)st.msgs_to_rx,(unsigned long)st.tx_error_counter,
                     (unsigned long)st.rx_error_counter);
        if(st.state == TWAI_STATE_BUS_OFF) ++mqbCanBusOffEvents;
    }
    if(st.state == TWAI_STATE_BUS_OFF &&
       (!mqbCanLastRecoveryTryMs || now-mqbCanLastRecoveryTryMs>=2500UL)) {
        mqbCanLastRecoveryTryMs=now;
        const esp_err_t rc=twai_initiate_recovery();
        if(rc == ESP_OK) {
            mqbCanRecoveryInProgress=true;
            Serial.println(F("[MQB CAN RECOVERY] bus-off recovery initiated"));
        } else Serial.printf("[MQB CAN RECOVERY] initiate failed rc=%d\n",(int)rc);
    }
    if(st.state == TWAI_STATE_STOPPED && mqbCanRecoveryInProgress) {
        const esp_err_t rc=twai_start();
        if(rc == ESP_OK) {
            mqbCanRecoveryInProgress=false;
            ++mqbCanRecoveryStarts;
            Serial.printf("[MQB CAN RECOVERY] controller restarted count=%lu\n",
                          (unsigned long)mqbCanRecoveryStarts);
        } else Serial.printf("[MQB CAN RECOVERY] restart failed rc=%d\n",(int)rc);
    }
}

void printMqbCanHealth() {
    twai_status_info_t st={};
    const esp_err_t rc=twai_get_status_info(&st);
    Serial.printf("[BRIDGE HEALTH] uptime=%lu heap=%lu minHeap=%lu reset=%d pqRX=%lu pqTX=%lu pqTXerr=%lu mqRX=%lu mqTX=%lu mqTXerr=%lu rxBudgetFull=%lu\n",
       (unsigned long)millis(), (unsigned long)ESP.getFreeHeap(),
       (unsigned long)ESP.getMinFreeHeap(), (int)esp_reset_reason(),
       (unsigned long)pqRxCount,(unsigned long)pqTxCount,(unsigned long)pqTxErrors,
       (unsigned long)canRxCount,(unsigned long)canTxCount,(unsigned long)canTxErrorCount,
       (unsigned long)mqbRxBudgetFullCount);
    if(rc==ESP_OK) {
        Serial.printf("[TWAI HEALTH] state=%u txQ=%lu rxQ=%lu txErr=%lu rxErr=%lu txFailed=%lu rxMissed=%lu rxOverrun=%lu busErr=%lu busOff=%lu recovered=%lu\n",
            (unsigned)st.state,(unsigned long)st.msgs_to_tx,(unsigned long)st.msgs_to_rx,
            (unsigned long)st.tx_error_counter,(unsigned long)st.rx_error_counter,
            (unsigned long)st.tx_failed_count,(unsigned long)st.rx_missed_count,
            (unsigned long)st.rx_overrun_count,(unsigned long)st.bus_error_count,
            (unsigned long)mqbCanBusOffEvents,(unsigned long)mqbCanRecoveryStarts);
    }
    Serial.printf("[IGNITION HEALTH] known=%u on=%u 531raw=%02X last531age=%lu gateway=%u shutdownPending=%u phoneAuto=%u phoneKeepalive=%u\n",
            (unsigned)pqIgnitionKnown,(unsigned)pqIgnitionState,(unsigned)pqLast531Raw,
            (unsigned long)(pqLast531 ? millis()-pqLast531 : 0),
            (unsigned)simulateGatewayEnabled,(unsigned)mibShutdownPending,
            (unsigned)pqPhoneOemAutoEnabled,(unsigned)pqPhoneOemKeepaliveEnabled);
    Serial.printf("[BAP HEALTH] radioBoot=%u frame=%u aborts=%lu replyQ=%u replyDropped=%lu musicActive=%d musicPending=%02X musicAborts=%lu mediaPending=%u phoneQueued=%u phoneActive=%u phoneRuns=%lu phoneErrors=%lu\n",
             (unsigned)pqRadioBootActive,(unsigned)pqRadioBootIndex,
             (unsigned long)pqRadioBootAbortCount,(unsigned)pqBapReplyCount,
             (unsigned long)pqBapReplyDropped,(int)pqMusicActiveGroup,
             (unsigned)pqMusicPendingMask,(unsigned long)pqMusicAbortedTransfers,
             (unsigned)pqMediaPending,(unsigned)pqPhoneOemMenuEnabled,
             (unsigned)pqPhoneOemMenuActive,(unsigned long)pqPhoneOemMenuRuns,
             (unsigned long)pqPhoneOemMenuErrors);
}

void loop()
{
    pollPqCan();
    updateMqbCanHealth();
    updatePqRadioReplay();
    updatePqTextTest();
    updatePqAudioTitleCandidate();
    if(!pqPhoneTransferActive && !pqPhoneOemMenuActive && !pqPhoneOemSegmentPending && !pqPhonePageTransferActive) updatePqAudioLive();
    updatePqAudioRecovery();
    updatePqNaviRecovery();
    updatePqNaviProperties();
    updatePqNaviLive();
    if(!pqPhoneTransferActive && !pqPhoneOemMenuActive && !pqPhoneOemSegmentPending && !pqPhonePageTransferActive) updatePqMediaTx();
    if(!pqPhoneTransferActive && !pqPhoneOemMenuActive && !pqPhoneOemSegmentPending && !pqPhonePageTransferActive) updatePqBapReplies();
    if(!pqPhoneTransferActive && !pqPhoneOemMenuActive && !pqPhoneOemSegmentPending && !pqPhonePageTransferActive) updatePqMusicFunctionReplay();
    if(!pqPhoneTransferActive && !pqPhoneOemMenuActive && !pqPhoneOemSegmentPending && !pqPhonePageTransferActive) updatePqOemStateReplay();
    if(!pqPhoneOemMenuActive) updatePqPhoneProbe();
    updatePqPhoneSession();
    updatePqPhoneOemMenu();
    updatePqPhoneOemKeepalive();
    updateAutoDiagnostics();
    updateMibShutdown();
    updateClock();

    // Gateway OFF means the emulator must be electrically quiet on the CAN
    // bus after the explicit shutdown burst. Previously several periodic
    // sources (notably MFSW idle 0x5BF, Dimmung_01 and extended motor frames)
    // continued transmitting and could partially wake the MIB again.
    if (simulateGatewayEnabled)
    {
        updateMfsw();
        sendMessages();
        sendExtendedVehicleMessages();
        updateBcProviderManagement();
        updateBcTripData();
        updateBcMfa0f();
    }

    monitorCan();
    processSerial();

    if (webReady)
    {
        webServer.handleClient();
    }

    if (otaReady)
    {
        ArduinoOTA.handle();
    }

    delay(1);
}


// ============================================================
// GENERIC INTEL/LITTLE-ENDIAN BIT WRITER
// ============================================================

void setBitsIntel(byte *data, byte startBit, byte length, uint32_t value)
{
    for (byte i = 0; i < length; i++)
    {
        byte absoluteBit = startBit + i;
        byte byteIndex = absoluteBit / 8;
        byte bitIndex = absoluteBit % 8;
        byte mask = (1 << bitIndex);

        if ((value >> i) & 0x01UL)
        {
            data[byteIndex] |= mask;
        }
        else
        {
            data[byteIndex] &= ~mask;
        }
    }
}


// ============================================================
// PERIODIC MESSAGE SCHEDULER
// ============================================================

void sendMessages()
{
    unsigned long now = millis();

    for (byte i = 0; i < MESSAGE_COUNT; i++)
    {
        CanMessage &message = messages[i];

        if (!message.enabled)
        {
            continue;
        }

        if ((now - message.lastSend) >= message.interval)
        {
            message.lastSend = now;

            if (message.update != NULL)
            {
                message.update(message);
            }

            // Apply the same bench reverse state to the corroborating gateway
            // and light request messages (captured 0 -> 1 -> 0).
            if (!message.extended && message.id == 0x3DB && message.dlc >= 4)
            {
                if (benchData.reverse) message.data[3] |= 0x02;
                else message.data[3] &= (byte)~0x02;
            }
            if (!message.extended && message.id == 0x3D5 && message.dlc >= 3)
            {
                if (benchData.reverse) message.data[2] |= 0x80;
                else message.data[2] &= (byte)~0x80;
            }
            sendCanMessage(message);
        }
    }
}


// ============================================================
// CAN TRANSMISSION
// ============================================================

bool mqbKombi02TraceEnabled = false; // Enable via mqbtemp on for detailed traces.
uint32_t mqbKombi02TraceLastMs=0;
bool sendCanMessage(CanMessage &message)
{
    if(message.id==0x6B7 && autoDiagEnabled && !mqbKombi02TraceEnabled && millis()-autoDiagMqbTempLastLogMs>=10000UL) { autoDiagMqbTempLastLogMs=millis(); Serial.println(F("[AUTO TEMP] 6B7 trace disabled; use mqbtemp on")); }
    if(message.id==0x6B7 && mqbKombi02TraceEnabled &&
       (mqbKombi02TraceLastMs==0 || millis()-mqbKombi02TraceLastMs>=1000UL)) {
        mqbKombi02TraceLastMs=millis();
        Serial.printf("[MQB TEMP TX] 6B7 dlc=%u data=", message.dlc);
        for(uint8_t i=0;i<message.dlc;i++) Serial.printf("%02X%s",message.data[i],i+1<message.dlc?" ":"");
        Serial.printf(" temp=%.1fC PQraw=%02X age=%lums qbit=%u\n",benchData.outsideTemperatureC,pqOutsideLastRaw,
            (unsigned long)(pqOutsideLastMs?millis()-pqOutsideLastMs:0),(unsigned)((message.data[6]>>7)&1));
    }
    bool sent=sendRawCan(message.id, message.extended, message.dlc, message.data);
    if(message.id==0x6B7 && autoDiagEnabled) {
      if(sent) ++autoDiagMqbTempOk; else ++autoDiagMqbTempFail;
    }
    return sent;
}

bool sendRawCan(unsigned long id, bool extended, byte dlc, const byte *data)
{
    if (!canReady || dlc > 8)
    {
        return false;
    }

    twai_message_t message = {};
    message.identifier = id & 0x1FFFFFFFUL;
    message.extd = extended ? 1 : 0;
    message.rtr = 0;
    message.data_length_code = dlc;

    for (byte i = 0; i < dlc; i++)
    {
        message.data[i] = data[i];
    }

    esp_err_t result = twai_transmit(&message, pdMS_TO_TICKS(5));

    if (result != ESP_OK)
    {
        canTxErrorCount++;

        if (canTxErrorCount <= 5 || canTxErrorCount % 100 == 0) {
            Serial.printf("[MQB CAN TX ERROR] id=%08lX err=%d cumulative=%lu\n",
                          id, (int)result, (unsigned long)canTxErrorCount);
        }
        return false;
    }

    canTxCount++;

    if (monitorMode == MONITOR_ALL || monitorMode == MONITOR_TX)
    {
        printCanFrame("TX", id, extended, dlc, data);
    }

    return true;
}


// ============================================================
// VCDS / UDS DID F197 COMPONENT IDENTITY SPOOF
// ============================================================

void processDiagnosticSpoof(
    unsigned long id,
    bool extended,
    byte dlc,
    const byte *data
)
{
    if (!diagIdentitySpoofEnabled ||
        extended ||
        id != VCDS_5F_REQUEST_ID ||
        dlc == 0)
    {
        return;
    }

    // ISO-TP single-frame UDS request:
    //   03 22 F1 97
    if (dlc >= 4 &&
        data[0] == 0x03 &&
        data[1] == 0x22 &&
        data[2] == 0xF1 &&
        data[3] == 0x97)
    {
        sendDiagF197FirstFrame();
        diagF197AwaitingFlowControl = true;

        Serial.println(F("[DIAG] PQ VCDS requested DID F197"));
        Serial.println(F("[DIAG] Sending component identity: MQB-PQ-BRIDGE"));
        return;
    }

    // ISO-TP flow control from tester:
    //   30 BS STmin ...
    if (diagF197AwaitingFlowControl &&
        dlc >= 3 &&
        (data[0] & 0xF0) == 0x30)
    {
        const byte flowStatus = data[0] & 0x0F;

        if (flowStatus == 0x00)
        {
            sendDiagF197ConsecutiveFrames();
        }
        else
        {
            Serial.print(F("[DIAG] F197 flow control status = 0x"));
            Serial.println(flowStatus, HEX);
        }

        diagF197AwaitingFlowControl = false;
    }
}

void sendDiagF197FirstFrame()
{
    // UDS payload:
    //   62 F1 97 + 13 ASCII bytes = 16 bytes total.
    //
    // ISO-TP first frame:
    //   10 10 | 62 F1 97 | "MQB"
    const byte frame[8] =
    {
        0x10, 0x10,
        0x62, 0xF1, 0x97,
        (byte)DIAG_COMPONENT_NAME[0],
        (byte)DIAG_COMPONENT_NAME[1],
        (byte)DIAG_COMPONENT_NAME[2]
    };

    sendPqFrame((uint16_t)VCDS_5F_RESPONSE_ID, 8, frame);
}

void sendDiagF197ConsecutiveFrames()
{
    // Remaining 10 characters after "MQB":
    //   "-PQ-BRIDGE"
    const byte frame21[8] =
    {
        0x21,
        (byte)DIAG_COMPONENT_NAME[3],
        (byte)DIAG_COMPONENT_NAME[4],
        (byte)DIAG_COMPONENT_NAME[5],
        (byte)DIAG_COMPONENT_NAME[6],
        (byte)DIAG_COMPONENT_NAME[7],
        (byte)DIAG_COMPONENT_NAME[8],
        (byte)DIAG_COMPONENT_NAME[9]
    };

    const byte frame22[8] =
    {
        0x22,
        (byte)DIAG_COMPONENT_NAME[10],
        (byte)DIAG_COMPONENT_NAME[11],
        (byte)DIAG_COMPONENT_NAME[12],
        0xAA, 0xAA, 0xAA, 0xAA
    };

    sendPqFrame((uint16_t)VCDS_5F_RESPONSE_ID, 8, frame21);

    // The capture used STmin = 1 ms.
    delay(1);

    sendPqFrame((uint16_t)VCDS_5F_RESPONSE_ID, 8, frame22);
}


// ============================================================
// KLEMMEN_STATUS_01 - 0x3C0
// ============================================================

void updateKlemmenStatus(CanMessage &message)
{
    byte terminalFlags = 0x00;

    if (vehicle.terminalS)  terminalFlags |= (1 << 0);
    if (vehicle.terminal15) terminalFlags |= (1 << 1);
    if (vehicle.terminalX)  terminalFlags |= (1 << 2);
    if (vehicle.terminal50) terminalFlags |= (1 << 3);

    message.data[0] = klemmenChecksum[klemmenCounter];
    message.data[1] = klemmenCounter & 0x0F;
    message.data[2] = terminalFlags;
    message.data[3] = 0x00;

    klemmenCounter++;

    if (klemmenCounter > 15)
    {
        klemmenCounter = 0;
    }
}


// ============================================================
// MOTOR_14 - 0x3BE
// ============================================================

void updateMotor14(CanMessage &message)
{
    for (byte i = 0; i < 8; i++)
    {
        message.data[i] = 0x00;
    }

    message.data[1] |= (vehicle.startStopStatus & 0x03) << 4;

    if (vehicle.terminal75)
    {
        message.data[2] |= (1 << 2);
    }

    if (vehicle.terminal50)
    {
        message.data[2] |= (1 << 3);
    }

    message.data[3] |= vehicle.startStopDriverRequest & 0x03;

    if (vehicle.engineRunning)
    {
        message.data[4] |= (1 << 7);
    }

    // DBC: MO_Kuppl_schalter bit 37, MO_Kickdown bit 40.
    setBitsIntel(message.data, 37, 1, extData.clutch ? 1 : 0);
    setBitsIntel(message.data, 40, 1, extData.kickdown ? 1 : 0);
}


// ============================================================
// DIMMUNG_01 - 0x5F0
// ============================================================

void updateDimming01(CanMessage &message)
{
    for (byte i = 0; i < 8; i++)
    {
        message.data[i] = 0x00;
    }

    /*
     * DBC-confirmed mapping:
     *
     * bits 0..7   DI_KL_58xd              raw 0..253
     * bits 8..14  DI_KL_58xs              0..100 %
     * bit  15     DI_Display_Nachtdesign
     * bits 16..22 DI_KL_58xt              0..100 %
     * bits 24..39 DI_Fotosensor
     *
     * Important v4 change:
     * DI_KL_58xd is no longer treated as a percentage.
     *
     * Volkswagen-group display simulation documentation uses:
     *   58xd = 0xFD
     *   58xs = 100
     *   58xt = 100
     *
     * Display brightness stays high during DAY mode; 58xs/58xt can be zero.
     */

    // Always send configured display brightness; lights OFF != display OFF.
    message.data[0] = lighting.dimming58xd;
    message.data[1] = lighting.dimming58xs & 0x7F;

    if (lighting.nightDesign)
    {
        message.data[1] |= 0x80;
    }

    message.data[2] = lighting.dimming58xt & 0x7F;
    message.data[3] = lighting.photoSensor & 0xFF;
    message.data[4] = (lighting.photoSensor >> 8) & 0xFF;
}


// ============================================================
// DIAGNOSE_01 - 0x6B2
// ============================================================

void updateDiagnose01(CanMessage &message)
{
    for (byte i = 0; i < 8; i++)
    {
        message.data[i] = 0x00;
    }

    /*
     * MQB DBC time/date mapping:
     *
     * bits 28..34  UH_Jahr
     * bits 35..38  UH_Monat
     * bits 39..43  UH_Tag
     * bits 44..48  UH_Stunde
     * bits 49..54  UH_Minute
     * bits 55..60  UH_Sekunde
     *
     * DBC scaling for UH_Jahr is factor 1, offset 2000.
     * Therefore the raw value is year - 2000.
     */

    uint16_t yearRaw = 0;

    if (clockState.year >= 2000)
    {
        yearRaw = clockState.year - 2000;
    }

    if (yearRaw > 127)
    {
        yearRaw = 127;
    }

    setBitsIntel(message.data, 28, 7, yearRaw);
    setBitsIntel(message.data, 35, 4, clockState.month);
    setBitsIntel(message.data, 39, 5, clockState.day);
    setBitsIntel(message.data, 44, 5, clockState.hour);
    setBitsIntel(message.data, 49, 6, clockState.minute);
    setBitsIntel(message.data, 55, 6, clockState.second);
}


// ============================================================
// EINHEITEN_01 - 0x643
// ============================================================

void updateEinheiten01(CanMessage &message)
{
    for (byte i = 0; i < 8; i++)
    {
        message.data[i] = 0x00;
    }

    /*
     * Exact DBC bit positions:
     *
     * 0|2   KBI_Einheit_Datum
     * 2|2   KBI_Einheit_Druck
     * 4|1   KBI_Einheit_Streckenanz
     * 5|1   KBI_MFA_v_Einheit_02
     * 6|1   KBI_Einheit_Temp
     * 7|1   KBI_Einheit_Uhrzeit
     * 8|2   KBI_Einheit_Verbrauch
     * 10|2  KBI_Einheit_Volumen
     * 16|8  KBI_Einheit_Sprache
     */

    setBitsIntel(message.data, 0, 2, units.dateFormat & 0x03);
    setBitsIntel(message.data, 2, 2, units.pressureUnit & 0x03);
    setBitsIntel(message.data, 4, 1, units.distanceMiles ? 1 : 0);
    setBitsIntel(message.data, 5, 1, units.mfaSpeedMph ? 1 : 0);
    setBitsIntel(message.data, 6, 1, units.temperatureF ? 1 : 0);
    setBitsIntel(message.data, 7, 1, units.clock12h ? 1 : 0);
    setBitsIntel(message.data, 8, 2, units.consumptionUnit & 0x03);
    setBitsIntel(message.data, 10, 2, units.volumeUnit & 0x03);
    setBitsIntel(message.data, 16, 8, units.language);
}


// ============================================================
// BCM_01 - 0x65A
// ============================================================

void updateBCM01(CanMessage &message)
{
    for (byte i = 0; i < 8; i++)
    {
        message.data[i] = 0x00;
    }

    // BCM1_Kl_15_HW_erkannt, bit 17.
    setBitsIntel(message.data, 17, 1, vehicle.terminal15 ? 1 : 0);

    // BCM1_Rueckfahrlicht_Schalter, bit 30.
    setBitsIntel(message.data, 30, 1, benchData.reverse ? 1 : 0);
}


// ============================================================
// KOMBI_01 - 0x30B
// ============================================================

void updateKombi01(CanMessage &message)
{
    for (byte i = 0; i < 8; i++)
    {
        message.data[i] = 0x00;
    }

    // Kombi_01_BZ, bits 8..11.
    setBitsIntel(message.data, 8, 4, kombi01Counter & 0x0F);

    // KBI_Handbremse, bit 23.
    setBitsIntel(message.data, 23, 1, benchData.parkingBrake ? 1 : 0);

    // KBI_V_Digital, bits 24..32, raw 1 km/h.
    uint16_t digitalSpeed = (uint16_t)(benchData.speedKph + 0.5);

    if (digitalSpeed > 511)
    {
        digitalSpeed = 511;
    }

    setBitsIntel(message.data, 24, 9, digitalSpeed);

    // KBI_angez_Geschw, bits 48..57, scale 0.32 km/h per bit.
    uint16_t displaySpeed = (uint16_t)((benchData.speedKph / 0.32) + 0.5);

    if (displaySpeed > 1023)
    {
        displaySpeed = 1023;
    }

    setBitsIntel(message.data, 48, 10, displaySpeed);

    // DBC-confirmed warning lamp bits.
    setBitsIntel(message.data, 0, 1, extData.absLamp ? 1 : 0);
    setBitsIntel(message.data, 1, 1, extData.espLamp ? 1 : 0);
    setBitsIntel(message.data, 3, 1, extData.airbagLamp ? 1 : 0);
    setBitsIntel(message.data, 5, 1, extData.steeringLamp ? 1 : 0);
    setBitsIntel(message.data, 22, 1, extData.oilWarning ? 1 : 0);

    // KBI_Einheit_Tacho, bit 58. 0 is used for metric bench mode.
    setBitsIntel(message.data, 58, 1, units.distanceMiles ? 1 : 0);

    kombi01Counter = (kombi01Counter + 1) & 0x0F;
}


// ============================================================
// KOMBI_02 - 0x6B7
// ============================================================

void updateKombi02(CanMessage &message)
{
    for (byte i = 0; i < 8; i++)
    {
        message.data[i] = 0x00;
    }

    // KBI_Inhalt_Tank, bits 40..46, liters.
    byte fuel = benchData.fuelLiters;

    if (fuel > 125)
    {
        fuel = 125;
    }

    setBitsIntel(message.data, 40, 7, fuel);

    // KBI_FStatus_Tank, bit 47. Keep zero = normal/valid test state.
    setBitsIntel(message.data, 47, 1, 0);

    // vw_mqb.dbc: KBI_QBit_Aussen_Temp_gef at bit 55 (byte 6 bit 7).
    // Experimental: mark fresh PQ temperature as valid, otherwise invalid.
    const bool freshTemp = pqOutsideLastMs && (millis()-pqOutsideLastMs <= PQ_OUTSIDE_TIMEOUT_MS);
    setBitsIntel(message.data, 55, 1, (mqbTempQualityTestEnabled && freshTemp) ? 1 : 0);

    // KBI_Aussen_Temp_gef, bits 56..63, factor 0.5, offset -50.
    float temp = benchData.outsideTemperatureC;

    if (temp < -50.0) temp = -50.0;
    if (temp > 75.0) temp = 75.0;

    byte rawTemp = (byte)(((temp + 50.0) / 0.5) + 0.5);
    setBitsIntel(message.data, 56, 8, rawTemp);
}


// ============================================================
// EXTENDED DBC MESSAGES
// ============================================================

void sendExtendedVehicleMessages()
{
    unsigned long now = millis();
    if ((now - lastMotor04) >= 100) { lastMotor04 = now; sendMotor04(); }
    if ((now - lastMotor07) >= 500) { lastMotor07 = now; sendMotor07(); }
    if ((now - lastMotor20) >= 100) { lastMotor20 = now; sendMotor20(); }
    if ((now - lastMotor26) >= 500) { lastMotor26 = now; sendMotor26(); }
}

void sendMotor04()
{
    byte d[8] = {0};
    uint16_t oilRaw = extData.oilPressureCentiBar / 4; // 0.04 bar/bit
    if (oilRaw > 250) oilRaw = 250;
    uint16_t rpmRaw = vehicle.engineRpm / 3;           // 3 rpm/bit
    if (rpmRaw > 4094) rpmRaw = 4094;
    uint16_t boostRaw = extData.boostCentiBar;         // 0.01 bar/bit
    if (boostRaw > 510) boostRaw = 510;
    setBitsIntel(d, 16, 8, oilRaw);
    setBitsIntel(d, 24, 12, rpmRaw);
    setBitsIntel(d, 39, 9, boostRaw);
    sendRawCan(0x107, false, 8, d);
}

void sendMotor07()
{
    byte d[8] = {0};
    int16_t iat10 = extData.intakeTempC10;
    int16_t oil10 = extData.oilTempC10;
    int16_t coolant10 = extData.coolantTempC10;
    if (iat10 < -480) iat10 = -480; if (iat10 > 1417) iat10 = 1417;
    if (oil10 < -600) oil10 = -600; if (oil10 > 1920) oil10 = 1920;
    if (coolant10 < -480) coolant10 = -480; if (coolant10 > 1417) coolant10 = 1417;
    byte iatRaw = (byte)(((long)iat10 + 480L) * 4L / 30L);       // 0.75 C/bit, -48
    byte oilRaw = (byte)((oil10 + 600) / 10);                    // 1 C/bit, -60
    byte coolantRaw = (byte)(((long)coolant10 + 480L) * 4L / 30L);
    setBitsIntel(d, 0, 1, 1); setBitsIntel(d, 1, 1, 1); setBitsIntel(d, 2, 1, 1);
    setBitsIntel(d, 8, 8, iatRaw);
    setBitsIntel(d, 16, 8, oilRaw);
    setBitsIntel(d, 24, 8, coolantRaw);
    sendRawCan(0x640, false, 8, d);
}

void sendMotor20()
{
    byte d[8] = {0};
    byte raw = (byte)(((uint16_t)extData.throttlePercent * 10U + 2U) / 4U); // 0.4 %/bit
    setBitsIntel(d, 12, 8, raw);
    setBitsIntel(d, 20, 1, 1); // valid
    sendRawCan(0x121, false, 8, d);
}

void sendMotor26()
{
    byte d[8] = {0};
    byte level = extData.oilLevelPercent;
    if (level > 100) level = 100;
    byte levelRaw = (byte)((level + 6) / 12.5); // 12.5 %/bit, rounded approximately
    if (levelRaw > 8) levelRaw = 8;
    setBitsIntel(d, 12, 1, 1); // WIV display active
    setBitsIntel(d, 13, 1, extData.oilWarning ? 1 : 0);
    setBitsIntel(d, 16, 4, levelRaw);
    setBitsIntel(d, 24, 1, 1); // oil system active
    setBitsIntel(d, 27, 1, vehicle.engineRunning ? 1 : 0);
    setBitsIntel(d, 48, 1, extData.engineWarning ? 1 : 0);
    setBitsIntel(d, 49, 1, extData.mil ? 1 : 0);
    setBitsIntel(d, 56, 1, extData.oilWarning ? 1 : 0);
    setBitsIntel(d, 60, 1, extData.oilWarning ? 1 : 0);
    sendRawCan(0x3C7, false, 8, d);
}

// ============================================================
// CLOCK
// ============================================================

void updateClock()
{
    if (!clockState.running)
    {
        return;
    }

    unsigned long now = millis();

    while ((now - clockState.lastTick) >= 1000)
    {
        clockState.lastTick += 1000;
        incrementClockOneSecond();
    }
}

void incrementClockOneSecond()
{
    clockState.second++;

    if (clockState.second < 60)
    {
        return;
    }

    clockState.second = 0;
    clockState.minute++;

    if (clockState.minute < 60)
    {
        return;
    }

    clockState.minute = 0;
    clockState.hour++;

    if (clockState.hour < 24)
    {
        return;
    }

    clockState.hour = 0;
    clockState.day++;

    if (clockState.day <= daysInMonth(clockState.year, clockState.month))
    {
        return;
    }

    clockState.day = 1;
    clockState.month++;

    if (clockState.month <= 12)
    {
        return;
    }

    clockState.month = 1;
    clockState.year++;
}

bool isLeapYear(uint16_t year)
{
    if ((year % 400) == 0) return true;
    if ((year % 100) == 0) return false;
    return (year % 4) == 0;
}

byte daysInMonth(uint16_t year, byte month)
{
    switch (month)
    {
        case 1:  return 31;
        case 2:  return isLeapYear(year) ? 29 : 28;
        case 3:  return 31;
        case 4:  return 30;
        case 5:  return 31;
        case 6:  return 30;
        case 7:  return 31;
        case 8:  return 31;
        case 9:  return 30;
        case 10: return 31;
        case 11: return 30;
        case 12: return 31;
    }

    return 31;
}


// ============================================================
// MFSW - 0x5BF, GOLF MK7 INFOTAINMENT CAN CAPTURE FORMAT
// ============================================================

void startMfswEvent(byte buttonCode)
{
    unsigned long now = millis();

    mfsw.buttonCode = buttonCode;
    mfsw.releaseAt = now + MFSW_PRESS_TIME_MS;
    mfsw.active = true;
    mfsw.releasePending = true;

    // Send the first press frame immediately.
    sendMfswPressed(buttonCode);
    mfswLastSend = now;

    Serial.print(F("[MFSW] "));
    Serial.print(mfswButtonName(buttonCode));
    Serial.print(F(" (0x"));
    if (buttonCode < 0x10) Serial.print('0');
    Serial.print(buttonCode, HEX);
    Serial.println(')');
}

void updateMfsw()
{
    unsigned long now = millis();

    if ((now - mfswLastSend) < MFSW_PERIOD_MS)
    {
        return;
    }

    mfswLastSend = now;

    if (mfsw.active)
    {
        if ((long)(now - mfsw.releaseAt) < 0)
        {
            // Captured pressed format: XX 00 01 40.
            sendMfswPressed(mfsw.buttonCode);
            return;
        }

        if (mfsw.releasePending)
        {
            // Captured release format: 00 00 01 40.
            sendMfswRelease();
            mfsw.releasePending = false;
            mfsw.active = false;
            return;
        }
    }

    // Captured periodic idle format: 00 00 00 40.
    sendMfswIdle();
}

void sendMfswPressed(byte buttonCode)
{
    byte data[4] = { buttonCode, 0x00, 0x01, 0x40 };
    sendRawCan(0x5BF, false, 4, data);
}

void sendMfswRelease()
{
    byte data[4] = { 0x00, 0x00, 0x01, 0x40 };
    sendRawCan(0x5BF, false, 4, data);
}

void sendMfswIdle()
{
    byte data[4] = { 0x00, 0x00, 0x00, 0x40 };
    sendRawCan(0x5BF, false, 4, data);
}


// ============================================================
// IGNITION
// ============================================================

void setIgnitionOn()
{
    vehicle.terminalS = true;
    vehicle.terminal15 = true;
    vehicle.terminalX = false;
    vehicle.terminal50 = false;
    vehicle.terminal75 = true;

    Serial.println();
    Serial.println(F("======================================"));
    Serial.println(F("IGNITION ON"));
    Serial.println(F("======================================"));

    printState();
}

void setIgnitionOff()
{
    vehicle.terminalS = false;
    vehicle.terminal15 = false;
    vehicle.terminalX = false;
    vehicle.terminal50 = false;
    vehicle.terminal75 = false;

    vehicle.engineRunning = false;
    vehicle.engineRpm = 0;
    vehicle.startStopStatus = 0;
    vehicle.startStopDriverRequest = 0;

    Serial.println();
    Serial.println(F("======================================"));
    Serial.println(F("IGNITION OFF"));
    Serial.println(F("======================================"));

    printState();
}


// ============================================================
// CAN RECEIVE MONITOR
// ============================================================

// Bounded receive processing: CAN bursts must never starve ignition handling.
void monitorCan()
{
    if (!canReady)
    {
        return;
    }

    twai_message_t rx = {};
    uint8_t processed = 0;
    static constexpr uint8_t MQB_RX_BUDGET_PER_LOOP = 48;
    while (processed < MQB_RX_BUDGET_PER_LOOP && twai_receive(&rx, 0) == ESP_OK)
    {
        ++processed;
        canRxCount++;

        bool extended = rx.extd != 0;
        unsigned long id = rx.identifier & 0x1FFFFFFFUL;
        byte len = rx.data_length_code;

        if (len > 8)
        {
            len = 8;
        }

        byte buffer[8] = {0};

        for (byte i = 0; i < len; i++)
        {
            buffer[i] = rx.data[i];
        }

        forwardMqbDiagnostic(id, extended, len, buffer);
        decodeInfotainmentFeedback(id, extended, len, buffer);
        processBcProvider(id, extended, len, buffer);

        if (shouldPrintRxFrame(id, extended))
        {
            printCanFrame("RX", id, extended, len, buffer);
        }
    }
    if (processed == MQB_RX_BUDGET_PER_LOOP) ++mqbRxBudgetFullCount;
}

void decodeInfotainmentFeedback(
    unsigned long id,
    bool extended,
    byte dlc,
    const byte *data
)
{
    if (!extended)
    {
        return;
    }

    if (volumeFeedbackEnabled && id == 0x17333110UL)
    {
        decodeVolumeFeedback(dlc, data);
    }

    // Phone and navigation decoding is kept independent of the generic ASCII
    // decoder because these captures use BAP segmented 0x8x/0x9x + 0xCx/0xDx
    // transport, not only the older B0/F0 text pattern.
    decodePhoneNaviBap(id, dlc, data);

    // FM/RDS station information observed on 0x17333110/11.
    decodeRadioBap(id, dlc, data);

    if (asciiDecoderEnabled)
    {
        decodeAsciiTransport(id, dlc, data);
    }

    if (mediaMetadataEnabled)
    {
        decodeMediaMetadata(id, dlc, data);
    }

    if (vehicleStatusProbeEnabled && vehicleStatusProbeActive)
    {
        decodeVehicleStatusProbe(id, dlc, data);
    }
}

void decodeVolumeFeedback(byte dlc, const byte *data)
{
    if (dlc < 3)
    {
        return;
    }

    // Periodic/event volume property:
    //   3C 52 XX ...
    //   4C 52 XX ...
    if ((data[0] == 0x3C || data[0] == 0x4C) && data[1] == 0x52)
    {
        byte volume = data[2];

        if (!volumeKnown)
        {
            volumeKnown = true;
            lastVolume = volume;

            Serial.print(F("[AUDIO] Volume = "));
            Serial.println(volume);
            return;
        }

        if (volume != lastVolume)
        {
            Serial.print(F("[AUDIO] Volume "));
            Serial.print(lastVolume);
            Serial.print(F(" -> "));
            Serial.println(volume);
            lastVolume = volume;
        }

        return;
    }

    // Observed acknowledgement:
    //   4C 6F 01 00 00 XX
    if (dlc >= 6 && data[0] == 0x4C && data[1] == 0x6F)
    {
        byte volume = data[5];

        if (!volumeAckKnown || volume != lastVolumeAck)
        {
            volumeAckKnown = true;
            lastVolumeAck = volume;

            Serial.print(F("[AUDIO] Volume ACK = "));
            Serial.println(volume);
        }
    }
}

static void resetBapLongMessage(BapLongMessageCapture &msg)
{
    msg.active = false;
    msg.canId = 0;
    msg.functionClass = 0;
    msg.functionId = 0;
    msg.continuationFamily = 0;
    msg.length = 0;
    msg.lastFrameMs = 0;
}

static void appendBapLongBytes(
    BapLongMessageCapture &msg,
    const byte *data,
    byte startIndex,
    byte dlc
)
{
    for (byte i = startIndex; i < dlc; i++)
    {
        if (msg.length >= sizeof(msg.buffer))
        {
            Serial.printf("[PQ AUDIO MQB OVERFLOW] BAP segmented=%u max=%u\n", (unsigned)msg.length, (unsigned)sizeof(msg.buffer));
            break;
        }

        msg.buffer[msg.length++] = data[i];
    }

    msg.lastFrameMs = millis();
}

static void printPrintableRuns(
    const __FlashStringHelper *prefix,
    const byte *buffer,
    uint16_t length
)
{
    bool printedHeader = false;
    byte runStart = 0;
    byte runLength = 0;

    for (byte i = 0; i <= length; i++)
    {
        bool printable =
            i < length &&
            buffer[i] >= 0x20 &&
            buffer[i] <= 0x7E;

        if (printable)
        {
            if (runLength == 0)
            {
                runStart = i;
            }

            runLength++;
            continue;
        }

        if (runLength >= 3)
        {
            if (!printedHeader)
            {
                Serial.print(prefix);
                printedHeader = true;
            }
            else
            {
                Serial.print(F(" | "));
            }

            Serial.print('"');

            for (byte j = 0; j < runLength; j++)
            {
                Serial.write(buffer[runStart + j]);
            }

            Serial.print('"');
        }

        runLength = 0;
    }

    if (printedHeader)
    {
        Serial.println();
    }
}

static void finishPhoneLongMessage()
{
    if (!phoneLongMessage.active)
    {
        return;
    }

    if (phoneLongMessage.functionClass == 0x4A &&
        phoneLongMessage.functionId == 0x17)
    {
        Serial.println(F("[PHONE] Caller/contact data received"));
        printPrintableRuns(
            F("[PHONE] Text: "),
            phoneLongMessage.buffer,
            phoneLongMessage.length
        );
    }

    resetBapLongMessage(phoneLongMessage);
}

static void finishNaviLongMessage()
{
    if (!naviLongMessage.active)
    {
        return;
    }

    if (naviLongMessage.functionClass == 0x4C &&
        naviLongMessage.functionId == 0xAE)
    {
        Serial.println(F("[NAVI] Destination/address data received"));
        printPrintableRuns(
            F("[NAVI] Destination text: "),
            naviLongMessage.buffer,
            naviLongMessage.length
        );
    }
    else if (naviLongMessage.functionClass == 0x4C &&
             (naviLongMessage.functionId == 0x93 || naviLongMessage.functionId == 0x94))
    {
        // MQB 0x93 = CURRENT road, MQB 0x94 = NEXT road. Both use
        // a one-byte string length followed by that many printable characters.
        const uint8_t fn=naviLongMessage.functionId;
        char street[sizeof(pqMqbCurrentStreet)] = {};
        size_t w=0;
        const uint16_t available=naviLongMessage.length;
        if (available >= 2) {
            const uint8_t expected=naviLongMessage.buffer[0];
            if (expected > 0 && expected <= available-1 && expected < sizeof(street)) {
                bool valid=true;
                for (uint8_t i=0;i<expected;i++) {
                    uint8_t c=naviLongMessage.buffer[1+i];
                    if(c < 0x20 || c > 0x7E) { valid=false; break; }
                    street[w++]=(char)c;
                }
                if(!valid) w=0;
            }
        }
        if (w >= 2) {
            char *dst=(fn==0x93)?pqMqbCurrentStreet:pqMqbNextStreet;
            if(strcmp(street,dst)!=0) {
                strncpy(dst,street,sizeof(pqMqbCurrentStreet)-1);
                dst[sizeof(pqMqbCurrentStreet)-1]='\0';
                if(fn==0x93) {
                    pqMqbStreetLastRxMs=millis();
                    pqNaviLiveStreetDueMs=0;
                    ++pqMqbStreetUpdates;
                }
                Serial.printf("[PQ NAVI ROAD] MQB %02X %s='%s'\n",fn,
                    fn==0x93?"CURRENT":"NEXT",dst);
            }
        } else {
            Serial.printf("[PQ NAVI ROAD] MQB %02X incomplete/invalid bytes=%u raw=",fn,(unsigned)available);
            for(uint16_t i=0;i<available && i<24;i++) Serial.printf("%02X%s",naviLongMessage.buffer[i],(i+1<available && i<23)?" ":"");
            Serial.println();
        }
    }

    resetBapLongMessage(naviLongMessage);
}

void decodePhoneNaviBap(unsigned long id, byte dlc, const byte *data)
{
    if (dlc == 0)
    {
        return;
    }

    unsigned long now = millis();

    if (phoneLongMessage.active &&
        (now - phoneLongMessage.lastFrameMs) > BAP_LONG_MESSAGE_TIMEOUT_MS)
    {
        finishPhoneLongMessage();
    }

    if (naviLongMessage.active &&
        (now - naviLongMessage.lastFrameMs) > BAP_LONG_MESSAGE_TIMEOUT_MS)
    {
        finishNaviLongMessage();
    }

    if (id == 0x17332810UL || id == 0x17332811UL)
    {
        handlePhoneBap(id, dlc, data);
        return;
    }

    if (id == 0x17333210UL || id == 0x17333211UL)
    {
        handleNaviBap(id, dlc, data);
        return;
    }
}

void handlePhoneBap(unsigned long id, byte dlc, const byte *data)
{
    // Short property/status frames.
    if (dlc >= 3 && data[0] == 0x4A)
    {
        if (data[1] == 0x21)
        {
            byte active = data[2];

            if (active != lastPhoneActiveFlag)
            {
                lastPhoneActiveFlag = active;

                Serial.print(F("[PHONE] Call present/active flag = "));
                Serial.println(active);

                if (active == 0x01)
                {
                    Serial.println(F("[PHONE] Call session present"));
                }
                else if (active == 0x00)
                {
                    Serial.println(F("[PHONE] No active call"));
                }
            }

            return;
        }

        if (data[1] == 0x19)
        {
            Serial.print(F("[PHONE] Call transition 0x19 = 0x"));
            if (data[2] < 0x10) Serial.print('0');
            Serial.println(data[2], HEX);
            return;
        }
    }

    // Segmented BAP start frames. Captures use 0x80/0x90 variants.
    if ((data[0] & 0xF0) == 0x80 || (data[0] & 0xF0) == 0x90)
    {
        if (dlc < 4 || data[2] != 0x4A)
        {
            return;
        }

        if (phoneLongMessage.active)
        {
            finishPhoneLongMessage();
        }

        resetBapLongMessage(phoneLongMessage);
        phoneLongMessage.active = true;
        phoneLongMessage.canId = id;
        phoneLongMessage.functionClass = data[2];
        phoneLongMessage.functionId = data[3];
        phoneLongMessage.continuationFamily =
            ((data[0] & 0xF0) == 0x90) ? 0xD0 : 0xC0;
        phoneLongMessage.lastFrameMs = millis();

        appendBapLongBytes(phoneLongMessage, data, 4, dlc);

        if (data[3] == 0x16 && dlc >= 5)
        {
            byte state = data[4];

            if (state != lastPhoneCallState)
            {
                lastPhoneCallState = state;

                Serial.print(F("[PHONE] Call state 0x16 = 0x"));
                if (state < 0x10) Serial.print('0');
                Serial.println(state, HEX);

                // Capture-derived state labels. Keep raw state in output because
                // sub-state meaning is not yet fully proven.
                if ((state & 0xF0) == 0x10)
                {
                    Serial.println(F("[PHONE] Incoming/ringing state"));
                }
                else if ((state & 0xF0) == 0x20)
                {
                    Serial.println(F("[PHONE] Call answered/active transition"));
                }
                else if ((state & 0xF0) == 0x40)
                {
                    Serial.println(F("[PHONE] Disconnect/hangup transition"));
                }
                else if (state == 0x00)
                {
                    Serial.println(F("[PHONE] Call state idle"));
                }
            }
        }

        // Some messages are short enough to contain everything in the first
        // frame. Finish only known fixed-state messages; text messages wait for
        // Cx/Dx continuations or timeout.
        if (data[3] == 0x16)
        {
            finishPhoneLongMessage();
        }

        return;
    }

    // Only accept continuation frames belonging to this transfer family.
    //
    // Capture-derived transport behavior:
    //   0x8x start -> Cx continuation
    //   0x9x start -> Dx continuation
    //
    // A previous decoder accepted both families. During caller-name transfer
    // this inserted an unrelated C1 00 00... frame between "THU" and "IS",
    // producing "THU" instead of "THUIS".
    if (phoneLongMessage.active &&
        id == phoneLongMessage.canId &&
        (data[0] & 0xF0) == phoneLongMessage.continuationFamily)
    {
        appendBapLongBytes(phoneLongMessage, data, 1, dlc);
        return;
    }
}

void handleNaviBap(unsigned long id, byte dlc, const byte *data)
{
    // Compass source probe only: do not equate the MQB function numbers to
    // the PQ Navigation_SD function catalogue without a matching CAN capture.
    if(dlc>=3 && data[0]==0x4C && data[1]==0x90) {
        ++pqMqbCompassProbeCount;
        if(dlc>=5) {
            // Deliberately unmodified MQB fct 0x90 payload -> PQ fct 0x10.
            // Experimental: this tests whether these three bytes share encoding.
            if(!pqNaviHeadingValid || memcmp(pqNaviHeading,data+2,3)!=0) {
                memcpy(pqNaviHeading,data+2,3);
                pqNaviHeadingLastRxMs=millis();
                pqNaviHeadingValid=true;
                pqNaviLiveNextMs=0;
            } else pqNaviHeadingLastRxMs=millis();
        }
        if(pqMqbCompassProbeCount<=12 || pqMqbCompassProbeCount%100==0) {
            Serial.printf("[PQ NAVI COMPASS PROBE] MQB id=%08lX raw=",id);
            for(byte i=0;i<dlc;i++) Serial.printf("%02X%s",data[i],i+1<dlc?" ":"\n");
        }
    }
    // Route/navigation state candidate captured on 0x17333210.
    if (dlc >= 3 && data[0] == 0x4C)
    {
        if (data[1] == 0x95)
        {
            byte active = data[dlc - 1];

            if (active != lastNaviRouteActive)
            {
                lastNaviRouteActive = active;

                Serial.print(F("[NAVI] Route state 0x95 = 0x"));
                if (active < 0x10) Serial.print('0');
                Serial.println(active, HEX);

                if (active != 0x00)
                {
                    Serial.println(F("[NAVI] Route guidance appears active"));
                }
                else
                {
                    Serial.println(F("[NAVI] Route guidance appears stopped"));
                }
            }

            return;
        }

        if (data[1] == 0x91 ||
            data[1] == 0x92 ||
            data[1] == 0x98)
        {
            Serial.print(F("[NAVI] State/reset field 0x"));
            if (data[1] < 0x10) Serial.print('0');
            Serial.print(data[1], HEX);
            Serial.print(F(": "));

            for (byte i = 2; i < dlc; i++)
            {
                if (data[i] < 0x10) Serial.print('0');
                Serial.print(data[i], HEX);
                if (i + 1 < dlc) Serial.print(' ');
            }

            Serial.println();
            return;
        }
    }

    // Segmented navigation text/application data.
    if ((data[0] & 0xF0) == 0x80 || (data[0] & 0xF0) == 0x90)
    {
        if (dlc < 4)
        {
            return;
        }

        if (data[2] != 0x4C && data[2] != 0x3C)
        {
            return;
        }

        if (naviLongMessage.active)
        {
            finishNaviLongMessage();
        }

        resetBapLongMessage(naviLongMessage);
        naviLongMessage.active = true;
        naviLongMessage.canId = id;
        naviLongMessage.functionClass = data[2];
        naviLongMessage.functionId = data[3];
        naviLongMessage.continuationFamily =
            ((data[0] & 0xF0) == 0x90) ? 0xD0 : 0xC0;
        naviLongMessage.lastFrameMs = millis();

        appendBapLongBytes(naviLongMessage, data, 4, dlc);

        if (data[2] == 0x4C && data[3] == 0x94)
        {
            Serial.println(F("[NAVI] Road/street text update"));
        }
        else if (data[2] == 0x4C && data[3] == 0xAE)
        {
            Serial.println(F("[NAVI] Destination/address update"));
        }

        // Non-text short frames do not need to remain open.
        if (!((data[2] == 0x4C && (data[3] == 0x93 || data[3] == 0x94)) ||
              (data[2] == 0x4C && data[3] == 0xAE)))
        {
            finishNaviLongMessage();
        }

        return;
    }

    if (naviLongMessage.active &&
        id == naviLongMessage.canId &&
        (data[0] & 0xF0) == naviLongMessage.continuationFamily)
    {
        appendBapLongBytes(naviLongMessage, data, 1, dlc);

        // Finalization happens on timeout or at the next segmented start.
        return;
    }
}


void decodeAsciiTransport(unsigned long id, byte dlc, const byte *data)
{
    if (dlc == 0)
    {
        return;
    }

    // Limit the automatic decoder to the infotainment extended-ID family.
    // This prevents random printable bytes on unrelated buses from flooding
    // the serial monitor.
    if ((id & 0xFFFF0000UL) != 0x17330000UL)
    {
        return;
    }

    // Start of a segmented text message observed in the captures.
    // Known layout example:
    //   B0 0B 4A 11 0A 47 61 6C
    //                ^^ expected text length
    //                   "Gal"
    if ((data[0] & 0xF0) == 0xB0 && dlc >= 6)
    {
        asciiMessageActive = true;
        asciiActiveId = id;
        pqMqbChannel=data[2]; pqMqbIndex=data[3];
        pqMqbTextLength=0;
        pqMqbTextBuffer[0]='\0';
        asciiExpectedLength = data[4];
        asciiPrintedLength = 0;

        if (id == 0x17332810UL)
        {
            Serial.print(F("[PHONE/TEXT] \""));
        }
        else
        {
            Serial.print(F("[TEXT 0x"));
            Serial.print(id, HEX);
            Serial.print(F(" ch=0x"));
            if (data[2] < 0x10) Serial.print('0');
            Serial.print(data[2], HEX);
            Serial.print(F(" idx=0x"));
            if (data[3] < 0x10) Serial.print('0');
            Serial.print(data[3], HEX);
            Serial.print(F("] \""));
        }

        printAsciiPayload(data, 5, dlc);

        if (asciiExpectedLength > 0 &&
            asciiPrintedLength >= asciiExpectedLength)
        {
            Serial.println('"');
            if(asciiActiveId==0x17333111UL || asciiActiveId==0x17333110UL ||
               asciiActiveId==0x17333211UL || asciiActiveId==0x17333210UL)
                pqAudioCompleteAscii(asciiActiveId,pqMqbChannel,pqMqbIndex);
            asciiMessageActive = false;
        }

        return;
    }

    // Continuation frames observed as F0, F1, F2 ...
    if (asciiMessageActive &&
        id == asciiActiveId &&
        (data[0] & 0xF0) == 0xF0)
    {
        printAsciiPayload(data, 1, dlc);

        if (asciiExpectedLength > 0 &&
            asciiPrintedLength >= asciiExpectedLength)
        {
            Serial.println('"');
            if(asciiActiveId==0x17333111UL || asciiActiveId==0x17333110UL ||
               asciiActiveId==0x17333211UL || asciiActiveId==0x17333210UL)
                pqAudioCompleteAscii(asciiActiveId,pqMqbChannel,pqMqbIndex);
            asciiMessageActive = false;
        }

        return;
    }
}

void printAsciiPayload(const byte *data, byte startIndex, byte dlc)
{
    for (byte i = startIndex; i < dlc; i++)
    {
        if (asciiExpectedLength > 0 &&
            asciiPrintedLength >= asciiExpectedLength)
        {
            break;
        }

        byte value = data[i];

        // Zero is commonly padding / string termination.
        if (value == 0x00)
        {
            if (asciiMessageActive)
            {
                Serial.println('"');
                if(asciiActiveId==0x17333111UL || asciiActiveId==0x17333110UL ||
                   asciiActiveId==0x17333211UL || asciiActiveId==0x17333210UL)
                    pqAudioCompleteAscii(asciiActiveId,pqMqbChannel,pqMqbIndex);
                asciiMessageActive = false;
            }
            return;
        }

        if (value >= 0x20 && value <= 0x7E)
        {
            if(pqMqbTextLength<sizeof(pqMqbTextBuffer)-1)
                pqMqbTextBuffer[pqMqbTextLength++]=(char)value;
            Serial.write(value);
        }
        else
        {
            // Preserve the position without dumping binary control bytes.
            Serial.print('.');
        }

        asciiPrintedLength++;
    }
}



static bool isAsciiDigitByte(byte value)
{
    return value >= '0' && value <= '9';
}

static void trimAsciiRun(char *text)
{
    size_t len = strlen(text);

    while (len > 0 && text[len - 1] == ' ')
    {
        text[--len] = '\0';
    }

    size_t start = 0;
    while (text[start] == ' ')
    {
        start++;
    }

    if (start > 0)
    {
        memmove(text, text + start, strlen(text + start) + 1);
    }
}

static bool looksLikeFmFrequency(const char *value)
{
    // Captures contain values such as 95.5, 99.0, 101.2, 103.7, 104.6.
    // Keep this deliberately conservative so normal RDS text is not
    // accidentally labelled as a frequency.
    size_t len = strlen(value);
    if (len < 4 || len > 6)
    {
        return false;
    }

    bool dotSeen = false;
    byte digitCount = 0;

    for (size_t i = 0; i < len; i++)
    {
        if (value[i] == '.')
        {
            if (dotSeen)
            {
                return false;
            }
            dotSeen = true;
            continue;
        }

        if (value[i] < '0' || value[i] > '9')
        {
            return false;
        }

        digitCount++;
    }

    return dotSeen && digitCount >= 3;
}

// Capture-confirmed RADIO long-message fallback: each printable field is
// length-prefixed; 0x48/0x49/0x4A label the Title/Artist/Album fields.
// Unlike printPrintableRuns(), do not count the length byte or next field
// tag as part of the displayed string.
// v0.5.9.4: decode the SAME grammar as tryPrintMediaMetadata().
// [titleLen] title 48 [00 00] [artistLen] artist 49 [albumLen] album 4A
// Previous parser erroneously treated 0x48/0x49 as optional PREFIXES.
static bool pqDecodeRadioTriplet(const byte *b, uint16_t n) {
    if(!b || n<7) return false;
    uint16_t p=0;
    const uint8_t tl=b[p++];
    if(!tl || tl>64 || p+tl+4>n) return false;
    const uint16_t tp=p; p+=tl;
    if(b[p++]!=0x48) return false;
    // OEM capture permits two zero bytes between title and artist length.
    for(uint8_t i=0;i<2 && p<n && b[p]==0x00;i++) ++p;
    if(p>=n) return false;
    const uint8_t al=b[p++];
    if(al>64 || p+al+2>n) return false;
    const uint16_t ap=p; p+=al;
    if(b[p++]!=0x49 || p>=n) return false;
    const uint8_t ll=b[p++];
    if(ll>64 || p+ll>=n) return false;
    const uint16_t lp=p; p+=ll;
    if(b[p]!=0x4A) return false;
    // Ensure these really are text fields, not coincidental binary markers.
    for(uint16_t i=tp;i<tp+tl;i++) if(b[i]<0x20 || b[i]>0x7E) return false;
    for(uint16_t i=ap;i<ap+al;i++) if(b[i]<0x20 || b[i]>0x7E) return false;
    for(uint16_t i=lp;i<lp+ll;i++) if(b[i]<0x20 || b[i]>0x7E) return false;
    char title[65]={},artist[65]={},album[65]={};
    memcpy(title,b+tp,tl); memcpy(artist,b+ap,al); memcpy(album,b+lp,ll);
    if (!title[0] || !artist[0] || !album[0]) return false;
    // PQ transport currently caps each string at 30 bytes. Preserve the
    // full decoded strings in debug output and clip only to storage capacity.
    const bool changed=strcmp(pqAudioLiveStation,title)!=0 ||
        strcmp(pqAudioArtist,artist)!=0 || strcmp(pqAudioAlbum,album)!=0;
    strncpy(pqAudioLiveStation,title,sizeof(pqAudioLiveStation)-1);
    pqAudioLiveStation[sizeof(pqAudioLiveStation)-1]=0;
    strncpy(pqAudioArtist,artist,sizeof(pqAudioArtist)-1);
    pqAudioArtist[sizeof(pqAudioArtist)-1]=0;
    strncpy(pqAudioAlbum,album,sizeof(pqAudioAlbum)-1);
    pqAudioAlbum[sizeof(pqAudioAlbum)-1]=0;
    pqAudioHasMetadata=true;
    pqAudioHasValidTitle=true;
    pqAudioRecoveryAttempts=0;
    pqAudioLoadingQueued=false;
    pqAudioTitleCandidate[0]=0;
    pqAudioCandidateDueMs=0;
    pqAudioFullMetadataRxMs=millis();
    if(changed) { pqAudioLivePending=true; pqAudioLiveDueMs=millis(); }
    Serial.printf("[PQ AUDIO RADIO TRIPLET] title='%s' artist='%s' album='%s' changed=%d queued=%d\n",
                  title,artist,album,(int)changed,(int)pqAudioLivePending);
    return true;
}

static void finishRadioLongMessage()
{
    if (!radioLongMessage.active)
    {
        return;
    }

    if (radioLongMessage.functionClass == 0x4C &&
        radioLongMessage.functionId == 0x55)
    {
        // A valid typed title/artist/album triplet can begin with a perfectly
        // printable title. Always attempt the complete grammar FIRST; the
        // larger v0.5.9.6 station buffer otherwise masks these messages.
        if (pqDecodeRadioTriplet(radioLongMessage.buffer, radioLongMessage.length)) {
            resetBapLongMessage(radioLongMessage);
            return;
        }
        char station[96] = {0};
        char frequency[12] = {0};

        // Capture-derived 0x55 layout:
        //   byte 0      = station/RDS name length
        //   bytes 1..N = station/RDS name
        //
        // Examples:
        //   03 68 72 31       -> "hr1"
        //   06 70 6C 61 6E 65 74 -> "planet"
        byte nameLength = radioLongMessage.buffer[0];

        if (nameLength > 0 &&
            nameLength < sizeof(station) &&
            (uint16_t)(1U + nameLength) <= radioLongMessage.length)
        {
            bool validName = true;

            for (byte i = 0; i < nameLength; i++)
            {
                byte value = radioLongMessage.buffer[1 + i];

                if (value < 0x20 || value > 0x7E)
                {
                    validName = false;
                    break;
                }

                station[i] = (char)value;
            }

            station[nameLength] = '\0';

            if (!validName)
            {
                station[0] = '\0';
            }
        }

        // Frequency is also present as printable ASCII later in the same
        // payload. Search only after the station-name field, so bytes such as
        // 0x44 in the binary structure cannot become part of the station name.
        byte searchStart = 1;
        if (nameLength < radioLongMessage.length)
        {
            searchStart = 1 + nameLength;
        }

        for (byte i = searchStart; i < radioLongMessage.length; )
        {
            if (radioLongMessage.buffer[i] < 0x20 ||
                radioLongMessage.buffer[i] > 0x7E)
            {
                i++;
                continue;
            }

            char run[20] = {0};
            byte out = 0;

            while (i < radioLongMessage.length &&
                   radioLongMessage.buffer[i] >= 0x20 &&
                   radioLongMessage.buffer[i] <= 0x7E &&
                   out < sizeof(run) - 1)
            {
                run[out++] = (char)radioLongMessage.buffer[i++];
            }

            run[out] = '\0';
            trimAsciiRun(run);

            if (looksLikeFmFrequency(run))
            {
                strncpy(frequency, run, sizeof(frequency) - 1);
                break;
            }
        }

        if (station[0] != '\0' && strcmp(station,"Not Provided") != 0)
        {
            // The 0x55 station-name field can also contain a track title.
            // In this case the complete artist/album triplet may not exist.
            Serial.printf("[PQ AUDIO SOURCE 55] title='%s' originalLen=%u; separate artist/album not guaranteed\n",
                station,(unsigned)nameLength);
            // A track title may arrive as the standalone RADIO Station field before
            // the 0x48/0x49/0x4A metadata triplet. Do not lock it out forever.
            // Existing full metadata wins if it has the same title.
            if (strncmp(pqAudioLiveStation,station,sizeof(pqAudioLiveStation)-1)!=0 &&
                strncmp(pqAudioTitleCandidate,station,sizeof(pqAudioTitleCandidate)-1)!=0) {
                strncpy(pqAudioTitleCandidate,station,sizeof(pqAudioTitleCandidate)-1);
                pqAudioTitleCandidate[sizeof(pqAudioTitleCandidate)-1]='\0';
                pqAudioCandidateSeenMs=millis();
                pqAudioCandidateDueMs=millis()+PQ_AUDIO_TITLE_GRACE_MS;
                Serial.printf("[PQ AUDIO CANDIDATE] title='%s' bytes=%u%s (wait for triplet)\n",
                    pqAudioTitleCandidate,(unsigned)nameLength,
                    nameLength>=sizeof(pqAudioTitleCandidate)?" TRUNCATED_FOR_PQ":"");
            }
            Serial.print(F("[RADIO] Station: "));
            Serial.println(station);
        }

        if (frequency[0] != '\0')
        {
            strncpy(pqAudioLiveFrequency,frequency,sizeof(pqAudioLiveFrequency)-1);
            pqAudioLiveFrequency[sizeof(pqAudioLiveFrequency)-1]='\0';
            Serial.print(F("[RADIO] Frequency: "));
            Serial.print(frequency);
            Serial.println(F(" MHz"));
        }

        if (station[0] == '\0' && frequency[0] == '\0')
        {
            // Complete metadata can arrive here without any [MEDIA UPDATE].
            // Decode and queue it immediately; retain printable debug output.
            if(!pqDecodeRadioTriplet(radioLongMessage.buffer,radioLongMessage.length)) {
                Serial.printf("[PQ AUDIO TRIPLET MISS] id=%08lX bytes=%u (raw follows)\n",
                    (unsigned long)radioLongMessage.canId,(unsigned)radioLongMessage.length);
                const uint16_t count=min((int)radioLongMessage.length,160);
                for(byte j=0;j<count;j++) Serial.printf("%02X ",radioLongMessage.buffer[j]);
                Serial.println();
            }
            printPrintableRuns(
                F("[RADIO] Text: "),
                radioLongMessage.buffer,
                radioLongMessage.length
            );
        }
    }

    resetBapLongMessage(radioLongMessage);
}

void decodeRadioBap(unsigned long id, byte dlc, const byte *data)
{
    if ((id != 0x17333110UL && id != 0x17333111UL) || dlc == 0)
    {
        return;
    }

    unsigned long now = millis();

    if (radioLongMessage.active &&
        (now - radioLongMessage.lastFrameMs) > BAP_LONG_MESSAGE_TIMEOUT_MS)
    {
        finishRadioLongMessage();
    }

    // 0x4C 0x50 changes with the selected FM station/preset.
    // In the capture the final byte increments 01,02,03,... while switching
    // between hr1, hr2, hr3, hr4, FFH, planet, etc.
    if (id == 0x17333111UL &&
        dlc >= 3 &&
        data[0] == 0x4C &&
        data[1] == 0x50)
    {
        byte index = data[dlc - 1];

        if (index != lastRadioPresetIndex)
        {
            lastRadioPresetIndex = index;
            Serial.print(F("[RADIO] Preset/index: "));
            Serial.println(index);
        }

        return;
    }

    // Related radio context/status. Meaning is not yet proven, so retain the
    // raw value without assigning a stronger label.
    if (id == 0x17333110UL &&
        dlc >= 4 &&
        (data[0] & 0xF0) == 0x80 &&
        data[2] == 0x4C &&
        data[3] == 0x56)
    {
        Serial.print(F("[RADIO] Context 0x56:"));
        for (byte i = 4; i < dlc; i++)
        {
            Serial.print(' ');
            if (data[i] < 0x10) Serial.print('0');
            Serial.print(data[i], HEX);
        }
        Serial.println();
        return;
    }

    // FM/RDS station information: segmented BAP function 0x55.
    // Captured examples:
    //   hr1    + 99.0 MHz
    //   hr2    + 95.5 MHz
    //   hr3    + 101.2 MHz
    //   FFH    + 103.7 MHz
    //   planet + 104.6 MHz
    if ((data[0] & 0xF0) == 0x80 || (data[0] & 0xF0) == 0x90)
    {
        if (dlc < 4 || data[2] != 0x4C || data[3] != 0x55)
        {
            return;
        }

        if (radioLongMessage.active)
        {
            finishRadioLongMessage();
        }

        resetBapLongMessage(radioLongMessage);
        radioLongMessage.active = true;
        radioLongMessage.canId = id;
        radioLongMessage.functionClass = data[2];
        radioLongMessage.functionId = data[3];
        radioLongMessage.continuationFamily =
            ((data[0] & 0xF0) == 0x90) ? 0xD0 : 0xC0;
        radioLongMessage.lastFrameMs = now;

        appendBapLongBytes(radioLongMessage, data, 4, dlc);
        return;
    }

    if (radioLongMessage.active &&
        id == radioLongMessage.canId &&
        (data[0] & 0xF0) == radioLongMessage.continuationFamily)
    {
        appendBapLongBytes(radioLongMessage, data, 1, dlc);
        return;
    }
}


void decodeMediaMetadata(unsigned long id, byte dlc, const byte *data)
{
    if (id != 0x17333111UL || dlc == 0)
    {
        return;
    }

    unsigned long now = millis();

    // Drop an incomplete old transfer if the sender went quiet.
    if (mediaMessageActive && (now - mediaLastFrameMs) > 300UL)
    {
        resetMediaMetadata();
    }

    // Start frame observed for media metadata.
    // Header bytes 0..3 are transport/application information.
    // Payload starts at byte 4.
    if (data[0] == 0x90 && dlc >= 5)
    {
        resetMediaMetadata();
        mediaMessageActive = true;
        mediaExpectedSequence = 0;
        mediaLastFrameMs = now;

        appendMediaBytes(data, 4, dlc);
        tryPrintMediaMetadata();
        return;
    }

    // Continuation frames D0, D1, D2 ...
    if (mediaMessageActive && (data[0] & 0xF0) == 0xD0)
    {
        byte sequence = data[0] & 0x0F;

        // Normally sequential. If a frame is repeated, ignore it.
        // If a sequence is skipped, abandon this transfer rather than
        // printing corrupt metadata.
        if (sequence < mediaExpectedSequence)
        {
            return;
        }

        if (sequence != mediaExpectedSequence)
        {
            resetMediaMetadata();
            return;
        }

        mediaExpectedSequence++;
        mediaLastFrameMs = now;

        appendMediaBytes(data, 1, dlc);
        tryPrintMediaMetadata();
        return;
    }
}

void resetMediaMetadata()
{
    mediaMessageActive = false;
    mediaBufferLength = 0;
    mediaExpectedSequence = 0;
    mediaLastFrameMs = 0;
}

void appendMediaBytes(const byte *data, byte startIndex, byte dlc)
{
    for (byte i = startIndex; i < dlc; i++)
    {
        if (mediaBufferLength >= sizeof(mediaBuffer))
        {
            Serial.printf("[PQ AUDIO MQB OVERFLOW] media=%u max=%u frame dropped\n", (unsigned)mediaBufferLength, (unsigned)sizeof(mediaBuffer));
            resetMediaMetadata();
            return;
        }

        mediaBuffer[mediaBufferLength++] = data[i];
    }
}

void printMediaField(
    const __FlashStringHelper *label,
    const byte *data,
    byte len
)
{
    Serial.print(label);
    Serial.print(F(": "));

    for (byte i = 0; i < len; i++)
    {
        byte value = data[i];

        if (value >= 0x20 && value <= 0x7E)
        {
            Serial.write(value);
        }
        else
        {
            Serial.print('.');
        }
    }

    Serial.println();
}

// PQ radio BAP observed on 0x66C in previous Polo captures:
// Capture 20261026-131346: 0x80 [length] 4C 55 ...
// followed by 0xC0, 0xC1, ... seven data bytes each.
// Both 0x80/0xC0 and 0x90/0xD0 occur in OEM captures; meaning must be validated.
// Source field meaning for the third string remains tentative. This is a lab
// encoder, not a confirmed drop-in replacement for original 5F initialization.
// Independent of USB: queued CAN transport state declared globally above.
void sendPqMediaText(const byte *title, byte titleLen, const byte *artist, byte artistLen,
                     const byte *album, byte albumLen)
{
    if (!pqMediaEnabled || !pqTxEnabled || !pqReady || !simulateGatewayEnabled) {
        ++pqMediaBlockedCount;
        if (pqMediaBlockedCount <= 3 || (pqMediaBlockedCount % 25) == 0)
            Serial.printf("[PQ MEDIA] Not sent: enabled=%d pqtx=%d ready=%d gateway=%d; use pqmedia status\n",
                          pqMediaEnabled,pqTxEnabled,pqReady,simulateGatewayEnabled);
        return;
    }
    // Maximum reconstructed transport payload: header, 3 length-prefixed strings, trailer.
    // Limit output to a single sequence family (0xD0..0xDF), conservatively.
    byte payload[108] = {};
    uint8_t n = 0;
    payload[n++] = 0x4C; payload[n++] = 0x55;
    // Use explicit capped lengths so a long title never overflows the frame buffer.
    const uint8_t a = min((int)artistLen, 30);
    const uint8_t t = min((int)titleLen, 30);
    const uint8_t l = min((int)albumLen, 30);
    payload[n++] = a;
    for (uint8_t i = 0; i < a; ++i) payload[n++] = artist[i];
    payload[n++] = t;
    for (uint8_t i = 0; i < t; ++i) payload[n++] = title[i];
    payload[n++] = l;
    for (uint8_t i = 0; i < l; ++i) payload[n++] = album[i];
    payload[n++] = 0x01; payload[n++] = 0x00; payload[n++] = 0x00;
    if (n > 108) { ++pqMediaRejectCount; return; }
    // Non-blocking transport: serialized in updatePqMediaTx(), not in CAN RX.
    if (pqMediaPending) { ++pqMediaRejectCount; return; }
    memcpy(pqMediaQueued,payload,n);
    pqMediaQueuedLength=n;
    pqMediaQueuedOffset=0;
    pqMediaQueuedSequence=0;
    pqMediaPending=true;
    pqMediaNextMs=millis();
}

void updatePqMediaTx() {
    if (!pqMediaPending || pqRadioBootActive) return; // never interleave BAP segmented transfers with startup
    if (!pqMediaEnabled || !pqTxEnabled || !pqReady || !simulateGatewayEnabled) {
        pqMediaPending=false; ++pqMediaBlockedCount; return;
    }
    const uint32_t now=millis();
    if ((int32_t)(now - pqMediaNextMs)<0) return;
    uint8_t d[8]={};
    uint8_t dlc=0, chunk=0;
    if (pqMediaQueuedOffset==0) {
        // KiSim BAP framing: 0x8000|application_data_length (excluding BAP header),
        // then the 2-byte BAP header, then the FIRST FOUR data bytes.
        // pqMediaQueued[0..1] = 4C 55 (LSG 0x31, Status fct 0x15).
        if (pqMediaQueuedLength < 2) { pqMediaPending=false; ++pqMediaRejectCount; return; }
        const uint16_t applicationLength = pqMediaQueuedLength - 2;
        d[0] = 0x80 | ((applicationLength >> 8) & 0x0F);
        d[1] = applicationLength & 0xFF;
        chunk = min((int)applicationLength, 4);
        memcpy(d+2, pqMediaQueued, 2);  // BAP header
        memcpy(d+4, pqMediaQueued+2, chunk);
        dlc = 4 + chunk;
        chunk += 2; // consumed bytes from queued buffer, including BAP header
    } else {
        if (pqMediaQueuedSequence>=16) {pqMediaPending=false; ++pqMediaRejectCount;return;}
        d[0]=0xC0 | pqMediaQueuedSequence;
        chunk=min((int)(pqMediaQueuedLength-pqMediaQueuedOffset),7);
        memcpy(d+1,pqMediaQueued+pqMediaQueuedOffset,chunk);
        dlc=1+chunk;
    }
    if (!sendPqFrame(0x66C,dlc,d)) {
        pqMediaPending=false; ++pqMediaRejectCount; ++pqAudioTxAbortCount;
        Serial.printf("[PQ AUDIO TX FAIL] id=66C fragment=%u reject=%lu\n",(unsigned)pqMediaQueuedSequence,(unsigned long)pqMediaRejectCount);
        // Force a retry of the current metadata on a subsequent pass.
        pqAudioLivePending=true;
        pqAudioLiveLastSent[0]='\0';
        pqAudioLiveDueMs=now+600UL;
        return;
    }
    pqMediaQueuedOffset += chunk;
    if (pqMediaQueuedOffset>=pqMediaQueuedLength) {
        pqMediaPending=false; ++pqMediaTxCount; ++pqAudioTxCompleteCount;
        Serial.printf("[PQ AUDIO TX DONE] 0x66C fragments=%u total=%lu\n",(unsigned)(pqMediaQueuedSequence+1),(unsigned long)pqAudioTxCompleteCount);
    } else {
        if (pqMediaQueuedOffset!=chunk) ++pqMediaQueuedSequence;
        pqMediaNextMs=now+3;
    }
}

void tryPrintMediaMetadata()
{
    if (!mediaMessageActive || mediaBufferLength < 2)
    {
        return;
    }

    // Observed payload grammar:
    //
    //   [titleLen] [title...]
    //   48 00 00
    //   [artistLen] [artist...]
    //   49
    //   [albumLen] [album...]
    //   4A ...
    //
    // Do not print until all three complete strings and the final 0x4A
    // marker are present.

    byte pos = 0;

    byte titleLen = mediaBuffer[pos++];

    if (titleLen == 0 || titleLen > 64)
    {
        return;
    }

    if ((unsigned int)pos + titleLen > mediaBufferLength)
    {
        return;
    }

    byte titlePos = pos;
    pos += titleLen;

    if ((unsigned int)pos + 4 > mediaBufferLength)
    {
        return;
    }

    if (mediaBuffer[pos] != 0x48)
    {
        // Different 0x90 message type on the same CAN ID.
        // Keep collecting, but do not interpret it as media metadata.
        return;
    }

    pos++;

    // In the captured stream two zero bytes follow field marker 0x48.
    if (mediaBuffer[pos] == 0x00) pos++;
    if (pos < mediaBufferLength && mediaBuffer[pos] == 0x00) pos++;

    if (pos >= mediaBufferLength)
    {
        return;
    }

    byte artistLen = mediaBuffer[pos++];

    if (artistLen > 64)
    {
        return;
    }

    if ((unsigned int)pos + artistLen > mediaBufferLength)
    {
        return;
    }

    byte artistPos = pos;
    pos += artistLen;

    if ((unsigned int)pos + 2 > mediaBufferLength)
    {
        return;
    }

    if (mediaBuffer[pos++] != 0x49)
    {
        return;
    }

    byte albumLen = mediaBuffer[pos++];

    if (albumLen > 64)
    {
        return;
    }

    if ((unsigned int)pos + albumLen > mediaBufferLength)
    {
        return;
    }

    byte albumPos = pos;
    pos += albumLen;

    if (pos >= mediaBufferLength)
    {
        return;
    }

    if (mediaBuffer[pos] != 0x4A)
    {
        return;
    }

    Serial.println();
    ++pqMediaDecodedCount;
    Serial.println(F("[MEDIA UPDATE]"));
    printMediaField(F("Title "), &mediaBuffer[titlePos], titleLen);
    printMediaField(F("Artist"), &mediaBuffer[artistPos], artistLen);
    printMediaField(F("Album "), &mediaBuffer[albumPos], albumLen);
    Serial.println();
    // MQB layout title/artist/album; PQ observed 0x66C layout artist/title/third.
    // Do not transmit unless both pqmedia and pqtx were enabled by operator.
    if (pqRadioReplayEnabled && pqRadioLastConfigMs == 0) sendPqRadioSetup(true);
    // Preserve the verified three-field decoding, but serialize through the live queue.
    // Prevent a transient Bluetooth device label from overwriting active music metadata:
    // only complete typed 0x48/0x49/0x4A triplets are accepted.
    if (titleLen>0 && titleLen<sizeof(pqAudioLiveStation)) {
        memcpy(pqAudioLiveStation,&mediaBuffer[titlePos],titleLen);
        pqAudioLiveStation[titleLen]='\0';
        const size_t artistN=min((size_t)artistLen,sizeof(pqAudioArtist)-1);
        memcpy(pqAudioArtist,&mediaBuffer[artistPos],artistN);
        pqAudioArtist[artistN]='\0';
        const size_t albumN=min((size_t)albumLen,sizeof(pqAudioAlbum)-1);
        memcpy(pqAudioAlbum,&mediaBuffer[albumPos],albumN);
        pqAudioAlbum[albumN]='\0';
        pqAudioHasMetadata=(artistLen>0 && albumLen>0);
        pqAudioHasValidTitle=true;
        if (pqAudioHasMetadata) pqAudioRecoveryAttempts=0;
        pqAudioFullMetadataRxMs=pqAudioHasMetadata ? millis() : 0;
        pqAudioTitleCandidate[0]='\0';
        pqAudioCandidateDueMs=0;
        pqAudioLoadingQueued=false;
        // Structured triplet supersedes the boot placeholder and phone labels immediately.
        pqAudioLivePending=true;
        pqAudioLiveLastSent[0]='\0';
        pqAudioLiveDueMs=millis();
        Serial.printf("[PQ AUDIO META] title='%s' artist='%s' album='%s' queued\n",pqAudioLiveStation,pqAudioArtist,pqAudioAlbum);
    }

    resetMediaMetadata();
}



const __FlashStringHelper *mfswButtonName(byte code)
{
    switch (code)
    {
        case MFSW_RIGHT_MENU:  return F("Right");
        case MFSW_LEFT_MENU:   return F("Left");
        case MFSW_UP:          return F("Up");
        case MFSW_DOWN:        return F("Down");
        case MFSW_OK:          return F("OK");
        case MFSW_VOLUME_UP:   return F("Volume +");
        case MFSW_VOLUME_DOWN: return F("Volume -");
        case MFSW_NEXT:        return F("Next track");
        case MFSW_PREVIOUS:    return F("Previous track");
        case MFSW_VOICE:       return F("Voice");
        case MFSW_PHONE:       return F("Phone");
    }

    return F("Unknown");
}

void printCompactExtFrame(
    const __FlashStringHelper *prefix,
    unsigned long id,
    byte dlc,
    const byte *data
)
{
    Serial.print(prefix);
    Serial.print(F(" 0x"));
    Serial.print(id, HEX);
    Serial.print(F("  "));

    for (byte i = 0; i < dlc; i++)
    {
        if (data[i] < 0x10) Serial.print('0');
        Serial.print(data[i], HEX);

        if (i + 1 < dlc)
        {
            Serial.print(' ');
        }
    }

    Serial.println();
}

void armVehicleStatusProbe(const __FlashStringHelper *reason)
{
    if (!vehicleStatusProbeEnabled)
    {
        return;
    }

    vehicleStatusProbeActive = true;
    vehicleStatusProbeUntil = millis() + VEHICLE_STATUS_PROBE_MS;

    Serial.println();
    Serial.print(F("[STATUS PROBE] "));
    Serial.println(reason);
}

void decodeVehicleStatusProbe(unsigned long id, byte dlc, const byte *data)
{
    unsigned long now = millis();

    if ((long)(now - vehicleStatusProbeUntil) >= 0)
    {
        vehicleStatusProbeActive = false;
        Serial.println(F("[STATUS PROBE] done"));
        Serial.println();
        return;
    }

    if (dlc == 0)
    {
        return;
    }

    // Candidate status data is expected on the Infotainment extended family.
    // Skip known audio/media/text channels so the probe stays useful.
    if ((id & 0xFFFF0000UL) != 0x17330000UL)
    {
        return;
    }

    if (id == 0x17333110UL ||
        id == 0x17333111UL ||
        id == 0x17332810UL)
    {
        return;
    }

    byte type = data[0];

    // Favor complete property/application frames and segmented-message starts.
    // Continuation-only traffic is intentionally suppressed.
    if (type == 0x30 ||
        type == 0x38 ||
        type == 0x39 ||
        type == 0x3A ||
        type == 0x3C ||
        type == 0x3D ||
        type == 0x4C ||
        (type & 0xF0) == 0x80 ||
        (type & 0xF0) == 0x90)
    {
        printCompactExtFrame(F("[STATUS]"), id, dlc, data);
    }
}



void sendBcConfig()
{
    // Capture-derived BC_MFA / logical channel 0x27 BAP_Config.
    //
    // MIB request:
    //   0x17332700  19 C2
    //
    // Provider response captured on:
    //   0x17332710  39 C2 03 00 27 00 03 03
    const byte response[8] =
    {
        0x39, 0xC2,
        0x03, 0x00,
        0x27, 0x00,
        0x03, 0x03
    };

    sendRawCan(0x17332710UL, true, 8, response);
    bcLastConfigMs = millis();

    Serial.println(
        F("[BC 0x27 TX] BAP_Config 39 C2 03 00 27 00 03 03")
    );
}


void sendBcFunctionList()
{
    // Capture-derived FunctionList for provider 0x27.
    //
    // Captured response:
    //   80 08 39 C3 38 07 F8 00
    //   C0 00 00 00 00
    const byte startFrame[8] =
    {
        0x80, 0x08,
        0x39, 0xC3,
        0x38, 0x07,
        0xF8, 0x00
    };

    const byte continuation[5] =
    {
        0xC0, 0x00, 0x00, 0x00, 0x00
    };

    sendRawCan(0x17332710UL, true, 8, startFrame);
    delay(10);
    sendRawCan(0x17332710UL, true, 5, continuation);
    bcLastFunctionListMs = millis();

    Serial.println(F("[BC 0x27 TX] FunctionList"));
}


void sendBcHeartbeatConfig()
{
    // Capture-derived HeartbeatConfig:
    //   0x17332710  39 C4 0A
    const byte response[3] =
    {
        0x39, 0xC4, 0x0A
    };

    sendRawCan(0x17332710UL, true, 3, response);
    bcLastHeartbeatMs = millis();

    Serial.println(F("[BC 0x27 TX] HeartbeatConfig 39 C4 0A"));
}


void sendBcTripDistance()
{
    // Experimental only.
    //
    // The old 0x0F-based 43 F9 reply is NOT considered valid for provider
    // 0x27. Keep this function disabled until a real 0x27 request/response
    // for the desired trip property has been identified in the capture.
    Serial.println(
        F("[BC 0x27] Trip-data reply not sent: function mapping not confirmed")
    );
}


void updateBcProviderManagement()
{
    if (!bcProviderEnabled)
    {
        return;
    }

    unsigned long now = millis();

    // Initial advertisement during MIB startup/discovery.
    if (bcStartupSequencePending)
    {
        sendBcConfig();
        delay(20);

        sendBcFunctionList();
        delay(20);

        sendBcHeartbeatConfig();

        bcStartupSequencePending = false;
        return;
    }

    // Capture-derived cyclic provider management.
    if ((unsigned long)(now - bcLastConfigMs) >= BC_CONFIG_INTERVAL_MS)
    {
        sendBcConfig();
    }

    if ((unsigned long)(now - bcLastHeartbeatMs) >= BC_HEARTBEAT_INTERVAL_MS)
    {
        sendBcHeartbeatConfig();
    }

    if ((unsigned long)(now - bcLastFunctionListMs) >= BC_FUNCTION_LIST_INTERVAL_MS)
    {
        sendBcFunctionList();
    }
}


// ============================================================
// BC_MFA (LSG 0x0F) CAPTURE-EXACT TRIP SNAPSHOT LAB
// ============================================================
// These frames reproduce three captured trip objects, including their
// transport segmentation. The displayed values were correlated with
// Polo 6C photos, but vehicle-status warnings use other services.
// This is an experimental open-loop bench stimulus, NOT a complete BAP
// provider. It does not yet handle Get, Config, FunctionList or ACKs.
void sendBcMfa0fSnapshot()
{
    struct SnapshotFrame { byte dlc; byte data[8]; };
    static const SnapshotFrame frames[] = {
        // FCT 0x18: Since Start, 11.0 l/100km, 3.4 km, 9 min, 21 km/h.
        {8, {0xB0,0x12,0x33,0xD8,0x6E,0x00,0x00,0xFF}},
        {8, {0xF0,0xFF,0x00,0x22,0x00,0x00,0x00,0x00}},
        {8, {0xF1,0x09,0x00,0x00,0x00,0xD2,0x00,0x00}},
        // FCT 0x19: Long Term, 6.6 l/100km, 4830.5 km, 5903 min, 49 km/h.
        {8, {0x90,0x12,0x33,0xD9,0x42,0x00,0x00,0xFF}},
        {8, {0xD0,0xFF,0x00,0xB1,0xBC,0x00,0x00,0x00}},
        {8, {0xD1,0x0F,0x17,0x00,0x00,0xEA,0x01,0x00}},
        // FCT 0x1A: Since Refuel, 7.6 l/100km, 42.2 km, 72 min, 35 km/h.
        {8, {0xA0,0x12,0x33,0xDA,0x4C,0x00,0x00,0xFF}},
        {8, {0xE0,0xFF,0x00,0xA6,0x01,0x00,0x00,0x00}},
        {8, {0xE1,0x48,0x00,0x00,0x00,0x5E,0x01,0x00}}
    };
    for (size_t i = 0; i < sizeof(frames)/sizeof(frames[0]); ++i)
    {
        if (!simulateGatewayEnabled || !bcMfa0fEnabled) return;
        if (sendRawCan(0x17330F10UL, true, frames[i].dlc, frames[i].data))
            bcMfa0fFrameCount++;
        // Preserve a small inter-frame gap and service CAN receive queue.
        delay(3);
    }
}

void updateBcMfa0f()
{
    if (!bcMfa0fEnabled || !simulateGatewayEnabled) return;
    unsigned long now = millis();
    if (now - bcMfa0fLastSendMs >= BC_MFA_0F_PERIOD_MS)
    {
        bcMfa0fLastSendMs = now;
        sendBcMfa0fSnapshot();
    }
}

void updateBcTripData()
{
    // Deliberately disabled for BC_MFA 0x27 until the actual trip property
    // request/response mapping has been reconstructed.
    if (!bcProviderEnabled || !bcTripTestEnabled)
    {
        return;
    }

    unsigned long now = millis();

    if ((unsigned long)(now - bcTripLastSend) < BC_TRIP_INTERVAL_MS)
    {
        return;
    }

    bcTripLastSend = now;
    sendBcTripDistance();
}


void processBcProvider(
    unsigned long id,
    bool extended,
    byte dlc,
    const byte *data
)
{
    if (!bcProviderEnabled ||
        !extended ||
        id != 0x17332700UL ||
        dlc < 2)
    {
        return;
    }

    Serial.print(F("[BC 0x27 RX] "));

    for (byte i = 0; i < dlc; i++)
    {
        if (data[i] < 0x10)
        {
            Serial.print('0');
        }

        Serial.print(data[i], HEX);

        if (i + 1 < dlc)
        {
            Serial.print(' ');
        }
    }

    Serial.println();

    // Standard BAP Get requests observed for logical channel 0x27.
    //
    // Request header for this provider is 0x19.
    if (data[0] == 0x19 && data[1] == 0xC2)
    {
        sendBcConfig();
        return;
    }

    if (data[0] == 0x19 && data[1] == 0xC3)
    {
        sendBcFunctionList();
        return;
    }

    if (data[0] == 0x19 && data[1] == 0xC4)
    {
        sendBcHeartbeatConfig();
        return;
    }

    // Do not guess application-function replies yet.
    // Log all other requests so the next MIB action can be mapped directly
    // against the known-good gateway capture.
    Serial.println(F("[BC 0x27] Unhandled request"));
}


bool shouldPrintRxFrame(unsigned long id, bool extended)
{
    switch (monitorMode)
    {
        case MONITOR_OFF:
        case MONITOR_TX:
            return false;

        case MONITOR_RX:
        case MONITOR_ALL:
            return true;

        case MONITOR_DIAG:
            return extended;
    }

    return false;
}

void printCanFrame(
    const char *direction,
    unsigned long id,
    bool extended,
    byte dlc,
    const byte *data
)
{
    Serial.print(millis());
    Serial.print(F(" ms  "));
    Serial.print(direction);
    Serial.print(F("  "));

    if (extended)
    {
        Serial.print(F("EXT  0x"));
    }
    else
    {
        Serial.print(F("STD  0x"));
    }

    if (!extended)
    {
        if (id < 0x100) Serial.print('0');
        if (id < 0x10)  Serial.print('0');
    }

    Serial.print(id, HEX);
    Serial.print(F("  ["));
    Serial.print(dlc);
    Serial.print(F("]  "));

    for (byte i = 0; i < dlc; i++)
    {
        if (data[i] < 0x10)
        {
            Serial.print('0');
        }

        Serial.print(data[i], HEX);

        if (i < (dlc - 1))
        {
            Serial.print(' ');
        }
    }

    Serial.println();
}


// ============================================================
// SERIAL INPUT
// ============================================================

String serialBuffer = "";

void processSerial()
{
    while (Serial.available())
    {
        char c = Serial.read();

        if (c == '\r')
        {
            continue;
        }

        if (c == '\n')
        {
            serialBuffer.trim();

            if (serialBuffer.length() > 0)
            {
                Serial.print(F("[COM] > "));
                Serial.println(serialBuffer);
                processCommand(serialBuffer);
            }

            serialBuffer = "";
        }
        else
        {
            if (serialBuffer.length() < 192)
                serialBuffer += c;
            else
            {
                Serial.println(F("[COM] command too long, discarding line"));
                serialBuffer = "";
                while (Serial.available()) { if (Serial.read() == '\n') break; }
            }
        }
    }
}


// ============================================================
// SERIAL COMMAND PROCESSOR
// ============================================================

void processCommand(String command)
{
    command.trim();
    command.toLowerCase();

    if(command == "pqphone trace on" || command == "pqphone trace off") {
        pqPhoneTraceEnabled=(command=="pqphone trace on");
        Serial.printf("[PQ PHONE KI] trace %s; passive only, no CAN transmission\n",pqPhoneTraceEnabled?"ON":"OFF");return;
    }
    if(command == "pqphone trace reset") {
        pqPhoneTraceRx=0;pqPhoneTraceLong=0;pqPhoneTraceLastMs=0;pqPhoneTraceLastFn=0xFF;
        for(uint8_t i=0;i<64;i++) pqPhoneTraceFunctionCount[i]=0;
        Serial.println(F("[PQ PHONE KI] counters reset"));return;
    }
    if(command == "pqphone trace status") {
        Serial.printf("[PQ PHONE KI] enabled=%u rx=%lu long=%lu lastFn=%02X session=%u sessionReq=%lu sessionTx=%lu sessionErr=%lu\n",
          (unsigned)pqPhoneTraceEnabled,(unsigned long)pqPhoneTraceRx,(unsigned long)pqPhoneTraceLong,
          (unsigned)pqPhoneTraceLastFn,(unsigned)pqPhoneSessionEnabled,(unsigned long)pqPhoneSessionRequestCount,
          (unsigned long)pqPhoneSessionResponseCount,(unsigned long)pqPhoneSessionTxErrors);
        Serial.print(F("[PQ PHONE KI] fct counts:"));
        for(uint8_t i=0;i<64;i++) if(pqPhoneTraceFunctionCount[i]) Serial.printf(" %02X=%lu",i,(unsigned long)pqPhoneTraceFunctionCount[i]);
        Serial.println();return;
    }
    if(command == "pqphone uifix on" || command == "pqphone uifix off") {
        pqPhoneUiFixEnabled=(command=="pqphone uifix on");
        pqPhonePageRequested=false;
        pqPhonePageTransferActive=false;
        pqPhoneD3ReplyPending=false;
        Serial.printf("[PQ PHONE UI] experiment %s\n",pqPhoneUiFixEnabled?"ON":"OFF");
        return;
    }
    if(command == "pqphone page refresh") {
        if(pqPhoneOemKeepaliveEnabled && pqPhoneUiFixEnabled) {
            pqPhonePageRequested=true;
            Serial.println(F("[PQ PHONE UI] page 1 display refresh queued"));
        } else Serial.println(F("[PQ PHONE UI] activate pqphone oem on and pqphone uifix on first"));
        return;
    }
    if(command == "pqphone uifix status") {
        Serial.printf("[PQ PHONE UI] enabled=%d page=%u lastReqMs=%lu d3Tx=%lu d4Tx=%lu d5Rx=%lu\n",
            (int)pqPhoneUiFixEnabled,(unsigned)pqPhoneCurrentPage,
            (unsigned long)pqPhoneLastPageRequestMs,(unsigned long)pqPhoneD3ReplyCount,
            (unsigned long)pqPhonePageTransferCount,(unsigned long)pqPhonePageRequestCount);
        return;
    }
    if(command == "pqphone oem on") {
        pqPhoneOemAutoEnabled=true;
        pqPhoneSessionEnabled=false;
        pqMusicFunctionReplayEnabled=true;
        pqMusicAutoReplayEnabled=true;
        pqPhoneProbeEnabled=false;
        pqPhoneOemKeepaliveEnabled=false;
        pqPhoneOemD7Pending=false;
        pqPhoneD3ReplyPending=false;
        pqPhonePageRequested=false;
        pqPhonePageTransferActive=false;
        pqPhoneOemMenuEnabled=true;
        pqPhoneOemMenuActive=false;
        pqPhoneOemMenuStep=0;
        pqPhoneOemMenuDue=millis()+1500;
        Serial.println(F("[PQ PHONE OEM] QUEUED: full PQ25 phone session + display text; does NOT replace Navi/Audio FunctionLists"));
        return;
    }
    if(command == "pqphone oem off") {
        pqPhoneOemAutoEnabled=false;
        pqPhoneOemMenuEnabled=false;pqPhoneOemMenuActive=false;
        pqPhoneOemKeepaliveEnabled=false; pqPhoneOemD7Pending=false; pqPhoneOemSegmentPending=false;
        Serial.println(F("[PQ PHONE OEM] OFF"));return;
    }
    if(command == "canhealth" || command == "bridgehealth") {
        printMqbCanHealth();
        return;
    }
    if(command == "pqphone oem status") {
        Serial.printf("[PQ PHONE OEM] enabled=%d active=%d frame=%u/%u tx=%lu errors=%lu runs=%lu\n",
         (int)pqPhoneOemMenuEnabled,(int)pqPhoneOemMenuActive,(unsigned)pqPhoneOemMenuStep,
         (unsigned)pqPhoneOemMenuCount,(unsigned long)pqPhoneOemMenuSent,
         (unsigned long)pqPhoneOemMenuErrors,(unsigned long)pqPhoneOemMenuRuns);
         Serial.printf("[PQ PHONE KEEPALIVE] enabled=%u step=%u/%u sent=%lu errors=%lu d7Tx=%lu pending=%u\n",
             (unsigned)pqPhoneOemKeepaliveEnabled,(unsigned)pqPhoneOemKeepaliveStep,
             (unsigned)pqPhoneKeepaliveFrameCount,(unsigned long)pqPhoneOemKeepaliveTx,
             (unsigned long)pqPhoneOemKeepaliveErr,(unsigned long)pqPhoneOemD7Tx,
             (unsigned)pqPhoneOemD7Pending);return;
    }
    if(command == "pqphone session on") {
        Serial.println(F("[PQ PHONE SESSION] BLOCKED v27: replaces critical 66F FunctionList and removes Navi. Use pqphone oem on instead."));
        return;
        // legacy session left unreachable for reference

        pqPhoneSessionEnabled=true;
        pqPhoneTraceEnabled=true; // Instrument requests during opt-in session experiment.
        pqPhoneProbeEnabled=false;
        // Keep shared music engine alive for 0x66C Radio and 0x67D NAVI.
        pqMusicFunctionReplayEnabled=true;
        pqMusicAutoReplayEnabled=true;
        pqMusicPendingMask=(pqMusicPendingMask & 0x06) | 0x06;
        if(pqMusicActiveGroup==0) pqMusicActiveGroup=-1;
        pqMusicAutoPending=false;
        pqPhoneSessionPending=0x13; // C1 GetAll + C2 + C3
        pqPhoneSessionC1Step=0;
        pqPhoneSessionListStep=0;pqPhoneSessionNextMs=millis()+250;
        Serial.println(F("[PQ PHONE SESSION] ON: only 66F replaced, 66C Radio + 67D NAVI maintained"));return;
    }
    if(command == "pqphone session off") {
        pqPhoneSessionEnabled=false;pqPhoneSessionPending=0;pqPhoneSessionListStep=0;pqPhoneSessionC1Step=0;
        pqMusicFunctionReplayEnabled=true; pqMusicAutoReplayEnabled=true;
        pqMusicPendingMask |= 0x01; // Restore OEM 66F group for next scheduler pass.
        Serial.println(F("[PQ PHONE SESSION] OFF; restore normal boot with pqmusic on / pqmusic auto on"));return;
    }
    if(command == "pqphone session status") {
        Serial.printf("[PQ PHONE SESSION] enabled=%u pending=%02X req=%lu tx=%lu err=%lu flStep=%u\n",
          (unsigned)pqPhoneSessionEnabled,(unsigned)pqPhoneSessionPending,(unsigned long)pqPhoneSessionRequestCount,
          (unsigned long)pqPhoneSessionResponseCount,(unsigned long)pqPhoneSessionTxErrors,(unsigned)pqPhoneSessionListStep);return;
    }
    if(command == "pqphone on" || command == "pqphone init" || command == "pqphone off") {
        if(pqPhoneSessionEnabled && command!="pqphone off") { Serial.println(F("[PQ PHONE] session mode active; use pqphone session off first")); return; }
        pqPhoneProbeEnabled=(command != "pqphone off");
        pqPhoneTransferActive=false;
        pqPhoneProbeStep=0; pqPhoneProbeNextMs=millis()+250UL;
        Serial.printf("[PQ PHONE INIT] %s; OEM capture one-shot, no simulated pairing/call\n",pqPhoneProbeEnabled?"QUEUED":"OFF");
        return;
    }
    if(command == "pqphone status") {
        Serial.printf("[PQ PHONE INIT] queued=%u active=%u sent=%lu errors=%lu step=%u/%u runs=%lu ignition=%u gateway=%u\n",
            (unsigned)pqPhoneProbeEnabled,(unsigned)pqPhoneTransferActive,(unsigned long)pqPhoneProbeSent,
            (unsigned long)pqPhoneProbeErrors,(unsigned)pqPhoneProbeStep,(unsigned)pqPhoneBootCount,
            (unsigned long)pqPhoneProbeRuns,(unsigned)pqIgnitionState,(unsigned)simulateGatewayEnabled);
        return;
    }
    if (command == "pqmonitor off") { pqMonitorMode=0; Serial.println(F("[PQ MON] OFF")); return; }
    if (command == "pqmonitor all" || command == "pqmonitor changes") {
        pqMonitorMode = command == "pqmonitor all" ? 1 : 2;
        resetPqMonitorHistory();
        Serial.printf("[PQ MON] %s; filter=%s; format=PQCSV,t_ms,id,dlc,hexbytes\n",
                      pqMonitorMode == 1 ? "ALL" : "CHANGES", pqMonitorFilterId==0xFFFF?"ALL":"SINGLE ID");
        return;
    }
    if (command == "pqmonitor filter off") {
        pqMonitorFilterId=0xFFFF; resetPqMonitorHistory();
        Serial.println(F("[PQ MON] ID filter OFF")); return;
    }
    if (command.startsWith("pqmonitor filter ")) {
        String hex = command.substring(17); hex.trim();
        if (hex.startsWith("0x")) hex.remove(0,2);
        if (hex.length()==0 || hex.length()>3) { Serial.println(F("Use: pqmonitor filter <3-digit hex ID|off>")); return; }
        for (unsigned i=0;i<hex.length();++i) if (!isxdigit((unsigned char)hex[i])) {
            Serial.println(F("Invalid hex CAN ID")); return;
        }
        unsigned long v = strtoul(hex.c_str(), nullptr, 16);
        if (v>0x7FF) { Serial.println(F("Only standard 11-bit PQ IDs supported")); return; }
        pqMonitorFilterId=(uint16_t)v; resetPqMonitorHistory();
        Serial.printf("[PQ MON] Filter ID 0x%03X\n",pqMonitorFilterId); return;
    }
    if (command == "pqmonitor status") {
        Serial.printf("[PQ MON] mode=%u filter=0x%03X printed=%lu unchanged=%lu slotsFull=%lu pqTx=%d\n",
                      pqMonitorMode,pqMonitorFilterId,(unsigned long)pqMonitorPrinted,
                      (unsigned long)pqMonitorUnchanged,(unsigned long)pqMonitorOverflow,pqTxEnabled); return;
    }
    if(command == "pqtext status") { Serial.printf("[PQ AUDIO TEST] enabled=%u pending=%u queued=%lu mediaTX=%lu rejects=%lu naviFct16=%lu\n", (unsigned)pqTextTestEnabled,(unsigned)pqTextTestPending,(unsigned long)pqTextTestAttempts,(unsigned long)pqMediaTxCount,(unsigned long)pqMediaRejectCount,(unsigned long)pqNaviFct16Requests);return; }
    if(command == "pqtext on" || command == "pqtext off") { pqTextTestEnabled=(command=="pqtext on"); if(!pqTextTestEnabled) pqTextTestPending=false; Serial.printf("[PQ AUDIO TEST] %s\n",pqTextTestEnabled?"ON":"OFF");return; }
    if(command == "pqtext test" || command == "pqaudio test") {pqTextTestEnabled=true; pqTextTestPending=true; pqTextTestDueMs=millis(); Serial.println(F("[PQ AUDIO KISIM] one-shot experiment queued (BAP fct=0x15); disable with pqtext off"));return;}
    if (command == "pqaudio live on" || command == "pqaudio live off") {
        pqAudioLiveEnabled=(command=="pqaudio live on");
        if (pqAudioLiveEnabled && pqAudioLiveStation[0]) {pqAudioLivePending=true;pqAudioLiveLastSent[0]='\0';pqAudioLiveDueMs=millis();}
        Serial.printf("[PQ AUDIO LIVE] %s\n",pqAudioLiveEnabled?"ON":"OFF");return;
    }
    if (command == "pqaudio live status") {
        Serial.printf("[PQ AUDIO LIVE] enabled=%u pending=%u station='%s' freq='%s' last='%s' updates=%lu rejects=%lu asciiAccepted=%lu asciiIgnored=%lu\n",
           (unsigned)pqAudioLiveEnabled,(unsigned)pqAudioLivePending,pqAudioLiveStation,pqAudioLiveFrequency,
           pqAudioLiveLastSent,(unsigned long)pqAudioLiveUpdates,(unsigned long)pqAudioLiveFailed,
           (unsigned long)pqAudioAsciiAccepted,(unsigned long)pqAudioAsciiIgnored);return;
    }
    if(command == "pqnavi live on" || command == "pqnavi live off") {
        pqNaviLiveEnabled=(command=="pqnavi live on");
        pqNaviLiveStreetFrameCount=0;
        pqNaviLiveStreetDueMs=0;
        Serial.printf("[PQ NAVI LIVE] %s\n",pqNaviLiveEnabled?"ON":"OFF"); return;
    }
    if(command == "pqnavi live status") {
        Serial.printf("[PQ NAVI LIVE] enabled=%u street='%s' streetSent=%lu compass=%02X %02X %02X compassValid=%u compassSent=%lu errors=%lu\n",
            (unsigned)pqNaviLiveEnabled,pqMqbCurrentStreet,(unsigned long)pqNaviLiveStreetSent,
            pqNaviHeading[0],pqNaviHeading[1],pqNaviHeading[2],(unsigned)pqNaviHeadingValid,
            (unsigned long)pqNaviLiveHeadingSent,(unsigned long)pqNaviLiveErrors);return;
    }
    if(command == "pqnavi props on" || command == "pqnavi props off") {
       pqNaviPropertiesEnabled=(command=="pqnavi props on");
       pqNaviPropertyNextMs=0;
       Serial.printf("[PQ NAVI PROP] %s\n",pqNaviPropertiesEnabled?"ON":"OFF");return;
    }
    if(command == "pqnavi street status") {
        Serial.printf("[PQ NAVI STREET] road='%s' ageMs=%lu updates=%lu; PQ TX=NOT_MAPPED\n",
            pqMqbCurrentStreet,(unsigned long)(pqMqbStreetLastRxMs?millis()-pqMqbStreetLastRxMs:0),
            (unsigned long)pqMqbStreetUpdates);
        Serial.printf("[PQ NAVI COMPASS] MQB candidate frames=%lu; auto heading=AWAITING_MAPPING\n",
            (unsigned long)pqMqbCompassProbeCount);
        return;
    }
    if(command == "pqnavi props status") {
       Serial.printf("[PQ NAVI PROP] enabled=%u tx=%lu errors=%lu step=%u\n",
          (unsigned)pqNaviPropertiesEnabled,(unsigned long)pqNaviPropertyTx,
          (unsigned long)pqNaviPropertyErrors,(unsigned)pqNaviPropertyStep);return;
    }
    if (command == "pqnavi recover on" || command == "pqnavi recover off") {
        pqNaviRecoveryEnabled=(command=="pqnavi recover on");
        if(!pqNaviRecoveryEnabled) pqNaviRecoveryPending=false;
        Serial.printf("[PQ NAVI RECOVERY] %s\n",pqNaviRecoveryEnabled?"ON":"OFF");return;
    }
    if (command == "pqnavi recover status") {
        Serial.printf("[PQ NAVI RECOVERY] enabled=%u pending=%u requests=%lu recovered=%lu last=%lu\n",
            (unsigned)pqNaviRecoveryEnabled,(unsigned)pqNaviRecoveryPending,(unsigned long)pqNaviFct16Requests,
            (unsigned long)pqNaviRecoveryCount,(unsigned long)pqNaviRecoveryLastMs);return;
    }
    if(command == "pqnavi status") {Serial.printf("[PQ NAVI] fct16 requests=%lu; no undocumented heartbeat injected\n",(unsigned long)pqNaviFct16Requests);return;}
    if(command == "pqbap smart status") { Serial.printf("[PQ BAP SMART] trace=%u req=%lu audio=%lu\n",(unsigned)pqBapSmartTrace,(unsigned long)pqBapSmartRequests,(unsigned long)pqBapSmartAudioRequests); return; }
    if(command == "pqbap smart on" || command == "pqbap smart off") { pqBapSmartTrace=(command=="pqbap smart on"); Serial.printf("[PQ BAP SMART] %s\n",pqBapSmartTrace?"ON":"OFF"); return; }
    if(command == "pqstate status") { Serial.printf("[PQ STATE] enabled=%d index=%u sent=%lu errors=%lu\n",pqOemStateReplayEnabled,pqOemStateIndex,(unsigned long)pqOemStateSent,(unsigned long)pqOemStateErrors); return; }
    if(command == "pqstate on" || command == "pqstate off") { pqOemStateReplayEnabled=(command=="pqstate on"); Serial.printf("[PQ STATE] %s\n",pqOemStateReplayEnabled?"ON":"OFF"); return; }
    if(command == "autodiag status") { Serial.printf("[AUTO DIAG] enabled=%d summary=10s tempTrace=%d musicTX=%lu musicErr=%lu tempTXok=%lu tempTXfail=%lu\n",autoDiagEnabled,mqbKombi02TraceEnabled,(unsigned long)pqMusicSent,(unsigned long)pqMusicFailed,(unsigned long)autoDiagMqbTempOk,(unsigned long)autoDiagMqbTempFail);return; }
    if(command == "autodiag on" || command == "autodiag off") { autoDiagEnabled=(command=="autodiag on"); Serial.printf("[AUTO DIAG] %s\n",autoDiagEnabled?"ON":"OFF");return; }
    if (command == "pqbap on" || command == "pqbap off") { pqBapTraceEnabled=(command=="pqbap on"); Serial.printf("[PQ BAP] Trace %s; logs RX/TX 66C/66F/67C/67D; no automatic guessed responses\n",pqBapTraceEnabled?"ON":"OFF"); return; }
    if (command == "pqbapreply on" || command == "pqbapreply off") {
        pqBapReplyEnabled=(command=="pqbapreply on");
        if(!pqBapReplyEnabled) pqBapReplyCount=0,pqBapReplyHead=pqBapReplyTail=0;
        Serial.printf("[PQ BAP REPLY] %s\n",pqBapReplyEnabled?"ENABLED":"DISABLED");return;
    }
    if (command == "pqbapreply status") {
        Serial.printf("[PQ BAP REPLY] enabled=%u pending=%u queued=%lu sent=%lu errors=%lu boot=%u media=%u\n",
            pqBapReplyEnabled,pqBapReplyCount,(unsigned long)pqBapReplyQueued,
            (unsigned long)pqBapReplySent,(unsigned long)pqBapReplyErrors,pqRadioBootActive,pqMediaPending);return;
    }
    if (command == "pqbap status") { Serial.printf("[PQ BAP] trace=%d rx=%lu tx=%lu last_mfa=%03X/0x%02X at=%lu (ms)\n",pqBapTraceEnabled,(unsigned long)pqBapRxCounter,(unsigned long)pqBapTxCounter,pqBapLastRequestId,pqBapLastRequestHeader,(unsigned long)pqBapLastRequestMs); return; }
    if (command == "pqtemp on" || command == "pqtemp off") { pqOutsideFollow=(command=="pqtemp on"); if(pqOutsideFollow) pqOutsideLastRaw=0; Serial.printf("[PQ TEMP] 0x527 forwarding %s\n",pqOutsideFollow?"ON":"OFF"); return; }
    if(command == "pqmusic status") { Serial.printf("[PQ MUSIC] enabled=%d auto=%d auto_pending=%d runs=%lu pending=0x%02X active=%d sent=%lu errors=%lu\n",pqMusicFunctionReplayEnabled,pqMusicAutoReplayEnabled,pqMusicAutoPending,(unsigned long)pqMusicAutoRuns,pqMusicPendingMask,pqMusicActiveGroup,(unsigned long)pqMusicSent,(unsigned long)pqMusicFailed); return; }
    if(command == "pqmusic auto on") { pqMusicAutoReplayEnabled=true; Serial.println(F("[PQ MUSIC AUTO] ON (on next ignition cycle)")); return; }
    if(command == "pqmusic auto off") { pqMusicAutoReplayEnabled=false; pqMusicAutoPending=false; Serial.println(F("[PQ MUSIC AUTO] OFF")); return; }
    if(command == "pqmusic replay") { if(!simulateGatewayEnabled){Serial.println(F("[PQ MUSIC] gateway OFF"));return;} pqMusicPendingMask |= 0x07; Serial.println(F("[PQ MUSIC] all three lists queued")); return; }
    if(command == "pqmusic on") { pqMusicFunctionReplayEnabled=true; Serial.println(F("[PQ MUSIC] OEM FunctionList request-replay ON")); return; }
    if(command == "pqmusic off") { pqMusicFunctionReplayEnabled=false; pqMusicPendingMask=0;pqMusicActiveGroup=-1;Serial.println(F("[PQ MUSIC] OFF"));return; }
    if(command == "mqbtemp quality on") { mqbTempQualityTestEnabled=true; Serial.println(F("[MQB TEMP] DBC quality bit test ON"));return; }
    if(command == "mqbtemp quality off") { mqbTempQualityTestEnabled=false; Serial.println(F("[MQB TEMP] quality bit test OFF"));return; }
    if(command == "mqbtemp status") { Serial.printf("[MQB TEMP] txlog=%d pqtemp=%.1fC raw=%02X quality_test=%d\n",mqbKombi02TraceEnabled,benchData.outsideTemperatureC,pqOutsideLastRaw,mqbTempQualityTestEnabled); return; }
    if(command == "mqbtemp on") { mqbKombi02TraceEnabled=true; Serial.println(F("[MQB TEMP] TX log ON"));return; }
    if(command == "mqbtemp off") { mqbKombi02TraceEnabled=false; Serial.println(F("[MQB TEMP] TX log OFF"));return; }
    if (command == "pqtemp status") { const unsigned long age=pqOutsideLastMs?millis()-pqOutsideLastMs:0; Serial.printf("[PQ TEMP] enabled=%d seen=%lu raw=0x%02X temp=%.1f C age_ms=%lu fresh=%d tx=0x6B7 via existing scheduler\n",pqOutsideFollow,(unsigned long)pqOutsideCount,pqOutsideLastRaw,benchData.outsideTemperatureC,age,(bool)(pqOutsideLastMs && age<=PQ_OUTSIDE_TIMEOUT_MS)); return; }
    if(command == "pqwake status") {
        Serial.printf("[PQ WAKE] known=%u ignition=%u gateway=%u shutdown=%u last531=%02X age531=%lums light470=%02X lightEvents=%lu\n",
            (unsigned)pqIgnitionKnown,(unsigned)pqIgnitionState,(unsigned)simulateGatewayEnabled,
            (unsigned)mibShutdownPending,(unsigned)pqLast531Raw,
            (unsigned long)(pqLast531?millis()-pqLast531:0),(unsigned)pqLightRaw,
            (unsigned long)pqLightWakeEvents);
        return;
    }
    if(command == "pqnavi roads") {
        Serial.printf("[PQ NAVI ROADS] current(93)='%s' next(94)='%s' sent=%lu\n",
            pqMqbCurrentStreet,pqMqbNextStreet,(unsigned long)pqNaviLiveStreetSent);
        return;
    }
    if (command == "pqradio on") { pqRadioReplayEnabled = true; pqRadioLastConfigMs=0; Serial.println(F("[PQ RADIO] Capture replay ARMED; requires pqmedia on + pqtx on; no original PQ radio on same bus")); return; }
    if (command == "pqradio off") { pqRadioReplayEnabled=false; Serial.println(F("[PQ RADIO] Capture replay OFF")); return; }
    if (command == "pqradio replay") { if (!pqRadioReplayEnabled) { Serial.println(F("[PQ RADIO] First use pqradio on")); return; } sendPqRadioSetup(true); return; }
    if (command == "pqradio status") { Serial.printf("[PQ RADIO] enabled=%d media=%d tx=%d gateway=%d frames=%lu errors=%lu lastSetup=%lu\n",pqRadioReplayEnabled,pqMediaEnabled,pqTxEnabled,simulateGatewayEnabled,(unsigned long)pqRadioReplayFrames,(unsigned long)pqRadioReplayFails,(unsigned long)pqRadioLastConfigMs); return; }
    if (command == "pqmedia on") { pqMediaEnabled = true; Serial.println(F("[PQ MEDIA] Experimental 0x66C encoder ARMED; PQ TX requires separate pqtx on")); return; }
    if (command == "pqmedia off") { pqMediaEnabled = false; pqRadioLastConfigMs=0; Serial.println(F("[PQ MEDIA] OFF")); return; }
    if (command == "pqmedia status") { Serial.printf("[PQ MEDIA] enabled=%d pqtx=%d ready=%d gateway=%d decoded=%lu sequences_sent=%lu blocked=%lu rejects=%lu\n",
        pqMediaEnabled,pqTxEnabled,pqReady,simulateGatewayEnabled,
        (unsigned long)pqMediaDecodedCount,(unsigned long)pqMediaTxCount,
        (unsigned long)pqMediaBlockedCount,(unsigned long)pqMediaRejectCount); return; }
    if (command == "pqdim wheel on" || command == "pqdim wheel off") {
        pqWheelDimmingEnabled = (command == "pqdim wheel on"); applyPqLighting();
        Serial.printf("[PQ DIM] wheel mapping %s; raw=0x%02X display=%u buttons=%u\n",
                      pqWheelDimmingEnabled?"ON":"OFF",pqLightRaw,lighting.dimming58xd,lighting.dimming58xs);
        return;
    }
    if (command == "pqdim wheel status") {
        Serial.printf("[PQ DIM] wheel=%d raw=0x%02X endpoints=%u..%u disp=%u..%u btn=%u..%u\n",
            pqWheelDimmingEnabled,pqLightRaw,PQ_DIM_WHEEL_MIN,PQ_DIM_WHEEL_MAX,
            pqWheelDisplayMin,pqWheelDisplayMax,pqWheelButtonMin,pqWheelButtonMax); return;
    }
    if (command == "pqdimlog on") { pqDimLogEnabled = true; pqLast470Valid = false; Serial.println(F("[PQ DIM] Raw 0x470 change log ON")); return; }
    if (command == "pqdimlog off") { pqDimLogEnabled = false; Serial.println(F("[PQ DIM] Raw log OFF")); return; }
    if (command == "pqdimstatus") { Serial.printf("[PQ DIM] raw=0x%02X night=%d 58xd=%u 58xs=%u 58xt=%u day=%u/%u night=%u/%u\n",pqLightRaw,lighting.nightDesign,lighting.dimming58xd,lighting.dimming58xs,lighting.dimming58xt,dayDisplayRaw,dayButtonPct,nightDisplayRaw,nightButtonPct); return; }
    if (command.startsWith("pqdim ")) {
        // pqdim day display 253 | pqdim night display 85 | pqdim night buttons 60
        int a=command.indexOf(' ',6);
        if (a<0) { Serial.println(F("Usage: pqdim <day|night> <display|buttons> <value>")); return; }
        int b=command.indexOf(' ',a+1);
        if (b<0) { Serial.println(F("Usage: pqdim <day|night> <display|buttons> <value>")); return; }
        String mode=command.substring(6,a), field=command.substring(a+1,b);
        int v=command.substring(b+1).toInt();
        bool validMode=(mode=="day" || mode=="night");
        bool validField=(field=="display" || field=="buttons");
        if (!validMode || !validField || v<0 || v>(field=="display"?253:100)) {
            Serial.println(F("Invalid pqdim: display 0..253; buttons 0..100")); return;
        }
        if (mode=="day" && field=="display") dayDisplayRaw=v;
        if (mode=="night" && field=="display") nightDisplayRaw=v;
        if (mode=="day" && field=="buttons") dayButtonPct=v;
        if (mode=="night" && field=="buttons") nightButtonPct=v;
        applyPqLighting();
        Serial.printf("[PQ DIM] %s %s = %d\n",mode.c_str(),field.c_str(),v);
        return;
    }
    if (command == "pqtx on") { setPqTx(true); return; }
    if (command == "pqtx off") { setPqTx(false); return; }
    if (command == "pqstats") {
        Serial.printf("[PQ] rx=%lu tx=%lu txErrors=%lu last470=%lu last531=%lu lastClock=%lu ignitionKnown=%d ignitionOn=%d pqTx=%d\n",
           (unsigned long)pqRxCount, (unsigned long)pqTxCount, (unsigned long)pqTxErrors,
           (unsigned long)pqLast470, (unsigned long)pqLastClock,
           pqIgnitionKnown, pqIgnitionState, pqTxEnabled);
        return;
    }
    if (command == "pqauto on") { pqAutoIgnition=true; Serial.println(F("[PQ] automatic ignition ON")); return; }
    if (command == "pqauto off") { pqAutoIgnition=false; Serial.println(F("[PQ] automatic ignition OFF")); return; }

    if (command == "canstats")
    {
        Serial.print(F("CAN RX/TX/ERR: "));
        Serial.print(canRxCount);
        Serial.print('/');
        Serial.print(canTxCount);
        Serial.print('/');
        Serial.println(canTxErrorCount);
        return;
    }

    if (command == "help")
    {
        printHelp();
        return;
    }

    if (command == "simulategateway on")
    {
        setGatewaySimulation(true);
        return;
    }

    if (command == "simulategateway off")
    {
        setGatewaySimulation(false);
        return;
    }

    if (command == "simulategateway")
    {
        Serial.print(F("[GATEWAY] Simulation = "));
        Serial.println(simulateGatewayEnabled ? F("ON") : F("OFF"));
        return;
    }

    if (command == "diagbridge on") { diagBridgeEnabled = true; Serial.println(F("[DIAG] PQ<->MQB 0x700..0x7FF bridge ON")); return; }
    if (command == "diagbridge off") { diagBridgeEnabled = false; Serial.println(F("[DIAG] bridge OFF")); return; }
    if (command == "diagbridge" || command == "diagbridge status") {
        Serial.printf("[DIAG] bridge=%u spoofF197=%u PQ->MQB=%lu MQB->PQ=%lu errors=%lu suppressed=%lu\n",
            (unsigned)diagBridgeEnabled, (unsigned)diagIdentitySpoofEnabled,
            (unsigned long)diagBridgePqToMqb, (unsigned long)diagBridgeMqbToPq,
            (unsigned long)diagBridgeTxErrors, (unsigned long)diagBridgeSuppressed);
        return;
    }

    if (command == "diagspoof on")
    {
        diagIdentitySpoofEnabled = true;
        diagF197AwaitingFlowControl = false;

        Serial.println(F("[DIAG] F197 component spoof = ON"));
        Serial.println(F("[DIAG] Component = MQB-PQ-BRIDGE"));
        Serial.println(F("[DIAG] F197 intercepted on PQ CAN; original 5F response suppressed during spoof."));
        return;
    }

    if (command == "diagspoof off")
    {
        diagIdentitySpoofEnabled = false;
        diagF197AwaitingFlowControl = false;

        Serial.println(F("[DIAG] F197 component spoof = OFF"));
        return;
    }

    if (command == "diagspoof")
    {
        Serial.print(F("[DIAG] F197 component spoof = "));
        Serial.println(diagIdentitySpoofEnabled ? F("ON") : F("OFF"));
        Serial.println(F("[DIAG] Component = MQB-PQ-BRIDGE"));
        return;
    }

    if (command == "bap0f on")
    {
        bcMfa0fEnabled = true;
        bcMfa0fLastSendMs = millis() - BC_MFA_0F_PERIOD_MS;
        Serial.println(F("[BAP 0x0F] Captured trip snapshots ON (bench only)"));
        return;
    }
    if (command == "bap0f off")
    {
        bcMfa0fEnabled = false;
        Serial.println(F("[BAP 0x0F] Trip snapshots OFF"));
        return;
    }
    if (command == "bap0f status")
    {
        Serial.printf("[BAP 0x0F] %s, sent frames: %lu\n",
                      bcMfa0fEnabled ? "ON" : "OFF", bcMfa0fFrameCount);
        return;
    }

    if (command == "bcprov on")
    {
        bcProviderEnabled = true;
        bcStartupSequencePending = true;
        bcLastConfigMs = 0;
        bcLastFunctionListMs = 0;
        bcLastHeartbeatMs = 0;

        Serial.println(F("[BC 0x27] Provider = ON"));
        return;
    }

    if (command == "bcprov off")
    {
        bcProviderEnabled = false;
        bcStartupSequencePending = false;

        Serial.println(F("[BC 0x27] Provider = OFF"));
        return;
    }

    if (command == "bctrip on")
    {
        bcProviderEnabled = true;
        bcTripTestEnabled = false;
        Serial.println(F("[BC 0x27] Trip TX disabled until function mapping is confirmed"));
        return;
    }

    if (command == "bctrip off")
    {
        bcTripTestEnabled = false;
        Serial.println(F("[BC] Trip test OFF"));
        return;
    }

    if (command.startsWith("bctrip "))
    {
        float km = command.substring(7).toFloat();

        if (km < 0.0f) km = 0.0f;
        if (km > 167772.15f) km = 167772.15f;

        bcTripDistanceKm = km;
        bcProviderEnabled = true;
        bcTripTestEnabled = false;

        Serial.print(F("[BC 0x27] Stored test distance = "));
        Serial.print(bcTripDistanceKm, 2);
        Serial.println(F(" km"));
        Serial.println(F("[BC 0x27] Not transmitted: function mapping not confirmed"));
        return;
    }

    if (command == "state")
    {
        printState();
        return;
    }

    if (command == "messages")
    {
        printMessages();
        return;
    }

    if (command == "clock")
    {
        printClock();
        return;
    }

    if (command == "lighting")
    {
        printLighting();
        return;
    }

    if (command == "mfsw")
    {
        printMfsw();
        return;
    }

    if (command == "on" || command == "ignition on")
    {
        setIgnitionOn();
        return;
    }

    if (command == "off" || command == "ignition off")
    {
        setIgnitionOff();
        return;
    }

    if (command == "engine on")
    {
        vehicle.terminalS = true;
        vehicle.terminal15 = true;
        vehicle.terminalX = false;
        vehicle.terminal50 = false;
        vehicle.terminal75 = true;
        vehicle.engineRunning = true;

        if (vehicle.engineRpm == 0)
        {
            vehicle.engineRpm = 850;
        }

        Serial.println(F("Engine ON"));
        printState();
        return;
    }

    if (command == "engine off")
    {
        vehicle.engineRunning = false;
        vehicle.engineRpm = 0;

        Serial.println(F("Engine OFF"));
        printState();
        return;
    }

    if (command == "starter on")
    {
        vehicle.terminalS = true;
        vehicle.terminal15 = true;
        vehicle.terminalX = false;
        vehicle.terminal50 = true;
        vehicle.terminal75 = false;
        vehicle.engineRunning = false;

        Serial.println(F("Starter ON"));
        printState();
        return;
    }

    if (command == "starter off")
    {
        vehicle.terminal50 = false;

        if (vehicle.terminal15)
        {
            vehicle.terminal75 = true;
        }

        Serial.println(F("Starter OFF"));
        printState();
        return;
    }

    if (command.startsWith("rpm "))
    {
        long rpm = command.substring(4).toInt();

        if (rpm < 0) rpm = 0;
        if (rpm > 16000) rpm = 16000;

        vehicle.engineRpm = (uint16_t)rpm;
        vehicle.engineRunning = rpm > 0;

        Serial.print(F("Engine RPM = "));
        Serial.println(vehicle.engineRpm);
        return;
    }

    if (command.startsWith("startstop "))
    {
        int status = command.substring(10).toInt();

        if (status < 0) status = 0;
        if (status > 3) status = 3;

        vehicle.startStopStatus = (byte)status;

        Serial.print(F("Start/stop status = "));
        Serial.println(vehicle.startStopStatus);
        return;
    }

    if (command.startsWith("terminal "))
    {
        int firstSpace = command.indexOf(' ');
        int secondSpace = command.indexOf(' ', firstSpace + 1);

        if (secondSpace < 0)
        {
            Serial.println(F("Usage: terminal <s|15|x|50|75> <on|off>"));
            return;
        }

        String terminalName = command.substring(firstSpace + 1, secondSpace);
        String value = command.substring(secondSpace + 1);
        bool state;

        if (!parseOnOff(value, state))
        {
            Serial.println(F("Expected ON or OFF."));
            return;
        }

        if      (terminalName == "s")  vehicle.terminalS = state;
        else if (terminalName == "15") vehicle.terminal15 = state;
        else if (terminalName == "x")  vehicle.terminalX = state;
        else if (terminalName == "50") vehicle.terminal50 = state;
        else if (terminalName == "75") vehicle.terminal75 = state;
        else
        {
            Serial.println(F("Unknown terminal."));
            return;
        }

        Serial.print(F("Terminal "));
        Serial.print(terminalName);
        Serial.print(F(" = "));
        Serial.println(state ? F("ON") : F("OFF"));
        return;
    }


    // --------------------------------------------------------
    // LIGHTING / DIMMING
    // --------------------------------------------------------

    if (command == "lights on")
    {
        lighting.lightsEnabled = true;

        if (lighting.dimming58xd == 0 &&
            lighting.dimming58xs == 0 &&
            lighting.dimming58xt == 0)
        {
            lighting.dimming58xd = 0xFD;
            lighting.dimming58xs = 100;
            lighting.dimming58xt = 100;
        }

        Serial.println(F("Interior/display lighting ON"));
        return;
    }

    if (command == "lights off")
    {
        lighting.lightsEnabled = false;
        lighting.nightDesign = false;

        Serial.println(F("Interior/display lighting OFF"));
        Serial.println(F("Dimmung_01 now transmits 00 00 00 00 00 00 00 00"));
        return;
    }

    if (command.startsWith("dimming "))
    {
        int value = command.substring(8).toInt();

        if (value < 0) value = 0;
        if (value > 100) value = 100;

        lighting.lightsEnabled = true;

        // 58xs and 58xt are real percentages.
        lighting.dimming58xs = (byte)value;
        lighting.dimming58xt = (byte)value;

        // 58xd is raw 0..253. Scale user-friendly 0..100 to 0..253.
        lighting.dimming58xd = (byte)((value * 253L) / 100L);

        Serial.print(F("Dimming = "));
        Serial.print(value);
        Serial.print(F("%, 58xd raw = "));
        Serial.println(lighting.dimming58xd);
        return;
    }

    if (command.startsWith("night "))
    {
        bool value;

        if (!parseOnOff(command.substring(6), value))
        {
            Serial.println(F("Usage: night on/off"));
            return;
        }

        lighting.nightDesign = value;

        Serial.print(F("Night design = "));
        Serial.println(value ? F("ON") : F("OFF"));
        return;
    }

    if (command.startsWith("photosensor "))
    {
        long value = command.substring(12).toInt();

        if (value < 0) value = 0;
        if (value > 65535) value = 65535;

        lighting.photoSensor = (uint16_t)value;

        Serial.print(F("Photo sensor = "));
        Serial.println(lighting.photoSensor);
        return;
    }


    // --------------------------------------------------------
    // CLOCK / DATE
    // --------------------------------------------------------

    if (command.startsWith("time "))
    {
        String value = command.substring(5);
        int p1 = value.indexOf(':');
        int p2 = value.indexOf(':', p1 + 1);

        if (p1 < 0)
        {
            Serial.println(F("Usage: time HH:MM[:SS]"));
            return;
        }

        int hour = value.substring(0, p1).toInt();
        int minute;
        int second = 0;

        if (p2 >= 0)
        {
            minute = value.substring(p1 + 1, p2).toInt();
            second = value.substring(p2 + 1).toInt();
        }
        else
        {
            minute = value.substring(p1 + 1).toInt();
        }

        if (hour < 0 || hour > 23 ||
            minute < 0 || minute > 59 ||
            second < 0 || second > 59)
        {
            Serial.println(F("Invalid time."));
            return;
        }

        clockState.hour = hour;
        clockState.minute = minute;
        clockState.second = second;
        clockState.lastTick = millis();

        printClock();
        return;
    }

    if (command.startsWith("date "))
    {
        String value = command.substring(5);
        int p1 = value.indexOf('-');
        int p2 = value.indexOf('-', p1 + 1);

        if (p1 < 0 || p2 < 0)
        {
            Serial.println(F("Usage: date YYYY-MM-DD"));
            return;
        }

        int year = value.substring(0, p1).toInt();
        int month = value.substring(p1 + 1, p2).toInt();
        int day = value.substring(p2 + 1).toInt();

        if (year < 2000 || year > 2127 ||
            month < 1 || month > 12 ||
            day < 1 || day > daysInMonth(year, month))
        {
            Serial.println(F("Invalid date."));
            return;
        }

        clockState.year = year;
        clockState.month = month;
        clockState.day = day;
        clockState.lastTick = millis();

        printClock();
        return;
    }

    if (command == "clock run")
    {
        clockState.running = true;
        clockState.lastTick = millis();
        Serial.println(F("Clock running."));
        return;
    }

    if (command == "clock stop")
    {
        clockState.running = false;
        Serial.println(F("Clock stopped."));
        return;
    }

    if (command == "clock 24h")
    {
        units.clock12h = false;
        Serial.println(F("Clock format test = 24 h"));
        return;
    }

    if (command == "clock 12h")
    {
        units.clock12h = true;
        Serial.println(F("Clock format test = 12 h"));
        return;
    }


    // --------------------------------------------------------
    // DBC-CONFIRMED UNITS / VEHICLE DATA
    // --------------------------------------------------------

    if (command == "units metric")
    {
        units.distanceMiles = false;
        units.mfaSpeedMph = false;
        units.temperatureF = false;
        Serial.println(F("Units = metric bench preset"));
        return;
    }

    if (command == "units imperial")
    {
        units.distanceMiles = true;
        units.mfaSpeedMph = true;
        units.temperatureF = true;
        Serial.println(F("Units = imperial bench preset"));
        return;
    }

    if (command == "temp c")
    {
        units.temperatureF = false;
        Serial.println(F("Temperature unit = Celsius"));
        return;
    }

    if (command == "temp f")
    {
        units.temperatureF = true;
        Serial.println(F("Temperature unit = Fahrenheit"));
        return;
    }

    if (command.startsWith("dateformat "))
    {
        int value = command.substring(11).toInt();

        if (value < 0 || value > 3)
        {
            Serial.println(F("Usage: dateformat <0-3>"));
            return;
        }

        units.dateFormat = (byte)value;
        Serial.print(F("KBI_Einheit_Datum raw = "));
        Serial.println(units.dateFormat);
        return;
    }

    if (command.startsWith("language "))
    {
        int value = command.substring(9).toInt();

        if (value < 0) value = 0;
        if (value > 255) value = 255;

        units.language = (byte)value;
        Serial.print(F("KBI_Einheit_Sprache raw = "));
        Serial.println(units.language);
        return;
    }

    if (command.startsWith("speed "))
    {
        float value = command.substring(6).toFloat();

        if (value < 0.0) value = 0.0;
        if (value > 325.0) value = 325.0;

        benchData.speedKph = value;
        Serial.print(F("Vehicle speed = "));
        Serial.print(benchData.speedKph, 1);
        Serial.println(F(" km/h"));
        return;
    }

    if (command.startsWith("outside "))
    {
        float value = command.substring(8).toFloat();

        if (value < -50.0) value = -50.0;
        if (value > 75.0) value = 75.0;

        pqOutsideFollow = false; // manual outside overrides live PQ until pqtemp on
        benchData.outsideTemperatureC = value;
        Serial.print(F("Outside temperature = "));
        Serial.print(benchData.outsideTemperatureC, 1);
        Serial.println(F(" C"));
        return;
    }

    if (command.startsWith("fuel "))
    {
        int value = command.substring(5).toInt();

        if (value < 0) value = 0;
        if (value > 125) value = 125;

        benchData.fuelLiters = (byte)value;
        Serial.print(F("Fuel content = "));
        Serial.print(benchData.fuelLiters);
        Serial.println(F(" L"));
        return;
    }

    if (command.startsWith("reverse "))
    {
        bool value;

        if (!parseOnOff(command.substring(8), value))
        {
            Serial.println(F("Usage: reverse on/off"));
            return;
        }

        benchData.reverse = value;
        Serial.print(F("Reverse = "));
        Serial.println(value ? F("ON") : F("OFF"));
        return;
    }

    if (command.startsWith("handbrake "))
    {
        bool value;

        if (!parseOnOff(command.substring(10), value))
        {
            Serial.println(F("Usage: handbrake on/off"));
            return;
        }

        benchData.parkingBrake = value;
        Serial.print(F("[VEHICLE] Handbrake = "));
        Serial.println(value ? F("ON") : F("OFF"));
        armVehicleStatusProbe(value ? F("Handbrake ON") : F("Handbrake OFF"));
        return;
    }


    // --------------------------------------------------------
    // MFSW - 0x5BF, GOLF MK7 INFOTAINMENT CAN CAPTURE FORMAT
    // --------------------------------------------------------

    if (command == "mfsw volup")
    {
        startMfswEvent(MFSW_VOLUME_UP);
        return;
    }

    if (command == "mfsw voldown")
    {
        startMfswEvent(MFSW_VOLUME_DOWN);
        return;
    }

    if (command == "mfsw next")
    {
        startMfswEvent(MFSW_NEXT);
        return;
    }

    if (command == "mfsw previous")
    {
        startMfswEvent(MFSW_PREVIOUS);
        return;
    }

    if (command == "mfsw phone")
    {
        startMfswEvent(MFSW_PHONE);
        return;
    }

    if (command == "mfsw voice")
    {
        startMfswEvent(MFSW_VOICE);
        return;
    }

    if (command == "mfsw left")
    {
        startMfswEvent(MFSW_LEFT_MENU);
        return;
    }

    if (command == "mfsw right")
    {
        startMfswEvent(MFSW_RIGHT_MENU);
        return;
    }

    if (command == "mfsw up")
    {
        startMfswEvent(MFSW_UP);
        return;
    }

    if (command == "mfsw down")
    {
        startMfswEvent(MFSW_DOWN);
        return;
    }

    if (command == "mfsw ok")
    {
        startMfswEvent(MFSW_OK);
        return;
    }

    if (command == "mfsw idle")
    {
        mfsw.active = false;
        mfsw.releasePending = false;
        mfsw.buttonCode = 0x00;
        sendMfswIdle();
        Serial.println(F("MFSW idle frame sent: 00 00 00 40"));
        return;
    }

    if (command == "mfsw release")
    {
        mfsw.active = false;
        mfsw.releasePending = false;
        mfsw.buttonCode = 0x00;
        sendMfswRelease();
        Serial.println(F("MFSW release frame sent: 00 00 01 40"));
        return;
    }


    // --------------------------------------------------------
    // INFOTAINMENT FEEDBACK / ASCII
    // --------------------------------------------------------

    if (command == "feedback on")
    {
        volumeFeedbackEnabled = true;
        Serial.println(F("Volume feedback = ON"));
        return;
    }

    if (command == "feedback off")
    {
        volumeFeedbackEnabled = false;
        Serial.println(F("Volume feedback = OFF"));
        return;
    }

    if (command == "ascii on")
    {
        asciiDecoderEnabled = true;
        Serial.println(F("Infotainment ASCII decoder = ON"));
        return;
    }

    if (command == "ascii off")
    {
        asciiDecoderEnabled = false;
        asciiMessageActive = false;
        Serial.println(F("Infotainment ASCII decoder = OFF"));
        return;
    }

    if (command == "feedback")
    {
        Serial.print(F("Volume feedback: "));
        Serial.println(volumeFeedbackEnabled ? F("ON") : F("OFF"));

        if (volumeKnown)
        {
            Serial.print(F("Last volume    : "));
            Serial.println(lastVolume);
        }
        else
        {
            Serial.println(F("Last volume    : unknown"));
        }

        Serial.print(F("ASCII decoder  : "));
        Serial.println(asciiDecoderEnabled ? F("ON") : F("OFF"));

        Serial.print(F("Media metadata : "));
        Serial.println(mediaMetadataEnabled ? F("ON") : F("OFF"));
        return;
    }

    if (command == "media on")
    {
        mediaMetadataEnabled = true;
        resetMediaMetadata();
        Serial.println(F("Media metadata decoder = ON"));
        return;
    }

    if (command == "media off")
    {
        mediaMetadataEnabled = false;
        resetMediaMetadata();
        Serial.println(F("Media metadata decoder = OFF"));
        return;
    }

    if (command == "media")
    {
        Serial.print(F("Media metadata decoder = "));
        Serial.println(mediaMetadataEnabled ? F("ON") : F("OFF"));
        return;
    }


    // --------------------------------------------------------
    // CLEAN SERIAL / DISCOVERY / VEHICLE STATUS HUNTER
    // --------------------------------------------------------

    if (command == "statuswatch on")
    {
        vehicleStatusProbeEnabled = true;
        Serial.println(F("[SYSTEM] Vehicle-status probe = ON"));
        return;
    }

    if (command == "statuswatch off")
    {
        vehicleStatusProbeEnabled = false;
        vehicleStatusProbeActive = false;
        Serial.println(F("[SYSTEM] Vehicle-status probe = OFF"));
        return;
    }

    if (command == "statuswatch")
    {
        Serial.print(F("[SYSTEM] Vehicle-status probe = "));
        Serial.println(vehicleStatusProbeEnabled ? F("ON") : F("OFF"));
        return;
    }

    // --------------------------------------------------------
    // MARK / MONITOR
    // --------------------------------------------------------

    if (command == "mark")
    {
        markerCounter++;

        Serial.println();
        Serial.println(F("======================================"));
        Serial.print(F("USER MARK "));
        Serial.print(markerCounter);
        Serial.print(F(" @ "));
        Serial.print(millis());
        Serial.println(F(" ms"));
        Serial.println(F("======================================"));
        Serial.println();
        return;
    }

    if (command == "monitor all" || command == "monitor on")
    {
        monitorMode = MONITOR_ALL;
        Serial.println(F("CAN monitor: RX + TX"));
        return;
    }

    if (command == "monitor rx")
    {
        monitorMode = MONITOR_RX;
        Serial.println(F("CAN monitor: RX only"));
        return;
    }

    if (command == "monitor tx")
    {
        monitorMode = MONITOR_TX;
        Serial.println(F("CAN monitor: TX only"));
        return;
    }

    if (command == "monitor diag")
    {
        monitorMode = MONITOR_DIAG;
        Serial.println(F("Diagnostic monitor: RX extended frames only."));
        return;
    }

    if (command == "monitor off")
    {
        monitorMode = MONITOR_OFF;
        Serial.println(F("CAN monitor OFF"));
        return;
    }

    // Extended DBC vehicle simulation commands.
    if (command.startsWith("oiltemp ")) { float v=command.substring(8).toFloat(); if(v<-60)v=-60;if(v>192)v=192;extData.oilTempC10=(int16_t)(v*10);Serial.println(F("Oil temperature updated"));return; }
    if (command.startsWith("coolant ")) { float v=command.substring(8).toFloat(); if(v<-48)v=-48;if(v>141.7)v=141.7;extData.coolantTempC10=(int16_t)(v*10);Serial.println(F("Coolant temperature updated"));return; }
    if (command.startsWith("iat ")) { float v=command.substring(4).toFloat(); if(v<-48)v=-48;if(v>141.7)v=141.7;extData.intakeTempC10=(int16_t)(v*10);Serial.println(F("Intake temperature updated"));return; }
    if (command.startsWith("oilpressure ")) { float v=command.substring(12).toFloat(); if(v<0)v=0;if(v>10)v=10;extData.oilPressureCentiBar=(uint16_t)(v*100);Serial.println(F("Oil pressure updated"));return; }
    if (command.startsWith("boost ")) { float v=command.substring(6).toFloat(); if(v<0)v=0;if(v>5.1)v=5.1;extData.boostCentiBar=(uint16_t)(v*100);Serial.println(F("Boost pressure updated"));return; }
    if (command.startsWith("throttle ")) { int v=command.substring(9).toInt();if(v<0)v=0;if(v>100)v=100;extData.throttlePercent=(byte)v;Serial.println(F("Throttle updated"));return; }
    if (command.startsWith("oillevel ")) { int v=command.substring(9).toInt();if(v<0)v=0;if(v>100)v=100;extData.oilLevelPercent=(byte)v;Serial.println(F("Oil level updated"));return; }

    if (command.startsWith("clutch ")) { bool v;if(!parseOnOff(command.substring(7),v)){Serial.println(F("Usage: clutch on/off"));return;}extData.clutch=v;Serial.println(v?F("Clutch ON"):F("Clutch OFF"));return; }
    if (command.startsWith("kickdown ")) { bool v;if(!parseOnOff(command.substring(9),v)){Serial.println(F("Usage: kickdown on/off"));return;}extData.kickdown=v;Serial.println(v?F("Kickdown ON"):F("Kickdown OFF"));return; }
    if (command.startsWith("mil ")) { bool v;if(!parseOnOff(command.substring(4),v)){Serial.println(F("Usage: mil on/off"));return;}extData.mil=v;Serial.println(v?F("[VEHICLE] MIL = ON"):F("[VEHICLE] MIL = OFF"));armVehicleStatusProbe(v?F("MIL ON"):F("MIL OFF"));return; }
    if (command.startsWith("enginewarn ")) { bool v;if(!parseOnOff(command.substring(11),v)){Serial.println(F("Usage: enginewarn on/off"));return;}extData.engineWarning=v;Serial.println(v?F("[VEHICLE] Engine warning = ON"):F("[VEHICLE] Engine warning = OFF"));armVehicleStatusProbe(v?F("Engine warning ON"):F("Engine warning OFF"));return; }
    if (command.startsWith("oilwarn ")) { bool v;if(!parseOnOff(command.substring(8),v)){Serial.println(F("Usage: oilwarn on/off"));return;}extData.oilWarning=v;Serial.println(v?F("[VEHICLE] Oil warning = ON"):F("[VEHICLE] Oil warning = OFF"));armVehicleStatusProbe(v?F("Oil warning ON"):F("Oil warning OFF"));return; }
    if (command.startsWith("abslamp ")) { bool v;if(!parseOnOff(command.substring(8),v)){Serial.println(F("Usage: abslamp on/off"));return;}extData.absLamp=v;Serial.println(v?F("[VEHICLE] ABS warning = ON"):F("[VEHICLE] ABS warning = OFF"));armVehicleStatusProbe(v?F("ABS warning ON"):F("ABS warning OFF"));return; }
    if (command.startsWith("esplamp ")) { bool v;if(!parseOnOff(command.substring(8),v)){Serial.println(F("Usage: esplamp on/off"));return;}extData.espLamp=v;Serial.println(v?F("[VEHICLE] ESP warning = ON"):F("[VEHICLE] ESP warning = OFF"));armVehicleStatusProbe(v?F("ESP warning ON"):F("ESP warning OFF"));return; }
    if (command.startsWith("airbaglamp ")) { bool v;if(!parseOnOff(command.substring(11),v)){Serial.println(F("Usage: airbaglamp on/off"));return;}extData.airbagLamp=v;Serial.println(v?F("[VEHICLE] Airbag warning = ON"):F("[VEHICLE] Airbag warning = OFF"));armVehicleStatusProbe(v?F("Airbag warning ON"):F("Airbag warning OFF"));return; }
    if (command.startsWith("steeringlamp ")) { bool v;if(!parseOnOff(command.substring(13),v)){Serial.println(F("Usage: steeringlamp on/off"));return;}extData.steeringLamp=v;Serial.println(v?F("[VEHICLE] Steering warning = ON"):F("[VEHICLE] Steering warning = OFF"));armVehicleStatusProbe(v?F("Steering warning ON"):F("Steering warning OFF"));return; }

    Serial.print(F("Unknown command: "));
    Serial.println(command);
    Serial.println(F("Type 'help' for available commands."));
}


// ============================================================
// HELPERS / STATUS
// ============================================================

bool parseOnOff(String value, bool &result)
{
    value.trim();
    value.toLowerCase();

    if (value == "on")
    {
        result = true;
        return true;
    }

    if (value == "off")
    {
        result = false;
        return true;
    }

    return false;
}

void printState()
{
    Serial.println();
    Serial.println(F("Vehicle state"));
    Serial.println(F("-------------"));

    Serial.print(F("Terminal S  : "));
    Serial.println(vehicle.terminalS ? F("ON") : F("OFF"));

    Serial.print(F("Terminal 15 : "));
    Serial.println(vehicle.terminal15 ? F("ON") : F("OFF"));

    Serial.print(F("Terminal X  : "));
    Serial.println(vehicle.terminalX ? F("ON") : F("OFF"));

    Serial.print(F("Terminal 50 : "));
    Serial.println(vehicle.terminal50 ? F("ON") : F("OFF"));

    Serial.print(F("Terminal 75 : "));
    Serial.println(vehicle.terminal75 ? F("ON") : F("OFF"));

    Serial.print(F("Engine      : "));
    Serial.println(vehicle.engineRunning ? F("RUNNING") : F("STOPPED"));

    Serial.print(F("RPM         : "));
    Serial.println(vehicle.engineRpm);

    byte flags = 0;

    if (vehicle.terminalS)  flags |= 0x01;
    if (vehicle.terminal15) flags |= 0x02;
    if (vehicle.terminalX)  flags |= 0x04;
    if (vehicle.terminal50) flags |= 0x08;

    Serial.print(F("3C0 flags   : 0x"));

    if (flags < 0x10)
    {
        Serial.print('0');
    }

    Serial.println(flags, HEX);

    printLighting();
    printClock();
    printMfsw();
}

void printLighting()
{
    Serial.println();
    Serial.println(F("Lighting"));
    Serial.println(F("--------"));

    Serial.print(F("Lights enabled: "));
    Serial.println(lighting.lightsEnabled ? F("YES") : F("NO"));

    Serial.print(F("Dimming 58xd : "));
    Serial.println(lighting.dimming58xd);

    Serial.print(F("Dimming 58xs : "));
    Serial.println(lighting.dimming58xs);

    Serial.print(F("Dimming 58xt : "));
    Serial.println(lighting.dimming58xt);

    Serial.print(F("Night design : "));
    Serial.println(lighting.nightDesign ? F("ON") : F("OFF"));

    Serial.print(F("Photo sensor : "));
    Serial.println(lighting.photoSensor);
}

void printClock()
{
    Serial.println();
    Serial.println(F("Clock"));
    Serial.println(F("-----"));

    if (clockState.day < 10) Serial.print('0');
    Serial.print(clockState.day);
    Serial.print('-');

    if (clockState.month < 10) Serial.print('0');
    Serial.print(clockState.month);
    Serial.print('-');

    Serial.println(clockState.year);

    if (clockState.hour < 10) Serial.print('0');
    Serial.print(clockState.hour);
    Serial.print(':');

    if (clockState.minute < 10) Serial.print('0');
    Serial.print(clockState.minute);
    Serial.print(':');

    if (clockState.second < 10) Serial.print('0');
    Serial.println(clockState.second);

    Serial.print(F("Running      : "));
    Serial.println(clockState.running ? F("YES") : F("NO"));
}

void printMfsw()
{
    Serial.println();
    Serial.println(F("MFSW 0x5BF - Golf Mk7 capture format"));
    Serial.println(F("------------------------------------"));
    Serial.println(F("DLC          : 4"));
    Serial.println(F("Idle         : 00 00 00 40"));
    Serial.println(F("Release      : 00 00 01 40"));

    Serial.print(F("Active       : "));
    Serial.println(mfsw.active ? F("YES") : F("NO"));

    Serial.print(F("Button code  : 0x"));
    if (mfsw.buttonCode < 0x10) Serial.print('0');
    Serial.println(mfsw.buttonCode, HEX);
}

void printMessages()
{
    Serial.println();
    Serial.println(F("CAN messages"));
    Serial.println(F("------------"));

    for (byte i = 0; i < MESSAGE_COUNT; i++)
    {
        CanMessage &message = messages[i];

        Serial.print(F("["));
        Serial.print(i);
        Serial.print(F("] "));
        Serial.print(message.name);
        Serial.print(F("  0x"));
        Serial.print(message.id, HEX);
        Serial.print(F("  "));
        Serial.print(message.interval);
        Serial.print(F(" ms  "));
        Serial.println(message.enabled ? F("ENABLED") : F("DISABLED"));
    }

    Serial.println(F("MFSW generator: 0x5BF, DLC 4, Golf Mk7 capture format"));
    Serial.println();
}

void printHelp()
{
    Serial.println();
    Serial.println(F("MQB Emulator ESP32-S3 v1.1.8 + Phone/Navi BAP Decoder"));
    Serial.println(F("simulategateway on/off | simulategateway"));
    Serial.println(F("on/off | engine on/off | rpm <n>"));
    Serial.println(F("lights on/off | dimming <0-100>"));
    Serial.println(F("speed/outside/fuel | handbrake/reverse on/off"));
    Serial.println(F("mfsw volup/voldown/next/previous"));
    Serial.println(F("mfsw phone/voice/left/right/up/down/ok"));
    Serial.println(F("feedback | ascii on/off | media on/off"));
    Serial.println(F("abslamp/esplamp/mil/oilwarn on/off"));
    Serial.println(F("enginewarn/airbaglamp/steeringlamp on/off"));
    Serial.println(F("statuswatch on/off | bcprov on/off (legacy 0x27)"));
    Serial.println(F("bap0f on/off/status (Polo 6C LSG 0x0F snapshots)"));
    Serial.println(F("diagbridge on/off/status (PQ<->MQB diagnostic 0x700..0x7FF, default ON)"));
    Serial.println(F("diagspoof on/off | diagspoof (PQ-side DID F197 default ON)"));
    Serial.println(F("bctrip <km>  (store only; TX disabled until 0x27 mapping is confirmed)"));
    Serial.println(F("monitor all/rx/tx/diag/off"));
    Serial.println(F("pqradio on/off/replay/status | pqmedia on/off/status | pqtx on/off (all ON at startup)"));
    Serial.println(F("pqbapreply on/off/status | pqbap on/off/status (BAP reply experiment)"));
    Serial.println(F("pqbap on/off/status | pqtemp on/off/status"));
    Serial.println(F("autodiag on/off/status (compact diagnostics default ON)"));
    Serial.println(F("canstats | canhealth | bridgehealth"));
    Serial.println(F("state | messages | mark | help"));
    Serial.println();
}
