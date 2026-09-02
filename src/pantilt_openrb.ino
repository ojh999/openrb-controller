#include <Dynamixel2Arduino.h>

#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial3
#define DXL_DIR_PIN  -1

#define DEBUG_PRINT  1

#define FRAME_START      0xAA
#define FRAME_END        0x55
#define RX_FRAME_LEN     11
#define TX_FRAME_LEN     40

#define MODE_SCAN        0
#define MODE_MANUAL      1
#define MODE_TRACK       2
#define MODE_IDLE        3

#define BTN_PAN_PLUS     0x01
#define BTN_PAN_MINUS    0x02
#define BTN_TILT_PLUS    0x04
#define BTN_TILT_MINUS   0x08
#define BTN_HOME         0x10

#define PAN_ID           1
#define TILT_ID          2

#define PAN_MIN          511
#define PAN_MAX          3583
#define TILT_MIN         1600
#define TILT_MAX         2450
#define PAN_CENTER       2047
#define TILT_CENTER      2047

#define SCAN_STEP_DEFAULT   5
#define SCAN_INTERVAL       20
#define MANUAL_INTERVAL     20

#define SCAN_STATUS_INTERVAL    50
#define MANUAL_STATUS_INTERVAL  20
#define TRACK_STATUS_INTERVAL   10

#define STEP_MIN         1
#define STEP_MAX         10

#define PROFILE_VEL_SCAN      50
#define PROFILE_ACC_SCAN      20
#define PROFILE_VEL_MANUAL   200
#define PROFILE_ACC_MANUAL   100
#define PROFILE_VEL_TRACK    300
#define PROFILE_ACC_TRACK    150

#define DXL_READ_ADDR    122
#define DXL_READ_LEN     25

#define OFFSET_MOVING        0
#define OFFSET_MOVING_STATUS 1
#define OFFSET_PWM           2
#define OFFSET_CURRENT       4
#define OFFSET_VELOCITY      6
#define OFFSET_POSITION      10
#define OFFSET_VOLTAGE       22
#define OFFSET_TEMPERATURE   24

#define HOME_GUARD_MS    1000

#if DEBUG_PRINT
  #define DBG(x)    Serial.println(x)
  #define DBGF(...) Serial.print(__VA_ARGS__)
#else
  #define DBG(x)
  #define DBGF(...)
#endif

const float DXL_PROTOCOL = 2.0;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

uint8_t  current_mode     = MODE_IDLE;

int32_t  scan_pos         = PAN_MIN;
int8_t   scan_dir         = 1;
int32_t  scan_step        = SCAN_STEP_DEFAULT;
uint32_t last_scan_tick   = 0;

int32_t  manual_pan       = PAN_CENTER;
int32_t  manual_tilt      = TILT_CENTER;
uint8_t  manual_btn       = 0;
int32_t  manual_step      = SCAN_STEP_DEFAULT;
uint32_t last_manual_tick = 0;

int32_t  track_pan        = PAN_CENTER;
int32_t  track_tilt       = TILT_CENTER;
int32_t  last_pan         = -1;
int32_t  last_tilt        = -1;

uint32_t last_status_tick = 0;

bool     home_moving      = false;
uint32_t home_tick        = 0;

uint8_t  rx_buf[RX_FRAME_LEN];
int      rx_idx = 0;

// ════════════════════════════════════════════════════════════
//  유틸
// ════════════════════════════════════════════════════════════
uint8_t calcChecksum(const uint8_t *data, uint8_t len)
{
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len; i++) sum += data[i];
    return sum;
}

// ════════════════════════════════════════════════════════════
//  모드 전환
// ════════════════════════════════════════════════════════════
void set_mode(uint8_t mode)
{
    if (current_mode == mode) return;
    current_mode = mode;

    uint16_t vel, acc;
    if      (mode == MODE_SCAN)   { vel = PROFILE_VEL_SCAN;   acc = PROFILE_ACC_SCAN;   }
    else if (mode == MODE_MANUAL) { vel = PROFILE_VEL_MANUAL; acc = PROFILE_ACC_MANUAL; }
    else if (mode == MODE_IDLE)   { vel = PROFILE_VEL_MANUAL; acc = PROFILE_ACC_MANUAL; }
    else                          { vel = PROFILE_VEL_TRACK;  acc = PROFILE_ACC_TRACK;  }

    dxl.torqueOff(PAN_ID);
    dxl.torqueOff(TILT_ID);

    dxl.writeControlTableItem(PROFILE_VELOCITY,     PAN_ID,  vel);
    dxl.writeControlTableItem(PROFILE_ACCELERATION, PAN_ID,  acc);
    dxl.writeControlTableItem(PROFILE_VELOCITY,     TILT_ID, vel);
    dxl.writeControlTableItem(PROFILE_ACCELERATION, TILT_ID, acc);

    if (mode == MODE_MANUAL) {
        manual_pan  = (int32_t)dxl.getPresentPosition(PAN_ID);
        manual_tilt = (int32_t)dxl.getPresentPosition(TILT_ID);
        manual_btn  = 0;
    }
    if (mode == MODE_TRACK) { last_pan = -1; last_tilt = -1; }
    if (mode == MODE_SCAN)  {
        scan_pos = constrain((int32_t)dxl.getPresentPosition(PAN_ID), PAN_MIN, PAN_MAX);
    }

    dxl.torqueOn(PAN_ID);
    dxl.torqueOn(TILT_ID);

    if      (mode == MODE_SCAN)   DBG("[MODE] SCAN");
    else if (mode == MODE_MANUAL) DBG("[MODE] MANUAL");
    else if (mode == MODE_IDLE)   DBG("[MODE] IDLE");
    else                          DBG("[MODE] TRACK");
}

// ════════════════════════════════════════════════════════════
//  상태 전송
// ════════════════════════════════════════════════════════════
void send_status()
{
    uint8_t pan_data[DXL_READ_LEN]  = {0};
    uint8_t tilt_data[DXL_READ_LEN] = {0};

    dxl.read(PAN_ID,  DXL_READ_ADDR, DXL_READ_LEN, pan_data,  sizeof(pan_data));
    dxl.read(TILT_ID, DXL_READ_ADDR, DXL_READ_LEN, tilt_data, sizeof(tilt_data));

    uint8_t pan_err  = (uint8_t)dxl.readControlTableItem(HARDWARE_ERROR_STATUS, PAN_ID);
    uint8_t tilt_err = (uint8_t)dxl.readControlTableItem(HARDWARE_ERROR_STATUS, TILT_ID);

#if DEBUG_PRINT
    int32_t pan_pos  = (int32_t)((uint32_t)pan_data[OFFSET_POSITION]
                               | ((uint32_t)pan_data[OFFSET_POSITION+1] <<  8)
                               | ((uint32_t)pan_data[OFFSET_POSITION+2] << 16)
                               | ((uint32_t)pan_data[OFFSET_POSITION+3] << 24));
    int32_t tilt_pos = (int32_t)((uint32_t)tilt_data[OFFSET_POSITION]
                               | ((uint32_t)tilt_data[OFFSET_POSITION+1] <<  8)
                               | ((uint32_t)tilt_data[OFFSET_POSITION+2] << 16)
                               | ((uint32_t)tilt_data[OFFSET_POSITION+3] << 24));
    int16_t pan_cur  = (int16_t)((uint16_t)pan_data[OFFSET_CURRENT]
                               | ((uint16_t)pan_data[OFFSET_CURRENT+1] << 8));
    int16_t tilt_cur = (int16_t)((uint16_t)tilt_data[OFFSET_CURRENT]
                               | ((uint16_t)tilt_data[OFFSET_CURRENT+1] << 8));

    Serial.print("[FB] mode=");   Serial.print(current_mode);
    Serial.print(" pan_pos=");    Serial.print(pan_pos);
    Serial.print(" pan_cur=");    Serial.print(pan_cur);
    Serial.print(" pan_temp=");   Serial.print(pan_data[OFFSET_TEMPERATURE]);
    Serial.print(" pan_err=");    Serial.print(pan_err);
    Serial.print(" | tilt_pos="); Serial.print(tilt_pos);
    Serial.print(" tilt_cur=");   Serial.print(tilt_cur);
    Serial.print(" tilt_temp=");  Serial.print(tilt_data[OFFSET_TEMPERATURE]);
    Serial.print(" tilt_err=");   Serial.println(tilt_err);
#endif

    uint8_t tx[TX_FRAME_LEN];
    uint8_t i = 0;

    tx[i++] = FRAME_START;
    tx[i++] = current_mode;
    tx[i++] = pan_data[OFFSET_MOVING];
    tx[i++] = pan_data[OFFSET_MOVING_STATUS];
    tx[i++] = pan_data[OFFSET_PWM];
    tx[i++] = pan_data[OFFSET_PWM + 1];
    tx[i++] = pan_data[OFFSET_CURRENT];
    tx[i++] = pan_data[OFFSET_CURRENT + 1];
    tx[i++] = pan_data[OFFSET_VELOCITY];
    tx[i++] = pan_data[OFFSET_VELOCITY + 1];
    tx[i++] = pan_data[OFFSET_VELOCITY + 2];
    tx[i++] = pan_data[OFFSET_VELOCITY + 3];
    tx[i++] = pan_data[OFFSET_POSITION];
    tx[i++] = pan_data[OFFSET_POSITION + 1];
    tx[i++] = pan_data[OFFSET_POSITION + 2];
    tx[i++] = pan_data[OFFSET_POSITION + 3];
    tx[i++] = pan_data[OFFSET_VOLTAGE];
    tx[i++] = pan_data[OFFSET_VOLTAGE + 1];
    tx[i++] = pan_data[OFFSET_TEMPERATURE];
    tx[i++] = pan_err;
    tx[i++] = tilt_data[OFFSET_MOVING];
    tx[i++] = tilt_data[OFFSET_MOVING_STATUS];
    tx[i++] = tilt_data[OFFSET_PWM];
    tx[i++] = tilt_data[OFFSET_PWM + 1];
    tx[i++] = tilt_data[OFFSET_CURRENT];
    tx[i++] = tilt_data[OFFSET_CURRENT + 1];
    tx[i++] = tilt_data[OFFSET_VELOCITY];
    tx[i++] = tilt_data[OFFSET_VELOCITY + 1];
    tx[i++] = tilt_data[OFFSET_VELOCITY + 2];
    tx[i++] = tilt_data[OFFSET_VELOCITY + 3];
    tx[i++] = tilt_data[OFFSET_POSITION];
    tx[i++] = tilt_data[OFFSET_POSITION + 1];
    tx[i++] = tilt_data[OFFSET_POSITION + 2];
    tx[i++] = tilt_data[OFFSET_POSITION + 3];
    tx[i++] = tilt_data[OFFSET_VOLTAGE];
    tx[i++] = tilt_data[OFFSET_VOLTAGE + 1];
    tx[i++] = tilt_data[OFFSET_TEMPERATURE];
    tx[i++] = tilt_err;
    tx[i++] = calcChecksum(&tx[1], i - 1);
    tx[i++] = FRAME_END;

    if (DEBUG_SERIAL.availableForWrite() >= TX_FRAME_LEN)
        DEBUG_SERIAL.write(tx, TX_FRAME_LEN);
}

// ════════════════════════════════════════════════════════════
//  시리얼 모니터 명령 처리
// ════════════════════════════════════════════════════════════
void handle_serial_cmd()
{
    if (!Serial.available()) return;

    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("home")) {
        set_mode(MODE_MANUAL);
        manual_pan  = PAN_CENTER;
        manual_tilt = TILT_CENTER;
        dxl.setGoalPosition(PAN_ID,  PAN_CENTER);
        dxl.setGoalPosition(TILT_ID, TILT_CENTER);
        Serial.println("[CMD] HOME → pan=2047, tilt=2047");
        return;
    }

    if (line.startsWith("pt ")) {
        int spaceIdx = line.indexOf(' ', 3);
        if (spaceIdx < 0) {
            Serial.println("[CMD] 형식 오류: pt <pan> <tilt>");
            return;
        }
        int32_t pval = constrain((int32_t)line.substring(3, spaceIdx).toInt(), PAN_MIN,  PAN_MAX);
        int32_t tval = constrain((int32_t)line.substring(spaceIdx + 1).toInt(), TILT_MIN, TILT_MAX);
        set_mode(MODE_MANUAL);
        manual_pan  = pval;
        manual_tilt = tval;
        dxl.setGoalPosition(PAN_ID,  manual_pan);
        dxl.setGoalPosition(TILT_ID, manual_tilt);
        Serial.print("[CMD] PAN="); Serial.print(pval);
        Serial.print(" TILT=");     Serial.println(tval);
        return;
    }

    if (line.startsWith("p ")) {
        int32_t val = constrain((int32_t)line.substring(2).toInt(), PAN_MIN, PAN_MAX);
        set_mode(MODE_MANUAL);
        manual_pan = val;
        dxl.setGoalPosition(PAN_ID, manual_pan);
        Serial.print("[CMD] PAN → "); Serial.println(val);
        return;
    }

    if (line.startsWith("t ")) {
        int32_t val = constrain((int32_t)line.substring(2).toInt(), TILT_MIN, TILT_MAX);
        set_mode(MODE_MANUAL);
        manual_tilt = val;
        dxl.setGoalPosition(TILT_ID, manual_tilt);
        Serial.print("[CMD] TILT → "); Serial.println(val);
        return;
    }

    Serial.println("[CMD] 알 수 없는 명령");
    Serial.println("  p <0~4095>        PAN 이동");
    Serial.println("  t <0~4095>        TILT 이동");
    Serial.println("  pt <pan> <tilt>   PAN+TILT 동시 이동");
    Serial.println("  home              센터로 이동");
}

// ════════════════════════════════════════════════════════════
//  프레임 처리
// ════════════════════════════════════════════════════════════
void frame_handle(uint8_t *frame)
{
    if (frame[0] != FRAME_START || frame[10] != FRAME_END) {
        DBG("[RX] boundary error"); return;
    }
    uint8_t chk = calcChecksum(&frame[1], 8);
    if (frame[9] != chk) { DBG("[RX] checksum error"); return; }

    uint8_t  mode       = frame[1];
    uint8_t  btn        = frame[2];
    int32_t  pan        = (int32_t)((uint32_t)frame[3] | ((uint32_t)frame[4] << 8));
    int32_t  tilt       = (int32_t)((uint32_t)frame[5] | ((uint32_t)frame[6] << 8));
    uint8_t  new_scan_s = frame[7];
    uint8_t  new_man_s  = frame[8];

    Serial.print("[RX] mode="); Serial.print(mode);
    Serial.print(" btn=");      Serial.print(btn);
    Serial.print(" pan=");      Serial.print(pan);
    Serial.print(" tilt=");     Serial.println(tilt);

    if (new_scan_s > 0) scan_step   = constrain((int32_t)new_scan_s, STEP_MIN, STEP_MAX);
    if (new_man_s  > 0) manual_step = constrain((int32_t)new_man_s,  STEP_MIN, STEP_MAX);

    if (mode == MODE_TRACK) {
        track_pan  = constrain(pan,  PAN_MIN,  PAN_MAX);
        track_tilt = constrain(tilt, TILT_MIN, TILT_MAX);
        set_mode(MODE_TRACK);
    } else if (mode == MODE_MANUAL) {
        set_mode(MODE_MANUAL);
        if (btn == BTN_HOME) {
            manual_pan   = PAN_CENTER;
            manual_tilt  = TILT_CENTER;
            dxl.setGoalPosition(PAN_ID,  PAN_CENTER);
            dxl.setGoalPosition(TILT_ID, TILT_CENTER);
            manual_btn   = 0;
            home_moving  = true;
            home_tick    = millis();
            DBG("[HOME] moving to center");
        } else {
            manual_btn = btn;
            if (btn == 0 && (pan != 0 || tilt != 0)) {
                if (home_moving && (millis() - home_tick < HOME_GUARD_MS)) {
                    // 홈 이동 중 — pan/tilt 명령 무시
                } else {
                    home_moving = false;
                    int32_t new_pan  = constrain(pan,  PAN_MIN,  PAN_MAX);
                    int32_t new_tilt = constrain(tilt, TILT_MIN, TILT_MAX);
                    if (new_pan != manual_pan || new_tilt != manual_tilt) {
                        manual_pan  = new_pan;
                        manual_tilt = new_tilt;
                        dxl.setGoalPosition(PAN_ID,  manual_pan);
                        dxl.setGoalPosition(TILT_ID, manual_tilt);
                    }
                }
            }
        }
    } else if (mode == MODE_IDLE) {
        set_mode(MODE_IDLE);
    } else {
        set_mode(MODE_SCAN);
    }
}

// ════════════════════════════════════════════════════════════
//  모드별 업데이트
// ════════════════════════════════════════════════════════════
void update_scan()
{
    uint32_t now = millis();
    if (now - last_scan_tick < (uint32_t)SCAN_INTERVAL) return;
    last_scan_tick = now;

    dxl.setGoalPosition(PAN_ID,  scan_pos);
    dxl.setGoalPosition(TILT_ID, TILT_CENTER);

    scan_pos += scan_step * scan_dir;
    if (scan_pos >= PAN_MAX) { scan_pos = PAN_MAX; scan_dir = -1; }
    if (scan_pos <= PAN_MIN) { scan_pos = PAN_MIN; scan_dir =  1; }
}

void update_manual()
{
    if (manual_btn == 0) return;

    uint32_t now = millis();
    if (now - last_manual_tick < (uint32_t)MANUAL_INTERVAL) return;
    last_manual_tick = now;

    int32_t pan_delta = 0, tilt_delta = 0;
    if (manual_btn & BTN_PAN_PLUS)   pan_delta  += manual_step;
    if (manual_btn & BTN_PAN_MINUS)  pan_delta  -= manual_step;
    if (manual_btn & BTN_TILT_PLUS)  tilt_delta += manual_step;
    if (manual_btn & BTN_TILT_MINUS) tilt_delta -= manual_step;

    manual_pan  = constrain(manual_pan  + pan_delta,  PAN_MIN,  PAN_MAX);
    manual_tilt = constrain(manual_tilt + tilt_delta, TILT_MIN, TILT_MAX);

    dxl.setGoalPosition(PAN_ID,  manual_pan);
    dxl.setGoalPosition(TILT_ID, manual_tilt);
}

void update_track()
{
    if (track_pan == last_pan && track_tilt == last_tilt) return;
    dxl.setGoalPosition(PAN_ID,  track_pan);
    dxl.setGoalPosition(TILT_ID, track_tilt);
    last_pan  = track_pan;
    last_tilt = track_tilt;
}

// ════════════════════════════════════════════════════════════
//  setup / loop
// ════════════════════════════════════════════════════════════
void setup()
{
#if DEBUG_PRINT
    Serial.begin(115200);
    delay(2000);
    Serial.println("=== 시리얼 명령어 ===");
    Serial.println("  p <0~4095>        PAN 이동");
    Serial.println("  t <0~4095>        TILT 이동");
    Serial.println("  pt <pan> <tilt>   PAN+TILT 동시 이동");
    Serial.println("  home              센터(2047)로 이동");
    Serial.println("====================");
#endif
    DEBUG_SERIAL.begin(115200);

    dxl.begin(1000000);
    dxl.setPortProtocolVersion(DXL_PROTOCOL);

    if (!dxl.ping(PAN_ID))  Serial.println("Pan  실패!");
    else                     Serial.println("Pan  성공!");
    if (!dxl.ping(TILT_ID)) Serial.println("Tilt 실패!");
    else                     Serial.println("Tilt 성공!");

    dxl.torqueOff(PAN_ID);
    dxl.torqueOff(TILT_ID);
    dxl.setOperatingMode(PAN_ID,  OP_POSITION);
    dxl.setOperatingMode(TILT_ID, OP_POSITION);

    dxl.writeControlTableItem(PROFILE_VELOCITY,     PAN_ID,  PROFILE_VEL_SCAN);
    dxl.writeControlTableItem(PROFILE_ACCELERATION, PAN_ID,  PROFILE_ACC_SCAN);
    dxl.writeControlTableItem(PROFILE_VELOCITY,     TILT_ID, PROFILE_VEL_SCAN);
    dxl.writeControlTableItem(PROFILE_ACCELERATION, TILT_ID, PROFILE_ACC_SCAN);

    dxl.torqueOn(PAN_ID);
    dxl.torqueOn(TILT_ID);

    DBG("OpenRB-150 ready  |  mode: IDLE");
}

void loop()
{
    handle_serial_cmd();

    while (DEBUG_SERIAL.available()) {
        uint8_t b = DEBUG_SERIAL.read();
        if (rx_idx == 0 && b != FRAME_START) continue;
        if (rx_idx < RX_FRAME_LEN) rx_buf[rx_idx++] = b;
        if (rx_idx == RX_FRAME_LEN) {
            frame_handle(rx_buf);
            rx_idx = 0;
        }
    }

    switch (current_mode) {
        case MODE_SCAN:   update_scan();   break;
        case MODE_MANUAL: update_manual(); break;
        case MODE_TRACK:  update_track();  break;
        case MODE_IDLE:                    break;
    }

    uint32_t interval;
    if      (current_mode == MODE_SCAN)   interval = SCAN_STATUS_INTERVAL;
    else if (current_mode == MODE_MANUAL) interval = MANUAL_STATUS_INTERVAL;
    else if (current_mode == MODE_IDLE)   interval = MANUAL_STATUS_INTERVAL;
    else                                  interval = TRACK_STATUS_INTERVAL;

    uint32_t now = millis();
    if (now - last_status_tick >= interval) {
        send_status();
        last_status_tick = now;
    }
}