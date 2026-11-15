// rover_dist.ino — Mecanum Rover 3.0 (VS-WRC058, WR6100A) serial speed control
// for the closed-loop social-distance experiment (Thor sends speed commands).
//
// Based on sketch_apr24a.ino (same motor init). Changes:
//   1. Line-based commands, so Thor can send continuous speeds:
//        V <vx>            forward(+)/backward(-) speed in m/s, e.g. "V 0.15", "V -0.1"
//        V <vx> <vy> <wz>  full velocity (m/s, m/s, rad/s)
//        S                 stop
//        PING              -> "PONG"
//      Old one-character commands still work when sent as a line:
//        1 forward 0.1 | 5 backward 0.1 (new) | 3 left 0.1 | 4 rotate 0.3 | 2 / 0 stop
//   2. Safety:
//      - speed limits: |vx|,|vy| <= MAX_LIN_CMD, |wz| <= MAX_ROT_CMD (commands are clipped)
//      - dead-man timeout: if no command arrives for CMD_TIMEOUT_MS while moving, the
//        rover stops by itself (protects against Thor crash / USB unplug)
//      - acceleration limit lowered from 1.0 to 0.5 m/s^2 (smoother start/stop near people)
//
// Replies: "Ready" after init, "OK ..." per command, "TIMEOUT stop", "ERR ...".

#define ROVER_TYPE WR6100A_30

#include <Arduino.h>
#include <vs_wrc058_wr6100a.h>

#define WDTIME 0

// ---- experiment safety parameters (change here, then re-flash) ----
const float MAX_LIN_CMD = 0.30;           // m/s, max |vx| and |vy| accepted from Thor
const float MAX_ROT_CMD = 0.50;           // rad/s, max |wz|
const unsigned long CMD_TIMEOUT_MS = 500; // stop if Thor goes quiet this long
// -------------------------------------------------------------------

void setRoverSpeed(float vx, float vy, float wz);
void stopRover();
void updateMotorControl();
void handleLine(char *line);

static char lineBuf[64];
static uint8_t lineLen = 0;
static unsigned long lastCmdMs = 0;
static bool moving = false;

static float clampf(float x, float lim) {
  if (x > lim) return lim;
  if (x < -lim) return -lim;
  return x;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Mecanum Rover rover_dist");
  Serial.println("V <vx> [vy wz] | S | PING | 1 fwd 5 back 3 left 4 rot 2/0 stop");

  setLPOW_EN(true);

  std_motor_param[MAX_SPEED] = 1.6;
  std_motor_param[MAX_RAD]   = 3.14;
  std_motor_param[MAX_ACC]   = 0.5;   // was 1.0
  std_motor_param[MAX_V_X]   = 1.6;
  std_motor_param[MAX_V_Y]   = 1.6;
  std_motor_param[MAX_RV_Z]  = 3.14;

  wrc058.memMapClean();

  wrc058.u16Map(MU16_P_SLIMX, std_motor_param[MAX_V_X] * 1000.0);
  wrc058.u16Map(MU16_P_SLIMY, std_motor_param[MAX_V_Y] * 1000.0);
  wrc058.u16Map(MU16_P_RLIM,  std_motor_param[MAX_RV_Z] * 1000.0);
  wrc058.u16Map(MU16_P_ALIM,  std_motor_param[MAX_ACC] * 1000.0);

  setMortorParam2Std();
  setBodyDetail(ROVER_TYPE);

  wdTime = WDTIME;

  setupInterruptTimer();
  clearPersBuf();

  wrc058.initMemmap(19.0);

  delay(50);

  initP_BTN();

  Serial.println("Motor init start");

  iMtrFL.setDEPin(12);
  iMtrFR.setDEPin(15);
  iMtrRL.setDEPin(12);
  iMtrRR.setDEPin(15);

  SerialIWS.begin(38400, SERIAL_8N1, 26, 27);
  SerialIWS_Right.begin(38400, SERIAL_8N1, 16, 17);

  iMtrFL.changeBaud();
  iMtrFR.changeBaud();
  iMtrRL.changeBaud();
  iMtrRR.changeBaud();

  SerialIWS.begin(115200, SERIAL_8N1, 26, 27);
  SerialIWS_Right.begin(115200, SERIAL_8N1, 16, 17);

  iMtrFL.init(ROVER_TYPE);
  iMtrFR.init(ROVER_TYPE);
  iMtrRL.init(ROVER_TYPE);
  iMtrRR.init(ROVER_TYPE);

  setDIN(ROVER_TYPE);
  spiInit();

  stopRover();
  lastCmdMs = millis();

  Serial.println("Ready");
}

void loop() {
  // read one complete line at a time (non-blocking)
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;  // overlong line: drop it
      Serial.println("ERR line too long");
    }
  }

  // dead-man timeout
  if (moving && (millis() - lastCmdMs > CMD_TIMEOUT_MS)) {
    stopRover();
    Serial.println("TIMEOUT stop");
  }

  updateMotorControl();
}

void handleLine(char *line) {
  while (*line == ' ') line++;
  lastCmdMs = millis();

  // legacy one-character commands
  if (line[1] == '\0') {
    switch (line[0]) {
      case '1': setRoverSpeed(0.1, 0.0, 0.0);  Serial.println("OK fwd 0.1"); return;
      case '5': setRoverSpeed(-0.1, 0.0, 0.0); Serial.println("OK back 0.1"); return;
      case '3': setRoverSpeed(0.0, 0.1, 0.0);  Serial.println("OK left 0.1"); return;
      case '4': setRoverSpeed(0.0, 0.0, 0.3);  Serial.println("OK rot 0.3"); return;
      case '2': case '0': case 'S': case 's':
        stopRover(); Serial.println("OK stop"); return;
    }
  }

  if (strcmp(line, "PING") == 0) { Serial.println("PONG"); return; }

  if (line[0] == 'V' || line[0] == 'v') {
    float vx = 0, vy = 0, wz = 0;
    int n = sscanf(line + 1, "%f %f %f", &vx, &vy, &wz);
    if (n != 1 && n != 3) { Serial.println("ERR usage: V vx [vy wz]"); return; }
    vx = clampf(vx, MAX_LIN_CMD);
    vy = clampf(vy, MAX_LIN_CMD);
    wz = clampf(wz, MAX_ROT_CMD);
    setRoverSpeed(vx, vy, wz);
    Serial.print("OK V ");
    Serial.print(vx, 3); Serial.print(' ');
    Serial.print(vy, 3); Serial.print(' ');
    Serial.println(wz, 3);
    return;
  }

  Serial.println("ERR unknown");
}

void setRoverSpeed(float vx, float vy, float wz) {
  wrc058.s16Map(MS16_S_XS, (int16_t)lroundf(vx * 1000.0f));
  wrc058.s16Map(MS16_S_YS, (int16_t)lroundf(vy * 1000.0f));
  wrc058.s16Map(MS16_S_ZS, (int16_t)lroundf(wz * 1000.0f));

  setCtrlMode(MODE_SPD);
  setO_EN(ON_ON);

  moving = (vx != 0.0f || vy != 0.0f || wz != 0.0f);
}

void stopRover() {
  setRoverSpeed(0.0, 0.0, 0.0);
}

void updateMotorControl() {
  if (isInterrupt) {
    isInterrupt = false;

    setTimeNow();
    chkPowOffT();
    checkWDT();

    memCom2V();
    ctl2Vcom();

    setIMGain();
    updIMGain();

    wrc058.u16Map(MU16_IM_ERR0, iMtrFL.sendMTRSpd(iMtrFL.calcTSpd(iMtrFL.calcRPMCom(v_com[F_L]))));
    wrc058.u16Map(MU16_IM_ERR1, iMtrFR.sendMTRSpd(iMtrFR.calcTSpd(iMtrFR.calcRPMCom(v_com[F_R]))));
    wrc058.u16Map(MU16_IM_ERR2, iMtrRL.sendMTRSpd(iMtrRL.calcTSpd(iMtrRL.calcRPMCom(v_com[R_L]))));
    wrc058.u16Map(MU16_IM_ERR3, iMtrRR.sendMTRSpd(iMtrRR.calcTSpd(iMtrRR.calcRPMCom(v_com[R_R]))));

    getV_IN();
    chkVLevel();

    getRoverV();
    getMCur();

    chkWDT(&wrc058);

    updO_EN();
    chkLEDFlag();
  }
}
