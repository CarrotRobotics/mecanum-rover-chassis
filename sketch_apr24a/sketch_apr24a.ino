#define ROVER_TYPE WR6100A_30

#include <Arduino.h>
#include <vs_wrc058_wr6100a.h>

#define WDTIME 0

void setRoverSpeed(float vx, float vy, float wz);
void stopRover();
void updateMotorControl();

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Mecanum Rover Serial Control");
  Serial.println("1: forward 0.1 m/s");
  Serial.println("2: stop");
  Serial.println("3: left 0.1 m/s");
  Serial.println("4: rotate 0.3 rad/s");
  Serial.println("0: stop");

  setLPOW_EN(true);

  std_motor_param[MAX_SPEED] = 1.6;
  std_motor_param[MAX_RAD]   = 3.14;
  std_motor_param[MAX_ACC]   = 1.0;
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

  Serial.println("Ready");
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == '1') {
      setRoverSpeed(0.1, 0.0, 0.0);
      Serial.println("Forward: vx = 0.1 m/s");
    }
    else if (cmd == '2' || cmd == '0') {
      stopRover();
      Serial.println("Stop");
    }
    else if (cmd == '3') {
      setRoverSpeed(0.0, 0.1, 0.0);
      Serial.println("Left: vy = 0.1 m/s");
    }
    else if (cmd == '4') {
      setRoverSpeed(0.0, 0.0, 0.3);
      Serial.println("Rotate: wz = 0.3 rad/s");
    }
    else if (cmd == '\n' || cmd == '\r') {
      // ignore
    }
    else {
      Serial.println("Unknown command");
    }
  }

  updateMotorControl();
}

void setRoverSpeed(float vx, float vy, float wz) {
  wrc058.s16Map(MS16_S_XS, (int16_t)(vx * 1000.0));
  wrc058.s16Map(MS16_S_YS, (int16_t)(vy * 1000.0));
  wrc058.s16Map(MS16_S_ZS, (int16_t)(wz * 1000.0));

  setCtrlMode(MODE_SPD);
  setO_EN(ON_ON);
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