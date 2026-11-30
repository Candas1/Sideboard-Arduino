#include <Arduino.h>
#include <defines.h>
#include <config.h>

#ifdef HOVER_SERIAL
  #include <Hoverserial.h>
  Hoverserial hoverserial(Serial2);
#endif

#ifdef IBUS
  #include "Ibus.h"
  #ifdef ARDUINO_ARCH_STM32
    HardwareSerial ibusSerial(PA10, PA9);   // USART1 (stm32duino only creates Serial2 on these boards)
  #else
    #define ibusSerial Serial1              // GD32: USART0 on PA10 (RX) / PA9 (TX)
  #endif
  Ibus ibus(ibusSerial);
#endif

#ifdef REMOTE
  #include <RCSwitch.h>
  RCSwitch mySwitch = RCSwitch();
#endif

#ifdef DEBUG_SERIAL
  #include <RTTStream.h>
  RTTStream rtt;
  #include <DebugCommander.h>
  DebugCommander commander(rtt);
  int debug = 0;
#endif

#ifdef IMU
  #include "Imu.h"
  Imu imuDevice;                       // finds the chip from its WHO_AM_I (see Imu.h)
  int imu_found = 0;
  ImuSample imu;                       // latest IMU sample

  // I2C fast mode for the IMU. Call after every Wire.begin(), which sets 100 kHz.
  static void setImuI2cClock(){
    Wire.setClock(IMU_I2C_CLOCK);
  }

  #ifdef AHRS
    #include "TiltFilter.h"
    TiltFilter filter;                 // pitch/roll, no yaw (see TiltFilter.h)
  #endif

#endif //IMU

#if defined(IMU) && defined(DEBUG_SERIAL)
  #include <Wire.h>
  // Read the ID registers directly, before (and independently of) the driver's
  // detection, to identify an unknown IMU and tell a bus problem from a wrong ID:
  //   0x75: WHO_AM_I of the MPU6050 family (MPU6050 0x68, ICM-20689 0x98, ...)
  //   0x00: WHO_AM_I of the ICM-20x48 family (ICM-20618, ICM-20948)
  static int readImuReg(uint8_t addr, uint8_t reg){
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return -1;            // no ACK
    if (Wire.requestFrom(addr, (uint8_t)1) != 1) return -1;
    return Wire.read();
  }

  static void printImuId(int id){
    if (id < 0) { DEBUG_SERIAL.print(F("--")); return; }
    DEBUG_SERIAL.print(F("0x"));
    DEBUG_SERIAL.print(id, HEX);
  }

  void probeImu(){
    Wire.begin();
    setImuI2cClock();
    for (uint8_t addr = 0x68; addr <= 0x69; addr++){         // AD0 low / high
      DEBUG_SERIAL.print(F("IMU @0x"));
      DEBUG_SERIAL.print(addr, HEX);
      int id75 = readImuReg(addr, 0x75);
      int id00 = readImuReg(addr, 0x00);
      if (id75 < 0 && id00 < 0){
        DEBUG_SERIAL.println(F(": no ACK"));
        continue;
      }
      DEBUG_SERIAL.print(F(": reg 0x75="));
      printImuId(id75);
      DEBUG_SERIAL.print(F(" reg 0x00="));
      printImuId(id00);
      DEBUG_SERIAL.println();
    }
  }

  void onCmdWhoAmI(char* cmd){ probeImu(); }
#endif


// Callbacks for custom commander commands
#ifdef DEBUG_SERIAL
  #ifdef HOVER_SERIAL
  void onCmdSerialIn(char* cmd){ debug ^= PRINT_SERIAL_IN; }
  void onCmdSerialOut(char* cmd){ debug ^= PRINT_SERIAL_OUT; }
  #endif
  #ifdef REMOTE
  void onCmdRemote(char* cmd){ debug ^= PRINT_REMOTE; }
  #endif
#endif

#ifdef DEBUG_SERIAL
// ########################## TELEMETRY ##########################
// Machine-readable lines for tools/rtt_monitor.py:
//   "$H,<names>"  header, printed when telemetry is enabled
//   "$T,<values>" one sample every TIME_TELEMETRY ms
// The fields depend on the enabled features; the header always matches.
void printTelemetryHeader(){
  DEBUG_SERIAL.print(F("$H,ms,s1,s2"));
  #ifdef IMU
    DEBUG_SERIAL.print(F(",ax,ay,az,gx,gy,gz,imu_temp"));
    #ifdef AHRS
      DEBUG_SERIAL.print(F(",roll,pitch,roll_bias,pitch_bias"));
    #endif
  #endif
  #ifdef HOVER_SERIAL
    DEBUG_SERIAL.print(F(",tx_cmd1,tx_cmd2,tx_pitch,tx_dpitch,tx_sensors"));
    DEBUG_SERIAL.print(F(",rx_frames,rx_cmd1,rx_cmd2,rx_speedR,rx_speedL,rx_bat,rx_temp,rx_led"));
  #endif
  #ifdef IBUS
    DEBUG_SERIAL.print(F(",ibus_frames,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,ch9,ch10"));
  #endif
  DEBUG_SERIAL.println();
}

// Functions, not macros: one print call each keeps flash use low (GD32F130C6: 32 KB)
static void TELEM(long v)  { DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(v); }
static void TELEMF(float v){ DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(v, 3); }

void printTelemetry(){
  DEBUG_SERIAL.print(F("$T,"));
  DEBUG_SERIAL.print(millis());
  TELEM(digitalRead(SENSOR1_PIN));
  TELEM(digitalRead(SENSOR2_PIN));
  #ifdef IMU
    TELEMF(imu.ax); TELEMF(imu.ay); TELEMF(imu.az);
    TELEMF(imu.gx); TELEMF(imu.gy); TELEMF(imu.gz);
    TELEMF(imu.temp);
    #ifdef AHRS
      TELEMF(filter.getRoll()); TELEMF(filter.getPitch());
      TELEMF(filter.getRollRateBias()); TELEMF(filter.getPitchRateBias());
    #endif
  #endif
  #ifdef HOVER_SERIAL
    const SerialCommand &c = hoverserial.getCommand();
    TELEM(c.cmd1); TELEM(c.cmd2); TELEM(c.pitch); TELEM(c.dPitch); TELEM(c.sensors);
    const SerialFeedback &f = hoverserial.getFeedback();
    TELEM(hoverserial.getFeedbackCount());
    TELEM(f.cmd1); TELEM(f.cmd2); TELEM(f.speedR_meas); TELEM(f.speedL_meas);
    TELEM(f.batVoltage); TELEM(f.boardTemp); TELEM(f.cmdLed);
  #endif
  #ifdef IBUS
    TELEM(ibus.getFrameCount());
    for (uint8_t n = 1; n <= 10; n++) TELEM(ibus.channel(n));
  #endif
  DEBUG_SERIAL.println();
}

// p: toggle telemetry, p1: on, p0: off
void onCmdTelemetry(char* cmd){
  if (cmd[0] == '1')      debug |= PRINT_TELEMETRY;
  else if (cmd[0] == '0') debug &= ~PRINT_TELEMETRY;
  else                    debug ^= PRINT_TELEMETRY;
  if (debug & PRINT_TELEMETRY) printTelemetryHeader();
}
#endif

// ########################## SETUP ##########################
void setup(){
  // Define Leds as output
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_UP_PIN, OUTPUT);
  pinMode(LED_DOWN_PIN, OUTPUT);

  // Turn all Leds ON for half a second and then OFF
  digitalWrite(LED_RED_PIN,HIGH);
  digitalWrite(LED_GREEN_PIN,HIGH);
  digitalWrite(LED_YELLOW_PIN,HIGH);
  digitalWrite(LED_UP_PIN,HIGH);
  digitalWrite(LED_DOWN_PIN,HIGH);
  delay(500);
  digitalWrite(LED_RED_PIN,LOW);
  digitalWrite(LED_GREEN_PIN,LOW);
  digitalWrite(LED_YELLOW_PIN,LOW);
  digitalWrite(LED_UP_PIN,LOW);
  digitalWrite(LED_DOWN_PIN,LOW);
 
  // Define Sensors as input
  pinMode(SENSOR1_PIN, INPUT);
  pinMode(SENSOR2_PIN, INPUT);

  #ifdef HOVER_SERIAL
    Serial2.begin(HOVER_SERIAL_BAUD);
  #endif

  #ifdef IBUS
    ibusSerial.begin(IBUS_BAUD);
  #endif

  #ifdef REMOTE
    mySwitch.enableReceive(digitalPinToInterrupt(RECEIVER_PIN));  // Receiver on interrupt
  #endif
  
  #if defined(IMU) && defined(AHRS)
    filter.begin(1000.0f / TIME_IMU, TILT_TIME_CONSTANT, TILT_BIAS_TIME_CONSTANT);   // updated every TIME_IMU ms
  #endif

  #ifdef IMU
    #ifdef DEBUG_SERIAL
      probeImu();                                    // prints the IMU IDs even if begin() rejects the chip
      commander.add('w',onCmdWhoAmI,"IMU WHO_AM_I");
    #endif
    if (!imuDevice.begin()){
      digitalWrite(LED_RED_PIN,HIGH);
      #ifdef DEBUG_SERIAL
      DEBUG_SERIAL.println(F("Failed to find IMU chip"));
      #endif
    }else{
      setImuI2cClock();
      digitalWrite(LED_GREEN_PIN,HIGH);
      #ifdef DEBUG_SERIAL
      DEBUG_SERIAL.print(F("IMU found: "));
      DEBUG_SERIAL.print(imuDevice.name());
      DEBUG_SERIAL.print(F(" @0x"));
      DEBUG_SERIAL.println(imuDevice.address(), HEX);
      #endif
      imu_found = 1;
    }
  #endif //IMU 


  // Add custom commander commands
  #ifdef DEBUG_SERIAL
    commander.add('p',onCmdTelemetry,"Telemetry (p1 on, p0 off)");
    #ifdef HOVER_SERIAL
      commander.add('i',onCmdSerialIn,"Print Serial In");
      commander.add('o',onCmdSerialOut,"Print Serial Out");
    #endif
    #ifdef REMOTE
      commander.add('r',onCmdRemote,"Print Remote");
    #endif

    DEBUG_SERIAL.println(F("Hoverboard Serial v1.0"));
  #endif

}


// ########################## LEDS ##########################
// With a mainboard link, the mainboard owns the LEDs (cmdLed). Without one
// (as hoverboard-sideboard-hack-STM): yellow blinks = no valid feedback,
// red blinks = IMU not found, green = IMU OK. Called every TIME_SEND ms.
static void writeLeds(uint16_t leds){
  digitalWrite(LED_RED_PIN,    leds & LED_RED_SET    ? HIGH : LOW);
  digitalWrite(LED_GREEN_PIN,  leds & LED_GREEN_SET  ? HIGH : LOW);
  digitalWrite(LED_YELLOW_PIN, leds & LED_YELLOW_SET ? HIGH : LOW);
  digitalWrite(LED_UP_PIN,     leds & LED_UP_SET     ? HIGH : LOW);
  digitalWrite(LED_DOWN_PIN,   leds & LED_DOWN_SET   ? HIGH : LOW);
}

void handleLeds(){
  static bool blink = false;
  blink = !blink;
  uint16_t leds = 0;
  #ifdef HOVER_SERIAL
    if (hoverserial.feedbackOk()){
      writeLeds(hoverserial.getCmdLed());
      return;
    }
    if (blink) leds |= LED_YELLOW_SET;
  #endif
  #ifdef IMU
    if (imu_found)  leds |= LED_GREEN_SET;
    else if (blink) leds |= LED_RED_SET;
  #endif
  writeLeds(leds);
}

// ########################## IBUS ##########################
#if defined(IBUS) && defined(HOVER_SERIAL)
// Position of a switch channel: 2 positions -> 0/1, 3 positions -> 0/1/2
static uint8_t switchPosition(uint16_t us, bool threePositions){
  if (threePositions) return (us < 1250) ? 0 : (us < 1850) ? 1 : 2;
  return us > 1850;
}

// Stick channel -> command: 1000..2000 us -> -1000..1000, 0 near the middle
static int16_t stickCommand(uint16_t us){
  int16_t offset = (int16_t)us - 1500;
  if (abs(offset) <= IBUS_DEADBAND) return 0;
  return offset * 2;
}

// Channels -> mainboard command (see config.h)
static void applyIbus(){
  if (!ibus.ok()){                                   // no receiver or signal lost: stop
    hoverserial.setCmd1(0);
    hoverserial.setCmd2(0);
    hoverserial.setAux(0);
    return;
  }
  hoverserial.setCmd1(stickCommand(ibus.channel(1)));
  hoverserial.setCmd2(stickCommand(ibus.channel(2)));
  hoverserial.setAux(switchPosition(ibus.channel(7), false));
  hoverserial.setCtrlTyp((ctrlTyp_t)switchPosition(ibus.channel(8), true));
  hoverserial.setCtrlMod((ctrlMod_t)switchPosition(ibus.channel(9), true));
  hoverserial.setFieldWeak(switchPosition(ibus.channel(10), false));
}
#endif

// ########################## LOOP ##########################

unsigned long iTimeSend = 0;
#ifdef IMU
  unsigned long iTimeImu = 0;
#endif

void loop(){

  #ifdef HOVER_SERIAL
    // Check for new received data
    hoverserial.receive();
  #endif

  #ifdef IBUS
    ibus.receive();
  #endif

  #ifdef DEBUG_SERIAL
    commander.run(); // reads Serial instance form constructor
  #endif
  
  #ifdef IMU
    // Fixed-rate IMU update: the AHRS filter assumes 1000/TIME_IMU Hz
    if (imu_found && (millis() - iTimeImu >= TIME_IMU)){
      iTimeImu += TIME_IMU;
      if (millis() - iTimeImu >= TIME_IMU) iTimeImu = millis();   // fell behind (e.g. at boot): resync, don't burst
      imuDevice.read(imu);                  // one 14-byte I2C read

      #ifdef AHRS
        filter.update(imu);
      #endif
    }
  #endif //IMU

  #ifdef DEBUG_SERIAL
    static unsigned long iTimeTelemetry = 0;
    if ((debug & PRINT_TELEMETRY) && (millis() - iTimeTelemetry >= TIME_TELEMETRY)){
      iTimeTelemetry = millis();
      printTelemetry();
    }
  #endif

  // Delay
  unsigned long timeNow = millis();
  if (timeNow - iTimeSend < TIME_SEND) return;   // wrap-safe
  iTimeSend = timeNow;
  
  #ifdef REMOTE
    if (mySwitch.available()) {
      #ifdef DEBUG_SERIAL
        if (debug & PRINT_REMOTE){
          DEBUG_SERIAL.print(F("Received "));
          DEBUG_SERIAL.print(mySwitch.getReceivedValue());
          DEBUG_SERIAL.print(F(" / "));
          DEBUG_SERIAL.print(mySwitch.getReceivedBitlength());
          DEBUG_SERIAL.print(F("bit "));
          DEBUG_SERIAL.print(F("Protocol: "));
          DEBUG_SERIAL.println(mySwitch.getReceivedProtocol());
        }
      #endif

      int button_pressed = 0;
      switch(mySwitch.getReceivedValue()){
        case REMOTE_BUTTON1:
          button_pressed = 1;
          #ifdef HOVER_SERIAL
            hoverserial.setCtrlTyp(FOC_CTRL);
          #endif
          break;
        case REMOTE_BUTTON2:
          button_pressed = 2;
          #ifdef HOVER_SERIAL
            hoverserial.setCtrlTyp(SIN_CTRL);
          #endif
          break;
        case REMOTE_BUTTON3:
          button_pressed = 3;
          #ifdef HOVER_SERIAL
            hoverserial.setCtrlTyp(COM_CTRL);
          #endif
          break;
        case REMOTE_BUTTON4:
          button_pressed = 4;
          break;
      }

      #ifdef DEBUG_SERIAL 
        if (button_pressed > 0){
          DEBUG_SERIAL.print(F("Button "));
          DEBUG_SERIAL.print(button_pressed); 
          DEBUG_SERIAL.println(F(" pressed"));
        }
      #endif

      mySwitch.resetAvailable();
    }
  #endif

  #ifdef HOVER_SERIAL
    #ifdef IMU
      hoverserial.setImuStatus(imu_found);
      #ifdef AHRS
        if (imu_found){
          hoverserial.setPitch((int16_t)(filter.getPitch() * 100.0f),             // [deg*100]
                               (int16_t)CLAMP((imu.gy * 57.29578f - filter.getPitchRateBias()) * 16.4f, -32768.0f, 32767.0f)); // LSB at 2000 deg/s, bias removed
        }
      #endif
    #endif
    #if defined(IBUS)
      applyIbus();
    #elif defined(TEST)
      hoverserial.test();
    #else
      hoverserial.setCmd1(0);
      hoverserial.setCmd2(0);
    #endif
    hoverserial.send();
  #endif

  handleLeds();
}
