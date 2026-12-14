#include <SimpleFOC.h>
#include <AS5600SoftI2C.h>
#include <current_sense/hardware_specific/stm32/stm32f4/stm32f4_timing_diagnostics.h>

AS5600SoftI2C sensor;
BLDCMotor motor(7);
BLDCDriver6PWM driver(PA8, PB13, PA9, PB14, PA10, PB15, PB12);
Commander command(Serial);


LowsideCurrentSense current_sense = LowsideCurrentSense(0.0005f, 10.0f, _NC, PC0, PC1);

bool driver_ready = false;
bool motor_initialized_ok = false;
bool fault_reported = false;
bool current_sense_ready = false;
const char* init_stage = "startup";

void printAdcTiming() {
  F4AdcTimingSnapshot s{};
  if (!simplefocF4AdcTimingSnapshot(s)) {
    Serial.println(F("ADC_TIM no injected completion recorded"));
    return;
  }
  Serial.print(F("ADC_TIM completions=")); Serial.print(s.count);
  Serial.print(F(" CNT=")); Serial.print(s.cnt);
  Serial.print(F(" DIR=")); Serial.print(s.dir);
  Serial.print(F(" ARR=")); Serial.print(s.arr);
  Serial.print(F(" RCR=")); Serial.println(s.rcr);
  Serial.print(F("ADC_TIM CCR1=")); Serial.print(s.ccr1);
  Serial.print(F(" CCR2=")); Serial.print(s.ccr2);
  Serial.print(F(" CCR3=")); Serial.println(s.ccr3);
  Serial.print(F("ADC_TIM CNT_min=")); Serial.print(s.cnt_min);
  Serial.print(F(" CNT_max=")); Serial.print(s.cnt_max);
  Serial.print(F(" up=")); Serial.print(s.up_count);
  Serial.print(F(" down=")); Serial.println(s.down_count);
  Serial.print(F("ADC_TIM raw_PC0=")); Serial.print(s.raw1);
  Serial.print(F(" raw_PC1=")); Serial.println(s.raw2);
}

// Read the existing PWM-synchronized ADC results, never analogRead(): that
// could reconfigure the ADC. Physical PC0/PC1 stay fixed across phase swaps.
void onAlignmentDiagnostic(char phase, uint8_t stage, float voltage,
                           const PhaseCurrent_s& currents) {
  static float before_pc0, before_pc1, applied_pc0, applied_pc1;
  static float ua, ub, uc;
  if (stage == 0) {
    _startADC3PinConversionLowSide();
    before_pc0 = _readADCVoltageLowSide(PC0, current_sense.params);
    before_pc1 = _readADCVoltageLowSide(PC1, current_sense.params);
    return;
  }
  if (stage == 1) {
    _startADC3PinConversionLowSide();
    applied_pc0 = _readADCVoltageLowSide(PC0, current_sense.params);
    applied_pc1 = _readADCVoltageLowSide(PC1, current_sense.params);
    ua = driver.dc_a * driver.voltage_power_supply;
    ub = driver.dc_b * driver.voltage_power_supply;
    uc = driver.dc_c * driver.voltage_power_supply;
    return;
  }
  // Print only after the original alignment code restores its zero vector.
  Serial.print(F("ALIGN phase=")); Serial.print(phase);
  Serial.print(F(" align_V=")); Serial.print(voltage, 6);
  Serial.print(F(" applied_delta_V="));
  Serial.println(phase == 'A' ? ua - ub : ub - ua, 6);
  Serial.print(F("ALIGN PWM_command_V Ua=")); Serial.print(ua, 6);
  Serial.print(F(" Ub=")); Serial.print(ub, 6);
  Serial.print(F(" Uc=")); Serial.println(uc, 6);
  Serial.print(F("ALIGN averaged_A Ia=")); Serial.print(currents.a, 6);
  Serial.print(F(" Ib=")); Serial.print(currents.b, 6);
  Serial.print(F(" Ic=")); Serial.println(currents.c, 6);
  Serial.print(F("ALIGN ADC_before_V PC0=")); Serial.print(before_pc0, 6);
  Serial.print(F(" PC1=")); Serial.println(before_pc1, 6);
  Serial.print(F("ALIGN ADC_applied_V PC0=")); Serial.print(applied_pc0, 6);
  Serial.print(F(" PC1=")); Serial.println(applied_pc1, 6);
  Serial.print(F("ALIGN phase_pins A=")); Serial.print(current_sense.pinA);
  Serial.print(F(" B=")); Serial.print(current_sense.pinB);
  Serial.print(F(" C=")); Serial.println(current_sense.pinC);
  printAdcTiming();
}

// Called synchronously inside the failed sensor read, including alignment.
void onSensorFault() {
  digitalWrite(PB12, LOW);
  motor.enabled = 0;
  motor_initialized_ok = false;

  if (driver_ready) driver.disable();
}

void doMotor(char* cmd) {
  if (!motor_initialized_ok || sensor.faulted()) {
    Serial.print(F("ERR: motor unavailable; stage="));
    Serial.print(init_stage);
    Serial.println(F("; send S/C for diagnostics; reboot after repair."));
    return;
  }
  command.motor(&motor, cmd);
}
void onPID(char* cmd) { command.pid(&motor.PID_velocity, cmd); }
void onLPF(char* cmd) { command.lpf(&motor.LPF_velocity, cmd); }
// Read-only diagnostics; works even if FOC alignment failed.
void onCurrentStatus(char*) {
  Serial.print(F("C stage=")); Serial.print(init_stage);
  Serial.print(F(" initialized=")); Serial.println(current_sense_ready ? 1 : 0);
  if (!current_sense_ready) return;
  Serial.print(F("C offset_B_V=")); Serial.print(current_sense.offset_ib, 6);
  Serial.print(F(" offset_C_V=")); Serial.println(current_sense.offset_ic, 6);
  Serial.print(F("C gain_B_A_per_V=")); Serial.print(current_sense.gain_b, 3);
  Serial.print(F(" gain_C_A_per_V=")); Serial.println(current_sense.gain_c, 3);
  printAdcTiming();
}
void onStatus(char*) {
  if (!sensor.faulted()) sensor.refreshMagnetStatus();
  Serial.print(F("S raw=")); Serial.print(sensor.rawAngle());
  Serial.print(F(" magnet=0x")); Serial.print(sensor.magnetStatus(), HEX);
  Serial.print(F(" status=")); Serial.print((int)sensor.lastStatus());
  Serial.print(F(" errors=")); Serial.print(sensor.errorCount());
  Serial.print(F(" read_us=")); Serial.print(sensor.readTimeUs());
  Serial.print(F(" fault=")); Serial.println(sensor.faulted() ? 1 : 0);
}

void setup() {
  digitalWrite(PB12, LOW);
  pinMode(PB12, OUTPUT);
  const uint32_t pwm_pins[] = {PA8, PB13, PA9, PB14, PA10, PB15};
  for (uint32_t pin : pwm_pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(115200);
  delay(1000);
  SimpleFOCDebug::enable(&Serial);
  command.add('M', doMotor, "Motor");
  command.add('V', onPID, "pid");
  command.add('L', onLPF, "lpf");
  command.add('S', onStatus, "AS5600 diagnostics");
  command.add('C', onCurrentStatus, "Current sense diagnostics");
  command.decimal_places = 5;

  sensor.min_elapsed_time = 0.005f;
  init_stage = "sensor init";
  if (!sensor.begin(onSensorFault)) {
    Serial.println(F("AS5600 init failed. Output disabled; send S."));
    return;
  }

  motor.linkSensor(&sensor);
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 6;
  init_stage = "driver init";
  if (!driver.init()) {
    digitalWrite(PB12, LOW);
    Serial.println(F("Driver init failed!"));
    return;
  }
  driver_ready = true;
  motor.linkDriver(&driver);
  // Required for ADC/PWM synchronization. B/C shunts: 0.5 mOhm, gain 10.
  // Gain must match the actual DRV8301 register setting.
  current_sense.linkDriver(&driver);

  motor.voltage_limit = 2.0f;
  motor.voltage_sensor_align = 3;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::torque;
  motor.PID_velocity.P = 0.1f;
  motor.PID_velocity.I = 0.0f;
  motor.PID_velocity.D = 0.0f;
  motor.LPF_velocity.Tf = 0.020f;
  motor.useMonitoring(Serial);
  // Official test_current format: Iq, Id in mA. Studio can change this mask.
  motor.monitor_downsample = 100;
  motor.monitor_variables = _MON_CURR_Q | _MON_CURR_D;

  init_stage = "motor init";
  if (!motor.init()) {
    onSensorFault();
    Serial.println(F("Motor init failed!"));
    return;
  }
  // PB12 must be high and the driver settled before offset calibration.
  // motor.init() above enables this board's driver with a zero voltage vector.
  init_stage = "current sense init";
  current_sense.skip_align = false;
  current_sense.alignment_diagnostic = onAlignmentDiagnostic;
  if (!current_sense.init()) {
    onSensorFault();
    Serial.println(F("Current sense init failed. Output disabled."));
    return;
  }
  current_sense_ready = true;
  motor.linkCurrentSense(&current_sense);
  onCurrentStatus(nullptr);

  init_stage = "FOC alignment";
  if (!motor.initFOC() || sensor.faulted()) {
    onSensorFault();
    Serial.println(F("FOC init failed. Output disabled; reboot after repair."));
    onCurrentStatus(nullptr);
    return;
  }
  motor.target = 0;
  motor_initialized_ok = true;
  init_stage = "ready";

  Serial.println(F("Motor ready. Torque mode. AS5600 software I2C: PA2=SCL PA3=SDA."));
  Serial.println(F("M0/M1/M2: torque voltage. MC1 then M3: velocity. MC2 then M3.14: angle."));
  Serial.println(F("ME0: disable; ME1: enable. VP/VI/VD: PID. LF: filter seconds. S: diagnostics."));
  Serial.println(F("Defaults: P=0.1 I=0 D=0 Tf=0.02 voltage_limit=2V."));
  Serial.println(F("Current test: Iq[mA], Id[mA]. Start M0, then M0.2. C: offsets/gains."));
}

void loop() {
  if (motor_initialized_ok && !sensor.faulted()) {
    motor.loopFOC(); // Updates the sensor even when ME0 has disabled the motor.
    if (!sensor.faulted()) {
      motor.move();
      motor.monitor();
    }
  }
 
  if (sensor.faulted() && !fault_reported) {
    fault_reported = true;
    Serial.println(F("ERR: AS5600 fault latched; output disabled. Send S. Repair and reboot."));
  }
  command.run();
}
