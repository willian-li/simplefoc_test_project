#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include <drivers/drv8301/drv8301.h>

// STM32 USBSerial gates TX on DTR; Studio often leaves DTR low.
extern "C" {
  extern volatile bool dtrState;
}

// 24-slot stator: pole pairs unknown. Start with 11 (common 24N22P).
// Change at runtime with P (example: P7). Studio uses command ID M.
BLDCMotor motor = BLDCMotor(11);
SPIClass driver_spi(PC12, PC11, PC10); // MOSI, MISO, SCK
DRV8301Driver3PWM driver(PA8, PA9, PA10, PC13, PB12, &driver_spi);

Commander command = Commander(Serial);
float openloop_voltage = 6.0f;

void applyOpenloopDriveVoltage() {
  if (fabsf(motor.target) < 1e-3f) {
    motor.voltage_limit = 0.0f;
  } else {
    motor.voltage_limit = openloop_voltage;
  }
}

// Open-loop loop is ~80kHz; Studio MMD100 would flood ~800 plot lines/s.
// Cap wall-clock monitor emit rate (~50Hz) without fighting Studio's MMD value.
static const unsigned long MONITOR_MIN_PERIOD_MS = 20;
unsigned long last_monitor_ms = 0;

void runThrottledMonitor() {
  if (!motor.monitor_downsample) {
    return;
  }
  const unsigned long now = millis();
  if ((now - last_monitor_ms) < MONITOR_MIN_PERIOD_MS) {
    return;
  }
  last_monitor_ms = now;
  const unsigned int ds = motor.monitor_downsample;
  motor.monitor_downsample = 1; // force one emit this call
  motor.monitor();
  motor.monitor_downsample = ds;
}

void doMotor(char* cmd) {
  command.motor(&motor, cmd);
  // Studio MLU / target changes come through here.
  if (fabsf(motor.target) >= 1e-3f && motor.voltage_limit > 0.05f) {
    openloop_voltage = motor.voltage_limit;
  }
  applyOpenloopDriveVoltage();
}

void doPolePairs(char* cmd) {
  const long pp = atol(cmd);
  if (pp < 1 || pp > 64) {
    Serial.println(F("P: use 1..64"));
    return;
  }
  motor.pole_pairs = (int)pp;
  Serial.print(F("pole_pairs="));
  Serial.println(motor.pole_pairs);
}

void setup() {
  Serial.begin(115200);
  Serial.dtr(false);
  dtrState = true;
  delay(500);

  // Register before driver init so Studio can talk during boot.
  command.add('M', doMotor, "Motor");
  command.add('P', doPolePairs, "Pole pairs");

  driver.voltage_power_supply = 24;
  driver.voltage_limit = 20;
  if (!driver.init()) {
    Serial.println(F("Driver init failed!"));
    return;
  }
  motor.linkDriver(&driver);

  // Open-loop voltage mode. No encoder / no initFOC.
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::velocity_openloop;
  motor.voltage_limit = openloop_voltage;
  motor.voltage_sensor_align = openloop_voltage;
  motor.updateVelocityLimit(130.0f); // ~1240 rpm at 50KV / 24V

  motor.useMonitoring(Serial);
  // Keep quiet until Studio enables monitoring (MMD).
  motor.monitor_downsample = 0;
  motor.monitor_variables = _MON_TARGET | _MON_VEL | _MON_ANGLE | _MON_VOLT_Q;

  if (!motor.init()) {
    Serial.println(F("Motor init failed!"));
    return;
  }

  motor.target = 0;
  applyOpenloopDriveVoltage();
  Serial.println(F("Motor ready."));
}

void loop() {
  // Refresh CDC TX gate; STM32 USBSerial can drop output after a TX timeout.
  dtrState = true;
  applyOpenloopDriveVoltage();
  // Open loop: move advances angle, loopFOC applies PWM.
  motor.move();
  motor.loopFOC();
  runThrottledMonitor();
  command.run();
}
