# AS5600 software I2C integration

Ported from Motor2/Project/makefile/Firmware/Interface/{Src,Inc}.
Reference project is unchanged. The current ADC event recorder is backed up as
src/test2.cpp.before_soft_i2c.bak; the earlier motor control backup remains intact.

## Wiring
- PA2 -> SCL, PA3 -> SDA; common GND.
- Use external pull-ups to an STM32-compatible voltage (normally 3.3V).
- OUT/PA0 is not read. No PWM-mode configuration or OTP writes are performed.
- USB CDC remains the serial interface, 115200 in the host tool.

## Behaviour
Default: torque mode, target 0, 7 pole pairs, 2V limit; P=0.1 I=0 D=0,
velocity LPF 20ms, minimum velocity interval 5ms. Alignment is still performed
at boot after sensor checks succeed. The library clamps alignment voltage to
the motor voltage limit. Software I2C uses the reference 5us half-period and
25ms SCL-release timeout; actual loop speed must be measured on the board.

The sensor reads ANGLE at 0x0E/0x0F in a single transaction, masks to 12 bits,
and converts counts with 2*pi/4096. Failure does not publish a partial sample.
On a detected transaction error, PB12 is lowered and the fault is latched.
The SCL timeout can delay detection by up to its timeout; this is not a
hardware instantaneous fault detector. Calibration can finish its remaining
software steps after a fault, but PB12 stays disabled and readiness is rejected.
Repair and reboot to clear faults; ME1 cannot bypass the latch.
No SimpleFOC library files are changed.

## Commands and test sequence
1. Compile/upload yourself. Observe boot calibration and Motor ready.
2. Studio: device command M, then Pull Params. Send ME0 before manual rotation.
3. Turn slowly in both directions across zero; monitor cumulative angle/velocity.
4. Send S: raw=last valid 12-bit count; magnet=status bits (MD=0x20,
   ML=0x10, MH=0x08); status=I2C result; errors=communication failure count;
   read_us=duration of the last angle transaction; fault=latched fault flag.
   S refreshes magnet status when healthy without replacing the angle read time.
   Magnet validity failure can set fault=1 with status=0/errors=0.
   I2C status values: 0 OK, 1 NACK, 2 TIMEOUT, 3 BUS_BUSY, 4 INVALID_ARGUMENT,
   5 BUS_ERROR, 6 ARBITRATION_LOST, 7 NOT_INITIALIZED.
5. M0, ME1, MC0, M1: test torque. MC1, M3: test velocity. M0: zero target.
6. VP/VI/VD read gains; VP0.1/VI0.2/VD0 write. LF/LF0.02 read/write filter.
   Changes are RAM-only. Studio monitoring defaults off and is controlled by Studio.
7. With output disabled, disconnect the sensor and confirm a latched fault and
   rejection of ME1. Reconnect and reboot for calibration.

Source/interface inspection only: no build, flashing or hardware tests performed.
