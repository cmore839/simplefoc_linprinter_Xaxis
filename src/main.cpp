#include <Arduino.h>
#include "SimpleFOC.h"
#include "SimpleFOCDrivers.h"
#include "utilities/stm32math/STM32G4CORDICTrigFunctions.h"
#include "communication/HWStepDirListener.h"

// ============================================================================
//  Mechanics / units
// ============================================================================
constexpr int   ENC_PPR       = 1110;
constexpr float RAD_PER_COUNT = _2PI / (4.0f * ENC_PPR);   // quadrature: 4440 counts per "rev"
constexpr float MM_PER_RAD    = 40.0f / _PI;               // 12.732395 mm/rad
constexpr float STEP_RAD      = 0.0014f;                   // rad per Klipper step

// ============================================================================
//  Tuning
// ============================================================================
constexpr float SUPPLY_VOLTAGE    = 31.0f;
constexpr long  PWM_FREQ          = 20000;
constexpr float PHASE_RESISTANCE  = 6.80f;
constexpr float D_INDUCTANCE      = 2.40e-3f;
constexpr float Q_INDUCTANCE      = 3.30e-3f;
constexpr float CURRENT_BANDWIDTH = 330.0f * 0.9f;          // Hz
constexpr float CURRENT_LIMIT     = 3.0f;                   // A
constexpr float VELOCITY_LIMIT    = 999.0f;                 // rad/s
constexpr float VEL_P             = 0.0858f * 0.9f;         // 164 Hz bandwidth
constexpr float VEL_LPF_TF        = 1.0f / (820.0f * 0.9f);
constexpr float ANGLE_P           = 550.0f * 0.9f;
constexpr float FF_LPF_TF         = 0.002f;                 // feed-forward velocity filter

// Fixed for this axis (Y axis is CCW). Alignment verifies it every boot.
const Direction SENSOR_DIRECTION  = Direction::CW;

// Alignment
constexpr float ALIGN_VOLTAGE     = 12.0f;
constexpr float ALIGN_VOLTAGE_MAX = 16.0f;
constexpr int   ALIGN_ATTEMPTS    = 3;
constexpr float ALIGN_CHECK_TOL   = 0.5f;                   // rad electrical

// Standstill hold: once Klipper stops stepping, position errors inside this
// band are treated as zero so the loop doesn't chase single encoder counts.
constexpr float HOLD_DEADBAND     = 1.5f * RAD_PER_COUNT;   // +-1 count
constexpr uint32_t HOLD_IDLE_US   = 20000;                  // no steps for 20 ms -> idle

// Following error
constexpr float    HARD_ERROR_MM    = 50.0f;  // trips immediately
constexpr float    SLOW_ERROR_MM    = 5.0f;   // trips if it persists...
constexpr uint32_t SLOW_ERROR_MS    = 2000;   // ...this long

// Klipper enable
const int     PIN_KLIPPER_EN      = PB7;
constexpr int ENABLE_DEBOUNCE_MS  = 5;

// Copies M1's live-tunable gains to M2 at 10 Hz, so you can tweak M1 from the
// debugger and both motors follow. Set to 0 once tuning is done.
#define LIVE_TUNING 1

// Trace capture for tuning: records M1's control signals at loop rate into RAM
// and prints them as CSV afterwards. See the serial commands in traceCommand().
#define TRACE 1

// ============================================================================
//  Hardware
// ============================================================================
BLDCMotor M1 = BLDCMotor(2);   // Probably leave as 2 for every linear motor combo
BLDCMotor M2 = BLDCMotor(2);
BLDCDriver3PWM DR1 = BLDCDriver3PWM(PC9,  PB4, PC7, PA9);  // M1 - Lower
BLDCDriver3PWM DR2 = BLDCDriver3PWM(PB10, PB3, PA5, PA8);  // M2 - Upper
Encoder E1 = Encoder(PC6, PC8, ENC_PPR);
Encoder E2 = Encoder(PB1, PB2, ENC_PPR);
LowsideCurrentSense CS1 = LowsideCurrentSense(0.01, 50, PA4, PA0, _NC);
LowsideCurrentSense CS2 = LowsideCurrentSense(0.01, 50, PB0, PA1, _NC);
HWStepDirListener SD1 = HWStepDirListener(TIM1, STEP_RAD);  // TIM1: PC0 step, PC1 dir
LowPassFilter v_ff_filter = LowPassFilter(FF_LPF_TF);

void doA1() { E1.handleA(); }
void doB1() { E1.handleB(); }
void doA2() { E2.handleA(); }
void doB2() { E2.handleB(); }

// ============================================================================
//  State
// ============================================================================
float received_angle = 0;
float received_velocity = 0;

bool axis_ok      = false;  // both motors aligned
bool axis_enabled = false;
bool fault        = false;  // following-error trip; cleared by Klipper disabling the axis

float    last_target  = 0;
uint32_t last_step_us = 0;
uint32_t slow_err_since_ms = 0;

// Telemetry (watch in the debugger; updated at 100 Hz)
PhaseCurrent_s current1, current2;
float set_distance_mm = 0;
float actual_distance1_mm = 0, actual_distance2_mm = 0;
float actual_distance1_velocity = 0, actual_distance2_velocity = 0;
float position_error1 = 0, position_error2 = 0;
float ff_velocity = 0;
uint32_t looptime = 0;   // us for one pass of the control loop
uint32_t loop_hz  = 0;

// ============================================================================
//  Helpers
// ============================================================================
void configureMotor(BLDCMotor& M, BLDCDriver3PWM& DR, LowsideCurrentSense& CS,
                    Encoder& E, void (*isrA)(), void (*isrB)()) {
  E.quadrature = Quadrature::ON;
  E.min_elapsed_time = 0.000050f;   // 20 kHz sensor update
  E.init();
  E.enableInterrupts(isrA, isrB);
  M.linkSensor(&E);

  DR.pwm_frequency = PWM_FREQ;
  DR.voltage_power_supply = SUPPLY_VOLTAGE;
  DR.init();

  M.voltage_limit = SUPPLY_VOLTAGE;
  M.current_limit = CURRENT_LIMIT;
  M.velocity_limit = VELOCITY_LIMIT;
  M.voltage_sensor_align = ALIGN_VOLTAGE;

  M.PID_velocity.P = VEL_P;
  M.PID_velocity.I = 0;
  M.PID_velocity.D = 0;
  M.PID_velocity.output_ramp = 0;
  M.LPF_velocity.Tf = VEL_LPF_TF;

  M.P_angle.P = ANGLE_P;
  M.P_angle.I = 0;
  M.P_angle.D = 0;
  M.P_angle.output_ramp = 0;
  M.LPF_angle.Tf = 0;

  // current loop, pole-zero cancellation tuning
  M.PID_current_q.P = Q_INDUCTANCE * CURRENT_BANDWIDTH * _2PI;
  M.PID_current_q.I = M.PID_current_q.P * PHASE_RESISTANCE / Q_INDUCTANCE;
  M.PID_current_d.P = D_INDUCTANCE * CURRENT_BANDWIDTH * _2PI;
  M.PID_current_d.I = M.PID_current_d.P * PHASE_RESISTANCE / D_INDUCTANCE;
  M.LPF_current_q.Tf = 1.0f / (5.0f * CURRENT_BANDWIDTH);
  M.LPF_current_d.Tf = 1.0f / (5.0f * CURRENT_BANDWIDTH);
  M.motion_downsample = 0;
  M.sensor_direction = SENSOR_DIRECTION;

  CS.linkDriver(&DR);
  M.linkDriver(&DR);
  CS.skip_align = false;
  CS.init();
  CS.gain_a *= -1;
  M.linkCurrentSense(&CS);

  M.foc_modulation    = FOCModulationType::SpaceVectorPWM;
  M.controller        = MotionControlType::angle;
  M.torque_controller = TorqueControlType::foc_current;
  M.init();   // leaves the driver enabled
}

// After initFOC, push the mover 90 deg electrical forward and confirm the
// calibrated electrical angle agrees. Catches a bad zero angle (mover didn't
// move during the hold) and a wrong SENSOR_DIRECTION.
bool verifyAlignment(BLDCMotor& M, float v) {
  // setPhaseVoltage(v, 0, 3PI/2) defines electrical 0, so holding at 0 (= 3PI/2 + PI/2)
  // should read back as PI/2.
  // Re-lock first (current-sense alignment moved the mover), using the same
  // two-step approach so we never start from the zero-torque point.
  M.setPhaseVoltage(v, 0, _PI);
  delay(200);
  M.setPhaseVoltage(v, 0, _3PI_2);
  delay(200);
  M.setPhaseVoltage(v, 0, 0);
  delay(300);
  M.sensor->update();
  float err = _normalizeAngle(M.electricalAngle() - _PI_2 + _PI) - _PI;   // wrap to [-PI, PI)
  // return to the alignment position and release
  M.setPhaseVoltage(v, 0, _3PI_2);
  delay(200);
  M.setPhaseVoltage(0, 0, 0);
  if (fabsf(err) > ALIGN_CHECK_TOL) {
    Serial.print("   check failed, electrical error (rad): ");
    Serial.println(err);
    return false;
  }
  return true;
}

// initFOC() with pre-positioning, a sanity check and retries.
//
// With sensor_direction fixed, initFOC only does a 700 ms hold at 3PI/2
// electrical and takes whatever the encoder reads as zero. If the mover sits
// ~180 deg from that vector, it gets ~zero force, stays put, and zero_electric_angle
// comes out wrong. Pulling it first to PI and then to 3PI/2 guarantees one of
// the two steps has full torque, so it's always locked on before initFOC reads it.
bool alignMotor(BLDCMotor& M, const char* name) {
  float v = ALIGN_VOLTAGE;
  for (int attempt = 1; attempt <= ALIGN_ATTEMPTS; attempt++) {
    M.enable();                       // initFOC() disables the motor on failure
    M.setPhaseVoltage(v, 0, _PI);
    delay(250);
    M.setPhaseVoltage(v, 0, _3PI_2);
    delay(250);

    M.sensor_direction     = SENSOR_DIRECTION;
    M.zero_electric_angle  = NOT_SET;
    M.voltage_sensor_align = v;
    if (M.initFOC() && verifyAlignment(M, v)) {
      Serial.print("***"); Serial.print(name); Serial.print(" aligned, attempt ");
      Serial.print(attempt); Serial.print(", "); Serial.print(v); Serial.println(" V***");
      return true;
    }
    Serial.print("***"); Serial.print(name); Serial.print(" align attempt ");
    Serial.print(attempt); Serial.println(" failed***");
    v = fminf(v * 1.25f, ALIGN_VOLTAGE_MAX);
  }
  Serial.println("   (if the check fails every time, SENSOR_DIRECTION is probably wrong)");
  return false;
}

// Re-reference a motor so "where it is now" == "where Klipper thinks it is".
// sensor_offset only shifts shaft_angle; commutation uses the raw sensor angle,
// so this is safe at any time.
void rebase(BLDCMotor& M, float target) {
  M.sensor->update();
  float raw = M.sensor_direction * M.sensor->getAngle();
  M.sensor_offset = raw - target;
  M.shaft_angle   = target;
}

// Position fed to move(). While Klipper is idle, an error inside the deadband
// is replaced by "you're already there", so the loop doesn't chase a single
// encoder count back and forth.
inline float holdTarget(BLDCMotor& M, float target, bool idle) {
  if (!idle) return target;
  float pos = M.sensor_direction * M.sensor->getAngle() - M.sensor_offset;  // fresh, after loopFOC's update()
  return (fabsf(target - pos) < HOLD_DEADBAND) ? pos : target;
}

void enableAxis() {
  SD1.update();
  rebase(M1, received_angle);
  rebase(M2, received_angle);
  M1.enable();   // enable() also resets all PIDs
  M2.enable();
  slow_err_since_ms = 0;
  axis_enabled = true;
}

void disableAxis() {
  M1.disable();
  M2.disable();
  axis_enabled = false;
}

void tripFault(const char* why) {
  disableAxis();
  fault = true;
  Serial.print("CRITICAL: "); Serial.print(why);
  Serial.print(" M1 err "); Serial.print(position_error1);
  Serial.print(" mm, M2 err "); Serial.print(position_error2);
  Serial.println(" mm. Toggle Klipper enable to reset.");
}

// ============================================================================
//  Trace capture
// ============================================================================
#if TRACE
constexpr int TRACE_LEN = 1500;           // 32 B each -> 48 KB of RAM
struct TraceSample {
  uint32_t t_us;
  float target, ff_vel, pos, vel, vel_sp, iq_sp, iq;
};
TraceSample trace_buf[TRACE_LEN];
enum class TraceState { Off, Armed, Recording, Dumping };
TraceState trace_state = TraceState::Off;
int trace_decim = 1;      // record every Nth loop
int trace_n = 0, trace_dump_i = -1, trace_skip = 0;
uint32_t trace_t0 = 0;

// Serial commands (115200 baud):
//   t      arm: start recording on the next move (first step after idle)
//   T      start recording now (e.g. to capture standstill buzz)
//   d<n>   record every n-th loop (d1 = every loop, d4 = 4x longer window)
void traceCommand() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 't' || c == 'T') {
    trace_n = 0;
    trace_skip = 0;
    trace_t0 = micros();
    trace_state = (c == 't') ? TraceState::Armed : TraceState::Recording;
    Serial.println(c == 't' ? "trace armed" : "trace recording");
  } else if (c == 'd') {
    int n = Serial.parseInt();
    if (n >= 1) trace_decim = n;
    Serial.print("trace decimation "); Serial.println(trace_decim);
  }
}

inline void traceRecord(uint32_t now_us, bool move_started) {
  if (trace_state == TraceState::Armed && move_started) {
    trace_state = TraceState::Recording;
    trace_t0 = now_us;
  }
  if (trace_state != TraceState::Recording) return;
  if (++trace_skip < trace_decim) return;
  trace_skip = 0;
  TraceSample& t = trace_buf[trace_n];
  t.t_us   = now_us - trace_t0;
  t.target = M1.shaft_angle_sp;
  t.ff_vel = M1.feed_forward_velocity;
  t.pos    = M1.shaft_angle;
  t.vel    = M1.shaft_velocity;
  t.vel_sp = M1.shaft_velocity_sp;
  t.iq_sp  = M1.current_sp;
  t.iq     = M1.current.q;
  if (++trace_n >= TRACE_LEN) { trace_state = TraceState::Dumping; trace_dump_i = -1; }
}

// Prints only what fits in the serial TX buffer, so the control loop never blocks.
void traceDump() {
  if (trace_state != TraceState::Dumping) return;
  while (Serial.availableForWrite() > 100) {
    if (trace_dump_i < 0) {
      Serial.println("t_us,target_mm,ff_vel_mms,pos_mm,vel_mms,vel_sp_mms,iq_sp_A,iq_A");
    } else if (trace_dump_i < TRACE_LEN) {
      const TraceSample& t = trace_buf[trace_dump_i];
      Serial.print(t.t_us);                    Serial.print(',');
      Serial.print(t.target * MM_PER_RAD, 4);  Serial.print(',');
      Serial.print(t.ff_vel * MM_PER_RAD, 2);  Serial.print(',');
      Serial.print(t.pos    * MM_PER_RAD, 4);  Serial.print(',');
      Serial.print(t.vel    * MM_PER_RAD, 2);  Serial.print(',');
      Serial.print(t.vel_sp * MM_PER_RAD, 2);  Serial.print(',');
      Serial.print(t.iq_sp, 4);                Serial.print(',');
      Serial.println(t.iq, 4);
    } else {
      Serial.println("trace end");
      trace_state = TraceState::Off;
      return;
    }
    trace_dump_i++;
  }
}
#endif

#if LIVE_TUNING
// Only parameters that matter after init. Driver/PWM settings, voltage_limit
// and current_limit are consumed by init() and do nothing when changed later;
// the runtime current limit lives in PID_velocity.limit.
void syncTuning() {
  M2.velocity_limit = M1.velocity_limit;
  M2.P_angle.P = M1.P_angle.P;
  M2.P_angle.I = M1.P_angle.I;
  M2.P_angle.D = M1.P_angle.D;
  M2.P_angle.output_ramp = M1.P_angle.output_ramp;
  M2.LPF_angle.Tf = M1.LPF_angle.Tf;
  M2.PID_velocity.P = M1.PID_velocity.P;
  M2.PID_velocity.I = M1.PID_velocity.I;
  M2.PID_velocity.D = M1.PID_velocity.D;
  M2.PID_velocity.limit = M1.PID_velocity.limit;
  M2.PID_velocity.output_ramp = M1.PID_velocity.output_ramp;
  M2.LPF_velocity.Tf = M1.LPF_velocity.Tf;
  M2.PID_current_q.P = M1.PID_current_q.P;
  M2.PID_current_q.I = M1.PID_current_q.I;
  M2.PID_current_d.P = M1.PID_current_d.P;
  M2.PID_current_d.I = M1.PID_current_d.I;
  M2.LPF_current_q.Tf = M1.LPF_current_q.Tf;
  M2.LPF_current_d.Tf = M1.LPF_current_d.Tf;
  M2.motion_downsample = M1.motion_downsample;
}
#endif

// ============================================================================
//  Setup
// ============================================================================
void setup() {
  Serial.begin(115200);
  SimpleFOCDebug::enable();
  SimpleFOC_CORDIC_Config();

  configureMotor(M1, DR1, CS1, E1, doA1, doB1);
  configureMotor(M2, DR2, CS2, E2, doA2, doB2);
  // Keep the other motor off while one aligns, so its shorted windings don't
  // add drag if the two movers share a carriage.
  M2.disable();
  bool ok1 = alignMotor(M1, "M1");
  M1.disable();
  bool ok2 = alignMotor(M2, "M2");
  M2.disable();
  axis_ok = ok1 && ok2;
  if (!axis_ok) Serial.println("***ALIGNMENT FAILED - axis will not enable***");

  SD1.init();
  SD1.attach(&received_angle, &received_velocity);
  pinMode(PIN_KLIPPER_EN, INPUT);
  last_step_us = micros();
}

// ============================================================================
//  Slow tasks (1 kHz): enable pin, following error, telemetry
// ============================================================================
void slowTasks(uint32_t now_ms) {
  static int en_stable = 0;
  static bool en_last = false;
  static uint32_t tick = 0;
  tick++;

  // --- Klipper enable, debounced ---
  bool en = digitalRead(PIN_KLIPPER_EN);
  en_stable = (en == en_last) ? en_stable + 1 : 0;
  en_last = en;
  if (en_stable == ENABLE_DEBOUNCE_MS) {
    if (!en) {
      if (axis_enabled) disableAxis();
      fault = false;
    } else if (!axis_enabled && axis_ok && !fault) {
      enableAxis();
    }
  }

  // --- Following error ---
  set_distance_mm = received_angle * MM_PER_RAD;
  position_error1 = set_distance_mm - M1.shaft_angle * MM_PER_RAD;
  position_error2 = set_distance_mm - M2.shaft_angle * MM_PER_RAD;
  if (axis_enabled) {
    float worst = fmaxf(fabsf(position_error1), fabsf(position_error2));
    if (worst > HARD_ERROR_MM) {
      tripFault("Hard following error.");
    } else if (worst > SLOW_ERROR_MM) {
      if (!slow_err_since_ms) slow_err_since_ms = now_ms;
      else if (now_ms - slow_err_since_ms > SLOW_ERROR_MS) tripFault("Timed following error.");
    } else {
      slow_err_since_ms = 0;
    }
  }

#if TRACE
  traceCommand();
  traceDump();
#endif

  // --- Telemetry at 100 Hz ---
  if (tick % 10 == 0) {
    current1 = CS1.getPhaseCurrents();
    current2 = CS2.getPhaseCurrents();
    actual_distance1_mm = M1.shaft_angle * MM_PER_RAD;
    actual_distance2_mm = M2.shaft_angle * MM_PER_RAD;
    actual_distance1_velocity = M1.shaft_velocity * MM_PER_RAD;
    actual_distance2_velocity = M2.shaft_velocity * MM_PER_RAD;
#if LIVE_TUNING
    if (tick % 100 == 0) syncTuning();
#endif
  }
}

// ============================================================================
//  Loop
// ============================================================================
void loop() {
  static uint32_t last_ms = 0, loops = 0, rate_ms = 0;
  uint32_t t0 = micros();

  SD1.update();
  float target = received_angle;
  bool was_idle = (t0 - last_step_us) > HOLD_IDLE_US;
  if (target != last_target) { last_target = target; last_step_us = t0; }
  bool idle = (t0 - last_step_us) > HOLD_IDLE_US;

  ff_velocity = v_ff_filter(received_velocity);
  M1.feed_forward_velocity = ff_velocity;
  M2.feed_forward_velocity = ff_velocity;

  // Always run: when disabled these just update the sensors and shaft_angle,
  // so position is tracked even while the axis is off.
  M1.loopFOC();
  M2.loopFOC();
  M1.move(holdTarget(M1, target, idle));
  M2.move(holdTarget(M2, target, idle));
#if TRACE
  traceRecord(t0, was_idle && !idle);
#endif

  // Time-based scheduling: the loop runs much faster while disabled, so loop
  // counters don't map to a fixed time.
  uint32_t now_ms = millis();
  if (now_ms != last_ms) {
    last_ms = now_ms;
    looptime = micros() - t0;
    slowTasks(now_ms);
  }
  loops++;
  if (now_ms - rate_ms >= 1000) { loop_hz = loops; loops = 0; rate_ms = now_ms; }
}
