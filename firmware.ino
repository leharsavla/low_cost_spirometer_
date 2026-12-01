// Test 5: GUIDED BLOW TEST  (zero 3 s -> you blow -> records 7 s -> automatic report)

// What happens, step by step (Serial Monitor, 115200 baud):
//   1. You press Enter.
//   2. ZEROING for 3 s. Mouthpiece OUT of your mouth, tube still. It checks the sensor is alive
//      AND that the zero is quiet and not drifting (wet or moving tubes are rejected here).
//   3. It says BLOW NOW. Breathe in fully, seal your lips on the mouthpiece, and blow out as
//      hard and as long as you can. It waits up to 20 s for you to start.
//   4. When it detects the blow it records for 7 s more (plus 0.5 s from just before the start).
//   5. It prints: PEF, FEV1, FEV6, FVC, FEV1/FVC, exhale time, start-of-blow check, ripple, and
//      a validity verdict. Then press Enter for another attempt.
//

#include <math.h>

// ---------- settings you may edit ----------
const int   PIN_SENSOR  = 34;
const float VS_VOLTS    = 5.0;     // MEASURE the sensor's VS pin with a multimeter and type it here
const int   N_AVG       = 8;       // ADC reads per 1 ms tick

const float ZERO_S      = 3.0;     // zeroing time
const float WAIT_S      = 20.0;    // how long it waits for you to start blowing
const float RECORD_S    = 7.0;     // for information: recording time after the start (fixed in code: 1400 samples)

const float D_INLET_MM  = 30.0;    // replace with your CALIPER-MEASURED values
const float D_THROAT_MM = 14.0;
const float CD          = 0.98;    // ASSUMED for a 3D-printed tube. Calibrate against a known volume.
const float RHO         = 1.2;     // air density, kg/m3
const float BTPS_FACTOR = 1.00;    // 1.00 = no correction. About 1.10 at 20 C, 1.075 at 25 C if the breath cooled to room temp.

const float START_PA    = 20.0;    // blow is detected when pressure rises this far above the verified zero
const float FLOOR_PA    = 4.0;     // minimum flow floor; it is raised automatically to 3x the rest noise (see zeroStep)
const float END_HOLD_S  = 1.0;     // exhale is over when flow stays at zero this long
const float MIN_PEF_LS  = 1.0;     // below this peak flow it is not treated as a real blow
const bool  PRINT_CURVE = true;    // print the flow/volume curve afterwards (copy into Excel to plot)

// limits for the checks.
const float ZERO_MAX_NOISE_PA = 6.0;   // zero rejected if the rest noise is above this
const float ZERO_MAX_DRIFT_PA = 5.0;   // zero rejected if the first and last second of the zero differ by more
const float QUIET_PA          = 8.0;   // pressure below this counts as quiet (arming and local zero)
const float ARM_S             = 0.5;   // the tube must be quiet this long before a blow can trigger
const float FVC_MAX_L         = 8.0;   // a volume above this is treated as not plausible
const float RATIO_MIN         = 0.40;  // FEV1/FVC below this is treated as not plausible for this instrument
const float PEF_MAX_T_S       = 0.50;  // peak flow later than this after the start is not a forced blow
const float RIPPLE_MAX_PCT    = 50.0;  // ripple above this makes the result invalid
const float CLIP_MV           = 148.0; // ADC reads at or below this are at the ADC floor (about 142 mV)
const float CLIP_MAX_PCT      = 2.0;   // more than this share of clipped reads makes the result invalid

// fixed sampling plan (array sizes depend on these numbers)
const float SAMPLE_HZ = 200.0;
const int   SUB_N     = 5;         // 1 kHz ticks averaged into each 5 ms sample
const int   RING_N    = 200;       // 1.0 s of history while waiting
const int   PRE_N     = 100;       // 0.5 s kept from before the trigger
const int   REC_N     = 1400;      // 7.0 s recorded after the trigger
const int   TOT_N     = PRE_N + REC_N;
const int   SMOOTH_N  = 10;        // 50 ms moving average

const float MV_PER_PA = 0.09f * VS_VOLTS;               // MPX5010DP: 0.09 * Vs mV per Pa
const float DT = 1.0f / SAMPLE_HZ;
const uint32_t PERIOD_US = (uint32_t)(1000000.0f / SAMPLE_HZ);
const uint32_t TICK_US   = PERIOD_US / SUB_N;           // 1000 us

float K_LS = 0;                   // Q[L/s] = K_LS * sqrt(dP[Pa])
float ring[RING_N];
int   wPos = 0;
float rec[TOT_N];                 // dP in Pa
float sm[TOT_N];                  // smoothed dP
float qf[TOT_N];                  // flow, L/s
float vol[TOT_N];                 // cumulative volume, L

int   attempt = 0;
float accFvc[8], accFev1[8];
int   nAcc = 0;
uint32_t nextUs = 0;

float floorPa = FLOOR_PA;         // flow floor in use (raised to 3x rest noise at each zeroing)
float zeroNoisePa = 0;
bool  countClip = false;
uint32_t clipReads = 0, totalReads = 0;
uint32_t overruns = 0;            // samples that took longer than planned

void computeK() {
  float d2 = D_THROAT_MM / 1000.0f;
  float beta = D_THROAT_MM / D_INLET_MM;
  float a2 = 3.14159265f / 4.0f * d2 * d2;
  K_LS = CD * a2 * sqrtf(2.0f / (RHO * (1.0f - powf(beta, 4.0f)))) * 1000.0f;
}

float readMV() {
  uint32_t sum = 0;
  for (int i = 0; i < N_AVG; i++) {
    uint32_t r = analogReadMilliVolts(PIN_SENSOR);
    sum += r;
    if (countClip) { totalReads++; if (r <= CLIP_MV) clipReads++; }
  }
  return sum / (float)N_AVG;
}

void startClock() { nextUs = micros() + TICK_US; }

float sampleMV() {
  float s = 0;
  for (int k = 0; k < SUB_N; k++) {
    while ((int32_t)(micros() - nextUs) < 0) { }
    if ((int32_t)(micros() - nextUs) > (int32_t)TICK_US) overruns++;
    nextUs += TICK_US;
    s += readMV();
  }
  return s / SUB_N;
}

void waitKey() {
  while (!Serial.available()) delay(10);
  while (Serial.available()) Serial.read();
}

// ---- Step 2: zero for ZERO_S, check the sensor, leave the last second in the ring buffer
bool zeroStep(float &zeroMV) {
  Serial.println();
  Serial.println("ZEROING for 3 s: mouthpiece OUT of your mouth, tube still, no blowing...");
  startClock();
  overruns = 0;
  int zeroN = (int)(ZERO_S * SAMPLE_HZ);
  double sum = 0, sum2 = 0, sumA = 0, sumB = 0;
  int nA = 0, nB = 0;
  wPos = 0;
  for (int n = 0; n < zeroN; n++) {
    float v = sampleMV();
    sum += v;
    sum2 += (double)v * v;
    if (n < (int)SAMPLE_HZ) { sumA += v; nA++; }                 // first second
    if (n >= zeroN - (int)SAMPLE_HZ) { sumB += v; nB++; }        // last second
    ring[wPos] = v;
    wPos = (wPos + 1) % RING_N;
  }
  zeroMV = (float)(sum / zeroN);
  double var = sum2 / zeroN - (double)zeroMV * zeroMV;
  float sdPa = (var > 0 ? sqrt(var) : 0.0) / MV_PER_PA;
  float driftPa = (float)((sumB / nB - sumA / nA) / MV_PER_PA);
  zeroNoisePa = sdPa;
  floorPa = fmaxf(FLOOR_PA, 3.0f * sdPa);
  Serial.printf("Zero = %.1f mV, noise at rest = %.1f Pa, drift over the zeroing = %+.1f Pa\n", zeroMV, sdPa, driftPa);

  if (zeroMV < 150.0f) {
    Serial.println("PROBLEM: zero is below 150 mV, so the ESP32 is at its ADC floor. The sensor signal is not");
    Serial.println("         arriving. Check power (5 V), the sensor VOUT, the LM324, and the GPIO34 wire.");
    return false;
  }
  if (zeroMV > 425.0f) {
    Serial.println("PROBLEM: zero is above the sensor's 425 mV datasheet maximum. Take BOTH tubes off the ports");
    Serial.println("         (trapped pressure) or check the wiring, then try again.");
    return false;
  }
  if (sdPa > ZERO_MAX_NOISE_PA) {
    Serial.printf("PROBLEM: rest noise %.1f Pa is above %.1f Pa. The tube is moving, wet, or something is touching it.\n", sdPa, ZERO_MAX_NOISE_PA);
    Serial.println("         Dry the tubes, hold everything still, and try again.");
    return false;
  }
  if (fabsf(driftPa) > ZERO_MAX_DRIFT_PA) {
    Serial.printf("PROBLEM: the zero drifted %+.1f Pa during the 3 s (limit %.1f Pa). Pressure is still settling or water is moving.\n", driftPa, ZERO_MAX_DRIFT_PA);
    Serial.println("         Wait a few seconds, dry the tubes, and try again.");
    return false;
  }
  // convert the ring (mV) into Pa relative to this zero
  for (int k = 0; k < RING_N; k++) ring[k] = (ring[k] - zeroMV) / MV_PER_PA;
  return true;
}

// ---- Step 3: wait for the blow; keeps the last 0.5 s before the trigger ----
bool waitForBlow(float zeroMV) {
  uint32_t endMs = millis() + (uint32_t)(WAIT_S * 1000.0f);
  int armN = (int)(ARM_S * SAMPLE_HZ);
  int quiet = 0;
  double s0 = 0;                                                         // already quiet at the start?
  for (int k = 1; k <= armN; k++) s0 += fabs(ring[(wPos - k + RING_N) % RING_N]);
  bool armed = (s0 / armN) < QUIET_PA;

  while ((int32_t)(millis() - endMs) < 0) {
    ring[wPos] = (sampleMV() - zeroMV) / MV_PER_PA;
    wPos = (wPos + 1) % RING_N;

    double recent = 0;                                    // newest 50 ms
    for (int k = 1; k <= SMOOTH_N; k++) recent += ring[(wPos - k + RING_N) % RING_N];
    recent /= SMOOTH_N;

    if (!armed) {
      quiet = (fabs(recent) < QUIET_PA) ? quiet + 1 : 0;
      if (quiet >= armN) armed = true;
    } else if (recent > START_PA) {                                      // above the verified zero, not a rolling baseline
      for (int k = 0; k < PRE_N; k++) rec[k] = ring[(wPos - PRE_N + k + RING_N) % RING_N];
      return true;
    }
  }
  if (!armed) Serial.println("The pressure never settled back to zero before the blow: tubes wet, moving, or still pressurised.");
  return false;
}

// ---- Step 4: record the rest ----
void recordRest(float zeroMV) {
  clipReads = 0; totalReads = 0; countClip = true;
  for (int i = PRE_N; i < TOT_N; i++) {
    rec[i] = (sampleMV() - zeroMV) / MV_PER_PA;
  }
  countClip = false;
}

// ---- Step 5: analysis and report ----
void analyse() {

  double z = 0;
  for (int i = 0; i < 40; i++) z += rec[i];
  z /= 40.0;
  if (fabs(z) < QUIET_PA) {
    for (int i = 0; i < TOT_N; i++) rec[i] -= (float)z;
  }

  // smooth pressure (50 ms), THEN take the square root
  for (int i = 0; i < TOT_N; i++) {
    int a = i - SMOOTH_N / 2, b = i + SMOOTH_N / 2 - 1;
    if (a < 0) a = 0;
    if (b > TOT_N - 1) b = TOT_N - 1;
    double s = 0;
    for (int k = a; k <= b; k++) s += rec[k];
    sm[i] = (float)(s / (b - a + 1));
    qf[i] = (sm[i] >= floorPa) ? K_LS * sqrtf(sm[i]) * BTPS_FACTOR : 0.0f;
  }

  // peak flow
  int p = 0;
  for (int i = 1; i < TOT_N; i++) if (qf[i] > qf[p]) p = i;
  float pef = qf[p];
  if (pef < MIN_PEF_LS) {
    Serial.printf("No real blow found (peak flow only %.2f L/s). Blow harder and try again.\n", pef);
    return;
  }

  // end of the exhale: first stretch of END_HOLD_S with zero flow after the peak
  int holdN = (int)(END_HOLD_S * SAMPLE_HZ);
  int e = TOT_N - 1;
  bool plateau = false;
  int run = 0;
  for (int i = p; i < TOT_N; i++) {
    if (qf[i] == 0.0f) {
      run++;
      if (run >= holdN) { e = i - holdN + 1; plateau = true; break; }
    } else {
      run = 0;
    }
  }

  // cumulative volume, frozen after the end of the exhale
  vol[0] = 0;
  for (int i = 1; i < TOT_N; i++) vol[i] = vol[i - 1] + (i <= e ? qf[i] * DT : 0.0f);
  float fvc = vol[TOT_N - 1];

  // time zero by back-extrapolating the steepest slope (at the peak flow) to zero volume
  float tpk = p * DT;
  float t0 = tpk - vol[p] / pef;
  int i0 = (int)lroundf(t0 * SAMPLE_HZ);
  if (i0 < 0) i0 = 0;
  if (i0 > p) i0 = p;
  float bev = vol[i0];
  float bevLimit = fmaxf(0.100f, 0.05f * fvc);
  bool startOk = (bev <= bevLimit);

  int j1 = i0 + (int)SAMPLE_HZ;
  if (j1 > e) j1 = e;
  float fev1 = vol[j1];
  int j6 = i0 + 6 * (int)SAMPLE_HZ;
  bool have6 = (j6 <= TOT_N - 1) || plateau;
  if (j6 > e) j6 = e;
  float fev6 = vol[j6];
  float fet = (e - i0) * DT;
  float ratio = (fvc > 0) ? fev1 / fvc : 0;

  // ripple: how much the raw pressure jumps around inside the blow
  double sq = 0, msum = 0;
  int cnt = 0;
  for (int i = i0; i <= e; i++) {
    float d = rec[i] - sm[i];
    sq += (double)d * d;
    msum += sm[i];
    cnt++;
  }
  float rippleRms = cnt > 0 ? (float)sqrt(sq / cnt) : 0;
  float meanDp = cnt > 0 ? (float)(msum / cnt) : 0;
  float ripplePct = meanDp > 0 ? 100.0f * rippleRms / meanDp : 0;

  // validity checks
  float tPkFromStart = tpk - (i0 * DT);
  float clipPct = (totalReads > 0) ? 100.0f * clipReads / (float)totalReads : 0.0f;
  bool bad1 = !startOk;
  bool bad2 = (fvc > FVC_MAX_L);
  bool bad3 = (tPkFromStart > PEF_MAX_T_S);
  bool bad4 = (plateau && ratio < RATIO_MIN);
  bool bad5 = (clipPct > CLIP_MAX_PCT);
  bool bad6 = (ripplePct > RIPPLE_MAX_PCT);
  bool bad7 = (overruns > 0);
  bool valid = !(bad1 || bad2 || bad3 || bad4 || bad5 || bad6 || bad7);

  Serial.println();
  Serial.printf("==== RESULT, attempt %d: %s ====\n", attempt,
                valid ? "valid" : "NOT VALID (numbers below are for debugging only)");
  Serial.printf("Peak flow (PEF): %.2f L/s, reached %.2f s after the start\n", pef, tPkFromStart);
  Serial.printf("FEV1: %.2f L\n", fev1);
  if (have6) Serial.printf("FEV6: %.2f L\n", fev6);
  Serial.printf("FVC:  %.2f L%s\n", fvc, plateau ? "" : "  (still blowing when the recording ended, so FVC may be higher)");
  Serial.printf("FEV1/FVC: %.2f\n", ratio);
  Serial.printf("Exhale time: %.1f s\n", fet);
  Serial.printf("Back-extrapolated volume: %.3f L (limit %.3f L) -> %s\n", bev, bevLimit,
                startOk ? "good start" : "HESITANT START: blow out faster at the beginning");
  if (plateau) Serial.printf("Exhale ended on its own (flow below about %.1f L/s for %.0f s).\n", K_LS * sqrtf(floorPa), END_HOLD_S);
  if (plateau && fet < 6.0f) Serial.println("Short exhale: fine if your lungs were empty; otherwise blow longer (6 s or more is recommended).");
  Serial.printf("Pressure ripple during the blow: %.0f Pa RMS = %.0f%% of the mean pressure %s\n", rippleRms, ripplePct,
                ripplePct > 30.0f ? "(LARGE: the pressure is jumping around, so volume is less trustworthy)" : "(small)");
  Serial.printf("Rest noise %.1f Pa, so the flow floor is %.1f Pa (%.2f L/s). ADC-floor clipping: %.1f%% of reads.\n",
                zeroNoisePa, floorPa, K_LS * sqrtf(floorPa), clipPct);
  if (BTPS_FACTOR == 1.0f) Serial.println("(Volumes are at room conditions, not BTPS-corrected.)");

  // say exactly why a result was rejected
  if (!valid) {
    Serial.println("Why this result is NOT valid:");
    if (bad1) Serial.println("  - the recording started mid-blow or the start was hesitant");
    if (bad2) Serial.printf("  - volume above %.1f L is not plausible: pressure stuck, tubes wet, or a pressure offset\n", FVC_MAX_L);
    if (bad3) Serial.printf("  - peak flow came %.2f s after the start (limit %.2f s): not a forced blow, or the trace is not breath\n", tPkFromStart, PEF_MAX_T_S);
    if (bad4) Serial.printf("  - FEV1/FVC %.2f is below %.2f: not plausible for this instrument yet\n", ratio, RATIO_MIN);
    if (bad5) Serial.printf("  - %.1f%% of ADC reads were at the ADC floor (limit %.1f%%): low swings were lost, volume reads high\n", clipPct, CLIP_MAX_PCT);
    if (bad6) Serial.printf("  - ripple %.0f%% is above %.0f%%\n", ripplePct, RIPPLE_MAX_PCT);
    if (bad7) Serial.printf("  - %lu samples ran late, so the time base is wrong\n", (unsigned long)overruns);
  }

  // repeatability across acceptable attempts (best two within 0.150 L)
  bool acceptable = valid && (plateau || fet >= 6.0f);
  if (acceptable && nAcc < 8) { accFvc[nAcc] = fvc; accFev1[nAcc] = fev1; nAcc++; }
  Serial.printf("Acceptable attempts so far: %d", nAcc);
  if (!acceptable) Serial.print("  (this one is not counted)");
  Serial.println();
  if (nAcc >= 2) {
    float f1 = -1, f2 = -1, v1 = -1, v2 = -1;
    for (int i = 0; i < nAcc; i++) {
      if (accFvc[i] > f1) { f2 = f1; f1 = accFvc[i]; } else if (accFvc[i] > f2) f2 = accFvc[i];
      if (accFev1[i] > v1) { v2 = v1; v1 = accFev1[i]; } else if (accFev1[i] > v2) v2 = accFev1[i];
    }
    Serial.printf("Repeatability: best two FVC differ by %.3f L, best two FEV1 by %.3f L -> %s (target 0.150 L)\n",
                  f1 - f2, v1 - v2, ((f1 - f2) <= 0.150f && (v1 - v2) <= 0.150f) ? "OK" : "not yet");
  }

  if (PRINT_CURVE) {
    Serial.println("---- curve (t = 0 at the extrapolated start) ----");
    Serial.println("t_s,dP_Pa,Q_Ls,V_L");
    int from = i0 - 10; if (from < 0) from = 0;
    for (int i = from; i <= e && i < TOT_N; i += 10) {
      Serial.printf("%.2f,%.1f,%.2f,%.3f\n", (i - i0) * DT, sm[i], qf[i], vol[i]);
    }
  }
}

void runAttempt() {
  attempt++;
  Serial.println();
  Serial.printf("Attempt %d. Press Enter to start (then keep the tube still for 3 s).\n", attempt);
  waitKey();

  float zeroMV = 0;
  if (!zeroStep(zeroMV)) { attempt--; return; }

  Serial.println();
  Serial.println(">>> BLOW NOW <<<  Breathe in fully, seal your lips, blow out as hard and as long as you can.");
  if (!waitForBlow(zeroMV)) {
    Serial.println("No blow detected in 20 s. Try again.");
    attempt--;
    return;
  }
  Serial.println("Blow detected. Recording 7 s: keep blowing until you are empty...");
  overruns = 0;                                              // count late samples during the recording only
  recordRest(zeroMV);
  Serial.println("Done. You can breathe normally. Calculating...");
  analyse();
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SENSOR, ADC_6db);
  computeK();
  delay(1500);
  Serial.println();
  Serial.println("Test 5: guided blow test (patched)");
  Serial.printf("K = %.4f L/s per sqrt(Pa) (inlet %.2f mm, throat %.2f mm, Cd %.2f)\n", K_LS, D_INLET_MM, D_THROAT_MM, CD);
  Serial.printf("VS_VOLTS is set to %.2f V: measure the sensor's VS pin with a multimeter and type the real value.\n", VS_VOLTS);
  Serial.println("Inlet tap -> P1 port, throat tap -> P2 port. Blow into the inlet end.");
}

void loop() {
  runAttempt();
}
