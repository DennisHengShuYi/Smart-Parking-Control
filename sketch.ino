/*
 * WIF3008 Real-Time Systems Group Project: Smart Parking Control
 * Platform : Wokwi ESP32-C3 (Arduino core) + FreeRTOS
 *
 * Critical event : the last free bay becomes occupied.
 * Completion     : the entrance display (LCD + red lamp) shows FULL.
 * Deadline       : 50 ms end to end (bay sensor event -> display shows FULL).
 *
 * One boot runs four experiments back to back, then prints raw CSV + summaries:
 *   1 SCHED_NORMAL       spurious sensor events every 50 ms
 *   2 SCHED_STRESS       spurious sensor events every 3 ms (only parameter changed)
 *   3 COMM_FIFO          scripted message workload, link policy FIFO
 *   4 COMM_URGENT_FIRST  same workload, link policy urgent-first
 * Afterwards it enters DEMO mode with an empty car park: each button press is one car
 * arriving, so 5 presses fill the bays one by one until the display shows FULL; a press
 * while FULL is a car leaving. Each DEMO line shows timestamps and the job/message IDs.
 *
 * Clock: esp_timer_get_time() (1 us resolution, one common board clock).
 * All logged times are microseconds relative to t0 of the phase.
 */
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// ---------------- Hardware ----------------
static const int PIN_LED_FULL = 4;  // red lamp   : FULL
static const int PIN_LED_FREE = 5;  // green lamp : spaces available
static const int PIN_BTN_CAR  = 6;  // demo button: car arrives / leaves
static const int PIN_SDA = 8, PIN_SCL = 9;
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---------------- Fixed timing parameters (identical in every run) ----------------
static const int      CAPACITY           = 5;       // bays
static const int      INITIAL_OCC        = 4;       // one bay free at t0 (test phases)
static const int      DEMO_START_OCC     = 0;       // demo starts empty: fill bays one by one
static const uint32_t DL_FULL_US         = 50000;   // urgent FULL end-to-end deadline
static const uint32_t DL_ROUTINE_US      = 500000;  // routine display update deadline
static const uint32_t SENSOR_C_US        = 2000;    // validation work per sensor event
static const uint32_t SENSOR_D_US        = 10000;   // sensor job relative deadline
static const uint32_t STATUS_T_MS        = 100;     // status refresh period (D = T)
static const uint32_t STATUS_C_US        = 5000;
static const uint32_t ANALYTICS_T_MS     = 200;     // occupancy analytics period (D = T)
static const uint32_t ANALYTICS_C_US     = 60000;
static const uint32_t ANALYTICS_CHUNK_US = 1000;
static const uint32_t TX_US              = 10000;   // simulated link transmission time
static const uint32_t CAR_OFFSET_MS      = 10;      // first car event at t0 + 10 ms
static const uint32_t CAR_INTERVAL_MS    = 250;     // scripted car events
static const uint32_t NOISE_OFFSET_MS    = 100;     // spurious events start at t0 + 100 ms
static const uint32_t COMM_CYCLE_MS      = 200;     // Part 3 workload repeats every 200 ms

// ---------------- Priorities (higher number = higher priority) ----------------
#define PRIO_CONTROL   6   // experiment controller, blocked while a phase runs
#define PRIO_SENSOR    5
#define PRIO_LINK      4
#define PRIO_DISPLAY   4
#define PRIO_STATUS    3
#define PRIO_ANALYTICS 2
#define PRIO_BUTTON    1

// ---------------- Types ----------------
enum PhaseKind : uint8_t { PK_SCHED, PK_COMM, PK_DEMO };
enum Policy : uint8_t { POL_FIFO, POL_URGENT_FIRST };
static const char *POLICY_NAME[] = {"FIFO", "URGENT_FIRST"};

struct PhaseCfg {
  const char *name;
  PhaseKind kind;
  uint32_t duration_ms;
  uint32_t noise_ms;   // 0 = none
  Policy policy;
};
static const PhaseCfg PHASES[] = {
  {"SCHED_NORMAL",      PK_SCHED, 10000, 50, POL_URGENT_FIRST},
  {"SCHED_STRESS",      PK_SCHED, 10000,  3, POL_URGENT_FIRST},
  {"COMM_FIFO",         PK_COMM,   2000,  0, POL_FIFO},
  {"COMM_URGENT_FIRST", PK_COMM,   2000,  0, POL_URGENT_FIRST},
};
static const PhaseCfg DEMO_PHASE = {"DEMO", PK_DEMO, 0xFFFFFFFFu, 0, POL_URGENT_FIRST};
static const int N_PHASES = sizeof(PHASES) / sizeof(PHASES[0]);

enum TaskId : uint8_t { T_SENSOR, T_STATUS, T_ANALYTICS, T_NOISE, T_COUNT };
static const char *TASK_NAME[] = {"SENSOR", "STATUS", "ANALYTICS", "NOISE"};
enum EvType : uint8_t { EV_ARRIVE, EV_DEPART, EV_NOISE };
static const char *EV_NAME[] = {"ARRIVE", "DEPART", "NOISE"};
enum MsgCls : uint8_t { ROUTINE, URGENT };
static const char *CLS_NAME[] = {"ROUTINE", "URGENT"};
enum MsgKind : uint8_t { MK_FULL, MK_FREE, MK_STATUS };
static const char *MK_NAME[] = {"FULL", "FREE", "STATUS"};

struct SensorEvt { uint32_t id; EvType type; int32_t rel; };
struct Release   { uint32_t k; int32_t rel; };
struct Msg {
  uint32_t id;       // unique message ID (also arrival order at the link)
  uint32_t src;      // job ID that produced it
  MsgCls cls;
  MsgKind kind;
  uint8_t freeBays;
  uint8_t applied;   // 1 = display changed, 0 = ignored as stale
  uint32_t ver;      // occupancy version, receiver ignores older versions
  int32_t tev;       // sender event time (generation)
  int32_t tsel;      // link selected it (transmission start)
  int32_t ttx;       // transmission finished
  int32_t trx;       // receiver started processing
  int32_t tdone;     // receiver action complete
  uint32_t dl;       // relative end-to-end deadline
};
struct JobRec { uint8_t task, kind; uint32_t id; int32_t rel, start, fin, dl; };

// ---------------- RTOS objects ----------------
static QueueHandle_t sensorQ, statusRelQ, analyticsRelQ, urgentQ, routineQ, deliverQ;
static SemaphoreHandle_t occMutex, submitMutex, txDoneSem;
static TaskHandle_t hLink;
static esp_timer_handle_t dispatchTimer, txTimer;

// ---------------- Shared state ----------------
static volatile int64_t g_t0 = 0;
static volatile uint32_t g_ms = 0;
static const PhaseCfg *volatile g_phase = nullptr;
static volatile Policy g_policy = POL_URGENT_FIRST;
static int g_occ = INITIAL_OCC;        // protected by occMutex
static uint32_t g_occVer = 0;          // protected by occMutex
static uint32_t g_appliedVer = 0;      // display task only
static uint32_t g_seq = 0;             // protected by submitMutex
static volatile uint32_t g_carIdx = 0, g_noiseIdx = 0;
static volatile uint32_t g_released[T_COUNT], g_finished[T_COUNT];
static volatile uint32_t g_msgSubmitted = 0, g_msgDone = 0, g_drops = 0;

#define JOB_MAX 700
#define MSG_MAX 450
#define TRACE_MAX 80
static JobRec jobs[JOB_MAX];
static volatile uint32_t nJobs = 0;
static Msg msgs[MSG_MAX];
static volatile uint32_t nMsgs = 0;
static int32_t traceChunk[TRACE_MAX];
static volatile uint32_t nTrace = 0;
struct NoiseStats { uint32_t n, misses; int32_t maxStartDelay, maxResp; };
static NoiseStats noiseStats;
static portMUX_TYPE recMux = portMUX_INITIALIZER_UNLOCKED;

static inline int32_t nowRel() { return (int32_t)(esp_timer_get_time() - g_t0); }
static inline bool isDemo() { return g_phase && g_phase->kind == PK_DEMO; }

// ---------------- Calibrated CPU work ----------------
// A fixed number of loop iterations = a fixed amount of computation. If the task is
// preempted the work simply takes longer in wall time, which is what we want to observe.
static uint32_t g_itersPerMs = 1;
static void __attribute__((noinline)) burnIters(uint32_t n) {
  uint32_t x = 12345;
  for (uint32_t i = 0; i < n; i++) {
    x = x * 1664525u + 1013904223u;
    __asm__ __volatile__("" : "+r"(x));
  }
}
static void workUs(uint32_t us) { burnIters((uint32_t)(((uint64_t)g_itersPerMs * us) / 1000ULL)); }

static void calibrate() {
  const uint32_t N = 2000000;
  int64_t a = esp_timer_get_time();
  burnIters(N);
  int64_t b = esp_timer_get_time();
  g_itersPerMs = (uint32_t)((uint64_t)N * 1000ULL / (uint64_t)(b - a));
  for (int k = 0; k < 2; k++) {               // refine through the same call path the tasks use
    a = esp_timer_get_time();
    workUs(20000);
    b = esp_timer_get_time();
    g_itersPerMs = (uint32_t)((uint64_t)g_itersPerMs * 20000ULL / (uint64_t)(b - a));
  }
}

// ---------------- Recording ----------------
static void recordJob(TaskId t, uint8_t kind, uint32_t id, int32_t rel, int32_t st, int32_t fin, int32_t dl) {
  portENTER_CRITICAL(&recMux);
  if (!isDemo() && nJobs < JOB_MAX) jobs[nJobs++] = JobRec{(uint8_t)t, kind, id, rel, st, fin, dl};
  g_finished[t]++;
  portEXIT_CRITICAL(&recMux);
}

// ---------------- Sender side: submit a message to the link ----------------
static void linkSubmit(Msg m) {
  xSemaphoreTake(submitMutex, portMAX_DELAY);   // ID order == queue order
  m.id = ++g_seq;
  BaseType_t ok = xQueueSend(m.cls == URGENT ? urgentQ : routineQ, &m, 0);
  if (ok == pdTRUE) g_msgSubmitted++; else g_drops++;
  xSemaphoreGive(submitMutex);
  if (ok == pdTRUE) xTaskNotifyGive(hLink);     // one notification per waiting message
}

// ---------------- Release dispatcher: esp_timer, every 1 ms ----------------
static void dispatchCb(void *) {
  uint32_t ms = g_ms++;
  const PhaseCfg *p = g_phase;
  if (!p || ms >= p->duration_ms) return;
  int32_t rel = (int32_t)(ms * 1000);

  if (p->kind == PK_SCHED || p->kind == PK_DEMO) {
    if (ms % STATUS_T_MS == 0) {
      Release r{ms / STATUS_T_MS, rel};
      if (xQueueSend(statusRelQ, &r, 0) == pdTRUE) g_released[T_STATUS]++; else g_drops++;
    }
    if (ms % ANALYTICS_T_MS == 0) {
      Release r{ms / ANALYTICS_T_MS, rel};
      if (xQueueSend(analyticsRelQ, &r, 0) == pdTRUE) g_released[T_ANALYTICS]++; else g_drops++;
    }
  }
  if (p->kind == PK_SCHED) {
    if (ms >= CAR_OFFSET_MS && (ms - CAR_OFFSET_MS) % CAR_INTERVAL_MS == 0) {
      uint32_t i = g_carIdx++;
      SensorEvt e{i, (i % 2 == 0) ? EV_ARRIVE : EV_DEPART, rel};   // occupancy 4->5->4->5...
      if (xQueueSend(sensorQ, &e, 0) == pdTRUE) g_released[T_SENSOR]++; else g_drops++;
    }
    if (p->noise_ms && ms >= NOISE_OFFSET_MS && (ms - NOISE_OFFSET_MS) % p->noise_ms == 0) {
      SensorEvt e{g_noiseIdx++, EV_NOISE, rel};
      if (xQueueSend(sensorQ, &e, 0) == pdTRUE) g_released[T_NOISE]++; else g_drops++;
    }
  } else if (p->kind == PK_COMM) {
    // Part 3 workload, every 200 ms cycle:
    //  case A (brief example): R@0, R@2, U@4
    //  case B (routine burst): R@50..54, U@56
    uint32_t off = ms % COMM_CYCLE_MS;
    bool r = (off == 0 || off == 2 || (off >= 50 && off <= 54));
    bool u = (off == 4 || off == 56);
    if (r || u) {
      Msg m{};
      m.src = ms;
      m.cls = u ? URGENT : ROUTINE;
      m.kind = u ? MK_FULL : MK_STATUS;
      m.freeBays = u ? 0 : 1;
      m.ver = 0;
      m.tev = nowRel();
      m.dl = u ? DL_FULL_US : DL_ROUTINE_US;
      linkSubmit(m);
    }
  }
}

static void txDoneCb(void *) { xSemaphoreGive(txDoneSem); }

// ---------------- Tasks ----------------
// SENSOR (event-driven, prio 5): validates each bay sensor event; a real change updates the
// shared occupancy (mutex) and sends a message; the last bay filling sends URGENT FULL.
static void sensorTask(void *) {
  SensorEvt e;
  for (;;) {
    xQueueReceive(sensorQ, &e, portMAX_DELAY);
    int32_t st = nowRel();
    workUs(SENSOR_C_US);                       // debounce / plausibility filter
    if (e.type == EV_NOISE) {                  // rejected as a spurious reading
      int32_t fin = nowRel();
      noiseStats.n++;
      if (st - e.rel > noiseStats.maxStartDelay) noiseStats.maxStartDelay = st - e.rel;
      if (fin - e.rel > noiseStats.maxResp) noiseStats.maxResp = fin - e.rel;
      if (fin > e.rel + (int32_t)SENSOR_D_US) noiseStats.misses++;
      portENTER_CRITICAL(&recMux); g_finished[T_NOISE]++; portEXIT_CRITICAL(&recMux);
      continue;
    }
    xSemaphoreTake(occMutex, portMAX_DELAY);
    if (e.type == EV_ARRIVE && g_occ < CAPACITY) g_occ++;
    else if (e.type == EV_DEPART && g_occ > 0) g_occ--;
    int occ = g_occ;
    uint32_t ver = ++g_occVer;
    xSemaphoreGive(occMutex);

    Msg m{};
    m.src = e.id;
    bool full = (occ >= CAPACITY);
    m.cls = full ? URGENT : ROUTINE;
    m.kind = full ? MK_FULL : MK_FREE;
    m.freeBays = CAPACITY - occ;
    m.ver = ver;
    m.tev = e.rel;                             // end-to-end clock starts at detection
    m.dl = full ? DL_FULL_US : DL_ROUTINE_US;
    linkSubmit(m);
    int32_t fin = nowRel();
    recordJob(T_SENSOR, e.type, e.id, e.rel, st, fin, e.rel + (int32_t)SENSOR_D_US);
  }
}

// STATUS (periodic 100 ms, prio 3): refreshes the entrance display with the current count.
static void statusTask(void *) {
  Release r;
  for (;;) {
    xQueueReceive(statusRelQ, &r, portMAX_DELAY);
    int32_t st = nowRel();
    workUs(STATUS_C_US);                       // build status frame, checksum
    xSemaphoreTake(occMutex, portMAX_DELAY);
    int occ = g_occ;
    uint32_t ver = g_occVer;
    xSemaphoreGive(occMutex);
    Msg m{};
    m.src = r.k;
    m.cls = ROUTINE;
    m.kind = MK_STATUS;
    m.freeBays = CAPACITY - occ;
    m.ver = ver;
    m.tev = r.rel;
    m.dl = DL_ROUTINE_US;
    linkSubmit(m);
    int32_t fin = nowRel();
    recordJob(T_STATUS, 0, r.k, r.rel, st, fin, r.rel + (int32_t)(STATUS_T_MS * 1000));
  }
}

// ANALYTICS (periodic 200 ms, prio 2): occupancy statistics, the CPU-heavy background job.
static volatile float g_avgOcc = 0;
static void analyticsTask(void *) {
  Release r;
  for (;;) {
    xQueueReceive(analyticsRelQ, &r, portMAX_DELAY);
    int32_t st = nowRel();
    xSemaphoreTake(occMutex, portMAX_DELAY);
    int occ = g_occ;
    xSemaphoreGive(occMutex);
    bool trace = (r.k == 0) && !isDemo();
    for (uint32_t c = 0; c < ANALYTICS_C_US / ANALYTICS_CHUNK_US; c++) {
      workUs(ANALYTICS_CHUNK_US);
      if (trace && nTrace < TRACE_MAX) traceChunk[nTrace++] = nowRel();
    }
    g_avgOcc = 0.9f * g_avgOcc + 0.1f * occ;
    int32_t fin = nowRel();
    recordJob(T_ANALYTICS, 0, r.k, r.rel, st, fin, r.rel + (int32_t)(ANALYTICS_T_MS * 1000));
  }
}

// LINK (prio 4): selects the next waiting message by policy, holds the link for TX_US
// (non-preemptive transmission, task is blocked meanwhile), then forwards to the receiver.
static void linkTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdFALSE, portMAX_DELAY);  // one waiting message
    Msg u, r, m;
    bool hu = xQueuePeek(urgentQ, &u, 0) == pdTRUE;
    bool hr = xQueuePeek(routineQ, &r, 0) == pdTRUE;
    if (!hu && !hr) continue;
    bool takeUrgent = (g_policy == POL_URGENT_FIRST) ? hu : (hu && (!hr || u.id < r.id));
    xQueueReceive(takeUrgent ? urgentQ : routineQ, &m, 0);
    m.tsel = nowRel();
    esp_timer_start_once(txTimer, TX_US);
    xSemaphoreTake(txDoneSem, portMAX_DELAY);
    m.ttx = nowRel();
    xQueueSend(deliverQ, &m, portMAX_DELAY);
  }
}

// DISPLAY / receiver (prio 4): performs the required action on the entrance display.
// Fast LCD write: the whole update is ONE I2C transaction (PCF8574 backpack:
// P0=RS, P2=EN, P3=backlight, P4..P7=D4..D7). The stock library needs ~6 transactions
// per character, which measured ~21 ms per update in the first test run.
static void lcdFastWrite(uint8_t row, const char *s, uint8_t n) {
  uint8_t buf[4 * 17];
  uint8_t k = 0;
  auto put = [&](uint8_t v, uint8_t rs) {
    uint8_t hi = (v & 0xF0) | 0x08 | rs, lo = ((v << 4) & 0xF0) | 0x08 | rs;
    buf[k++] = hi | 0x04; buf[k++] = hi; buf[k++] = lo | 0x04; buf[k++] = lo;
  };
  put(0x80 | (row ? 0x40 : 0x00), 0);          // set DDRAM address
  for (uint8_t i = 0; i < n; i++) put((uint8_t)s[i], 1);
  Wire.beginTransmission(0x27);
  Wire.write(buf, k);
  Wire.endTransmission();
}

static void showDisplay(uint8_t freeBays) {
  bool full = (freeBays == 0);
  digitalWrite(PIN_LED_FULL, full ? HIGH : LOW);
  digitalWrite(PIN_LED_FREE, full ? LOW : HIGH);
  char b[9];
  if (full) snprintf(b, sizeof b, "FULL    ");
  else snprintf(b, sizeof b, "FREE %-3u", (unsigned)freeBays);
  lcdFastWrite(0, b, 8);
}

static void displayTask(void *) {
  Msg m;
  for (;;) {
    xQueueReceive(deliverQ, &m, portMAX_DELAY);
    m.trx = nowRel();
    if (m.ver >= g_appliedVer) { showDisplay(m.freeBays); g_appliedVer = m.ver; m.applied = 1; }
    else m.applied = 0;                        // older occupancy version: ignore
    m.tdone = nowRel();
    if (isDemo() && m.kind != MK_STATUS) {     // demo: print only real occupancy changes
      Serial.printf("DEMO,job=SENSOR#%u,msg=%u,%s,%s,occupied=%d/%d,free=%u,detect_ms=%.3f,tx_start_ms=%.3f,"
                    "tx_end_ms=%.3f,done_ms=%.3f,e2e_ms=%.3f,deadline_ms=%.1f,%s\n",
                    m.src, m.id, CLS_NAME[m.cls], MK_NAME[m.kind], CAPACITY - m.freeBays, CAPACITY, m.freeBays,
                    m.tev / 1000.0, m.tsel / 1000.0, m.ttx / 1000.0, m.tdone / 1000.0,
                    (m.tdone - m.tev) / 1000.0, m.dl / 1000.0,
                    (uint32_t)(m.tdone - m.tev) <= m.dl ? "MET" : "MISS");
    }
    portENTER_CRITICAL(&recMux);
    if (!isDemo() && nMsgs < MSG_MAX) msgs[nMsgs++] = m;
    g_msgDone++;
    portEXIT_CRITICAL(&recMux);
  }
}

// BUTTON (demo only, prio 1): a press simulates a car arriving (or leaving when full).
static void buttonTask(void *) {
  bool last = HIGH;
  uint32_t id = 1;                             // demo sensor job IDs: SENSOR#1, #2, ...
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(20));
    bool now = digitalRead(PIN_BTN_CAR);
    if (isDemo() && last == HIGH && now == LOW) {
      xSemaphoreTake(occMutex, portMAX_DELAY);
      bool full = g_occ >= CAPACITY;
      xSemaphoreGive(occMutex);
      SensorEvt e{id++, full ? EV_DEPART : EV_ARRIVE, nowRel()};
      if (xQueueSend(sensorQ, &e, 0) == pdTRUE) g_released[T_SENSOR]++;
    }
    last = now;
  }
}

// ---------------- Experiment controller ----------------
static void resetPhase(const PhaseCfg *p) {
  nJobs = 0; nMsgs = 0; nTrace = 0;
  noiseStats = NoiseStats{0, 0, 0, 0};
  for (int i = 0; i < T_COUNT; i++) { g_released[i] = 0; g_finished[i] = 0; }
  g_msgSubmitted = 0; g_msgDone = 0; g_drops = 0;
  g_carIdx = 0; g_noiseIdx = 0; g_seq = 0;
  int occ0 = (p->kind == PK_DEMO) ? DEMO_START_OCC : INITIAL_OCC;
  g_occ = occ0; g_occVer = 0; g_appliedVer = 0;
  g_policy = p->policy; g_ms = 0;
  showDisplay(CAPACITY - occ0);
  lcd.setCursor(0, 1);
  char b[17];
  snprintf(b, sizeof b, "%-16s", p->name);
  lcd.print(b);
}

static bool allDone() {
  for (int i = 0; i < T_COUNT; i++) if (g_released[i] != g_finished[i]) return false;
  return g_msgSubmitted == g_msgDone;
}

static void summariseJobs(const char *ph, TaskId t, int kindFilter) {
  uint32_t n = 0, miss = 0;
  int32_t maxResp = 0, maxSd = 0;
  for (uint32_t i = 0; i < nJobs; i++) {
    const JobRec &j = jobs[i];
    if (j.task != t) continue;
    if (kindFilter >= 0 && j.kind != kindFilter) continue;
    n++;
    if (j.fin - j.rel > maxResp) maxResp = j.fin - j.rel;
    if (j.start - j.rel > maxSd) maxSd = j.start - j.rel;
    if (j.fin > j.dl) miss++;
  }
  uint32_t unfinished = g_released[t] - g_finished[t];
  Serial.printf("SUM_JOB,%s,%s,jobs=%u,max_start_delay_ms=%.3f,max_resp_ms=%.3f,misses=%u,unfinished=%u\n",
                ph, TASK_NAME[t], n, maxSd / 1000.0, maxResp / 1000.0, miss + unfinished, unfinished);
}

static void summariseMsgs(const char *ph, MsgCls c, int kindFilter) {
  uint32_t n = 0, miss = 0;
  int32_t maxE = 0, minE = INT32_MAX;
  int64_t sum = 0;
  for (uint32_t i = 0; i < nMsgs; i++) {
    const Msg &m = msgs[i];
    if (m.cls != c) continue;
    if (kindFilter >= 0 && m.kind != kindFilter) continue;
    int32_t e = m.tdone - m.tev;
    n++; sum += e;
    if (e > maxE) maxE = e;
    if (e < minE) minE = e;
    if ((uint32_t)e > m.dl) miss++;
  }
  if (n == 0) minE = 0;
  Serial.printf("SUM_MSG,%s,%s,msgs=%u,min_e2e_ms=%.3f,avg_e2e_ms=%.3f,max_e2e_ms=%.3f,deadline_ms=%.1f,misses=%u\n",
                ph, CLS_NAME[c], n, minE / 1000.0, n ? (sum / (double)n) / 1000.0 : 0.0, maxE / 1000.0,
                (c == URGENT ? DL_FULL_US : DL_ROUTINE_US) / 1000.0, miss);
}

static void dumpPhase(const PhaseCfg *p, int32_t endT, bool done) {
  const char *ph = p->name;
  Serial.printf("\n#PHASE_END,%s,end_us=%d,all_finished=%s,drops=%u,msgs=%u\n", ph, endT,
                done ? "yes" : "NO", g_drops, g_msgDone);
  Serial.println("#JOB,phase,task,id,kind,release_us,start_us,finish_us,deadline_us,start_delay_us,response_us,met");
  for (uint32_t i = 0; i < nJobs; i++) {
    const JobRec &j = jobs[i];
    Serial.printf("JOB,%s,%s,%u,%s,%d,%d,%d,%d,%d,%d,%s\n", ph, TASK_NAME[j.task], j.id,
                  j.task == T_SENSOR ? EV_NAME[j.kind] : "-", j.rel, j.start, j.fin, j.dl,
                  j.start - j.rel, j.fin - j.rel, j.fin <= j.dl ? "MET" : "MISS");
  }
  Serial.println("#MSG,phase,id,src,class,kind,free,ver,applied,event_us,tx_start_us,tx_end_us,rx_us,done_us,e2e_us,deadline_us,met");
  for (uint32_t i = 0; i < nMsgs; i++) {
    const Msg &m = msgs[i];
    int32_t e = m.tdone - m.tev;
    Serial.printf("MSG,%s,%u,%u,%s,%s,%u,%u,%u,%d,%d,%d,%d,%d,%d,%u,%s\n", ph, m.id, m.src, CLS_NAME[m.cls],
                  MK_NAME[m.kind], m.freeBays, m.ver, m.applied, m.tev, m.tsel, m.ttx, m.trx, m.tdone, e, m.dl,
                  (uint32_t)e <= m.dl ? "MET" : "MISS");
  }
  if (p->kind == PK_SCHED) {
    for (uint32_t i = 0; i < nTrace; i++) Serial.printf("TRACE,%s,ANALYTICS_J0_CHUNK,%u,%d\n", ph, i, traceChunk[i]);
    Serial.printf("NOISE,%s,jobs=%u,max_start_delay_ms=%.3f,max_resp_ms=%.3f,misses=%u\n", ph, noiseStats.n,
                  noiseStats.maxStartDelay / 1000.0, noiseStats.maxResp / 1000.0,
                  noiseStats.misses + (g_released[T_NOISE] - g_finished[T_NOISE]));
    summariseJobs(ph, T_SENSOR, -1);
    summariseJobs(ph, T_STATUS, -1);
    summariseJobs(ph, T_ANALYTICS, -1);
    summariseMsgs(ph, URGENT, MK_FULL);
    summariseMsgs(ph, ROUTINE, -1);
  } else {
    Serial.printf("ORDER,%s,", ph);   // delivery order of the first cycle
    for (uint32_t i = 0; i < nMsgs && i < 9; i++)
      Serial.printf("%s%u%s", msgs[i].cls == URGENT ? "U" : "R", msgs[i].id, i + 1 < 9 ? ">" : "\n");
    summariseMsgs(ph, URGENT, -1);
    summariseMsgs(ph, ROUTINE, -1);
  }
  Serial.printf("#PHASE_DONE,%s\n", ph);
}

static void controllerTask(void *) {
  Serial.println("\n#RUN_START,WIF3008 Smart Parking RTS");
  Serial.printf("#CONFIG,cpu_mhz=%u,tick_hz=%u,tick_ms=%.3f,iters_per_ms=%u\n", getCpuFrequencyMhz(),
                (unsigned)configTICK_RATE_HZ, 1000.0 / configTICK_RATE_HZ, g_itersPerMs);
  Serial.printf("#PARAMS,capacity=%d,initial_occ=%d,DL_FULL_ms=%.1f,DL_ROUTINE_ms=%.1f,sensor_C_ms=%.1f,sensor_D_ms=%.1f,"
                "status_T_ms=%u,status_C_ms=%.1f,analytics_T_ms=%u,analytics_C_ms=%.1f,tx_ms=%.1f,car_interval_ms=%u\n",
                CAPACITY, INITIAL_OCC, DL_FULL_US / 1000.0, DL_ROUTINE_US / 1000.0, SENSOR_C_US / 1000.0,
                SENSOR_D_US / 1000.0, STATUS_T_MS, STATUS_C_US / 1000.0, ANALYTICS_T_MS, ANALYTICS_C_US / 1000.0,
                TX_US / 1000.0, CAR_INTERVAL_MS);
  for (int i = 0; i < N_PHASES; i++) {
    const PhaseCfg *p = &PHASES[i];
    resetPhase(p);
    vTaskDelay(pdMS_TO_TICKS(200));
    Serial.printf("#PHASE_START,%s,kind=%s,duration_ms=%u,noise_interval_ms=%u,policy=%s\n", p->name,
                  p->kind == PK_SCHED ? "SCHED" : "COMM", p->duration_ms, p->noise_ms, POLICY_NAME[p->policy]);
    Serial.flush();
    int64_t s = esp_timer_get_time();
    g_t0 = s + 1000;                           // first dispatcher callback = ms 0
    g_phase = p;
    esp_timer_start_periodic(dispatchTimer, 1000);
    vTaskDelay(pdMS_TO_TICKS(p->duration_ms + 20));
    esp_timer_stop(dispatchTimer);
    int waited = 0;
    while (!allDone() && waited < 5000) { vTaskDelay(pdMS_TO_TICKS(10)); waited += 10; }
    dumpPhase(p, nowRel(), allDone());
  }
  Serial.println("#RUN_END");
  Serial.println("DEMO mode: car park starts EMPTY (5 free). Each press = one car arriving;");
  Serial.println("press 5 times to fill the bays one by one until FULL. A press while FULL = a car leaving.");
  Serial.println("#DEMO,job,msg,class,kind,occupied,free,detect_ms,tx_start_ms,tx_end_ms,done_ms,e2e_ms,deadline_ms,met");
  resetPhase(&DEMO_PHASE);
  int64_t s = esp_timer_get_time();
  g_t0 = s + 1000;
  g_phase = &DEMO_PHASE;
  esp_timer_start_periodic(dispatchTimer, 1000);
  vTaskDelete(NULL);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(PIN_LED_FULL, OUTPUT);
  pinMode(PIN_LED_FREE, OUTPUT);
  pinMode(PIN_BTN_CAR, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  lcd.init();
  lcd.backlight();
  Wire.setClock(400000);
  lcd.clear();
  lcd.print("Parking      ");

  calibrate();
  // isolated execution-time check of the calibrated work (nothing else is running yet)
  const uint32_t checks[] = {SENSOR_C_US, STATUS_C_US, ANALYTICS_C_US};
  for (uint32_t c : checks) {
    int64_t a = esp_timer_get_time();
    workUs(c);
    int64_t b = esp_timer_get_time();
    Serial.printf("#CAL,target_us=%u,measured_us=%lld\n", c, b - a);
  }

  sensorQ       = xQueueCreate(64, sizeof(SensorEvt));
  statusRelQ    = xQueueCreate(32, sizeof(Release));
  analyticsRelQ = xQueueCreate(64, sizeof(Release));
  urgentQ       = xQueueCreate(32, sizeof(Msg));
  routineQ      = xQueueCreate(64, sizeof(Msg));
  deliverQ      = xQueueCreate(16, sizeof(Msg));
  occMutex      = xSemaphoreCreateMutex();
  submitMutex   = xSemaphoreCreateMutex();
  txDoneSem     = xSemaphoreCreateBinary();

  esp_timer_create_args_t da = {};
  da.callback = &dispatchCb;
  da.name = "dispatch";
  esp_timer_create(&da, &dispatchTimer);
  esp_timer_create_args_t ta = {};
  ta.callback = &txDoneCb;
  ta.name = "txdone";
  esp_timer_create(&ta, &txTimer);

  xTaskCreate(sensorTask,    "SENSOR",    4096, nullptr, PRIO_SENSOR,    nullptr);
  xTaskCreate(linkTask,      "LINK",      4096, nullptr, PRIO_LINK,      &hLink);
  xTaskCreate(displayTask,   "DISPLAY",   4096, nullptr, PRIO_DISPLAY,   nullptr);
  xTaskCreate(statusTask,    "STATUS",    4096, nullptr, PRIO_STATUS,    nullptr);
  xTaskCreate(analyticsTask, "ANALYTICS", 4096, nullptr, PRIO_ANALYTICS, nullptr);
  xTaskCreate(buttonTask,    "BUTTON",    2048, nullptr, PRIO_BUTTON,    nullptr);
  xTaskCreate(controllerTask,"CONTROL",   6144, nullptr, PRIO_CONTROL,   nullptr);
}

void loop() { vTaskDelete(NULL); }   // Arduino loop task not needed
