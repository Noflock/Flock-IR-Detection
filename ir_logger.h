#pragma once
// Passive strobe logger and phone page.
// Reads ADC samples only. Does not write detector state, LEDs, or the buzzer.

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <esp_heap_caps.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static_assert(LOG_MAX_MS <= 65535, "LOG_MAX_MS must fit in a uint16 rise time");

static const uint16_t LOG_MAX_PULSES = 1500;
static const int LOG_HISTORY = 8;
static const int LOG_EMA_DEN = 256;          // ~0.25 s at 1 kHz
static const uint16_t LOG_BIN_MS = 5;
static const uint16_t LOG_MAX_PERIOD_MS = 3000;
static const int LOG_BINS = LOG_MAX_PERIOD_MS / LOG_BIN_MS;
static const size_t LOG_HEAP_RESERVE = 120000;

static inline void logBarrier() {
  __asm__ __volatile__("memw" ::: "memory");
}

struct __attribute__((packed)) LogPulse {
  uint16_t t_rise_ms;
  uint16_t on_ms;
  uint16_t peak_ac;
};

struct ChSum {
  bool hasPeriod;
  bool irregular;
  bool outside;
  bool clipped;
  uint16_t pulses;
  uint16_t cluster;
  uint16_t onMed, onMin, onMax;
  uint16_t offMed, offMin, offMax;
  uint16_t periodMed;
  uint16_t inBand;
  uint16_t maxPeak;
  uint16_t hzTenths;
  char line[72];
  char note[192];
};

struct LogSlot {
  uint32_t id;
  char label[40];
  uint32_t durationMs;
  bool autoStopped;
  bool anyPulses;
  uint8_t primary;
  uint16_t nPulse[N_CH];
  LogPulse* pulses[N_CH];
  ChSum sum[N_CH];
};

// One byte so the other core cannot observe "stopped" and "not holding" at the same time.
static const uint8_t LOG_IDLE = 0;
static const uint8_t LOG_ARMED = 1;
static const uint8_t LOG_ACTIVE = 2;
static const uint8_t LOG_HOLD = 3;
static volatile uint8_t logPhase = LOG_IDLE;
static volatile bool stopAsked = false;
static volatile uint32_t stageStartMs = 0;
static volatile uint32_t stageDurationMs = 0;
static volatile bool stageAuto = false;
static volatile uint16_t stageCount[N_CH] = {0, 0, 0};
static volatile uint16_t liveRises[N_CH] = {0, 0, 0};

static bool loggerReady = false;
static bool stageClipped[N_CH] = {false, false, false};
static char stageLabel[40];
static LogPulse* stagePulses[N_CH] = {NULL, NULL, NULL};

static int32_t logBase[N_CH];
static int32_t logBaseErr[N_CH];
static bool logInPulse[N_CH];
static uint16_t logPeak[N_CH];
static uint32_t logRiseRel[N_CH];

static uint16_t* envMin = NULL;
static uint16_t* envMax = NULL;
static uint16_t envBucketMs = 0;
static uint32_t envBuckets = 0;
static uint32_t envUsed = 0;
static uint32_t envForId = 0;
static volatile bool envelopeValid = false;

static LogSlot hist[LOG_HISTORY];
static int histSlots = 0;
static int histPos = 0;
static int latestSlot = -1;
static uint32_t nextCaptureId = 0;

static WebServer server(80);
static DNSServer dnsServer;
static char apURL[40] = "http://192.168.4.1/";

static uint16_t sortBufA[LOG_MAX_PULSES];
static uint16_t sortBufB[LOG_MAX_PULSES];
static uint16_t sortBufC[LOG_MAX_PULSES];
static uint8_t markBuf[LOG_MAX_PULSES];
static uint16_t histBins[LOG_BINS];

static int cmpU16(const void* a, const void* b) {
  uint16_t xa = *(const uint16_t*)a;
  uint16_t xb = *(const uint16_t*)b;
  if (xa < xb) return -1;
  if (xa > xb) return 1;
  return 0;
}

static uint16_t medianSort(uint16_t* a, int n) {
  if (n <= 0) return 0;
  qsort(a, (size_t)n, sizeof(uint16_t), cmpU16);
  if (n & 1) return a[n / 2];
  return (uint16_t)(((uint32_t)a[n / 2 - 1] + a[n / 2]) / 2);
}

static void* allocInternal(size_t n) {
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < n + LOG_HEAP_RESERVE) return NULL;
  return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

static void* allocPsram(size_t n) {
  if (!psramFound()) return NULL;
  return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static void copyLabel(char* dst, size_t dstLen, const String& src) {
  size_t j = 0;
  size_t maxCopy = dstLen > 0 ? dstLen - 1 : 0;
  if (maxCopy > 32) maxCopy = 32;
  for (unsigned i = 0; i < src.length() && j < maxCopy; i++) {
    char c = src[i];
    if (c >= 32 && c < 127 && c != '"' && c != '\\' && c != '<' && c != '>') dst[j++] = c;
  }
  while (j > 0 && dst[j - 1] == ' ') j--;
  dst[j] = 0;
}

static void noteAdd(char* note, size_t noteLen, const char* add) {
  if (!add || !add[0] || noteLen < 2) return;
  size_t len = strlen(note);
  size_t addLen = strlen(add);
  if (len && len + 1 < noteLen) {
    note[len++] = ' ';
    note[len] = 0;
  }
  if (len + addLen >= noteLen) return;
  memcpy(note + len, add, addLen + 1);
}

static void summarizeChannel(const LogPulse* p, int n, bool clipped, ChSum* o) {
  memset(o, 0, sizeof(*o));
  o->clipped = clipped;
  if (n < 0) n = 0;
  if (!p) n = 0;
  o->pulses = (uint16_t)n;
  if (n <= 0) {
    snprintf(o->line, sizeof(o->line), "no pulses");
    snprintf(o->note, sizeof(o->note), "nothing crossed the logging threshold");
    return;
  }

  uint16_t maxPeak = 0;
  for (int i = 0; i < n; i++) {
    if (p[i].peak_ac > maxPeak) maxPeak = p[i].peak_ac;
  }
  o->maxPeak = maxPeak;

  for (int i = 0; i < n; i++) sortBufA[i] = p[i].on_ms;
  uint16_t allOnMed = medianSort(sortBufA, n);
  uint16_t allOnMin = sortBufA[0];
  uint16_t allOnMax = sortBufA[n - 1];

  char threshNote[96];
  char bandNote[128];
  char shapeNote[96];
  threshNote[0] = 0;
  bandNote[0] = 0;
  shapeNote[0] = 0;
  if (maxPeak < THR_IDLE) {
    snprintf(threshNote, sizeof(threshNote),
             "peak %u is below the detector threshold (%d)", maxPeak, THR_IDLE);
  }

  if (n < 2) {
    o->onMed = allOnMed;
    o->onMin = allOnMin;
    o->onMax = allOnMax;
    snprintf(o->line, sizeof(o->line), "%u ms on, frequency unknown", allOnMed);
    noteAdd(o->note, sizeof(o->note), "need at least two flashes to measure frequency");
    noteAdd(o->note, sizeof(o->note), threshNote);
    if (clipped) noteAdd(o->note, sizeof(o->note), "pulse list full; later flashes were dropped");
    return;
  }

  memset(histBins, 0, sizeof(histBins));
  int considered = 0;
  int inBand = 0;
  for (int i = 0; i < n - 1; i++) {
    if (p[i + 1].t_rise_ms <= p[i].t_rise_ms) continue;
    uint32_t dt = (uint32_t)p[i + 1].t_rise_ms - p[i].t_rise_ms;
    if (dt >= MIN_PERIOD_MS && dt <= MAX_PERIOD_MS) inBand++;
    if (dt < LOG_MAX_PERIOD_MS) {
      considered++;
      histBins[dt / LOG_BIN_MS]++;
    }
  }
  o->inBand = (uint16_t)inBand;

  int bestBin = -1;
  int bestCount = 0;
  for (int i = 0; i < LOG_BINS; i++) {
    if (histBins[i] > bestCount) {
      bestCount = histBins[i];
      bestBin = i;
    }
  }

  if (bestBin < 0 || bestCount < 1) {
    o->onMed = allOnMed;
    o->onMin = allOnMin;
    o->onMax = allOnMax;
    snprintf(o->line, sizeof(o->line), "%u ms on, frequency unknown", allOnMed);
    if (inBand < REQUIRED_VALID_INTERVALS) {
      o->outside = true;
      snprintf(bandNote, sizeof(bandNote),
               "only %u interval(s) in the detector band (needs %u)",
               inBand, REQUIRED_VALID_INTERVALS);
    }
    noteAdd(o->note, sizeof(o->note), bandNote);
    noteAdd(o->note, sizeof(o->note), threshNote);
    if (clipped) noteAdd(o->note, sizeof(o->note), "pulse list full; later flashes were dropped");
    return;
  }

  int lo = bestBin > 0 ? bestBin - 1 : 0;
  int hi = (bestBin + 1 < LOG_BINS) ? bestBin + 1 : LOG_BINS - 1;
  memset(markBuf, 0, (size_t)n);
  int nPer = 0;
  int nOff = 0;
  int cluster = 0;
  for (int i = 0; i < n - 1; i++) {
    if (p[i + 1].t_rise_ms <= p[i].t_rise_ms) continue;
    uint32_t dt = (uint32_t)p[i + 1].t_rise_ms - p[i].t_rise_ms;
    if (dt == 0 || dt >= LOG_MAX_PERIOD_MS) continue;
    int bin = (int)(dt / LOG_BIN_MS);
    if (bin < lo || bin > hi) continue;
    sortBufB[nPer++] = (uint16_t)dt;
    uint32_t off = dt > p[i].on_ms ? dt - p[i].on_ms : 0;
    sortBufC[nOff++] = (uint16_t)off;
    markBuf[i] = 1;
    markBuf[i + 1] = 1;
    cluster++;
  }

  int nOn = 0;
  for (int i = 0; i < n; i++) {
    if (markBuf[i]) sortBufA[nOn++] = p[i].on_ms;
  }
  if (nOn == 0) {
    for (int i = 0; i < n; i++) sortBufA[i] = p[i].on_ms;
    nOn = n;
  }

  uint16_t periodMed = medianSort(sortBufB, nPer);
  uint16_t onMed = medianSort(sortBufA, nOn);
  uint16_t onMin = sortBufA[0];
  uint16_t onMax = sortBufA[nOn - 1];
  uint16_t offMin = 0;
  uint16_t offMax = 0;
  if (nOff > 0) {
    medianSort(sortBufC, nOff);
    offMin = sortBufC[0];
    offMax = sortBufC[nOff - 1];
  }

  if (periodMed == 0) {
    o->onMed = allOnMed;
    o->onMin = allOnMin;
    o->onMax = allOnMax;
    snprintf(o->line, sizeof(o->line), "%u ms on, frequency unknown", allOnMed);
    return;
  }

  uint16_t offHead = periodMed > onMed ? (uint16_t)(periodMed - onMed) : 0;
  uint32_t tenths = (10000u + periodMed / 2u) / periodMed;
  if (tenths > 65535u) tenths = 65535u;

  o->hasPeriod = true;
  o->cluster = (uint16_t)cluster;
  o->onMed = onMed;
  o->onMin = onMin;
  o->onMax = onMax;
  o->offMed = offHead;
  o->offMin = offMin;
  o->offMax = offMax;
  o->periodMed = periodMed;
  o->hzTenths = (uint16_t)tenths;
  snprintf(o->line, sizeof(o->line), "%u.%u Hz, %u ms on, %u ms off",
           o->hzTenths / 10, o->hzTenths % 10, o->onMed, o->offMed);

  bool lowConf = cluster < 3;
  bool scattered = !lowConf && considered >= 4 && cluster * 2 < considered;
  o->irregular = lowConf || scattered;
  if (lowConf) snprintf(shapeNote, sizeof(shapeNote), "low confidence; read the trace");
  else if (scattered) snprintf(shapeNote, sizeof(shapeNote), "irregular pattern; read the trace");

  if (periodMed < MIN_PERIOD_MS || periodMed > MAX_PERIOD_MS) {
    o->outside = true;
    snprintf(bandNote, sizeof(bandNote),
             "median period %u ms is outside the %u-%u ms detector band",
             periodMed, (unsigned)MIN_PERIOD_MS, (unsigned)MAX_PERIOD_MS);
  } else if (inBand < REQUIRED_VALID_INTERVALS) {
    o->outside = true;
    snprintf(bandNote, sizeof(bandNote),
             "only %u interval(s) in the detector band (needs %u)",
             inBand, REQUIRED_VALID_INTERVALS);
  }

  noteAdd(o->note, sizeof(o->note), bandNote);
  noteAdd(o->note, sizeof(o->note), threshNote);
  noteAdd(o->note, sizeof(o->note), shapeNote);
  if (clipped) noteAdd(o->note, sizeof(o->note), "pulse list full; later flashes were dropped");
}

static int scoreChannel(const ChSum* s) {
  if (s->pulses == 0) return -1;
  if (s->hasPeriod) return (int)s->cluster * 1000 + (int)s->maxPeak;
  return (int)s->pulses;
}

static void loggerArchive() {
  if (logPhase != LOG_HOLD) return;
  logBarrier();
  if (histSlots <= 0) {
    logPhase = LOG_IDLE;
    return;
  }

  LogSlot* s = &hist[histPos];
  LogPulse* keep[N_CH];
  for (uint8_t ch = 0; ch < N_CH; ch++) keep[ch] = s->pulses[ch];
  memset(s, 0, sizeof(*s));
  for (uint8_t ch = 0; ch < N_CH; ch++) s->pulses[ch] = keep[ch];

  s->id = ++nextCaptureId;
  strncpy(s->label, stageLabel, sizeof(s->label) - 1);
  s->label[sizeof(s->label) - 1] = 0;
  s->durationMs = stageDurationMs;
  s->autoStopped = stageAuto;

  int bestScore = -1;
  s->primary = 0;
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    uint16_t n = stageCount[ch];
    if (n > LOG_MAX_PULSES) n = LOG_MAX_PULSES;
    if (!s->pulses[ch] || !stagePulses[ch]) n = 0;
    s->nPulse[ch] = n;
    if (n) {
      memcpy(s->pulses[ch], (const void*)stagePulses[ch], (size_t)n * sizeof(LogPulse));
    }
    summarizeChannel(n ? s->pulses[ch] : NULL, n, stageClipped[ch], &s->sum[ch]);
    if (s->sum[ch].pulses) s->anyPulses = true;
    int score = scoreChannel(&s->sum[ch]);
    if (score > bestScore) {
      bestScore = score;
      s->primary = ch;
    }
  }

  uint32_t used = 0;
  if (envBucketMs > 0) {
    used = s->durationMs / envBucketMs + 1;
    if (used > envBuckets) used = envBuckets;
  }
  envUsed = used;
  envForId = s->id;
  envelopeValid = (envMin != NULL && envMax != NULL && used > 0);
  latestSlot = histPos;
  histPos = (histPos + 1) % histSlots;

  const ChSum* primary = &s->sum[s->primary];
  if (!s->anyPulses) {
    Serial.printf("LOG #%lu: no pulses\n", (unsigned long)s->id);
  } else {
    Serial.printf("LOG #%lu %s", (unsigned long)s->id, CH_NAME[s->primary]);
    if (s->label[0]) Serial.printf(" [%s]", s->label);
    Serial.printf(": %s\n", primary->line);
    if (primary->note[0]) Serial.printf("  %s\n", primary->note);
    for (uint8_t ch = 0; ch < N_CH; ch++) {
      if (ch == s->primary || !s->sum[ch].pulses) continue;
      Serial.printf("  %s: %s\n", CH_NAME[ch], s->sum[ch].line);
    }
  }

  logBarrier();
  logPhase = LOG_IDLE;
}

static void closePulse(uint8_t ch, uint32_t rel) {
  if (!logInPulse[ch]) return;
  logInPulse[ch] = false;
  if (!stagePulses[ch] || stageCount[ch] >= LOG_MAX_PULSES) {
    stageClipped[ch] = true;
    return;
  }
  uint32_t rise = logRiseRel[ch];
  if (rise > 65535u) rise = 65535u;
  uint32_t on = (rel > rise) ? rel - rise : 0;
  if (on > 65535u) on = 65535u;
  LogPulse* pulse = &stagePulses[ch][stageCount[ch]];
  pulse->t_rise_ms = (uint16_t)rise;
  pulse->on_ms = (uint16_t)on;
  pulse->peak_ac = logPeak[ch];
  stageCount[ch]++;
}

static void loggerBegin(uint32_t nowMs) {
  if (!loggerReady || logPhase != LOG_ARMED) {
    if (logPhase == LOG_ARMED) logPhase = LOG_IDLE;
    return;
  }
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    logBase[ch] = baseline[ch];
    logBaseErr[ch] = 0;
    logInPulse[ch] = false;
    logPeak[ch] = 0;
    logRiseRel[ch] = 0;
    stageCount[ch] = 0;
    liveRises[ch] = 0;
    stageClipped[ch] = false;
  }
  stageStartMs = nowMs;
  stageDurationMs = 0;
  stageAuto = false;
  logBarrier();
  logPhase = LOG_ACTIVE;
}

// Observer only. Does not write detector baselines, edges, LEDs, or the buzzer.
static void loggerObserve(uint8_t ch, int v, uint32_t nowMs) {
  if (logPhase != LOG_ACTIVE || ch >= N_CH) return;

  uint32_t rel = nowMs - stageStartMs;
  if (rel > 65535u) rel = 65535u;

  if (envMin && envMax && envBucketMs) {
    uint32_t bucket = rel / envBucketMs;
    if (bucket >= envBuckets) bucket = envBuckets - 1;
    size_t idx = (size_t)bucket * N_CH + ch;
    uint16_t sample = (uint16_t)v;
    if (sample < envMin[idx]) envMin[idx] = sample;
    if (sample > envMax[idx]) envMax[idx] = sample;
  }

  if (!logInPulse[ch]) {
    logBaseErr[ch] += (int32_t)v - logBase[ch];
    int32_t step = logBaseErr[ch] / LOG_EMA_DEN;
    if (step != 0) {
      logBase[ch] += step;
      logBaseErr[ch] -= step * LOG_EMA_DEN;
    }
  }

  int32_t ac = (int32_t)v - logBase[ch];
  if (!logInPulse[ch]) {
    if (ac >= LOG_THR) {
      logInPulse[ch] = true;
      logRiseRel[ch] = rel;
      logPeak[ch] = (ac > 65535) ? 65535 : (uint16_t)ac;
      if (liveRises[ch] < 65535) liveRises[ch]++;
    }
  } else {
    if (ac > (int32_t)logPeak[ch] && ac < 65536) logPeak[ch] = (uint16_t)ac;
    if (ac <= LOG_THR - LOG_HYST) closePulse(ch, rel);
  }
}

static void loggerForceStop(uint32_t nowMs) {
  if (logPhase == LOG_ARMED) {
    stopAsked = false;
    logPhase = LOG_IDLE;
    return;
  }
  if (logPhase != LOG_ACTIVE) {
    stopAsked = false;
    return;
  }
  uint32_t rel = nowMs - stageStartMs;
  bool autoStop = rel >= LOG_MAX_MS;
  if (rel > 65535u) rel = 65535u;
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    if (logInPulse[ch]) closePulse(ch, rel);
  }
  stageDurationMs = autoStop ? LOG_MAX_MS : rel;
  stageAuto = autoStop;
  logBarrier();
  stopAsked = false;
  logPhase = LOG_HOLD;
}

static void sendRaw(const char* s) {
  server.sendContent(s, strlen(s));
}

static void sendJson(int code, const char* body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

static int jadd(char* dst, int used, int cap, const char* fmt, ...) {
  if (used < 0 || used >= cap - 1) return -1;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(dst + used, (size_t)(cap - used), fmt, ap);
  va_end(ap);
  if (n < 0 || used + n >= cap) return -1;
  return used + n;
}

static void sendU16Series(const uint16_t* data, int count, int stride, int offset) {
  char buf[192];
  int used = 0;
  sendRaw("[");
  for (int i = 0; i < count; i++) {
    char tmp[16];
    int m = snprintf(tmp, sizeof(tmp), i ? ",%u" : "%u", data[offset + i * stride]);
    if (m < 0) continue;
    if (used + m >= (int)sizeof(buf)) {
      buf[used] = 0;
      server.sendContent(buf, (size_t)used);
      used = 0;
    }
    memcpy(buf + used, tmp, (size_t)m);
    used += m;
    if ((i & 511) == 511) delay(0);
  }
  if (used) server.sendContent(buf, (size_t)used);
  sendRaw("]");
}

static void sendTrace(const LogPulse* p, int n) {
  char buf[192];
  int used = 0;
  sendRaw("[");
  for (int i = 0; i < n; i++) {
    char tmp[40];
    int m = snprintf(tmp, sizeof(tmp), i ? ",[%u,%u,%u]" : "[%u,%u,%u]",
                     p[i].t_rise_ms, p[i].on_ms, p[i].peak_ac);
    if (m < 0) continue;
    if (used + m >= (int)sizeof(buf)) {
      buf[used] = 0;
      server.sendContent(buf, (size_t)used);
      used = 0;
    }
    memcpy(buf + used, tmp, (size_t)m);
    used += m;
  }
  if (used) server.sendContent(buf, (size_t)used);
  sendRaw("]");
}

static void sendChannelJson(const LogSlot* s, uint8_t ch, bool leadingComma) {
  const ChSum* c = &s->sum[ch];
  char head[640];
  int u = 0;
  u = jadd(head, u, sizeof(head), "%s{\"name\":\"%s\",\"line\":\"%s\",\"note\":\"%s\"",
           leadingComma ? "," : "", CH_NAME[ch], c->line, c->note);
  u = jadd(head, u, sizeof(head),
           ",\"irregular\":%s,\"outside_band\":%s,\"pulses\":%u,\"cluster\":%u,\"peak\":%u",
           c->irregular ? "true" : "false",
           c->outside ? "true" : "false",
           c->pulses, c->cluster, c->maxPeak);
  if (u < 0) {
    sendRaw(leadingComma ? ",{}" : "{}");
    return;
  }
  sendRaw(head);

  if (c->hasPeriod) {
    char num[180];
    snprintf(num, sizeof(num),
             ",\"hz\":%u.%u,\"on_ms\":%u,\"off_ms\":%u,\"period_ms\":%u,\"on_min\":%u,\"on_max\":%u,\"off_min\":%u,\"off_max\":%u",
             c->hzTenths / 10, c->hzTenths % 10,
             c->onMed, c->offMed, c->periodMed, c->onMin, c->onMax, c->offMin, c->offMax);
    sendRaw(num);
  } else if (c->pulses) {
    char num[180];
    snprintf(num, sizeof(num),
             ",\"hz\":null,\"on_ms\":%u,\"off_ms\":null,\"period_ms\":null,\"on_min\":%u,\"on_max\":%u,\"off_min\":null,\"off_max\":null",
             c->onMed, c->onMin, c->onMax);
    sendRaw(num);
  } else {
    sendRaw(",\"hz\":null,\"on_ms\":null,\"off_ms\":null,\"period_ms\":null,\"on_min\":null,\"on_max\":null,\"off_min\":null,\"off_max\":null");
  }

  sendRaw(",\"trace\":");
  if (s->pulses[ch] && c->pulses) sendTrace(s->pulses[ch], c->pulses);
  else sendRaw("[]");
  sendRaw("}");
}

static int slotById(uint32_t id) {
  for (int i = 0; i < LOG_HISTORY; i++) {
    if (hist[i].id == id) return i;
  }
  return -1;
}

static void streamCapture(int slotIndex, bool download) {
  if (slotIndex < 0 || slotIndex >= LOG_HISTORY || hist[slotIndex].id == 0) {
    sendJson(404, "{\"ok\":false,\"error\":\"capture not found\"}");
    return;
  }
  const LogSlot* s = &hist[slotIndex];
  if (download) {
    char cd[72];
    snprintf(cd, sizeof(cd), "attachment; filename=\"ir-capture-%lu.json\"", (unsigned long)s->id);
    server.sendHeader("Content-Disposition", cd);
  }
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");

  char head[512];
  if (!s->anyPulses) {
    snprintf(head, sizeof(head),
             "{\"ok\":true,\"id\":%lu,\"label\":\"%s\",\"duration_ms\":%lu,\"auto_stopped\":%s,\"primary\":0,\"primary_name\":\"\",\"headline\":\"no pulses\",\"channels\":[",
             (unsigned long)s->id, s->label, (unsigned long)s->durationMs,
             s->autoStopped ? "true" : "false");
  } else {
    snprintf(head, sizeof(head),
             "{\"ok\":true,\"id\":%lu,\"label\":\"%s\",\"duration_ms\":%lu,\"auto_stopped\":%s,\"primary\":%u,\"primary_name\":\"%s\",\"headline\":\"%s\",\"channels\":[",
             (unsigned long)s->id, s->label, (unsigned long)s->durationMs,
             s->autoStopped ? "true" : "false",
             s->primary, CH_NAME[s->primary], s->sum[s->primary].line);
  }
  sendRaw(head);
  for (uint8_t ch = 0; ch < N_CH; ch++) sendChannelJson(s, ch, ch > 0);
  sendRaw("]");

  if (envelopeValid && envForId == s->id && envMin && envMax && envUsed > 0) {
    char envHead[96];
    snprintf(envHead, sizeof(envHead), ",\"envelope\":{\"bucket_ms\":%u,\"count\":%lu,\"min\":[",
             envBucketMs, (unsigned long)envUsed);
    sendRaw(envHead);
    for (uint8_t ch = 0; ch < N_CH; ch++) {
      if (ch) sendRaw(",");
      sendU16Series(envMin, (int)envUsed, N_CH, ch);
    }
    sendRaw("],\"max\":[");
    for (uint8_t ch = 0; ch < N_CH; ch++) {
      if (ch) sendRaw(",");
      sendU16Series(envMax, (int)envUsed, N_CH, ch);
    }
    sendRaw("]}");
  } else {
    sendRaw(",\"envelope\":null");
  }
  sendRaw("}");
  server.sendContent("");
}

static char statusBuf[3072];

static void handleStatus() {
  char* buf = statusBuf;
  uint8_t phase = logPhase;
  logBarrier();
  bool active = phase == LOG_ACTIVE;
  bool holding = phase == LOG_HOLD;
  uint32_t elapsed = 0;
  if (active) elapsed = millis() - stageStartMs;

  int u = 0;
  u = jadd(buf, u, sizeof(statusBuf),
           "{\"ok\":true,\"enabled\":%s,\"logging\":%s,\"archiving\":%s,\"elapsed_ms\":%lu,\"latest_id\":%lu,\"pulses\":[",
           systemEnabled() ? "true" : "false",
           active ? "true" : "false",
           holding ? "true" : "false",
           (unsigned long)elapsed,
           (latestSlot >= 0) ? (unsigned long)hist[latestSlot].id : 0ul);
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    u = jadd(buf, u, sizeof(statusBuf), "%s%u", ch ? "," : "", liveRises[ch]);
  }
  u = jadd(buf, u, sizeof(statusBuf), "],\"names\":[");
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    u = jadd(buf, u, sizeof(statusBuf), "%s\"%s\"", ch ? "," : "", CH_NAME[ch]);
  }
  u = jadd(buf, u, sizeof(statusBuf), "],\"history\":[");
  if (u < 0) {
    sendJson(500, "{\"ok\":false,\"error\":\"status too long\"}");
    return;
  }

  bool first = true;
  uint32_t seen = 0xFFFFFFFFu;
  for (int n = 0; n < LOG_HISTORY; n++) {
    int best = -1;
    uint32_t bestId = 0;
    for (int i = 0; i < LOG_HISTORY; i++) {
      uint32_t id = hist[i].id;
      if (id == 0 || id >= seen) continue;
      if (id > bestId) {
        bestId = id;
        best = i;
      }
    }
    if (best < 0) break;
    seen = bestId;
    const LogSlot* s = &hist[best];
    const char* line = s->anyPulses ? s->sum[s->primary].line : "no pulses";
    const char* name = s->anyPulses ? CH_NAME[s->primary] : "";
    u = jadd(buf, u, sizeof(statusBuf),
             "%s{\"id\":%lu,\"label\":\"%s\",\"ms\":%lu,\"line\":\"%s\",\"ch\":\"%s\"}",
             first ? "" : ",",
             (unsigned long)s->id, s->label, (unsigned long)s->durationMs, line, name);
    first = false;
    if (u < 0) break;
  }
  if (u < 0) {
    sendJson(500, "{\"ok\":false,\"error\":\"status too long\"}");
    return;
  }
  u = jadd(buf, u, sizeof(statusBuf), "]}");
  if (u < 0) {
    sendJson(500, "{\"ok\":false,\"error\":\"status too long\"}");
    return;
  }
  sendJson(200, buf);
}

static void handleStart() {
  if (!loggerReady) {
    sendJson(409, "{\"ok\":false,\"error\":\"logger is out of memory\"}");
    return;
  }
  if (!systemEnabled()) {
    sendJson(409, "{\"ok\":false,\"error\":\"detector switch is off\"}");
    return;
  }
  if (logPhase != LOG_IDLE) {
    sendJson(409, "{\"ok\":false,\"error\":\"already logging\"}");
    return;
  }

  if (server.hasArg("label")) copyLabel(stageLabel, sizeof(stageLabel), server.arg("label"));
  else stageLabel[0] = 0;

  envelopeValid = false;
  if (envMin && envMax && envBuckets) {
    size_t cells = (size_t)envBuckets * N_CH;
    memset(envMin, 0xFF, cells * sizeof(uint16_t));
    memset(envMax, 0, cells * sizeof(uint16_t));
  }

  if (logPhase != LOG_IDLE) {
    sendJson(409, "{\"ok\":false,\"error\":\"already logging\"}");
    return;
  }
  stopAsked = false;
  logBarrier();
  logPhase = LOG_ARMED;
  sendJson(200, "{\"ok\":true}");
}

static void handleStop() {
  uint8_t phase0 = logPhase;
  uint32_t before = (latestSlot >= 0) ? hist[latestSlot].id : 0;
  bool stopping = phase0 != LOG_IDLE;
  stopAsked = true;
  uint32_t t0 = millis();
  while (logPhase != LOG_IDLE && (millis() - t0) < 2000) {
    if (logPhase == LOG_HOLD) loggerArchive();
    if (logPhase == LOG_IDLE) break;
    delay(2);
  }
  stopAsked = false;
  if (logPhase != LOG_IDLE) {
    sendJson(503, "{\"ok\":false,\"error\":\"stop timed out\"}");
    return;
  }
  uint32_t after = (latestSlot >= 0) ? hist[latestSlot].id : 0;
  bool fresh = after != 0 && (after != before || phase0 == LOG_ACTIVE || phase0 == LOG_HOLD);
  if (!stopping || !fresh) {
    sendJson(409, "{\"ok\":false,\"error\":\"not logging\"}");
    return;
  }
  streamCapture(latestSlot, false);
}

static void handleCapture() {
  uint32_t id = 0;
  if (server.hasArg("id")) id = (uint32_t)server.arg("id").toInt();
  int slot = -1;
  if (id == 0) slot = latestSlot;
  else slot = slotById(id);
  bool download = server.hasArg("download");
  streamCapture(slot, download);
}

static void sendPortalRedirect() {
  server.sendHeader("Location", apURL, true);
  server.sendHeader("Cache-Control", "no-store");
  server.send(302, "text/plain", "IR detector");
}

static const char LOG_PAGE[] PROGMEM = R"LOGPAGE(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="theme-color" content="#0c0f14">
<title>IR strobe log</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  body {
    margin: 0 auto; max-width: 40rem; padding: 16px 16px calc(20px + env(safe-area-inset-bottom));
    background: #0c0f14; color: #f2f4f8; font: 16px/1.4 system-ui, Segoe UI, sans-serif;
  }
  h1 { font-size: 1.35rem; margin: 0 0 4px; }
  .sub, .meta, .foot { color: #9aa3b2; }
  .sub { margin: 0 0 14px; }
  label { display: block; margin: 12px 0 6px; color: #c5ccd6; }
  input {
    width: 100%; font: inherit; padding: 12px 14px; border-radius: 12px;
    border: 1px solid #2c3544; background: #121820; color: #f2f4f8;
  }
  button {
    font: inherit; cursor: pointer; border: 0; border-radius: 14px;
    touch-action: manipulation; user-select: none;
  }
  #go {
    width: 100%; min-height: 76px; margin-top: 14px; font-size: 1.35rem; font-weight: 700;
    background: #1f8a4c; color: #fff;
  }
  #go.stop { background: #c4362c; }
  #go:disabled { background: #2a3140; color: #9aa3b2; }
  #err { min-height: 1.2em; color: #ff8d7a; margin: 10px 0 0; }
  .live { display: flex; justify-content: space-between; padding: 4px 0; }
  .card {
    background: #161b22; border: 1px solid #2c3544; border-radius: 14px;
    padding: 12px 14px; margin: 10px 0;
  }
  .card.primary { border-color: #ffb020; }
  .card .name { color: #9aa3b2; font-size: 0.85rem; }
  .card .line { font-size: 1.15rem; font-weight: 650; margin: 2px 0; }
  .card.primary .line { font-size: 1.7rem; letter-spacing: -0.02em; }
  .note { color: #e6b15c; margin-top: 6px; }
  .row { display: flex; gap: 8px; margin: 8px 0; }
  .row button, #dl {
    background: #1c2430; color: #f2f4f8; border: 1px solid #3a4558; padding: 10px 12px;
  }
  .row button.on { border-color: #ffb020; color: #ffb020; }
  #dl { width: 100%; margin-top: 8px; }
  canvas { width: 100%; height: 280px; background: #fff; border-radius: 12px; display: block; }
  .hist button {
    display: block; width: 100%; text-align: left; margin: 8px 0; padding: 12px 14px;
    background: #161b22; color: #f2f4f8; border: 1px solid #2c3544; border-radius: 12px;
  }
  .dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; background: #c4362c; margin-right: 6px; }
  #result { margin-top: 16px; }
  h2 { font-size: 1rem; margin: 22px 0 8px; }
</style>
</head>
<body>
<h1>IR strobe log</h1>
<p class="sub" id="switch">Checking the detector switch...</p>
<label for="label">Label <span class="sub">(optional)</span></label>
<input id="label" maxlength="32" autocomplete="off" placeholder="intersection or camera">
<button id="go" type="button">Start logging</button>
<p id="err"></p>
<div id="live"></div>
<section id="result" hidden>
  <div class="card primary" id="hero"></div>
  <div id="cards"></div>
  <div class="row" id="pick"></div>
  <canvas id="scope" width="720" height="280"></canvas>
  <p class="meta" id="scopeMeta"></p>
  <button id="dl" type="button">Download JSON</button>
</section>
<h2>This boot</h2>
<div id="hist"></div>
<p class="foot">Captures stay here until power-off. A session stops itself after 60 s. Download a capture to keep it.</p>
<script>
var logging = false;
var wasLogging = false;
var archiving = false;
var enabled = false;
var inflight = '';
var armUntil = 0;
var needLatest = false;
var viewingId = 0;
var current = null;
var selected = 0;
var names = ['Rear 1', 'Rear 2', 'Roof'];
var histKey = '';
var polling = false;

function setErr(t) { document.getElementById('err').textContent = t || ''; }

function paintButton() {
  var btn = document.getElementById('go');
  var label = document.getElementById('label');
  if (inflight) {
    btn.disabled = true;
    btn.className = logging ? 'stop' : '';
    btn.textContent = inflight;
    return;
  }
  var showLog = logging || Date.now() < armUntil;
  if (!enabled && !showLog) {
    btn.disabled = true;
    btn.className = '';
    btn.textContent = 'Turn the detector switch on';
    label.disabled = false;
    return;
  }
  if (archiving && !showLog) {
    btn.disabled = true;
    btn.className = 'stop';
    btn.textContent = 'Saving capture...';
    label.disabled = true;
    return;
  }
  btn.disabled = false;
  if (showLog) {
    btn.className = 'stop';
    btn.textContent = 'Stop logging';
    label.disabled = true;
  } else {
    btn.className = '';
    btn.textContent = 'Start logging';
    label.disabled = false;
  }
}

function renderStatus(s) {
  enabled = !!s.enabled;
  archiving = !!s.archiving;
  if (s.names && s.names.length) names = s.names;
  var showLog = !!s.logging || Date.now() < armUntil;
  document.getElementById('switch').textContent = enabled ? 'Detector switch is on' : 'Detector switch is off';
  var live = document.getElementById('live');
  live.innerHTML = '';
  if (showLog || archiving) {
    var head = document.createElement('div');
    head.className = 'live';
    var left = document.createElement('span');
    left.innerHTML = '<span class="dot"></span>Logging';
    var right = document.createElement('span');
    right.textContent = (s.elapsed_ms / 1000).toFixed(1) + ' s';
    head.appendChild(left);
    head.appendChild(right);
    live.appendChild(head);
    var pulses = s.pulses || [];
    for (var i = 0; i < names.length; i++) {
      var row = document.createElement('div');
      row.className = 'live';
      var n = document.createElement('span');
      n.textContent = names[i];
      var c = document.createElement('span');
      c.textContent = (pulses[i] || 0) + ' pulses';
      row.appendChild(n);
      row.appendChild(c);
      live.appendChild(row);
    }
  }
  paintButton();
  renderHist(s.history || []);
}

function renderHist(items) {
  var key = JSON.stringify(items);
  if (key === histKey) return;
  histKey = key;
  var box = document.getElementById('hist');
  box.innerHTML = '';
  if (!items.length) {
    var empty = document.createElement('p');
    empty.className = 'meta';
    empty.textContent = 'No captures yet.';
    box.appendChild(empty);
    return;
  }
  for (var i = 0; i < items.length; i++) {
    var h = items[i];
    var b = document.createElement('button');
    b.type = 'button';
    var text = '#' + h.id + '  ';
    if (h.label) text += h.label + '  ';
    text += h.line;
    if (h.ch) text += '  (' + h.ch + ')';
    b.textContent = text;
    b.setAttribute('data-id', h.id);
    b.addEventListener('click', function(ev) {
      loadCapture(ev.currentTarget.getAttribute('data-id'));
    });
    box.appendChild(b);
  }
}

function showCapture(cap) {
  if (!cap || !cap.ok) {
    setErr((cap && cap.error) || 'capture failed');
    return;
  }
  current = cap;
  viewingId = cap.id;
  setErr('');
  var result = document.getElementById('result');
  result.hidden = false;
  var hero = document.getElementById('hero');
  hero.innerHTML = '';
  if (cap.primary_name) {
    var nm = document.createElement('div');
    nm.className = 'name';
    nm.textContent = cap.primary_name;
    hero.appendChild(nm);
  }
  var line = document.createElement('div');
  line.className = 'line';
  line.textContent = cap.headline || 'no pulses';
  hero.appendChild(line);
  var meta = document.createElement('div');
  meta.className = 'meta';
  var bits = [(cap.duration_ms / 1000).toFixed(1) + ' s'];
  if (cap.label) bits.push(cap.label);
  if (cap.auto_stopped) bits.push('stopped at 60 s');
  meta.textContent = bits.join(' · ');
  hero.appendChild(meta);

  var cards = document.getElementById('cards');
  cards.innerHTML = '';
  var chs = cap.channels || [];
  for (var i = 0; i < chs.length; i++) {
    if (i === cap.primary && cap.primary_name) continue;
    cards.appendChild(channelCard(chs[i], false));
  }
  if (cap.primary_name && chs[cap.primary]) {
    var range = document.createElement('div');
    range.className = 'meta';
    range.textContent = channelMeta(chs[cap.primary]);
    hero.appendChild(range);
    var extra = channelNote(chs[cap.primary]);
    if (extra) hero.appendChild(extra);
  }

  selected = cap.primary || 0;
  var pick = document.getElementById('pick');
  pick.innerHTML = '';
  for (var c = 0; c < chs.length; c++) {
    var b = document.createElement('button');
    b.type = 'button';
    b.textContent = chs[c].name;
    b.setAttribute('data-ch', c);
    if (c === selected) b.className = 'on';
    b.addEventListener('click', function(ev) {
      selected = parseInt(ev.currentTarget.getAttribute('data-ch'), 10) || 0;
      var kids = pick.getElementsByTagName('button');
      for (var k = 0; k < kids.length; k++) kids[k].className = (k === selected) ? 'on' : '';
      draw();
    });
    pick.appendChild(b);
  }
  draw();
  requestAnimationFrame(draw);
  result.scrollIntoView({block: 'nearest'});
}

function channelCard(ch) {
  var d = document.createElement('div');
  d.className = 'card';
  var nm = document.createElement('div');
  nm.className = 'name';
  nm.textContent = ch.name;
  var line = document.createElement('div');
  line.className = 'line';
  line.textContent = ch.line;
  var meta = document.createElement('div');
  meta.className = 'meta';
  meta.textContent = channelMeta(ch);
  d.appendChild(nm);
  d.appendChild(line);
  d.appendChild(meta);
  var note = channelNote(ch);
  if (note) d.appendChild(note);
  return d;
}

function channelMeta(ch) {
  var bits = [(ch.pulses || 0) + ' pulses'];
  if (ch.period_ms != null && ch.on_min != null) {
    bits.push('on ' + ch.on_min + '-' + ch.on_max + ' ms');
    bits.push('off ' + ch.off_min + '-' + ch.off_max + ' ms');
  } else if (ch.on_min != null) {
    bits.push('on ' + ch.on_min + '-' + ch.on_max + ' ms');
  }
  if (ch.peak) bits.push('peak ' + ch.peak);
  return bits.join(' · ');
}

function channelNote(ch) {
  if (!ch.note) return null;
  var n = document.createElement('div');
  n.className = 'note';
  n.textContent = ch.note;
  return n;
}

function pickStep(spanMs, maxTicks) {
  var steps = [1, 2, 5, 10, 20, 25, 50, 100, 200, 250, 500, 1000, 2000, 5000, 10000];
  for (var i = 0; i < steps.length; i++) {
    if (Math.floor(spanMs / steps[i]) <= maxTicks) return steps[i];
  }
  return 10000;
}

function draw() {
  var canvas = document.getElementById('scope');
  var metaEl = document.getElementById('scopeMeta');
  var cap = current;
  if (!cap) return;
  var dpr = Math.min(window.devicePixelRatio || 1, 2);
  var W = canvas.clientWidth || 320;
  var H = 280;
  canvas.width = Math.floor(W * dpr);
  canvas.height = Math.floor(H * dpr);
  var g = canvas.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.fillStyle = '#ffffff';
  g.fillRect(0, 0, W, H);

  var padL = 48, padR = 20, padT = 20, padB = 48;
  var x0 = padL;
  var x1 = W - padR;
  var y0 = H - padB;
  var yHi = padT + 14;
  var plotW = x1 - x0;

  var all = (cap.channels[selected] && cap.channels[selected].trace) ? cap.channels[selected].trace : [];
  var clean = [];
  for (var i = 0; i < all.length; i++) {
    if (all[i][1] >= 2) clean.push(all[i]);
  }
  if (!clean.length) {
    for (var i = 0; i < all.length; i++) {
      if (all[i][1] >= 1) clean.push(all[i]);
    }
  }
  if (clean.length > 1) {
    var tail = clean[clean.length - 1];
    if (tail[0] + tail[1] >= cap.duration_ms) clean.pop();
  }
  var shown = clean.length > 10 ? clean.slice(clean.length - 10) : clean;

  var origin = 0, winStart = 0, winEnd = 100;
  if (shown.length) {
    origin = shown[0][0];
    var tLastEnd = shown[shown.length - 1][0] + shown[shown.length - 1][1];
    var rawSpan = Math.max(1, tLastEnd - origin);
    var lead = shown.length === 1 ? Math.max(10, rawSpan) : Math.max(2, Math.round(rawSpan * 0.03));
    var trail = shown.length === 1 ? Math.max(10, rawSpan) : Math.max(5, Math.round(rawSpan * 0.05));
    winStart = origin - lead;
    winEnd = tLastEnd + trail;
  }
  var winSpan = Math.max(1, winEnd - winStart);

  function xOf(t) {
    var x = x0 + ((t - winStart) / winSpan) * plotW;
    if (x < x0) return x0;
    if (x > x1) return x1;
    return x;
  }

  var relSpan = Math.max(1, winEnd - origin);
  var useSec = relSpan > 5000;
  var maxTicks = Math.max(3, Math.floor(plotW / 56));
  var step = pickStep(relSpan, maxTicks);

  // Subtle top-level guide and vertical time grid
  g.strokeStyle = '#e4e8ee';
  g.lineWidth = 1;
  g.beginPath();
  g.moveTo(x0, yHi);
  g.lineTo(x1, yHi);
  g.stroke();

  if (shown.length) {
    for (var dt = 0; dt <= relSpan; dt += step) {
      var gx = xOf(origin + dt);
      g.beginPath();
      g.moveTo(gx, yHi);
      g.lineTo(gx, y0);
      g.stroke();
    }
  }

  // Axes
  g.strokeStyle = '#111';
  g.fillStyle = '#111';
  g.lineWidth = 1.5;

  g.beginPath();
  g.moveTo(x0, y0);
  g.lineTo(x1 + 10, y0);
  g.stroke();
  g.beginPath();
  g.moveTo(x1 + 10, y0);
  g.lineTo(x1 + 2, y0 - 4);
  g.lineTo(x1 + 2, y0 + 4);
  g.closePath();
  g.fill();

  g.beginPath();
  g.moveTo(x0, y0);
  g.lineTo(x0, yHi - 12);
  g.stroke();
  g.beginPath();
  g.moveTo(x0, yHi - 16);
  g.lineTo(x0 - 4, yHi - 6);
  g.lineTo(x0 + 4, yHi - 6);
  g.closePath();
  g.fill();

  // Y labels
  g.font = '12px sans-serif';
  g.textAlign = 'right';
  g.textBaseline = 'middle';
  g.fillText('0', x0 - 6, y0);
  g.fillText('+', x0 - 6, yHi);
  g.save();
  g.translate(15, (y0 + yHi) / 2);
  g.rotate(-Math.PI / 2);
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillText('Amplitude', 0, 0);
  g.restore();

  // Time scale ticks and axis title
  g.font = '11px sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'top';
  if (shown.length) {
    for (var dt = 0; dt <= relSpan; dt += step) {
      var tx = xOf(origin + dt);
      g.beginPath();
      g.moveTo(tx, y0);
      g.lineTo(tx, y0 + 5);
      g.stroke();
      var lbl = useSec ? (dt / 1000).toFixed(step < 1000 ? 1 : 0) : String(dt);
      g.fillText(lbl, tx, y0 + 8);
    }
  }
  g.font = '12px sans-serif';
  g.fillText(useSec ? 'Time (s)' : 'Time (ms)', (x0 + x1) / 2, y0 + 26);

  if (!shown.length) {
    g.fillStyle = '#666';
    g.font = '13px sans-serif';
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillText('No clean pulses on this channel', (x0 + x1) / 2, (y0 + yHi) / 2);
    if (metaEl) metaEl.textContent = all.length ? ('All ' + all.length + ' recorded pulse(s) were too brief to plot.') : 'No pulses recorded on this channel.';
    return;
  }

  // Square-wave trace of last 10 clean pulses
  g.beginPath();
  g.strokeStyle = '#d00000';
  g.lineWidth = 2;
  g.lineJoin = 'miter';
  g.miterLimit = 2;
  g.moveTo(x0, y0);
  for (var p = 0; p < shown.length; p++) {
    var t0 = shown[p][0];
    var on = shown[p][1];
    var xa = xOf(t0);
    var xb = xOf(t0 + on);
    g.lineTo(xa, y0);
    g.lineTo(xa, yHi);
    g.lineTo(xb, yHi);
    g.lineTo(xb, y0);
  }
  g.lineTo(x1, y0);
  g.stroke();

  if (metaEl) {
    var spanMs = (shown[shown.length - 1][0] + shown[shown.length - 1][1]) - origin;
    var atStart = (origin / 1000).toFixed(2);
    var atEnd = ((origin + spanMs) / 1000).toFixed(2);
    var msg = clean.length > shown.length
      ? ('Showing last ' + shown.length + ' of ' + clean.length + ' clean pulses (' + atStart + ' s to ' + atEnd + ' s). All ' + all.length + ' logged pulses are in the summary and JSON.')
      : ('Showing all ' + shown.length + ' clean pulse' + (shown.length === 1 ? '' : 's') + ' (' + atStart + ' s to ' + atEnd + ' s).');
    metaEl.textContent = msg;
  }
}

async function loadCapture(id) {
  try {
    var r = await fetch('/api/capture?id=' + id);
    var cap = await r.json();
    showCapture(cap);
  } catch (e) {
    setErr('Could not load that capture');
  }
}

async function toggle() {
  if (inflight) return;
  var going = !(logging || Date.now() < armUntil);
  inflight = going ? 'Starting...' : 'Saving capture...';
  paintButton();
  try {
    if (!going) {
      var rs = await fetch('/api/stop', {method: 'POST'});
      var cap = await rs.json();
      armUntil = 0;
      logging = false;
      showCapture(cap);
    } else {
      var body = 'label=' + encodeURIComponent(document.getElementById('label').value || '');
      var rr = await fetch('/api/start', {
        method: 'POST',
        headers: {'Content-Type': 'application/x-www-form-urlencoded'},
        body: body
      });
      var j = await rr.json();
      if (!j.ok) setErr(j.error || 'Could not start');
      else {
        setErr('');
        armUntil = Date.now() + 1500;
        logging = true;
      }
    }
  } catch (e) {
    setErr('Phone lost the link to the detector');
    needLatest = true;
  } finally {
    inflight = '';
    paintButton();
  }
}

async function poll() {
  if (polling) return;
  polling = true;
  try {
    var r = await fetch('/api/status');
    var s = await r.json();
    var shouldLoad = wasLogging && !s.logging && !s.archiving && s.latest_id && s.latest_id !== viewingId && !inflight;
    if (s.logging) wasLogging = true;
    else if (!s.archiving) wasLogging = false;
    logging = !!s.logging;
    renderStatus(s);
    if (s.logging) armUntil = 0;
    if (needLatest && !s.logging && !s.archiving && s.latest_id) {
      needLatest = false;
      shouldLoad = s.latest_id !== viewingId;
    }
    if (shouldLoad) await loadCapture(s.latest_id);
  } catch (e) {
    setErr('No link to the detector. Stay on Wi-Fi IR-Detector.');
  } finally {
    polling = false;
  }
}

document.getElementById('go').addEventListener('click', toggle);
document.getElementById('dl').addEventListener('click', function() {
  if (!current || !current.id) return;
  var blob = new Blob([JSON.stringify(current)], {type: 'application/json'});
  var a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'ir-capture-' + current.id + '.json';
  document.body.appendChild(a);
  a.click();
  setTimeout(function() {
    URL.revokeObjectURL(a.href);
    a.remove();
  }, 1000);
});
window.addEventListener('resize', draw);
setInterval(poll, 500);
poll();
</script>
</body>
</html>
)LOGPAGE";

static void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", LOG_PAGE);
}

static void handleFavicon() {
  server.send(204, "text/plain", "");
}

static void handleNotFound() {
  String uri = server.uri();
  if (uri.startsWith("/api/")) {
    sendJson(404, "{\"ok\":false,\"error\":\"not found\"}");
    return;
  }
  sendPortalRedirect();
}

static void loggerAlloc() {
  memset(hist, 0, sizeof(hist));
  size_t pulseBytes = (size_t)LOG_MAX_PULSES * sizeof(LogPulse);
  loggerReady = true;
  for (uint8_t ch = 0; ch < N_CH; ch++) {
    void* p = heap_caps_malloc(pulseBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!p) p = allocPsram(pulseBytes);
    if (!p) {
      loggerReady = false;
      break;
    }
    memset(p, 0, pulseBytes);
    stagePulses[ch] = (LogPulse*)p;
  }

  if (loggerReady) {
    uint32_t buckets = LOG_MAX_MS / 5;
    size_t cells = (size_t)buckets * N_CH;
    size_t bytes = cells * sizeof(uint16_t);
    void* lo = allocPsram(bytes);
    void* hi = allocPsram(bytes);
    if (lo && hi) {
      envBucketMs = 5;
      envBuckets = buckets;
      envMin = (uint16_t*)lo;
      envMax = (uint16_t*)hi;
    } else {
      if (lo) heap_caps_free(lo);
      if (hi) heap_caps_free(hi);
      buckets = LOG_MAX_MS / 20;
      cells = (size_t)buckets * N_CH;
      bytes = cells * sizeof(uint16_t);
      lo = allocInternal(bytes);
      hi = allocInternal(bytes);
      if (lo && hi) {
        envBucketMs = 20;
        envBuckets = buckets;
        envMin = (uint16_t*)lo;
        envMax = (uint16_t*)hi;
      } else {
        if (lo) heap_caps_free(lo);
        if (hi) heap_caps_free(hi);
        envMin = NULL;
        envMax = NULL;
        envBucketMs = 0;
        envBuckets = 0;
      }
    }
  }

  histSlots = 0;
  if (loggerReady) {
    for (int s = 0; s < LOG_HISTORY; s++) {
      bool ok = true;
      LogPulse* bufs[N_CH] = {NULL, NULL, NULL};
      for (uint8_t ch = 0; ch < N_CH; ch++) {
        void* p = allocPsram(pulseBytes);
        if (!p) p = allocInternal(pulseBytes);
        if (!p) {
          ok = false;
          bufs[ch] = NULL;
          break;
        }
        bufs[ch] = (LogPulse*)p;
      }
      if (!ok) {
        for (uint8_t ch = 0; ch < N_CH; ch++) {
          if (bufs[ch]) heap_caps_free(bufs[ch]);
        }
        break;
      }
      for (uint8_t ch = 0; ch < N_CH; ch++) hist[s].pulses[ch] = bufs[ch];
      histSlots++;
    }
  }

  if (!loggerReady || histSlots < 1) {
    loggerReady = false;
    Serial.println("Logger disabled: not enough memory");
    return;
  }

  Serial.printf("Logger: %d saved capture%s", histSlots, histSlots == 1 ? "" : "s");
  if (envBucketMs) Serial.printf(", scope buckets %u ms", envBucketMs);
  else Serial.printf(", no scope envelope");
  if (psramFound()) Serial.println(", PSRAM on");
  else Serial.println(", PSRAM off (Tools > PSRAM > OPI PSRAM for a finer trace)");
}

static void webTask(void* arg) {
  (void)arg;
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  IPAddress ip(192, 168, 4, 1);
  IPAddress gw(192, 168, 4, 1);
  IPAddress mask(255, 255, 255, 0);
  WiFi.softAPConfig(ip, gw, mask);
  if (!WiFi.softAP(LOG_AP_SSID, LOG_AP_PASS)) {
    Serial.println("Logger AP failed to start");
  }
  IPAddress actual = WiFi.softAPIP();
  snprintf(apURL, sizeof(apURL), "http://%u.%u.%u.%u/", actual[0], actual[1], actual[2], actual[3]);
  dnsServer.start(53, "*", actual);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/start", HTTP_POST, handleStart);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/capture", HTTP_GET, handleCapture);
  server.on("/favicon.ico", HTTP_GET, handleFavicon);
  const char* probes[] = {
    "/generate_204",
    "/gen_204",
    "/hotspot-detect.html",
    "/library/test/success.html",
    "/connecttest.txt",
    "/ncsi.txt",
    "/fwlink",
    "/redirect"
  };
  for (unsigned i = 0; i < sizeof(probes) / sizeof(probes[0]); i++) {
    server.on(probes[i], HTTP_ANY, sendPortalRedirect);
  }
  server.onNotFound(handleNotFound);
  server.begin();

  Serial.printf("Logger AP \"%s\"  password \"%s\"\n", LOG_AP_SSID, LOG_AP_PASS);
  Serial.printf("Open %s\n", apURL);

  for (;;) {
    if (logPhase == LOG_HOLD) loggerArchive();
    dnsServer.processNextRequest();
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

static void loggerStartTask() {
  BaseType_t ok = xTaskCreatePinnedToCore(webTask, "irlog", 20480, NULL, 1, NULL, 0);
  if (ok != pdPASS) Serial.println("Logger task failed to start");
}
