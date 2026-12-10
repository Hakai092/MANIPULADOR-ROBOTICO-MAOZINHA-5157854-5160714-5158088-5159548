#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
WebServer web(80);
const int N = 6;
const int adcPins[2] = { 4, 6 }, axesADC[2] = { 0, 4 };
const uint8_t port[N] = { 3, 4, 7, 8, 11, 15 };
const int lo[N] = { 80, 15, 15, 15, 15, 15 }, hi[N] = { 125, 170, 170, 170, 170, 170 };
int points[9][N] = { { 90, 90, 90, 90, 90, 90 }, { 80, 90, 70, 160, 90, 90 }, { 120, 90, 70, 160, 90, 90 }, { 120, 90, 90, 140, 110, 90 }, { 120, 90, 70, 140, 110, 170 }, { 120, 90, 70, 160, 90, 170 }, { 80, 90, 70, 160, 90, 170 }, { 90, 90, 90, 100, 90, 170 }, { 90, 90, 90, 90, 90, 90 } };
int lastProfile = 0;
int profile = 0;  // 0 cubico, 1 quintico
float vmax[N] = { 55, 55, 55, 55, 55, 55 }, amax[N] = { 140, 140, 140, 140, 140, 140 };
int offset[N] = {}, sent[N] = { -1, -1, -1, -1, -1, -1 };
float pos[N] = { 90, 90, 90, 90, 90, 90 }, origin[N] = { 90, 90, 90, 90, 90, 90 }, target[N] = { 90, 90, 90, 90, 90, 90 }, vel[N] = {}, acc[N] = {};
// Calibracao independente: valores iniciais, confirmar experimentalmente.
const float v0[2] = { .1f, .1f }, v180[2] = { 3.3f, 3.3f };
struct Sensor {
  float rawV = 0, raw = 0, avg = 0, angle = 0, v = 0, a = 0, display = 0, window[10] = {};
  uint16_t batch[32] = {};
  int n = 0, w = 0, idx = 0;
  bool initialized = false;
  uint32_t last = 0, quiet = 0, interval = 0;
};
Sensor sensors[2];
// Ajuste quadratico com tempos reais; derivadas no centro da janela.
struct Fit {
  float y[64];
  uint32_t t[64];
  int n = 0, head = 0;
};
Fit fits[2];
void fitDerivatives(int ch, uint32_t now, float y, float &v, float &a) {
  Fit &f = fits[ch];
  if (f.n && now - f.t[(f.head + 63) % 64] > 400) f.n = 0;
  f.y[f.head] = y;
  f.t[f.head] = now;
  f.head = (f.head + 1) % 64;
  if (f.n < 64) f.n++;
  double m[3][4] = {};
  int used = 0;
  uint32_t span = 0;
  for (int j = 0; j < f.n; j++) {
    int k = (f.head + 63 - j) % 64;
    uint32_t age = now - f.t[k];
    if (age > 400) break;
    span = age;
    double x = -double(age) / 100.0, b[3] = { 1, x, x * x };
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) m[r][c] += b[r] * b[c];
      m[r][3] += b[r] * f.y[k];
    }
    used++;
  }
  if (used < 5 || span < 100) {
    v = a = NAN;
    return;
  }
  for (int i = 0; i < 3; i++) {
    int k = i;
    for (int j = i + 1; j < 3; j++)
      if (fabs(m[j][i]) > fabs(m[k][i])) k = j;
    if (fabs(m[k][i]) < 1e-8) {
      v = a = NAN;
      return;
    }
    for (int j = i; j < 4; j++) {
      double tmp = m[i][j];
      m[i][j] = m[k][j];
      m[k][j] = tmp;
    }
    double d = m[i][i];
    for (int j = i; j < 4; j++) m[i][j] /= d;
    for (int r = 0; r < 3; r++)
      if (r != i) {
        double q = m[r][i];
        for (int j = i; j < 4; j++) m[r][j] -= q * m[i][j];
      }
  }
  v = 10 * (m[1][3] - m[2][3] * span / 100.0);
  a = 200 * m[2][3];
}
String jsonFloat(float x) {
  return isfinite(x) ? String(x, 3) : String("null");
}

bool fault = false, moving = false, ready = false;
int mode = 0, stage = 0;
uint32_t startMs = 0, duration = 1000, nextStep = 0, lastTick = 0;
String state = "Aguardando ativacao", line;
struct AxisSample {
  float ref, cmd, raw, angle, v, a, rv, ra, voltage, trimmed, display;
};
struct Sample {
  uint32_t t;
  AxisSample axis[2];
};
const int CAP = 1000;
Sample logbuf[CAP];
int head = 0, count = 0;
bool recording = false;
uint32_t recordStart = 0, recordLength = 25000, lastLog = 0, runId = 0;
bool timed = false, completed = false;
String runName = "manual";
void startRecord(bool automatic, uint32_t ms, String name) {
  head = count = 0;
  recordStart = millis();
  lastLog = recordStart - 40;
  recordLength = ms;
  timed = automatic;
  completed = false;
  recording = true;
  runName = name;
  runId++;
}
void recordTick() {
  if (recording && timed && millis() - recordStart >= recordLength) {
    recording = false;
    completed = true;
  }
}
bool valid(int i, int x, int o) {
  return x >= lo[i] && x <= hi[i] && x + o >= lo[i] && x + o <= hi[i];
}
void stopMotion() {
  moving = false;
  mode = 0;
  for (int i = 0; i < N; i++) {
    vel[i] = acc[i] = 0;
    if (sent[i] >= 0) pos[i] = sent[i] - offset[i];
  }
  state = fault ? "Falha I2C" : "Parado";
}
bool sendAngle(int i, int x) {
  if (!valid(i, x, offset[i])) {
    stopMotion();
    return false;
  }
  int y = x + offset[i];
  if (sent[i] == y) return true;
  Wire.beginTransmission(0x00);
  Wire.write(port[i]);
  Wire.write((uint8_t)y);
  if (Wire.endTransmission() != 0) {
    fault = true;
    stopMotion();
    return false;
  }
  sent[i] = y;
  return true;
}
// Ate quatro leituras por chamada; alterna canais, sem delay explicito.
void sampleADC() {
  static int k = 0;
  static uint32_t lastRead = 0;
  uint32_t us = micros();
  if (us - lastRead < 10000) return;
  lastRead = us;
  Sensor &z = sensors[k];
  for (int n = 0; n < 32 && z.n < 32; n++) z.batch[z.n++] = analogReadMilliVolts(adcPins[k]);
  k = 1 - k;
  if (z.n < 32) return;
  uint32_t now = millis();
  float dt = (now - z.last) * .001f;
  z.interval = z.last ? now - z.last : 0;
  z.last = now;
  float sum = 0;
  for (int i = 0; i < 32; i++) sum += z.batch[i];
  z.rawV = sum / 32000.f;
  for (int i = 1; i < 32; i++) {
    uint16_t x = z.batch[i];
    int j = i;
    while (j > 0 && z.batch[j - 1] > x) {
      z.batch[j] = z.batch[j - 1];
      j--;
    }
    z.batch[j] = x;
  }
  sum = 0;
  for (int i = 4; i < 28; i++) sum += z.batch[i];
  z.avg = sum / 24000.f;
  z.n = 0;
  int ch = 1 - k, ax = axesADC[ch];
  z.raw = 180 * (z.rawV - v0[ch]) / (v180[ch] - v0[ch]);
  float angle = 180 * (z.avg - v0[ch]) / (v180[ch] - v0[ch]);
  z.window[z.idx] = angle;
  z.idx = (z.idx + 1) % 10;
  if (z.w < 10) z.w++;
  float mean = 0;
  for (int i = 0; i < z.w; i++) mean += z.window[i];
  mean /= z.w;
  bool active = moving && fabsf(target[ax] - origin[ax]) > .01f;
  if (!z.initialized || dt > .5f) {
    z.angle = z.display = angle;
    fits[ch].n = 0;
    z.v = z.a = NAN;
    z.initialized = true;
    z.quiet = now;
  } else {
    float tau = .045f;
    z.angle += dt / (tau + dt) * (angle - z.angle);
    z.display = z.angle;
  }
  if (dt > 0) fitDerivatives(ch, now, z.angle, z.v, z.a);
  // Registra ambos os canais apos completar o lote S5.
  if (ch == 1 && recording && sensors[0].initialized && (!timed || now - recordStart < recordLength) && now - lastLog >= 40) {
    lastLog = now;
    Sample &r = logbuf[head];
    r.t = now - recordStart;
    for (int j = 0; j < 2; j++) {
      Sensor &x = sensors[j];
      int i = axesADC[j];
      r.axis[j] = { pos[i] + offset[i], float(sent[i]), x.raw, x.angle, x.v, x.a, vel[i], acc[i], x.rawV, x.avg, x.display };
    }
    head = (head + 1) % CAP;
    if (count < CAP) count++;
  }
}
bool beginMove(const int *p) {
  float T = .15f;
  for (int i = 0; i < N; i++)
    if (!valid(i, p[i], offset[i])) return false;
  for (int i = 0; i < N; i++) {
    origin[i] = pos[i];
    target[i] = p[i];
    float d = fabsf(target[i] - origin[i]);
    T = fmaxf(T, fmaxf((profile ? 1.875f : 1.5f) * d / vmax[i], sqrtf((profile ? 5.773502692f : 6.f) * d / amax[i])));
  }
  lastProfile = profile;
  duration = 20 * uint32_t(ceilf(T * 50));
  startMs = millis();
  lastTick = startMs - 20;
  moving = true;
  return true;
}
void motionTick() {
  if (!moving) return;
  uint32_t now = millis();
  if (now - lastTick < 20) return;
  lastTick = now;
  float T = duration * .001f, u = fminf(1.f, float(now - startMs) / duration), s, ds, dds;
  if (profile) {
    s = u * u * u * (10 - 15 * u + 6 * u * u);
    ds = 30 * u * u * (1 - u) * (1 - u);
    dds = 60 * u * (1 - u) * (1 - 2 * u);
  } else {
    s = u * u * (3 - 2 * u);
    ds = 6 * u * (1 - u);
    dds = 6 - 12 * u;
  }
  for (int i = 0; i < N; i++) {
    float d = target[i] - origin[i];
    pos[i] = origin[i] + d * s;
    vel[i] = d * ds / T;
    acc[i] = d * dds / (T * T);
    if (!sendAngle(i, lroundf(pos[i]))) return;
  }
  if (u >= 1) {
    moving = false;
    for (int i = 0; i < N; i++) vel[i] = acc[i] = 0;
    nextStep = millis() + 100;
    if (mode == 0) state = "Pronto";
  }
}
void sequenceTick() {
  if (moving || !mode || int32_t(millis() - nextStep) < 0) return;
  int p[6] = { 90, 90, 90, 90, 90, 90 };
  if (mode == 3) {
    if (stage == 0) {
      for (int i = 0; i < N; i++)
        if (!sendAngle(i, 90)) return;
      ready = true;
      stage++;
      nextStep = millis() + 1000;
      return;
    }
    if (stage == 1)
      for (int &x : p) x = 100;
    if (stage > 2) {
      mode = 0;
      state = "Pronto";
      return;
    }
  } else {
    if (stage > 8) {
      mode = 0;
      state = "Pronto";
      return;
    }
    int k = mode == 1 ? stage : 8 - stage;
    memcpy(p, points[k], sizeof(p));
  }
  stage++;
  if (!beginMove(p)) {
    stopMotion();
    state = "Limite angular";
  }
}
bool command(String c, bool autoRec = false, uint32_t recMs = 25000) {
  c.trim();
  c.toLowerCase();
  if (c == "parar" || c == "stop") {
    stopMotion();
    return true;
  }
  if (moving || mode || fault || (recording && timed)) return false;
  if (c == "teste" || c == "3") {
    mode = 3;
    stage = ready ? 1 : 0;
  } else if (!ready) return false;
  else if (c == "direto" || c == "1" || c == "inverso" || c == "2") {
    mode = (c == "direto" || c == "1") ? 1 : 2;
    stage = 0;
    if (autoRec) {
      if (recording) {
        mode = 0;
        return false;
      }
      startRecord(true, recMs, mode == 1 ? "direto" : "inverso");
    }
  } else if (c == "home" || c == "0") {
    state = "Home";
    return beginMove(points[0]);
  } else {
    int p[N];
    bool used[N] = {};
    for (int i = 0; i < N; i++) p[i] = lroundf(pos[i]);
    int k = 0;
    while (k < c.length()) {
      int end = c.indexOf(';', k);
      if (end < 0) end = c.length();
      String part = c.substring(k, end);
      part.trim();
      int n, x;
      char extra;
      if (sscanf(part.c_str(), "s%d %d %c", &n, &x, &extra) != 2 || n < 1 || n > 6 || used[n - 1] || !valid(n - 1, x, offset[n - 1])) return false;
      used[n - 1] = true;
      p[n - 1] = x;
      k = end + 1;
    }
    if (!c.length()) return false;
    state = "Manual";
    return beginMove(p);
  }
  nextStep = millis();
  state = c;
  return true;
}
template<class T> String arr(T *p) {
  String s = "[";
  for (int i = 0; i < N; i++) {
    if (i) s += ",";
    s += String(p[i]);
  }
  return s + "]";
}
void data() {
  String s = "{\"profile\":" + String(profile) + ",\"lastProfile\":" + String(lastProfile) + ",\"origin\":" + arr(origin) + ",\"target\":" + arr(target) + ",\"duration\":" + String(duration * .001f, 3) + ",\"state\":\"" + state + "\",\"busy\":" + String(moving || mode ? 1 : 0) + ",\"pos\":" + arr(pos) + ",\"v\":" + arr(vmax) + ",\"a\":" + arr(amax) + ",\"o\":" + arr(offset) + ",\"p\":[";
  for (int i = 1; i <= 7; i++) {
    if (i > 1) s += ",";
    s += arr(points[i]);
  }
  s += "],\"sensors\":[";
  for (int j = 0; j < 2; j++) {
    if (j) s += ",";
    Sensor &z = sensors[j];
    int i = axesADC[j];
    bool stable = !(moving && fabsf(target[i] - origin[i]) > .01f) && millis() - z.quiet >= 350;
    s += "{\"m\":" + jsonFloat(z.initialized ? z.angle : NAN) + ",\"raw\":" + String(z.raw, 3) + ",\"mv\":" + jsonFloat(z.v) + ",\"ma\":" + jsonFloat(z.a) + ",\"rv\":" + String(vel[i], 3) + ",\"ra\":" + String(acc[i], 3) + ",\"voltage\":" + String(v0[j] + z.angle * (v180[j] - v0[j]) / 180, 3) + ",\"rawVoltage\":" + String(z.rawV, 3) + ",\"interval\":" + String(z.interval) + ",\"age\":" + String(millis() - z.last) + ",\"cmd\":" + String(sent[i]) + ",\"ref\":" + String(pos[i] + offset[i], 3) + "}";
  }
  s += "],\"t\":" + String(millis()) + ",\"recording\":" + String(recording ? 1 : 0) + ",\"completed\":" + String(completed ? 1 : 0) + ",\"runId\":" + String(runId) + ",\"elapsed\":" + String(recording ? millis() - recordStart : (completed ? recordLength : 0)) + ",\"count\":" + String(count) + "}";
  web.send(200, "application/json", s);
}
bool num(String k, float &v) {
  if (!web.hasArg(k)) return false;
  String s = web.arg(k);
  char *e;
  v = strtof(s.c_str(), &e);
  return e != s.c_str() && !*e && isfinite(v);
}
void config() {
  if (moving || mode) {
    web.send(409, "text/plain", "Ocupado");
    return;
  }
  float v[N], a[N], o[N], q;
  int p[9][N];
  memcpy(p, points, sizeof(p));
  bool ok = num("q", q) && (q == 0 || q == 1);
  for (int i = 0; i < N && ok; i++) {
    ok = num("v" + String(i), v[i]) && num("a" + String(i), a[i]) && num("o" + String(i), o[i]) && v[i] >= 5 && v[i] <= 100 && a[i] >= 5 && a[i] <= 250 && fabsf(o[i]) <= 10 && o[i] == roundf(o[i]) && valid(i, 90, o[i]) && valid(i, 100, o[i]);
    if (ok && sent[i] >= 0) ok = valid(i, sent[i] - int(o[i]), o[i]);
    for (int j = 1; j <= 7 && ok; j++) {
      float x;
      ok = num("p" + String(j) + "_" + String(i), x) && x >= lo[i] && x <= hi[i] && x == roundf(x) && valid(i, int(x), int(o[i]));
      if (ok) p[j][i] = int(x);
    }
  }
  if (!ok) {
    web.send(400, "text/plain", "Parametros ou limites invalidos");
    return;
  }
  for (int i = 0; i < N; i++) {
    vmax[i] = v[i];
    amax[i] = a[i];
    offset[i] = o[i];
    if (sent[i] >= 0) pos[i] = sent[i] - offset[i];
  }
  profile = int(q);
  memcpy(points, p, sizeof(p));
  web.send(200, "text/plain", "Aplicado em RAM");
}
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="pt-BR"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Robotic Arm Control TCC</title><style>*{box-sizing:border-box}body{background:#0b1220;color:#e2e8f0;font:15px Arial;margin:16px}main{max-width:1100px;margin:auto}section{background:#162033;border:1px solid #334155;border-radius:12px;padding:16px;margin:12px 0}h1{color:#38bdf8}button,input,select{background:#0f172a;color:white;border:1px solid #475569;border-radius:6px;padding:9px;margin:4px}button{background:#0369a1}button.stop{background:#b91c1c}input{width:75px}#manual{width:230px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:10px}canvas{width:100%;background:#0f172a;border-radius:8px}td{text-align:center}.scroll{overflow:auto}small{color:#94a3b8}#axes{display:grid;grid-template-columns:repeat(6,minmax(65px,1fr));gap:8px;overflow:auto}.axis{background:#0f172a;border:1px solid #334155;border-radius:8px;padding:10px}.axis strong,.axis small{display:block}.axis strong{font-size:24px;color:#38bdf8}#settings>div{background:#0f172a;padding:15px;border:1px solid #334155;border-radius:10px}main{max-width:1600px}h1{margin:0 0 6px}h2{font-size:18px;margin:8px 0}canvas{display:block;height:clamp(135px,18vw,220px);margin-top:5px}#buttons{display:flex;flex-wrap:wrap;gap:4px}#buttons button{flex:1;min-height:44px}button{min-height:44px}.grid>div{min-width:0}#axes{overflow:visible}#axes .axis{min-width:0} @media (orientation:landscape) and (min-width:720px){body{margin:10px}section{padding:12px;margin:8px 0}.grid{grid-template-columns:repeat(3,minmax(0,1fr))}#settings{grid-template-columns:repeat(3,minmax(0,1fr))}canvas{height:clamp(145px,19vh,220px)}} @media(max-width:600px){#axes{grid-template-columns:repeat(3,minmax(0,1fr))}.grid{grid-template-columns:1fr}}#kinLayout{display:grid;grid-template-columns:1fr 1fr;gap:12px}#kinView{height:300px;width:100%;background:#0f172a;border-radius:8px}#kinM td{padding:9px;background:#0f172a;border-radius:4px}#kinM td:last-child{color:#38bdf8;background:#123047}#kinM tr:last-child td{color:#94a3b8}#kinM th{font-size:12px;color:#94a3b8}#matrix td,#matrix th{padding:7px}#matrix tr:nth-child(even){background:#0f172a}.modelCard{background:#0f172a;padding:12px;border-radius:8px} @media(max-width:700px){#kinLayout{grid-template-columns:1fr}}</style><main><h1>ROBOTIC ARM CONTROL</h1><p>ESP32-S3 | LU9685 | 6 DOF | TCC</p><section><h2>Controle operacional</h2><p id="state">Conectando</p><div id="axes"></div><div id="buttons"></div><input id="manual" value="s5 110; s4 160"><button onclick="cmd(document.getElementById('manual').value)">Manual</button><p id="msg"></p></section><section><h2>Telemetria S1 — GPIO 4</h2><p id="read0"></p><div class="grid"><div>Posição angular θ(t) (°)<canvas id="g00" width="480" height="180"></canvas></div><div>Velocidade angular θ̇(t) (°/s)<canvas id="g01" width="480" height="180"></canvas></div><div>Aceleração angular θ̈(t) (°/s²)<canvas id="g02" width="480" height="180"></canvas></div></div><small>Azul: referência; verde: medição tratada. Posição filtrada contínua; derivadas por ajuste quadrático de até 400 ms (atraso de metade da janela efetiva). CSV inclui média bruta e sinal tratado.</small><h2>Telemetria S5 — GPIO 6</h2><p id="read1"></p><div class="grid"><div>Posição angular θ(t) (°)<canvas id="g10" width="480" height="180"></canvas></div><div>Velocidade angular θ̇(t) (°/s)<canvas id="g11" width="480" height="180"></canvas></div><div>Aceleração angular θ̈(t) (°/s²)<canvas id="g12" width="480" height="180"></canvas></div></div><small>Azul: referência; verde: medição tratada. Posição filtrada contínua; derivadas por ajuste quadrático de até 400 ms (atraso de metade da janela efetiva). CSV inclui média bruta e sinal tratado.</small><p><small>Janela móvel de <span id="windowSec">25</span> s; eixo horizontal relativo ao instante atual. Escalas iniciais fixas, ampliadas conforme os dados visíveis e reavaliadas a cada segundo.</small> <label>Escala temporal (5 divisões) <select id="timeStep" onchange="changeTimeScale()"><option value="0.5">0,5 s/div — janela 2,5 s</option><option value="1">1 s/div — janela 5 s</option><option value="2">2 s/div — janela 10 s</option><option value="5" selected>5 s/div — janela 25 s</option><option value="10">10 s/div — janela 50 s</option></select></label> <button onclick="document.querySelectorAll('canvas').forEach(c=>delete c.scaleBounds)">Reajustar escalas</button></p><p><label><input type="checkbox" id="autoRec" style="width:auto"> Registro automático a cada DIRETO / INVERSO</label> <label>Duração (s) <input id="recSec" type="number" min="1" max="35" value="25"></label></p><p id="recStatus"></p><p><button onclick="post('/record',{on:1})">Iniciar registro</button><button onclick="post('/record',{on:0})">Encerrar registro</button><a href="/csv" style="color:#38bdf8">Exportar CSV (robô parado)</a></p></section><section><h2>Parâmetros individuais</h2><p>Perfil de trajetória <select id="profile"><option value="0">Cúbico — grau 3</option><option value="1">Quíntico — grau 5</option></select></p><h2>Modelo matricial — último trecho</h2><div class="modelCard"><p id="modelInfo"></p><p id="modelEq"></p><small>Δθ: deslocamento | aₖ: coeficientes do polinômio | picos: valores teóricos do trecho.</small></div><div class="scroll"><table id="matrix"></table></div><small>Coeficientes em tempo real (graus e segundos). S1 é a garra; cinemática nominal apresentada na seção abaixo.</small><div id="settings" class="grid"></div><h2>Editor de trajetória</h2><div class="scroll"><table id="points"></table></div><button onclick="save()">Aplicar configurações</button><small>Alterações em RAM; HOME fixo em 90°.</small></section><section><h2>Cinemática direta — transformação homogênea ⁰T₅</h2><small>Modelo nominal por operadores elementares; origem no eixo da base, referência angular HOME = 90°. Posição do referencial da garra, não da ponta dos dedos. Não é medição cartesiana.</small><p id="kinQ"></p><div class="grid"><div>X (mm)<h2 id="kinX">--</h2></div><div>Y (mm)<h2 id="kinY">--</h2></div><div>Z (mm)<h2 id="kinZ">--</h2></div></div><div id="kinLayout"><div><h2>Vista espacial nominal</h2><svg id="kinView" viewBox="0 0 420 330" role="img" aria-label="Modelo espacial do braço"></svg><small>Azul: articulações; verde: referencial da garra. Projeção oblíqua, sem verificação de colisões.</small></div><div><h2>Matriz ⁰T₅</h2><div class="scroll"><table id="kinM" style="width:100%;font-family:monospace"></table></div><p><small>Colunas 1–3: orientação R (adimensional). Coluna azul: posição p (mm). Última linha: coordenadas homogêneas.</small></p><div id="kinAngles" class="modelCard"></div></div></div><p><small>Rotações locais Z,Y,Y,Y,Z; comprimentos 30,100,125,65,40 mm. Offset de comando não altera a referência geométrica nominal. Validar sentidos físicos e alinhamento dos eixos antes de usar para posicionamento.</small></p></section></main><script>const $=x=>document.getElementById(x);let histories=[[],[]],loaded=false;async function post(url,d){try{let r=await fetch(url,{method:'POST',body:new URLSearchParams(d)});$('msg').textContent=await r.text()}catch(e){$('msg').textContent=e.message}}let downloaded=0,pending=false,lastRun=0,expectedRun=0;function cmd(c){let auto=$('autoRec').checked&&['direto','inverso'].includes(c);let sec=Number($('recSec').value);if(auto&&(!Number.isFinite(sec)||sec<1||sec>35)){ $('msg').textContent='Duração: 1 a 35 s';return;}if(auto&&pending){$('msg').textContent='Aguarde a exportação anterior';return;}if(auto){pending=true;expectedRun=lastRun+1;fetch('/cmd',{method:'POST',body:new URLSearchParams({c,auto:1,sec})}).then(async r=>{$('msg').textContent=await r.text();if(!r.ok)pending=false}).catch(e=>{pending=false;$('msg').textContent=e.message});}else post('/cmd',{c})}for(let c of ['direto','inverso','home','teste','parar']){let b=document.createElement('button');b.textContent=c.toUpperCase();b.onclick=()=>cmd(c);if(c==='parar')b.className='stop';$('buttons').append(b)}function init(d){$("profile").value=d.profile;for(let i=0;i<6;i++)$('settings').innerHTML+=`<div>S${i+1}<br>|θ̇| limite <input id="v${i}" type="number" value="${d.v[i]}"> °/s<br>|θ̈| limite <input id="a${i}" type="number" value="${d.a[i]}"> °/s²<br>Offset <input id="o${i}" type="number" value="${d.o[i]}"> °</div>`;$('points').innerHTML='<tr><th>Ponto</th>'+Array.from({length:6},(_,i)=>`<th>S${i+1}</th>`).join('')+'</tr>';d.p.forEach((p,j)=>$('points').innerHTML+=`<tr><td>P${j+1}</td>${p.map((x,i)=>`<td><input type="number" id="p${j+1}_${i}" value="${x}"></td>`).join('')}</tr>`);loaded=true}function save(){let d={q:$("profile").value};for(let e of document.querySelectorAll('#settings input,#points input'))d[e.id]=e.value;post('/config',d)}function changeTimeScale(){ $('windowSec').textContent=Number($('timeStep').value)*5; histories.forEach((history,j)=>{if(!history.length)return;plot('g'+j+'0','ref','m',history);plot('g'+j+'1','rv','mv',history);plot('g'+j+'2','ra','ma',history)})}function plot(id,a,b,history){let c=$(id),x=c.getContext('2d'),ratio=Math.min(2,window.devicePixelRatio||1),w=c.clientWidth,h=c.clientHeight;if(w<80||h<60)return;let pw=Math.round(w*ratio),ph=Math.round(h*ratio);if(c.width!==pw||c.height!==ph){c.width=pw;c.height=ph}x.setTransform(ratio,0,0,ratio,0,0);let kind=Number(id.slice(-1)),base=kind===0?[0,180]:kind===1?[-60,60]:[-150,150],step=kind===0?30:kind===1?20:50;let timeStep=Number($('timeStep').value),windowMs=timeStep*5000;let end=history.at(-1).t,start=end-windowMs,rows=history.filter(d=>d.t>=start);let vals=rows.flatMap(d=>[d[a],d[b]]).filter(Number.isFinite);let min=vals.length?Math.min(base[0],Math.floor(Math.min(...vals)/step)*step):base[0],max=vals.length?Math.max(base[1],Math.ceil(Math.max(...vals)/step)*step):base[1];let old=c.scaleBounds;if(old&&end-(c.scaleTime||0)<1000){min=Math.min(min,old[0]);max=Math.max(max,old[1])}else{c.scaleTime=end}c.scaleBounds=[min,max];let L=44,R=w-24,U=12,B=h-25;let X=t=>L+(R-L)*(t-start)/windowMs,Y=v=>B-(B-U)*(v-min)/(max-min);x.clearRect(0,0,w,h);x.font='11px Arial';x.fillStyle='#94a3b8';x.textAlign='right';let tick=step;while((max-min)/tick>8)tick*=2;for(let v=Math.ceil(min/tick)*tick;v<=max;v+=tick){let y=Y(v);x.strokeStyle=v===0?'#64748b':'#334155';x.beginPath();x.moveTo(L,y);x.lineTo(R,y);x.stroke();x.fillText(String(v),L-5,y+4)}x.textAlign='center';for(let i=0;i<=5;i++){let xx=L+(R-L)*i/5;x.strokeStyle='#334155';x.beginPath();x.moveTo(xx,U);x.lineTo(xx,B);x.stroke();x.fillText(String((i-5)*timeStep).replace('.',',')+'s',xx,h-7)}x.save();x.beginPath();x.rect(L,U,R-L,B-U);x.clip();for(let [key,col] of [[a,'#38bdf8'],[b,'#22c55e']]){x.strokeStyle=col;x.lineWidth=1.7;x.lineJoin='round';x.lineCap='round';x.beginPath();let prev=null;for(let d of rows){if(!Number.isFinite(d[key])){prev=null;continue}let xx=X(d.t),yy=Y(d[key]);if(prev===null||d.t-prev>1000)x.moveTo(xx,yy);else x.lineTo(xx,yy);prev=d.t}x.stroke()}x.restore()}function model(d){let T=d.duration;if(!(T>0)){ $('modelInfo').textContent='Aguardando primeiro movimento';return;}let k=d.lastProfile?1.875:1.5, h=d.lastProfile?10/Math.sqrt(3):6; $('modelInfo').textContent=`T = ${T.toFixed(3)} s | ${d.lastProfile?'Quíntico':'Cúbico'} | coeficientes a0…a5`;$("modelEq").textContent=d.lastProfile?"θ(t) = a₀ + a₁t + a₂t² + a₃t³ + a₄t⁴ + a₅t⁵":"θ(t) = a₀ + a₁t + a₂t² + a₃t³";let rows=d.origin.map((o,i)=>{let z=d.target[i]-o, c=d.lastProfile?[o+d.o[i],0,0,10*z/T**3,-15*z/T**4,6*z/T**5]:[o+d.o[i],0,3*z/T**2,-2*z/T**3,0,0];return [i+1,z,...c,k*Math.abs(z)/T,h*Math.abs(z)/T**2]});$('matrix').innerHTML='<tr>'+['Servo','Δθ (°)','a0','a1','a2','a3','a4','a5','|θ̇|max','|θ̈|max'].map(x=>'<th>'+x+'</th>').join('')+'</tr>'+rows.map(r=>'<tr>'+r.map((x,i)=>'<td>'+(i===0?'S'+x:x.toFixed(3))+'</td>').join('')+'</tr>').join('')}
function kin(d){const rad=Math.PI/180,p=d.pos,q=[90-p[5],90-p[4],p[3]-90,90-p[2],90-p[1]];const mul=(a,b)=>a.map(row=>b[0].map((_,j)=>row.reduce((sum,v,k)=>sum+v*b[k][j],0)));const rz=a=>{let c=Math.cos(a*rad),s=Math.sin(a*rad);return [[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]]};const ry=a=>{let c=Math.cos(a*rad),s=Math.sin(a*rad);return [[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]]};const tz=l=>[[1,0,0,0],[0,1,0,0],[0,0,1,l],[0,0,0,1]];let M=tz(0),chain=[M];[rz(q[0]),ry(q[1]),ry(q[2]),ry(q[3]),rz(q[4])].forEach((r,i)=>{M=mul(mul(M,r),tz([30,100,125,65,40][i]));chain.push(M)});return {q,M,chain};}function drawKin(chain){const project=p=>[210+.36*(p[0]-.65*p[1]),180-.36*p[2]+.12*(p[0]+p[1])],pt=m=>[m[0][3],m[1][3],m[2][3]],line=(a,b,c,w)=>`<line x1="${project(a)[0]}" y1="${project(a)[1]}" x2="${project(b)[0]}" y2="${project(b)[1]}" stroke="${c}" stroke-width="${w}" stroke-linecap="round"/>`,label=(p,t,c)=>`<text x="${project(p)[0]+7}" y="${project(p)[1]-5}" fill="${c}" font-size="11">${t}</text>`;let h='';for(let i=-150;i<=150;i+=50){h+=line([i,-150,0],[i,150,0],'#334155',1)+line([-150,i,0],[150,i,0],'#334155',1)}for(let [p,t,c] of [[[150,0,0],'X','#ef4444'],[[0,150,0],'Y','#22c55e'],[[0,0,400],'Z','#38bdf8']])h+=line([0,0,0],p,c,1.5)+label(p,t,c);h+=line([-65,-65,0],[65,65,0],'#64748b',9)+line([-65,65,0],[65,-65,0],'#64748b',9);chain.slice(1).forEach((m,i)=>{let p=pt(m),a=project(p);h+=line(pt(chain[i]),p,'#94a3b8',9)+`<circle cx="${a[0]}" cy="${a[1]}" r="5" fill="${i===4?'#22c55e':'#38bdf8'}"/>`+label(p,['S5','S4','S3','S2','Garra'][i],'#e2e8f0')});let m=chain[5],p=pt(m);for(let i=0;i<3;i++){let e=p.map((v,j)=>v+25*m[j][i]);h+=line(p,e,['#ef4444','#22c55e','#38bdf8'][i],2)}$('kinView').innerHTML=h;}function showKin(d){let {q,M,chain}=kin(d);drawKin(chain);$("kinAngles").textContent=q.map((v,i)=>`S${6-i}: q${i+1} = ${v.toFixed(1)}°`).join(" | ");$('kinQ').textContent=q.map((v,i)=>'q'+(i+1)+' = '+v.toFixed(2)+'°').join(' | ');['X','Y','Z'].forEach((a,i)=>$('kin'+a).textContent=M[i][3].toFixed(2));$('kinM').innerHTML='<tr><th>R₁</th><th>R₂</th><th>R₃</th><th>p (mm)</th></tr>'+M.map(row=>'<tr>'+row.map(v=>'<td>'+ (Math.abs(v)<0.00005?0:v).toFixed(4)+'</td>').join('')+'</tr>').join('');}async function poll(){try{let d=await(await fetch('/data',{cache:'no-store'})).json();if(!loaded)init(d);model(d);showKin(d);$('state').textContent=d.state;lastRun=d.runId;$('recStatus').textContent=d.recording?'Registrando: '+(d.elapsed/1000).toFixed(1)+' s | '+d.count+' amostras duplas':d.completed?'Registro concluído | '+d.count+' amostras duplas':'Registro inativo';if(pending&&d.completed&&!d.busy&&!d.recording&&d.runId===expectedRun&&d.runId!==downloaded){downloaded=d.runId;pending=false;let link=document.createElement('a');link.href='/csv';link.download='';document.body.append(link);link.click();link.remove();}$('axes').innerHTML=d.pos.map((p,i)=>`<div class=axis><small>S${i+1}${(i===4||i===0)?' · ADC':''}</small><strong>${p.toFixed(1)}°</strong><small>Comandado</small></div>`).join('');d.sensors.forEach((z,j)=>{let history=histories[j];$('read'+j).textContent=`Tensão filtrada ${z.voltage.toFixed(3)} V | Bruta ${z.rawVoltage.toFixed(3)} V | Medido ${Number.isFinite(z.m)?z.m.toFixed(2):"--"}° | Enviado ${z.cmd}° | Erro ${z.cmd<0||!Number.isFinite(z.m)?'--':(z.cmd-z.m).toFixed(2)+'°'} | ADC: ${z.interval} ms/lote | idade: ${z.age} ms`;history.push({...z,t:d.t,m:z.age>150?null:z.m,mv:z.age>150?null:z.mv,ma:z.age>150?null:z.ma});while(history.length>1&&history[0].t<d.t-50000)history.shift();if(history.length>1000)history.shift();plot('g'+j+'0','ref','m',history);plot('g'+j+'1','rv','mv',history);plot('g'+j+'2','ra','ma',history)})}catch(e){$('state').textContent='Sem conexão'}setTimeout(poll,100)}poll()</script></html>)HTML";
void setup() {
  Serial.begin(115200);
// LED RGB integrado: branco fixo
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, 150, 150, 150);
#else
  rgbLedWrite(48, 150, 150, 150);
#endif
  Wire.begin(8, 9);
  Wire.setClock(10000);
  Wire.setTimeOut(100);
  analogReadResolution(12);
  for (int pin : adcPins) analogSetPinAttenuation(pin, ADC_11db);
  WiFi.mode(WIFI_AP);
  WiFi.softAP("ROBO_ESP32", "robotica123");
  web.on("/", [] {
    web.send_P(200, "text/html; charset=utf-8", PAGE);
  });
  web.on("/data", data);
  web.on("/cmd", HTTP_POST, [] {
    float sec = web.arg("sec").toFloat();
    bool ar = web.arg("auto") == "1";
    bool ok = (!ar || (sec >= 1 && sec <= 35)) && command(web.arg("c"), ar, ar ? uint32_t(sec * 1000) : 25000);
    web.send(ok ? 200 : 409, "text/plain", ok ? "Comando aceito" : "Bloqueado ou invalido");
  });
  web.on("/config", HTTP_POST, config);
  web.on("/record", HTTP_POST, [] {
    if (web.arg("on") == "1") {
      if (recording) {
        web.send(409, "text/plain", "Registro ativo");
        return;
      }
      startRecord(false, 0, "manual");
    } else {
      recording = false;
      completed = false;
    }
    web.send(200, "text/plain", recording ? "Registrando" : "Registro encerrado");
  });
  web.on("/csv", [] {
    if (moving || mode || recording) {
      web.send(409, "text/plain", "Pare o robo e encerre o registro");
      return;
    }
    web.setContentLength(CONTENT_LENGTH_UNKNOWN);
    web.sendHeader("Content-Disposition", "attachment; filename=S1_S5_" + runName + "_" + String(runId) + ".csv");
    web.send(200, "text/csv", "");
    web.sendContent("ms,servo,ref_deg,cmd_deg,raw_deg,filtered_deg,filtered_vel,filtered_acc,ref_vel,ref_acc,raw_voltage_mean,trimmed_voltage,display_deg\n");
    for (int i = 0; i < count; i++) {
      Sample &r = logbuf[(head - count + i + CAP) % CAP];
      for (int j = 0; j < 2; j++) {
        AxisSample &s = r.axis[j];
        char b[250];
        snprintf(b, sizeof(b), "%lu,S%d,%.3f,%.0f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.3f\n", (unsigned long)r.t, axesADC[j] + 1, s.ref, s.cmd, s.raw, s.angle, s.v, s.a, s.rv, s.ra, s.voltage, s.trimmed, s.display);
        web.sendContent(b);
      }
    }
    web.sendContent("");
  });
  web.begin();
  Serial.println(WiFi.softAPIP());
  Serial.println("Posicione em 90 graus e envie teste para ativar.");
}
void loop() {
  motionTick();
  sequenceTick();
  sampleADC();
  recordTick();
  web.handleClient();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) {
        Serial.println(command(line) ? "OK" : "Bloqueado");
        line = "";
      }
    } else if (line.length() < 150) line += c;
  }
  yield();
}
