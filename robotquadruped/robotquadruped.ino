#include <Servo.h>
#include <Arduino.h>

// ==================== CONFIGURAÇÕES MECÂNICAS ====================
// Comprimentos (mm) — AJUSTE para o seu robô
const float L2 = 70.0f;   // fêmur
const float L3 = 90.0f;   // tíbia

// Postura de referência (posição neutra da ponta do pé em cada perna)
struct Vec3 { float x, y, z; };

// Stance (ajuste para abrir mais a base, altura etc.)
const Vec3 STANCE_FL = { +110.0f, -80.0f, +70.0f };  // Front-Left
const Vec3 STANCE_FR = { +110.0f, -80.0f, -70.0f };  // Front-Right
const Vec3 STANCE_RL = {  +80.0f, -80.0f, +70.0f };  // Rear-Left
const Vec3 STANCE_RR = {  +80.0f, -80.0f, -70.0f };  // Rear-Right

// ==================== PINAGEM DOS 12 SERVOS (UNO: 2–13) ====================
/*
   Ordem de pernas: 0=FL, 1=FR, 2=RL, 3=RR
   Para cada perna: [0]=hip yaw (γ), [1]=hip pitch (α), [2]=knee (β)
   AJUSTE os pinos conforme seu hardware.
*/
const uint8_t SERVO_PINS[4][3] = {
  {2, 3, 4},   // FL: γ, α, β
  {5, 6, 7},   // FR
  {8, 9, 10},  // RL
  {11, 12, 13} // RR
};

// Janela de pulsos – ajuste se necessário aos seus servos (usualmente 500–2500 µs)
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;

// Offsets mecânicos e inversão por servo (graus e sinal)
float SERVO_OFFSET_DEG[4][3] = {
  {  0,  0,  0},  // FL
  {  0,  0,  0},  // FR
  {  0,  0,  0},  // RL
  {  0,  0,  0}   // RR
};
int SERVO_INVERT[4][3] = {
  { +1, +1, +1},  // FL  (coloque -1 se o servo for espelhado)
  { -1, +1, -1},  // FR  (exemplo: yaw e knee espelhados à direita)
  { +1, +1, +1},  // RL
  { -1, +1, -1}   // RR
};

// ==================== OBJETOS SERVO ====================
Servo servo[4][3];

// ==================== PARÂMETROS DE PASSO ====================
// Comprimento do passo (mm), altura de levantamento (mm), período (ms)
float STEP_LENGTH = 50.0f;     // avança/recua no eixo x
float STEP_HEIGHT = 25.0f;     // levanta no eixo y (positivo para cima)
unsigned long GAIT_PERIOD = 2000; // tempo do ciclo completo (1 perna) em ms

// Fase inicial por perna (wave/creep: sequencial FL->FR->RL->RR)
float PHASE_OFFSET[4] = {0.00f, 0.25f, 0.50f, 0.75f};

// ==================== UTILIDADES ====================
static inline float rad2deg(float r) { return r * 180.0f / PI; }
static inline float clampf(float v, float vmin, float vmax) {
  return (v < vmin) ? vmin : (v > vmax ? vmax : v);
}

// Envia ângulo (graus) para o servo, aplicando offset e inversão
void writeServoDeg(int leg, int j, float deg) {
  float d = SERVO_OFFSET_DEG[leg][j] + SERVO_INVERT[leg][j] * deg;
  d = clampf(d, 0.0f, 180.0f);        // limite de segurança – ajuste se necessário
  servo[leg][j].write(d);
}

// ==================== CINEMÁTICA INVERSA ====================
// Entrada: posição desejada do pé (x,y,z) em mm no frame da perna.
// Saída:   ângulos (graus) para γ (yaw), α (hip pitch), β (knee).
// Retorno: true=ok, false=fora da área alcançável (clamp interno).
bool inverseKinematics(float x, float y, float z, float &gammaDeg, float &alphaDeg, float &betaDeg) {
  // 1) Yaw (γ) no plano XZ
  float gamma = atan2(z, x);   // conforme abordagem geométrica (base no XZ)
  // 2) Redução ao plano da perna (R = distância no XZ, D = distância ao quadril)
  float R = sqrtf(x*x + z*z);
  float D = sqrtf(R*R + y*y);

  // Checagem de alcance
  float minReach = fabsf(L2 - L3);
  float maxReach = (L2 + L3);
  float Dc = clampf(D, minReach + 1e-3f, maxReach - 1e-3f); // clamp suave

  // 3) Joelho (β) – solução “perna dobrada” (convencional)
  float cosBeta = (L2*L2 + L3*L3 - Dc*Dc) / (2.0f*L2*L3);
  cosBeta = clampf(cosBeta, -1.0f, 1.0f);
  float beta = PI - acosf(cosBeta);

  // 4) Quadril pitch (α)
  float phi = atan2f(y, R);
  float cosAlphaAux = (L2*L2 + Dc*Dc - L3*L3) / (2.0f*L2*Dc);
  cosAlphaAux = clampf(cosAlphaAux, -1.0f, 1.0f);
  float alpha = phi - acosf(cosAlphaAux);

  gammaDeg = rad2deg(gamma);
  alphaDeg = rad2deg(alpha);
  betaDeg  = rad2deg(beta);

  // Se D foi “clampado”, estamos forçando borda do workspace
  return (D >= minReach && D <= maxReach);
}

// ==================== TRAJETÓRIA DO PÉ ====================
// Trajetória por fase (0..1). Fase < 0.5 = apoio; >=0.5 = balanço.
// Avança em x, levanta em y no balanço. z fica fixo (base).
Vec3 footTrajectory(const Vec3 &stance, float phase) {
  Vec3 p = stance;
  float s = STEP_LENGTH;
  float h = STEP_HEIGHT;

  // Movimento em x: triangulação simples (apoio vai para trás; balanço volta para frente)
  if (phase < 0.5f) {
    float t = phase / 0.5f;                 // 0..1
    p.x = stance.x + ( -s/2.0f + t * (-s/2.0f) ); // de +s/2 para -s/2 (aprox. “roda de esteira”)
  } else {
    float t = (phase - 0.5f) / 0.5f;        // 0..1
    p.x = stance.x + ( s/2.0f - t * ( s/2.0f) );  // de -s/2 para +s/2
    // Elevação em y (meia senoide) no balanço
    p.y = stance.y + h * sinf(PI * t);
  }
  return p;
}

// ==================== SETUP ====================
void setup() {
  // Anexe todos os 12 servos
  for (int leg = 0; leg < 4; ++leg) {
    for (int j = 0; j < 3; ++j) {
      servo[leg][j].attach(SERVO_PINS[leg][j], SERVO_MIN_US, SERVO_MAX_US);
    }
  }

  // Pose inicial: guarda neutra (suave)
  float g,a,b;
  const Vec3 stance[4] = {STANCE_FL, STANCE_FR, STANCE_RL, STANCE_RR};
  for (int leg = 0; leg < 4; ++leg) {
    inverseKinematics(stance[leg].x, stance[leg].y, stance[leg].z, g, a, b);
    writeServoDeg(leg, 0, g);
    writeServoDeg(leg, 1, a);
    writeServoDeg(leg, 2, b);
  }
  delay(800);
}

// ==================== LOOP ====================
void loop() {
  static unsigned long t0 = millis();
  unsigned long now = millis();
  unsigned long dt  = now - t0;

  // Fase base 0..1 (tempo / período)
  float basePhase = (dt % GAIT_PERIOD) / (float)GAIT_PERIOD;

  // Para cada perna, aplica um deslocamento de fase (wave gait)
  const Vec3 stance[4] = {STANCE_FL, STANCE_FR, STANCE_RL, STANCE_RR};

  for (int leg = 0; leg < 4; ++leg) {
    float ph = basePhase + PHASE_OFFSET[leg];
    ph -= floorf(ph);              // wrap 0..1

    // Trajetória alvo do pé
    Vec3 target = footTrajectory(stance[leg], ph);

    // IK → ângulos
    float g, a, b;
    inverseKinematics(target.x, target.y, target.z, g, a, b);

    // Aplica nos servos (com offsets e inversão definidos no topo)
    writeServoDeg(leg, 0, g);
    writeServoDeg(leg, 1, a);
    writeServoDeg(leg, 2, b);
  }

  // Ritmo de atualização – 20ms é amigável para servos
  delay(20);
}