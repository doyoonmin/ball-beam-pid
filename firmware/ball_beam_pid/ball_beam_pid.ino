// =====================================================================
// 볼앤빔 PID 제어  (Arduino Uno + SG90 서보 + HC-SR04 초음파)
// ---------------------------------------------------------------------
// 핀: 서보 D9, Trig D6, Echo D7  (서보 전원은 아두이노 5 V = PC USB 전원)
// 구조: ㄷ 채널 빔 32 cm (공은 두 윗모서리 위에서 구름), 한쪽 끝 피벗
//       모터바 d = 3.5 cm, 피벗 축 ~ 수직바 관절 L = 31 cm
// 모델: r'' = g / (1 + (2/3)(R/r0)^2) * (d/L) * theta
//       R = 2.0 cm, r0 = 1.6 cm  ->  K_b = 0.947 cm/s^2 (서보 1도당)
// 극점 배치 (zeta 0.7, wn 1.5):  Kp = wn^2/K_b = 2.4,  Kd = 2 zeta wn/K_b = 2.2
// 최종 게인: Kp 2.4, Ki 0.1, Kd 2.2, D항 속도 필터 va 0.15
//
// 시리얼 115200 baud, 줄 끝 = Newline
// 출력 CSV: t_ms,setpoint,raw,pos,tilt,p,i,d
//
// 시리얼 명령
//   m p | m pd | m pi | m pid  -> 제어 모드
//   kp 2.4 / ki 0.1 / kd 2.2   -> 게인
//   s 15                       -> 목표 위치 [cm] (I항 초기화)
//   lv 85                      -> LEVEL (빔이 수평이 되는 서보 값)
//   va 0.15                    -> D항 속도 필터 (0.05~1, 작을수록 부드러움)
//   d -1                       -> DIR (빔이 반대로 기울면 부호 변경)
//   t 10                       -> 개루프 시험: 서보를 10도 고정, PID 끔
//   go                         -> 폐루프로 복귀
//   pl                         -> 출력 형식 전환 (CSV <-> 시리얼 플로터)
//   ?                          -> 현재 설정 출력
// =====================================================================

#include <Servo.h>

const int SERVO_PIN = 9, TRIG_PIN = 6, ECHO_PIN = 7;

// ---- 보정값 ----
int   LEVEL    = 85;     // 빔이 수평이 되는 서보 값
int   DIR      = 1;      // +1 또는 -1 ("t 10"에서 공이 센서 반대쪽으로 굴러야 함)
const int TILT_MAX = 50; // LEVEL 기준 서보 최대 각도 (빔 약 ±5도)
const float D_MIN = 2.5, D_MAX = 29.0;  // 유효 측정 범위 [cm]
const float NEAR_POS = 2.5;             // 공이 센서 앞 사각지대에 있을 때 가정 위치
const int   BAD_LIMIT = 3;              // 연속 측정 실패 허용 횟수

// ---- 제어 ----
float Kp = 2.4, Ki = 0.1, Kd = 2.2;
float setpoint = 15.0;   // 빔 중앙에 공이 있을 때의 센서 값
bool useI = true, useD = true;
bool openLoop = false;
float openTilt = 0;
bool plotMode = false;   // true면 아두이노 시리얼 플로터 형식으로 출력

const unsigned long PERIOD_MS = 40;     // 25 Hz 제어 주기
const float DT = PERIOD_MS / 1000.0;
const float I_MAX = 30.0;               // 적분 와인드업 방지: I항 최대 [서보 도]

Servo servo;

// ---- 필터 상태 ----
const int N = 5;
float buf[N]; int bi = 0; bool bfull = false;
float pos = 11.0, posPrev = 11.0, vel = 0, integ = 0;
int badCount = 0;
float lastGood = 11.0;     // 마지막 정상 측정값 (공이 어느 끝에 있는지 판단)
const float A_POS = 0.6;   // 위치 EMA 가중치
float A_VEL = 0.15;        // 속도 EMA 가중치 (작을수록 D항이 부드러움), 명령: va

float readCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 25000);
  if (us == 0) return -1;
  return us * 0.0343f / 2.0f;
}

float median() {
  int n = bfull ? N : bi; float t[N];
  for (int i = 0; i < n; i++) t[i] = buf[i];
  for (int i = 1; i < n; i++) { float k = t[i]; int j = i - 1;
    while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; j--; } t[j + 1] = k; }
  return t[n / 2];
}

void setMode(String m) {
  m.trim();
  if (m == "p")   { useI = false; useD = false; }
  if (m == "pd")  { useI = false; useD = true;  }
  if (m == "pi")  { useI = true;  useD = false; }
  if (m == "pid") { useI = true;  useD = true;  }
  integ = 0;
}

void printSettings() {
  Serial.print("# mode="); Serial.print(useI ? (useD ? "PID" : "PI") : (useD ? "PD" : "P"));
  Serial.print(" Kp="); Serial.print(Kp); Serial.print(" Ki="); Serial.print(Ki);
  Serial.print(" Kd="); Serial.print(Kd); Serial.print(" sp="); Serial.print(setpoint);
  Serial.print(" va="); Serial.print(A_VEL);
  Serial.print(" LEVEL="); Serial.print(LEVEL); Serial.print(" DIR="); Serial.print(DIR);
  Serial.println(openLoop ? " [OPEN LOOP]" : "");
}

void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n'); line.trim();
  if (line.length() == 0) return;
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String arg = sp < 0 ? "" : line.substring(sp + 1);
  float v = arg.toFloat();
  if (cmd == "m")       setMode(arg);
  else if (cmd == "kp") Kp = v;
  else if (cmd == "ki") { Ki = v; integ = 0; }
  else if (cmd == "kd") Kd = v;
  else if (cmd == "s")  { setpoint = v; integ = 0; }
  else if (cmd == "lv") LEVEL = (int)v;
  else if (cmd == "va") A_VEL = constrain(v, 0.05, 1.0);
  else if (cmd == "d")  DIR = (v < 0) ? -1 : 1;
  else if (cmd == "t")  { openLoop = true; openTilt = constrain(v, -TILT_MAX, TILT_MAX); }
  else if (cmd == "go") { openLoop = false; integ = 0; }
  else if (cmd == "pl") { plotMode = !plotMode; if (plotMode) return; }
  if (plotMode) return;          // 플로터 모드에서는 설정 출력 생략
  printSettings();
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  servo.attach(SERVO_PIN);
  servo.write(LEVEL);
  delay(500);
  printSettings();
  Serial.println("t_ms,setpoint,raw,pos,tilt,p,i,d");
}

void loop() {
  handleSerial();
  static unsigned long last = 0;
  if (millis() - last < PERIOD_MS) return;
  last += PERIOD_MS;

  // 1) 측정 + 사각지대 처리 (중앙값 5개 -> EMA)
  float raw = readCm();
  if (raw >= D_MIN && raw <= D_MAX) {
    badCount = 0;
    lastGood = raw;
    buf[bi] = raw; bi = (bi + 1) % N; if (bi == 0) bfull = true;
    pos = A_POS * median() + (1 - A_POS) * pos;
  } else if (raw > D_MAX) {
    // 너무 먼 값 = 공을 놓치고 벽에서 반사된 값 -> 이전 위치 유지
  } else if (lastGood < 8.0 && ++badCount >= BAD_LIMIT) {
    // 공이 센서 근처에서 마지막으로 보였고 연속 측정 실패
    // -> 센서 앞 사각지대에 있다고 보고 NEAR_POS로 처리
    pos = NEAR_POS; posPrev = NEAR_POS; vel = 0;      // D항 튐 방지
    for (int i = 0; i < N; i++) buf[i] = NEAR_POS;
    bfull = true;
  }
  // (1~2회 실패는 이전 위치 유지)

  // 2) 측정값 미분 + 속도 EMA 필터
  float v = (pos - posPrev) / DT; posPrev = pos;
  vel = A_VEL * v + (1 - A_VEL) * vel;

  // 3) PID
  float err = setpoint - pos;
  float pTerm = Kp * err;
  float dTerm = useD ? -Kd * vel : 0;              // 측정값 미분 (목표 변경 시 D항 튐 방지)
  float iTerm = 0;
  float u = pTerm + dTerm;
  if (useI && Ki > 0) {
    float iNext = integ + err * DT;
    if (fabs(u + Ki * iNext) < TILT_MAX)              // 출력 포화 시 적분 정지
      integ = constrain(iNext, -I_MAX / Ki, I_MAX / Ki);
    iTerm = Ki * integ;
    u += iTerm;
  }

  float tilt = openLoop ? openTilt : constrain(u, -TILT_MAX, TILT_MAX);
  servo.write(constrain(LEVEL + DIR * (int)round(tilt), 0, 180));

  // 4) 출력
  if (plotMode) {
    Serial.print("setpoint:"); Serial.print(setpoint, 1);
    Serial.print(" pos:");     Serial.print(pos, 2);
    Serial.print(" tilt/5:");  Serial.print(tilt / 5.0, 2);   // 같은 축에 보이도록 1/5 스케일
    Serial.print(" P/5:");     Serial.print(pTerm / 5.0, 2);
    Serial.print(" I/5:");     Serial.print(iTerm / 5.0, 2);
    Serial.print(" D/5:");     Serial.println(dTerm / 5.0, 2);
    return;
  }
  Serial.print(millis()); Serial.print(',');
  Serial.print(setpoint, 2); Serial.print(',');
  Serial.print(raw, 1); Serial.print(',');
  Serial.print(pos, 2); Serial.print(',');
  Serial.print(tilt, 1); Serial.print(',');
  Serial.print(pTerm, 1); Serial.print(',');
  Serial.print(iTerm, 1); Serial.print(',');
  Serial.println(dTerm, 1);
}
