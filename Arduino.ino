#include <Stepper.h>
#include <dht11.h>

// ==================================================
// 실시간(1초) 온습도/사운드/압력 출력 + 5분 자세 판별 통합 코드
// ==================================================

// 멀티플렉서 핀 (압력센서)
const int S0 = 2;
const int S1 = 3;
const int S2 = 4;
const int S3 = 5;
const int SIG = A0;
const int SENSOR_COUNT = 8;

// 온습도 센서 (dht11.h)
const int DHTPIN = 6;
dht11 DHT11;

// 사운드 센서
const int SOUND_PIN = A1;

// 스텝모터 설정
const int stepsPerRevolution = 2048;
Stepper myStepper(stepsPerRevolution, 8, 10, 9, 11);

// 시간 설정
const unsigned long REALTIME_INTERVAL = 1000UL; // 1초마다 실시간 센서 전송
const unsigned long ONE_MINUTE = 60000UL;       // 1분 단위 카운트
const int MINUTES_PER_RESULT = 5;               // 5분마다 자세 판별

const float RELATIVE_DIFFERENCE = 0.20;

// 5분 자세 누적 변수
unsigned long fiveMinuteSum[SENSOR_COUNT] = {0};
unsigned long fiveMinuteCount = 0;

unsigned long lastRealtimeTime = 0;
unsigned long minuteStartTime = 0;
int completedMinutes = 0;

// ==================================================
// 초기 설정
// ==================================================
void setup() {
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);

  Serial.begin(9600);
  Serial.setTimeout(50); // 웹 버튼 클릭 시 지연 없이 즉시 반응

  Serial.println("======================================");
  Serial.println("스텝모터 초기 동작을 실행합니다...");
  myStepper.setSpeed(10);
  myStepper.step(stepsPerRevolution * 1.2);
  delay(500);
  myStepper.step(-stepsPerRevolution * 1.35);
  Serial.println("스텝모터 초기 동작 완료.");
  Serial.println("======================================");

  unsigned long now = millis();
  minuteStartTime = now;
  lastRealtimeTime = now;
}

// 멀티플렉서 채널 선택
void selectChannel(int channel) {
  digitalWrite(S0, (channel >> 0) & 1);
  digitalWrite(S1, (channel >> 1) & 1);
  digitalWrite(S2, (channel >> 2) & 1);
  digitalWrite(S3, (channel >> 3) & 1);
  delayMicroseconds(100);
}

// ==================================================
// 1초마다 실시간 센서 측정 및 웹 전송 (온습도 / 소리 / 압력)
// ==================================================
void sendRealtimeSensors() {
  // 1. 압력센서 8개 측정 및 5분 자세용 누적
  Serial.print("RT_PRESSURE:");
  for (int ch = 0; ch < SENSOR_COUNT; ch++) {
    selectChannel(ch);
    analogRead(SIG);
    int val = analogRead(SIG);
    fiveMinuteSum[ch] += val;

    Serial.print(val);
    if (ch < SENSOR_COUNT - 1) Serial.print(",");
  }
  Serial.println();
  fiveMinuteCount++;

  // 2. 사운드 센서 측정 (5회 빠르게 샘플링해 순간 피크 포착)
  int soundMax = 0;
  for (int i = 0; i < 5; i++) {
    analogRead(SOUND_PIN);
    int s = analogRead(SOUND_PIN);
    if (s > soundMax) soundMax = s;
    delay(2);
  }
  Serial.print("RT_SOUND:");
  Serial.println(soundMax);

  // 3. 온습도 센서 측정 (DHT11)
  int chk = DHT11.read(DHTPIN);
  if (chk == DHTLIB_OK) {
    Serial.print("RT_ENV:");
    Serial.print((float)DHT11.temperature, 1);
    Serial.print(",");
    Serial.println((float)DHT11.humidity, 1);
  } else {
    Serial.print("RT_ENV_ERR:");
    Serial.println(chk);
  }
}

// ==================================================
// 5분 자세 추정 로직
// ==================================================
int compareSides(float leftValue, float rightValue) {
  float largerValue = (leftValue > rightValue) ? leftValue : rightValue;
  if (largerValue == 0) return 0;
  float diff = abs(leftValue - rightValue);
  if (diff / largerValue <= RELATIVE_DIFFERENCE) return 0;
  return (leftValue > rightValue) ? -1 : 1;
}

void classifyPosture() {
  if (fiveMinuteCount == 0) return;

  float avg[SENSOR_COUNT];
  for (int i = 0; i < SENSOR_COUNT; i++) {
    avg[i] = (float)fiveMinuteSum[i] / fiveMinuteCount;
  }

  float bodyLeft = (avg[6] + avg[3]) / 2.0;   // 압력7, 압력4
  float bodyRight = (avg[4] + avg[2]) / 2.0;  // 압력5, 압력3
  float legLeft = avg[1];                     // 압력2
  float legRight = avg[0];                    // 압력1

  int bodyDir = compareSides(bodyLeft, bodyRight);
  int legDir = compareSides(legLeft, legRight);

  Serial.print("POSTURE_DETAIL:");
  Serial.print(bodyLeft, 1); Serial.print(",");
  Serial.print(bodyRight, 1); Serial.print(",");
  Serial.print(legLeft, 1); Serial.print(",");
  Serial.println(legRight, 1);

  Serial.print("자세 추정 결과: ");
  if (bodyDir == 0 && legDir == 0) Serial.println("[1번] 전반적으로 중앙에 누운 자세 추정");
  else if (bodyDir == -1 && legDir == 0) Serial.println("[2번] 몸통이 왼쪽으로 치우친 자세 추정");
  else if (bodyDir == 1 && legDir == 0) Serial.println("[3번] 몸통이 오른쪽으로 치우친 자세 추정");
  else if (bodyDir == 0 && legDir != 0) {
    if (legDir == -1) Serial.println("[4번] 몸통은 중앙, 다리는 왼쪽에 치우친 자세 추정");
    else Serial.println("[4번] 몸통은 중앙, 다리는 오른쪽에 치우친 자세 추정");
  }
  else if (bodyDir == -1 && legDir == -1) Serial.println("[5번] 몸통과 다리가 모두 왼쪽에 치우친 자세 추정");
  else if (bodyDir == -1 && legDir == 1) Serial.println("[6번] 몸통은 왼쪽, 다리는 오른쪽에 치우친 자세 추정");
  else if (bodyDir == 1 && legDir == -1) Serial.println("[7번] 몸통은 오른쪽, 다리는 왼쪽에 치우친 자세 추정");
  else if (bodyDir == 1 && legDir == 1) Serial.println("[8번] 몸통과 다리가 모두 오른쪽에 치우친 자세 추정");
}

// ==================================================
// 메인 루프
// ==================================================
void loop() {
  // 웹사이트에서 보낸 명령 수신 ("SLEEP_ON" 수신 시 스텝모터 즉시 작동)
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "SLEEP_ON") {
      Serial.println("잠자기 모드 실행: 스텝모터 작동 중...");
      myStepper.setSpeed(10);
      myStepper.step(stepsPerRevolution * 1.2);
      delay(500);
      myStepper.step(-stepsPerRevolution * 1.35);
      Serial.println("잠자기 모드 스텝모터 동작 완료.");
      // 모터 회전 시간만큼 타이머 보정
      lastRealtimeTime = millis();
    }
  }

  unsigned long now = millis();

  // 1초마다 실시간 온습도 / 사운드 / 압력 전송
  if (now - lastRealtimeTime >= REALTIME_INTERVAL) {
    lastRealtimeTime = now;
    sendRealtimeSensors();
  }

  // 1분 경과 체크 -> 5분 도달 시 자세 판별
  if (now - minuteStartTime >= ONE_MINUTE) {
    minuteStartTime = now;
    completedMinutes++;
    Serial.print("MINUTE_PROGRESS:");
    Serial.println(completedMinutes);

    if (completedMinutes >= MINUTES_PER_RESULT) {
      classifyPosture();
      for (int i = 0; i < SENSOR_COUNT; i++) fiveMinuteSum[i] = 0;
      fiveMinuteCount = 0;
      completedMinutes = 0;
    }
  }
}
