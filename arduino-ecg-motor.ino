// *BPM = 60000(ms) / 박동 사이 시간 간격(ms)


// [[lib, pin 설정]]

#include <SoftwareSerial.h> // 임의 디지털 핀 (D2,3)를 serial port처럼 사용 lib

// AD8232
const int ECG_PIN = A0;   // AD8232 OUTPUT → A0

// Bluetooth (HC-05 / HC-06)
// BT TX → D2, BT RX → D3 
const int BT_RX = 2;      // BT TX
const int BT_TX = 3;      // BT RX

SoftwareSerial bt(BT_RX, BT_TX);
// sw serial 객체 생성 
// bt가 bluetooth임

// Vibration motor
const int MOTOR_PIN = 9;  // 진동 모터 제어 핀 (D9) 



// [[심박 계산 상수]]

const int THRESHOLD = 50;            // 심박 결정 기준
const unsigned long REFRACT_MS = 300; // 300ms 이내 재검출 방지
// 1초 1000ms 
// 인간 심박수 빠를 때 180~200bpm
// 1분 60000ms 
// 200bpm일 때 박동 간격 300ms _ 이것보다 빠를 수는 없음 => so 300ms를 박동 간격 기준으로 set

// BPM 정제
const int MIN_BPM = 40;
const int MAX_BPM = 180;

// 최근 N개의 BPM을 평균 내기 위한 윈도우 -> for smoothing
const int BPM_WINDOW = 3;        // 최근 3번 심박 평균
int bpmBuf[BPM_WINDOW] = {0};    // bpm 저장 배열
int bpmCount = 0;                // 유효 bpm 개수 
int bpmIndex = 0;                // 배열 저장 위치
int bpmSmooth = 0;               // 정제된 BPM _ by average



// [[baseline, flag]]

int baseline = 0;          // DC 오프셋 제거용 베이스라인
bool wasAbove = false;     // 이전 반복에서 threshold 보다 위였는지 판단
unsigned long lastBeatTime = 0;  // 마지막 박동 시간 



// [[전송 타이밍, 타임아웃]]

unsigned long lastSendTime = 0;
const unsigned long SEND_INTERVAL = 200;  // 0.2초마다 한 번 bt로 현재 BPM 전송

// timeout
const unsigned long NO_BEAT_TIMEOUT = 2000; // 2초 동안 심박 없으면 0으로 reset



// [[setup()]]

void setup() {
  Serial.begin(9600);   // USB 통신 with PC _ 9600이 기본 통신 속도
  bt.begin(9600);       // HC-05 기본 통신속도

  // 모터 핀 설정
  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);  // 처음엔 진동 OFF

  // for 초기 베이스라인
  int sum = 0;
  for (int i = 0; i < 50; i++) {
    sum += analogRead(ECG_PIN);
    delay(5); // 5ms 간격으로 50번 => for 250ms sampling
  }
  baseline = sum / 50;
}



// [[loop() _ main]]

void loop() {
  // 1) read analog value
  int raw = analogRead(ECG_PIN);

  // 2) 간단 high-pass filter
  baseline = (baseline * 15 + raw) / 16;   // 새 baseline = 이전 baseline 15/16 + 새 raw 1/16
  int signal = raw - baseline;             // 실제 사용은 baseline을 뺀 값 → High-pass 신호

  unsigned long now = millis();            // 현재까지 아두이노가 켜져 있던 시간

  // 3) peak 검출
  bool isAbove = (signal > THRESHOLD);

  if (!wasAbove && isAbove) {
    // 막 threshold를 넘어간 순간 = rising edge
    if (now - lastBeatTime > REFRACT_MS) {       // 바로 직전 박동 이후 REFRACT_MS(300ms) 이상 지났는지 확인
                                                 // 300ms 이내면 같은 박동의 잔파/노이즈일 가능성이 높으므로 무시
      if (lastBeatTime > 0) {                    // lastBeatTime == 0 이면 아직 첫 박동은 계산할 수 없음
        unsigned long diff = now - lastBeatTime; // ms 단위
        int bpmInstant = 60000 / diff;           // 순간 BPM

        // 3-1) filtering
        if (bpmInstant >= MIN_BPM && bpmInstant <= MAX_BPM) {
          // 3-2) BPM_WINDOW개 average (smoothing)
          bpmBuf[bpmIndex] = bpmInstant;
          bpmIndex = (bpmIndex + 1) % BPM_WINDOW; // circular buffer (0,1,2)
          if (bpmCount < BPM_WINDOW) bpmCount++;  // 처음 bpmCount가 3에 도달할 때까지는 개수만 늘려감

          long sum = 0;
          for (int i = 0; i < bpmCount; i++) {
            sum += bpmBuf[i];
          }
          bpmSmooth = sum / bpmCount;
        }
      }
      lastBeatTime = now;
    }
  }

  wasAbove = isAbove;                           // 현재 상태 _ 다음 루프에서는 이전 상태로 

  // 4) 주기(200ms)마다 Bluetooth로 전송
  if (now - lastSendTime > SEND_INTERVAL) {
    lastSendTime = now;

    int sendBpm = bpmSmooth; // 전송값 _ 평균 BPM

    // 일정 시간 동안 심박이 안 잡히면 0으로 리셋
    if (lastBeatTime > 0 && (now - lastBeatTime > NO_BEAT_TIMEOUT)) {
      sendBpm = 0;
      bpmSmooth = 0;
      bpmCount = 0;  // 윈도우 초기화
      bpmIndex = 0;
    }

    // Bluetooth로 보내는 포맷
    bt.println(sendBpm);

    // 디버깅용 시리얼 출력
    Serial.print("RAW:");
    Serial.print(raw);
    Serial.print("  SIGNAL:");
    Serial.print(signal);
    Serial.print("  BPM_smooth:");
    Serial.println(sendBpm);
  }

  // 5) Bluetooth에서 진동 명령 수신
  // 앱에서 '1' 보내면 진동 ON, '0' 보내면 진동 OFF 
  if (bt.available()) {
    char cmd = bt.read();

    if (cmd == '1') {
      digitalWrite(MOTOR_PIN, HIGH);  // 진동 ON
      Serial.println("MOTOR: ON");
    } 
    else if (cmd == '0') {
      digitalWrite(MOTOR_PIN, LOW);   // 진동 OFF
      Serial.println("MOTOR: OFF");
    }
  }

  // 샘플링 속도
  delay(4);
}
