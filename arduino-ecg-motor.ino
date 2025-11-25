// *BPM = 60000(ms) / 박동 사이 시간 간격(ms)

// [[lib, pin 설정]]

#include <SoftwareSerial.h> 

const int ECG_PIN = A0;   

const int BT_RX = 2;      
const int BT_TX = 3;   

SoftwareSerial bt(BT_RX, BT_TX);

const int MOTOR_PIN = 9; 

// [[심박 계산 상수]]

const int THRESHOLD = 50;           
const unsigned long REFRACT_MS = 300;

const int MIN_BPM = 40;
const int MAX_BPM = 180;

const int BPM_WINDOW = 3;      
int bpmBuf[BPM_WINDOW] = {0};   
int bpmCount = 0;            
int bpmIndex = 0;        
int bpmSmooth = 0;        

// [[baseline, flag]]

int baseline = 0;         
bool wasAbove = false;  
unsigned long lastBeatTime = 0;  

// [[전송 타이밍, 타임아웃]]

unsigned long lastSendTime = 0;
const unsigned long SEND_INTERVAL = 200; 

// timeout
const unsigned long NO_BEAT_TIMEOUT = 2000;

// [[setup()]]

void setup() {
  Serial.begin(9600);   
  bt.begin(9600);

  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);  
  
  int sum = 0;
  for (int i = 0; i < 50; i++) {
    sum += analogRead(ECG_PIN);
    delay(5); 
  }
  baseline = sum / 50;
}

void loop() {
  // 1) read analog value
  int raw = analogRead(ECG_PIN);

  // 2) 간단 high-pass filter
  baseline = (baseline * 15 + raw) / 16;  
  int signal = raw - baseline;    

  unsigned long now = millis();         

  // 3) peak 검출
  bool isAbove = (signal > THRESHOLD);

  if (!wasAbove && isAbove) {
    if (now - lastBeatTime > REFRACT_MS) {      
      if (lastBeatTime > 0) {                  
        unsigned long diff = now - lastBeatTime;
        int bpmInstant = 60000 / diff;    

        // 3-1) filtering
        if (bpmInstant >= MIN_BPM && bpmInstant <= MAX_BPM) {
          // 3-2) BPM_WINDOW개 average (smoothing)
          bpmBuf[bpmIndex] = bpmInstant;
          bpmIndex = (bpmIndex + 1) % BPM_WINDOW; 
          if (bpmCount < BPM_WINDOW) bpmCount++;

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

  wasAbove = isAbove;           

  // 4) 주기(200ms)마다 Bluetooth로 전송
  if (now - lastSendTime > SEND_INTERVAL) {
    lastSendTime = now;

    int sendBpm = bpmSmooth;
    
    if (lastBeatTime > 0 && (now - lastBeatTime > NO_BEAT_TIMEOUT)) {
      sendBpm = 0;
      bpmSmooth = 0;
      bpmCount = 0; 
      bpmIndex = 0;
    }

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
  if (bt.available()) {
    char cmd = bt.read();

    if (cmd == '1') {
      digitalWrite(MOTOR_PIN, HIGH); 
      Serial.println("MOTOR: ON");
    } 
    else if (cmd == '0') {
      digitalWrite(MOTOR_PIN, LOW);
      Serial.println("MOTOR: OFF");
    }
  }

  // 샘플링 속도
  delay(4);
}
