const int valvePin = 8;
const int ledCome = 9;   // 背景燈 (Come)
const int ledWave = 10;  // 動作燈 (Wave)
const int ledPat = 11;   // PatPat 燈 (LED3)

unsigned long patStartTime = 0; 
bool patActive = false;         

void setup() {
  pinMode(valvePin, OUTPUT);
  pinMode(ledCome, OUTPUT);
  pinMode(ledWave, OUTPUT);
  pinMode(ledPat, OUTPUT);
  Serial.begin(9600);

  // 初始：吸住 (NC 接法給 LOW)
  digitalWrite(valvePin, LOW); 
  analogWrite(ledCome, 40); 
  analogWrite(ledPat, 0); 
}

void loop() {
  // --- 1. 處理序列埠指令 ---
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    
    if (cmd == '1') {          // Wave -> 電磁閥放開
      digitalWrite(valvePin, HIGH); 
      analogWrite(ledWave, 40);
      analogWrite(ledCome, 0);
      // 如果 Wave 時拍拍燈亮著，也順便熄滅
      patActive = false;
      analogWrite(ledPat, 0);
    } 
    else if (cmd == '2') {     // Come -> 電磁閥吸住 (恢復初始狀態)
      digitalWrite(valvePin, LOW); 
      analogWrite(ledWave, 0);
      analogWrite(ledCome, 40);
      patActive = false;
      analogWrite(ledPat, 0);
    }
    else if (cmd == '3') {     // PatPat -> 只亮燈，不准動電磁閥
      analogWrite(ledPat, 40);      // 點亮 LED3 (40 為軟體限流，保護無電阻 LED)
      patStartTime = millis();    
      patActive = true;           
      // 注意：這裡完全沒有 digitalWrite(valvePin, ...) 
    }
  }

  // --- 2. 處理 LED3 的 3 秒自動熄滅 ---
  if (patActive) {
    if (millis() - patStartTime >= 3000) { 
      analogWrite(ledPat, 0);       // 3 秒後只熄滅 LED3
      patActive = false;            
    }
  }
}
