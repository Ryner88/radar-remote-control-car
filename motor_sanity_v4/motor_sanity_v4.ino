/* motor_sanity_v4.ino - Elegoo Smart Car V4 (TB6612) direct test
   Spins Left then Right for 2s each. Battery must be ON.
   Map A (most common V4 shields):
     STBY=3, PWMA=5, AIN1=4, AIN2=7,  PWMB=6, BIN1=8, BIN2=9
*/
const int STBY = 3;
const int PWMA = 5;  const int AIN1 = 4;  const int AIN2 = 7;   // Left (A)
const int PWMB = 6;  const int BIN1 = 8;  const int BIN2 = 9;   // Right (B)

void spinForward(int in1, int in2, int pwm, int pwmVal, unsigned long ms) {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  analogWrite(pwm, pwmVal);
  delay(ms);
  analogWrite(pwm, 0);
  delay(300);
}

void setup() {
  pinMode(STBY, OUTPUT);
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  Serial.begin(115200);
  digitalWrite(STBY, HIGH);   // enable TB6612
  delay(500);

  Serial.println("SANITY: Map A (STBY=3 AIN1=4 AIN2=7 PWMA=5  BIN1=8 BIN2=9 PWMB=6)");
  Serial.println("Left forward 2s");
  spinForward(AIN1, AIN2, PWMA, 180, 2000);

  Serial.println("Right forward 2s");
  spinForward(BIN1, BIN2, PWMB, 180, 2000);

  Serial.println("Done.");
}

void loop() { }
