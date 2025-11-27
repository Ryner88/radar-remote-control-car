const uint8_t BUF_SZ = 64;
char buf[BUF_SZ]; uint8_t len = 0;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  Serial.println(F("UNO ready @ 115200"));
}

void tryParse() {
  buf[len] = '\0';
  char *p = buf;
  long t = strtol(p, &p, 10); if (*p++ != ',') return;
  long s = strtol(p, &p, 10); if (*p++ != ',') return;
  long L = strtol(p, &p, 10);
  digitalWrite(LED_BUILTIN, (L != 0) ? HIGH : LOW);
  Serial.print(F("ACK:")); Serial.print(t); Serial.print(',');
  Serial.print(s); Serial.print(','); Serial.println(L);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { tryParse(); len = 0; }
    else if (len < BUF_SZ - 1) buf[len++] = c;
    else len = 0;
  }
}