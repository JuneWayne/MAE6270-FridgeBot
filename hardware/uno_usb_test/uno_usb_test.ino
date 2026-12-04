void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
}

void loop() {
  // The LED shows that the sketch runs even when Serial Monitor is closed
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("UNO USB TEST");
  delay(200);
  digitalWrite(LED_BUILTIN, LOW);
  delay(800);
}
