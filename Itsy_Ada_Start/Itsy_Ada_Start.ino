const unsigned int gLed = 8;
const unsigned int rLed = 13; 

void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  pinMode(rLed, OUTPUT); 
  pinMode(gLed, OUTPUT); 

}

void loop() {
  // put your main code here, to run repeatedly:
  Serial.println("hello world");
  digitalWrite(rLed, HIGH);
  digitalWrite(gLed, HIGH);
  delay(100);
  digitalWrite(rLed, LOW); 
  digitalWrite(gLed, LOW);
  delay(100);
}
