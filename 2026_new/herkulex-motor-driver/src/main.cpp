#include <Arduino.h>
#include <Herkulex.h>

void setup() {
  // put your setup code here, to run once:
  delay(2000);  //a delay to have time for serial monitor opening
  Serial.begin(9600);    // Open serial communications
  Serial.println("Begin");
  Herkulex.begin(115200, 16, 17);
  Herkulex.reboot(12); //reboot first motor
  delay(500); 
  Herkulex.initialize(); //initialize motors
  Herkulex.setLed(12, 0x02);
  delay(200);  
}

void loop() {
  // put your main code here, to run repeatedly:
  Serial.println(Herkulex.getPositionData(12));
  delay(2000);
}
