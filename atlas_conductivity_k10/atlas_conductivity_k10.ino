// Program to switch to I2C
// Wire the purple carrier board's bottom pins to your Arduino (VCC  5V, GND  GND, TX  Pin 0 (RX), RX  Pin 1 (TX)
void setup() {
  Serial1.begin(9600);
  delay(1500);
  Serial1.print("I2C,100\r"); // Switches EZO-EC to I2C address 100 (0x64)
}


void loop() {
  // put your main code here, to run repeatedly:

}
