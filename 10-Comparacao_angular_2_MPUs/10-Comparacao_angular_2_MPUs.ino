#include <MPU6050.h>

const int MPU1 = 0x68; //Endereço do 1 MPU
const int MPU2 = 0x69; //Endereço do 2 MPU (Pino AD0 com 5V)


void setup() {

  //Inicialização dos dois MPUs
  Wire.beginTransmission(MPU1);
  Wire.write(0x6B);
  Wire.write(0); 
  Wire.endTransmission(true);
  
  Wire.beginTransmission(MPU2);
  Wire.write(0x6B);
  Wire.write(0); 
  Wire.endTransmission(true);

}

void loop() {
  // put your main code here, to run repeatedly:

}
