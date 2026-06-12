#include <Wire.h> 

float Gyro_X, Gyro_Y, Gyro_Z;

float AccX, AccY, AccZ;
float Angulo_X, Angulo_Y;

int mpu = 0x68;

float LoopTimer;

void setup() {
  Serial.begin(57600);

  Wire.setClock(400000); // velocidade do clock de 400Hz conforme especificação do datasheet do MPU-6050
  Wire.begin();
  delay(250);

  Wire.beginTransmission(mpu);
  Wire.write(0x6B); // liga o MPU-6050
  Wire.write(0x00); //transforma todos os bits em zero para que o MPU possa ligar
  Wire.endTransmission();
}

void loop() {
  acelerometro_e_giroscopio (); //chama a função que coleta os dados do giroscópio e acelerometro

  Serial.print("Angulo_X:");
  Serial.print(Angulo_X);
  Serial.print(",");
  Serial.print("Angulo_Y:");
  Serial.println(Angulo_Y);

  /*Serial.print("Aceleração_X(g):");
  Serial.print(AccX);
  Serial.print(",");
  
  Serial.print("Aceleração_Y(g):");
  Serial.print(AccY);
  Serial.print(",");

  Serial.print("Aceleração_Z(g):");
  Serial.println(AccZ);*/

  delay(100);
  
}



void acelerometro_e_giroscopio (void){ // função para a coleta de dados do acelerometro e giroscópio
  
  // acelerometro
  Wire.beginTransmission(mpu); //realiza a inicialização da conexão I2C com o MPU-6050

  Wire.write(0x1A); // pela documentação, o local 1A ativa a função de lowfilter para o giroscópio e para o acelerometro
  Wire.write(0x05); // realiza a configuração do filtro passa-baixa, que, nesse caso, está configurado para eliminar uma banda de 10Hz
  Wire.endTransmission(); 

  Wire.beginTransmission(mpu);
  Wire.write(0x1C); // local onde os dados do acelerometro ficam armazenado no MPU-6050. O resultado é gravado em uma configuração de bit menos significativo.
  Wire.write(0x10); //  Essa linha configura que a coleta será de 8g (0x00 = 2g 0x02 = 4g 0x10 = 8g)
  Wire.endTransmission();

  Wire.beginTransmission(mpu);
  Wire.write(0x3B); // os dados, coletados pelo acelerometro, são gravados nos registradores hexadecimal 3B, 3C...3F e 40
  Wire.endTransmission();

  Wire.requestFrom(mpu, 6); // possibilita a coleta dos dados de todos os registradores do acelerometro

  int16_t RawAccelX = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente X
  int16_t RawAccelY = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente Y
  int16_t RawAccelZ = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente Z


  // giroscópio

  Wire.beginTransmission(mpu);
  Wire.write(0x1B); // local de ativação do giroscópio no MPU-6050. O resultado é gravado em uma configuração de bit menos significativo.
  Wire.write(0x8); //  Essa linha configura para uma taxa de coleta de 65.5 LSB/º/s 
  Wire.endTransmission();

  Wire.beginTransmission(mpu);
  Wire.write(0x43); // os dados, coletados pelo giroscópio, são gravados nos registradores hexadecimal 43 à 48
  Wire.endTransmission();

  Wire.requestFrom(mpu, 6); // possibilita a coleta dos dados de tod os os registradores do giroscópio

  int16_t RawGyroX = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente X
  int16_t RawGyroY = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Y
  int16_t RawGyroZ = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Z


  // converte os valores para leitura 
  Gyro_X = (float) RawGyroX/65.5; // está sendo dividido por 65.5 pois a taxa de coleta é na casa de 65.5LBS/º/s
  Gyro_Y = (float) RawGyroY/65.5;
  Gyro_Z = (float) RawGyroZ/65.5;

  AccX = (float) RawAccelX/4096 ; // como foi utilizado a coleta da aceleração em 8g, isto é, uma sensibilidade de coleta de 4096 LSB/g
  AccY = (float) RawAccelY/4096 + 0.11; // o valor 0.03 é para calibrar o sensor
  AccZ = (float) RawAccelZ/4096  - 0.26;


  //AccX = (float) RawAccelX/4096; // como foi utilizado a coleta da aceleração em 8g, isto é, uma sensibilidade de coleta de 4096 LSB/g
  //AccY = (float) RawAccelY/4096; // o valor 0.03 é para calibrar o sensor
  //AccZ = (float) RawAccelZ/4096;


  // calcula o angulo gerado na movimentação do MPU
  Angulo_X = atan(AccY/ sqrt(AccX*AccX + AccZ*AccZ)) * 1/(3.142/180); // A multiplicação por 1/(pi*180) é para transformar o ângulo gerado da função arcTan do arduino de rad para º
  Angulo_Y = atan(AccX / sqrt(AccY*AccY + AccZ*AccZ)) * 1/(3.142/180);


}