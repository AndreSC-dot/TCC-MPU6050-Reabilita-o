//baseado no video: https://www.youtube.com/watch?v=Yh6mYF3VdFQ&list=PLeuMA6tJBPKsAfRfFuGrEljpBow5hPVD4&index=7

#include <Wire.h> 

float Gyro_X, Gyro_Y, Gyro_Z;

float Calibra_Gyro_X, Calibra_Gyro_Y, Calibra_Gyro_Z;

int Calibra_Numero;

void setup() {
  Serial.begin(57600);
  //pinMode(13,OUTPUT);
  //digitalWrite(13, HIGH);

  Wire.setClock(400000); // velocidade do clock de 400Hz conforme especificação do datasheet do MPU-6050
  Wire.begin();
  delay(250);

  Wire.beginTransmission(0x68);
  Wire.write(0x6B); // liga o MPU-6050
  Wire.write(0x00); //transforma todos os bits em zero para que o MPU possa ligar
  Wire.endTransmission();

  Serial.println ("Calibração em andamento para o MPU 1");

  for (Calibra_Numero = 0; Calibra_Numero < 2000; Calibra_Numero ++){ //Irá coletar 2000 interações do giroscópio para gerar a calibração do sensor
    giroscopio ();
    Calibra_Gyro_X += Gyro_X;
    Calibra_Gyro_Y += Gyro_Y;
    Calibra_Gyro_Z += Gyro_Z;
    delay(1);
  } // irá tomar 2s para realizar a calibração do sensor e com isso o sensor deve ficar estacionário

  Calibra_Gyro_X /= 2000; //irá gerar a média dos valores para ter o valor que irá calibrar o sensor
  Calibra_Gyro_Y /= 2000;
  Calibra_Gyro_Z /= 2000;

  
}

void loop() {
  giroscopio (); //chama a função que coleta os dados do giroscópio

  Gyro_X -= Calibra_Gyro_X; // irá realizar a calibração do valor coletado pelo sensor
  Gyro_Y -= Calibra_Gyro_Y;
  Gyro_Z -= Calibra_Gyro_Z;

  Serial.print("Rotação_X:");
  Serial.print(Gyro_X);
  Serial.print(",");

  Serial.print("Rotação_Y:");
  Serial.print(Gyro_Y);
  Serial.print(",");

  Serial.print("Rotação_Z:");
  Serial.println(Gyro_Z);

  delay(100);
  
}

void giroscopio (void){ // função para a coleta de dados do giroscópio
  Wire.beginTransmission(0x68); //realiza a inicialização da conexão I2C com o MPU-6050

  Wire.write(0x1A); // pela documentação, o local 1A ativa a função de lowfilter para o giroscópio e para o acelerometro
  Wire.write(0x05); // realiza a configuração do filtro passa-baixa, que, nesse caso, está configurado para eliminar uma banda de 10Hz
  Wire.endTransmission(); 

  Wire.beginTransmission(0x68);
  Wire.write(0x1B); // local de ativação do giroscópio no MPU-6050. O resultado é gravado em uma configuração de bit menos significativo.
  Wire.write(0x8); //  Essa linha configura para uma taxa de coleta de 65.5 LSB/º/s 
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x43); // os dados, coletados pelo giroscópio, são gravados nos registradores hexadecimal 43 à 48
  Wire.endTransmission();

  Wire.requestFrom(0x68, 6); // possibilita a coleta dos dados de tod os os registradores do giroscópio

  int16_t RawX = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente X
  int16_t RawY = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Y
  int16_t RawZ = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Z

  Gyro_X = (float) RawX/65.5; // está sendo dividido por 65.5 pois a taxa de coleta é na casa de 65.5LBS/º/s
  Gyro_Y = (float) RawY/65.5;
  Gyro_Z = (float) RawZ/65.5;

}