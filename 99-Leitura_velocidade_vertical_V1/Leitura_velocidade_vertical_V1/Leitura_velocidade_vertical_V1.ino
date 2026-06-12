// código da série de videos https://www.youtube.com/watch?v=5HuN9iL-zxU&list=PLeuMA6tJBPKsAfRfFuGrEljpBow5hPVD4&index=18 parte 18
#include <Wire.h> 

float Gyro_X, Gyro_Y, Gyro_Z; // Valores do giroscópio

float AccX, AccY, AccZ; // variáveis de aceleração

float Angulo_X, Angulo_Y; // angulos gerados pelo acelerometro

float LoopTimer; // quantidade de vezes de interações no loop de calibração

float AccZ_inercial; // variavel da aceleração na componente Z
float Velocidade_Vertical; // variável da velocidade vertical

void setup() {
  Serial.begin(57600);

  Wire.setClock(400000); // velocidade do clock de 400Hz conforme especificação do datasheet do MPU-6050
  Wire.begin();
  delay(250);

  Wire.beginTransmission(0x68);
  Wire.write(0x6B); // liga o MPU-6050
  Wire.write(0x00); //transforma todos os bits em zero para que o MPU possa ligar
  Wire.endTransmission();


}

void loop() {

  acelerometro_e_giroscopio ();

  AccZ_inercial = sin(Angulo_X*(3.142/180))*AccX + cos(Angulo_X*(3.142/180))*sin(Angulo_Y*(3.142/180))*AccY + cos(Angulo_Y*(3.142/180))*cos(Angulo_X*(3.142/180))*AccZ; // calcula, por meio da trigonometria, o valor da aceleração na componente Z
  AccZ_inercial = (AccZ_inercial - 1)*9.81*100; // Transforma a aceleração medida em g para m/s^2 e, ao multiplicar por 100, transforma para cm/s^2

  Velocidade_Vertical = Velocidade_Vertical + AccZ_inercial*0.004; // integração do valor da aceleração para velocidade vertical 

  // Isso irá gerar uma quantiade de erros em sequencia que irá impedir a leitura correta da velocidade vertical no sensor

  Serial.print("Velocidade Vertical [cm/s]: ");
  Serial.print(Velocidade_Vertical);

  while(micros() - LoopTimer < 4000);
  LoopTimer = micros();

}

void acelerometro_e_giroscopio (void){ // função para a coleta de dados do acelerometro e giroscópio
  
  // acelerometro
  Wire.beginTransmission(0x68); //realiza a inicialização da conexão I2C com o MPU-6050

  Wire.write(0x1A); // pela documentação, o local 1A ativa a função de lowfilter para o giroscópio e para o acelerometro
  Wire.write(0x05); // realiza a configuração do filtro passa-baixa, que, nesse caso, está configurado para eliminar uma banda de 10Hz
  Wire.endTransmission(); 

  Wire.beginTransmission(0x68);
  Wire.write(0x1C); // local onde os dados do acelerometro ficam armazenado no MPU-6050. O resultado é gravado em uma configuração de bit menos significativo.
  Wire.write(0x10); //  Essa linha configura que a coleta será de 8g (0x00 = 2g 0x02 = 4g 0x10 = 8g)
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x3B); // os dados, coletados pelo acelerometro, são gravados nos registradores hexadecimal 3B, 3C...3F e 40
  Wire.endTransmission();

  Wire.requestFrom(0x68, 6); // possibilita a coleta dos dados de todos os registradores do acelerometro

  int16_t RawAccelX = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente X
  int16_t RawAccelY = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente Y
  int16_t RawAccelZ = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente Z


  // giroscópio

  Wire.beginTransmission(0x68);
  Wire.write(0x1B); // local de ativação do giroscópio no MPU-6050. O resultado é gravado em uma configuração de bit menos significativo.
  Wire.write(0x8); //  Essa linha configura para uma taxa de coleta de 65.5 LSB/º/s 
  Wire.endTransmission();

  Wire.beginTransmission(0x68);
  Wire.write(0x43); // os dados, coletados pelo giroscópio, são gravados nos registradores hexadecimal 43 à 48
  Wire.endTransmission();

  Wire.requestFrom(0x68, 6); // possibilita a coleta dos dados de tod os os registradores do giroscópio

  int16_t RawGyroX = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente X
  int16_t RawGyroY = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Y
  int16_t RawGyroZ = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Z


  // converte os valores para leitura 
  Gyro_X = (float) RawGyroX/65.5; // está sendo dividido por 65.5 pois a taxa de coleta é na casa de 65.5LBS/º/s
  Gyro_Y = (float) RawGyroY/65.5;
  Gyro_Z = (float) RawGyroZ/65.5;

  AccX = (float) RawAccelX/4096 - 0.02; // como foi utilizado a coleta da aceleração em 8g, isto é, uma sensibilidade de coleta de 4096 LSB/g
  AccY = (float) RawAccelY/4096 + 0.09; // o valor 0.03 é para calibrar o sensor
  AccZ = (float) RawAccelZ/4096 - 0.26;

  // calcula o angulo gerado na movimentação do MPU
  Angulo_X = atan(AccY/ sqrt(AccX*AccX + AccZ*AccZ)) * 1/(3.142/180); // A multiplicação por 1/(pi*180) é para transformar o ângulo gerado da função arcTan do arduino de rad para º
  Angulo_Y = atan(AccX / sqrt(AccY*AccY + AccZ*AccZ)) * 1/(3.142/180);


}