// código da série de videos https://www.youtube.com/watch?v=5HuN9iL-zxU&list=PLeuMA6tJBPKsAfRfFuGrEljpBow5hPVD4&index=18 parte 15
#include <Wire.h> 

float Gyro_X, Gyro_Y, Gyro_Z; // Valores do giroscópio

float Calibra_Gyro_X, Calibra_Gyro_Y, Calibra_Gyro_Z; // variáveis de calibração do giroscópio

int Calibra_Numero; // número de interações para a calibração do giroscópio

float AccX, AccY, AccZ; // variáveis de aceleração

float Angulo_X, Angulo_Y, Angulo_Z; // angulos gerados pelo acelerometro

float LoopTimer; // quantidade de vezes de interações no loop de calibração

float KalmanAngX = 0, KalmanUncertaintyAngX = 2*2; // Definição do angulo a ser previsto e sua incerteza
float KalmanAngY = 0, KalmanUncertaintyAngY = 2*2;
float KalmanAngZ = 0, KalmanUncertaintyAngZ = 2*2;

float Kalman1DOOutput[] = {0,0}; // Vetor de outputs do filtro de Kalman

void setup() {
  Serial.begin(57600);

  Wire.setClock(400000); // velocidade do clock de 400Hz conforme especificação do datasheet do MPU-6050
  Wire.begin();
  delay(250);

  Wire.beginTransmission(0x68);
  Wire.write(0x6B); // liga o MPU-6050
  Wire.write(0x00); //transforma todos os bits em zero para que o MPU possa ligar
  Wire.endTransmission();

  Serial.println ("Calibração em andamento");
  for (Calibra_Numero = 0; Calibra_Numero < 2000; Calibra_Numero ++){ //Irá coletar 2000 interações do giroscópio para gerar a calibração do sensor
    acelerometro_e_giroscopio ();
    Calibra_Gyro_X += Gyro_X;
    Calibra_Gyro_Y += Gyro_Y;
    Calibra_Gyro_Z += Gyro_Z;
    delay(1);

  } // irá tomar 2s para realizar a calibração do sensor e com isso o sensor deve ficar estacionário

  Serial.println ("Calibração finalizada");
  
  Calibra_Gyro_X /= 2000; //irá gerar a média dos valores para ter o valor que irá calibrar o sensor
  Calibra_Gyro_Y /= 2000;
  Calibra_Gyro_Z /= 2000;
  LoopTimer = micros();
}

void loop() {
  acelerometro_e_giroscopio (); //chama a função que coleta os dados do giroscópio e acelerometro

  Gyro_X -= Calibra_Gyro_X; // irá realizar a calibração do valor coletado pelo sensor
  Gyro_Y -= Calibra_Gyro_Y;
  Gyro_Z -= Calibra_Gyro_Z;

  Kalman_1d (KalmanAngX, KalmanUncertaintyAngX, Gyro_X, Angulo_X);  //Utilização da função de filtro de Kalman para o angulo X
  KalmanAngX = Kalman1DOOutput[0]; // define o angulo X após o filtro de Kalman
  KalmanUncertaintyAngX = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

  Kalman_1d (KalmanAngY, KalmanUncertaintyAngY, Gyro_Y, Angulo_Y);  //Utilização da função de filtro de Kalman para o angulo Y
  KalmanAngY = Kalman1DOOutput[0]; // define o angulo Y após o filtro de Kalman
  KalmanUncertaintyAngY = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

  Kalman_1d (KalmanAngZ, KalmanUncertaintyAngZ, Gyro_Z, Angulo_Z);  //Utilização da função de filtro de Kalman para o angulo Y
  KalmanAngZ = Kalman1DOOutput[0]; // define o angulo Y após o filtro de Kalman
  KalmanUncertaintyAngZ = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

  Serial.print("Angulo_X [º]: ");
  Serial.print(KalmanAngX);

  Serial.print("Angulo_Y [º]: ");
  Serial.print(KalmanAngY);

  Serial.print("Angulo_Z [º]: ");
  Serial.println(KalmanAngZ);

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
  Angulo_Z = atan(AccZ / sqrt(AccY*AccY + AccX*AccX)) * 1/(3.142/180);


}

void Kalman_1d (float KalmanState, float KalmanUncertainty, float KalmanInput, float KalmanMeasurement) {

  // KalmanInput = rotação medida pelo giroscópio
  // KalmanMesaurement = angulo gerado pelo acelerometro
  // KalmanState = angulo calculado pelo filtro de Kalman

  KalmanState = KalmanState + 0.004*KalmanInput;

  KalmanUncertainty = KalmanUncertainty + 0.004*0.004 + 4*4;

  float KalmanGain = KalmanUncertainty*1 / (1*KalmanUncertainty + 3*3);

  KalmanState = KalmanState + KalmanGain*(KalmanMeasurement - KalmanState);

  KalmanUncertainty = (1 - KalmanGain) * KalmanUncertainty;

  Kalman1DOOutput[0] = KalmanState;
  Kalman1DOOutput[1] = KalmanUncertainty;
}