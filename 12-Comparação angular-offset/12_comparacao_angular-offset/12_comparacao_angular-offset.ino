// código da série de videos https://www.youtube.com/watch?v=5HuN9iL-zxU&list=PLeuMA6tJBPKsAfRfFuGrEljpBow5hPVD4&index=18 parte 15
#include <Wire.h> 


//Variáveis MPU 1

const int MPU1 = 0x68; // Endereços do sensor MPU classificado como o 1

float Gyro_X_1, Gyro_Y_1, Gyro_Z_1; // Valores do giroscópio

float Calibra_Gyro_X_1, Calibra_Gyro_Y_1, Calibra_Gyro_Z_1; // variáveis de calibração do giroscópio

float AccX_1, AccY_1, AccZ_1; // variáveis de aceleração

float calibra_Acc_X_1 = 0.02, calibra_Acc_Y_1 = 0.12, calibra_Acc_Z_1 = - 0.25; //valores de calibração do acelerometro do MPU 1

float Angulo_X_1, Angulo_Y_1; // angulos gerados pelo acelerometro

float KalmanAngX_1 = 0, KalmanUncertaintyAngX_1 = 2*2; // Definição do angulo a ser previsto e sua incerteza
float KalmanAngY_1 = 0, KalmanUncertaintyAngY_1 = 2*2;

//Variáveis MPU 2

const int MPU2 = 0x69; // Endereços do sensor MPU classificado como o 2

float Gyro_X_2, Gyro_Y_2, Gyro_Z_2; // Valores do giroscópio

float Calibra_Gyro_X_2, Calibra_Gyro_Y_2, Calibra_Gyro_Z_2; // variáveis de calibração do giroscópio

float AccX_2, AccY_2, AccZ_2; // variáveis de aceleração

float calibra_Acc_X_2 = - 0.02, calibra_Acc_Y_2 = -0.04, calibra_Acc_Z_2 = 0.02; //valores de calibração do acelerometro do MPU 2

float Angulo_X_2, Angulo_Y_2; // angulos gerados pelo acelerometro

float KalmanAngX_2 = 0, KalmanUncertaintyAngX_2 = 2*2; // Definição do angulo a ser previsto e sua incerteza
float KalmanAngY_2 = 0, KalmanUncertaintyAngY_2 = 2*2;

//Variaveis auxiliares

int Calibra_Numero; // número de interações para a calibração do giroscópio

float LoopTimer; // quantidade de vezes de interações no loop de calibração

float Kalman1DOOutput[] = {0,0}; // Vetor de outputs do filtro de Kalman

int Interacao_Total = 1000; // número total de interações que a calibração irá realziar

float jointOffsetX = 0;
float jointOffsetY = 0;

void setup() {

  Serial.begin(57600);

  Wire.setClock(400000); // velocidade do clock de 400Hz conforme especificação do datasheet do MPU-6050
  Wire.begin();
  delay(250);


  //Inicializa o MPU 1
  Wire.beginTransmission(MPU1);
  Wire.write(0x6B); // liga o MPU-6050
  Wire.write(0x00); //transforma todos os bits em zero para que o MPU possa ligar
  Wire.endTransmission();

    //Inicializa o MPU 2
  Wire.beginTransmission(MPU2);
  Wire.write(0x6B); // liga o MPU-6050
  Wire.write(0x00); //transforma todos os bits em zero para que o MPU possa ligar
  Wire.endTransmission();

  Calibra_giroscopio(); //realiza a função de calibrar os giroscópios que devem permanecer parados na posição inicial
  calibra_cotovelo();
}

void loop() {
  acelerometro_e_giroscopio (MPU1, Gyro_X_1, Gyro_Y_1, Gyro_Z_1, AccX_1, AccY_1, AccZ_1, calibra_Acc_X_1, calibra_Acc_Y_1, calibra_Acc_Z_1, Angulo_X_1, Angulo_Y_1); //chama a função que coleta os dados do giroscópio e acelerometro

  Gyro_X_1 -= Calibra_Gyro_X_1; // irá realizar a calibração do valor coletado pelo sensor
  Gyro_Y_1 -= Calibra_Gyro_Y_1;
  Gyro_Z_1 -= Calibra_Gyro_Z_1;

  acelerometro_e_giroscopio (MPU2, Gyro_X_2, Gyro_Y_2, Gyro_Z_2, AccX_2, AccY_2, AccZ_2, calibra_Acc_X_2, calibra_Acc_Y_2, calibra_Acc_Z_2, Angulo_X_2, Angulo_Y_2);

  Gyro_X_2 -= Calibra_Gyro_X_2; // irá realizar a calibração do valor coletado pelo sensor
  Gyro_Y_2 -= Calibra_Gyro_Y_2;
  Gyro_Z_2 -= Calibra_Gyro_Z_2;

 Kalman_1d (KalmanAngX_1, KalmanUncertaintyAngX_1, Gyro_X_1, Angulo_X_1);  //Utilização da função de filtro de Kalman para o angulo X
  KalmanAngX_1 = Kalman1DOOutput[0]; // define o angulo X após o filtro de Kalman
  KalmanUncertaintyAngX_1 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

  Kalman_1d (KalmanAngY_1, KalmanUncertaintyAngY_1, Gyro_Y_1, Angulo_Y_1);  //Utilização da função de filtro de Kalman para o angulo Y
  KalmanAngY_1 = Kalman1DOOutput[0]; // define o angulo Y após o filtro de Kalman
  KalmanUncertaintyAngY_1 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

  Kalman_1d (KalmanAngX_2, KalmanUncertaintyAngX_2, Gyro_X_2, Angulo_X_2);  //Utilização da função de filtro de Kalman para o angulo X
  KalmanAngX_2 = Kalman1DOOutput[0]; // define o angulo X após o filtro de Kalman
  KalmanUncertaintyAngX_2 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

  Kalman_1d (KalmanAngY_2, KalmanUncertaintyAngY_2, Gyro_Y_2, Angulo_Y_2);  //Utilização da função de filtro de Kalman para o angulo Y
  KalmanAngY_2 = Kalman1DOOutput[0]; // define o angulo Y após o filtro de Kalman
  KalmanUncertaintyAngY_2 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

  /*Serial.print("Angulo_X MPU 1[º]: ");
  Serial.print(KalmanAngX_1);

  Serial.print("Angulo_Y MPU 1[º]: ");
  Serial.println(KalmanAngY_1);

  Serial.print("Angulo_X MPU 2[º]: ");
  Serial.print(KalmanAngX_2);

  Serial.print("Angulo_Y MPU 2[º]: ");
  Serial.println(KalmanAngY_2);*/





  float Angulo_cotovelo_X = (KalmanAngX_1 - KalmanAngX_2) - jointOffsetX;
  float Angulo_cotovelo_Y = (KalmanAngY_1 - KalmanAngY_2) - jointOffsetY;


  Serial.print("Angulo_X Cotovelo:");
  Serial.print(Angulo_cotovelo_X);
  Serial.print(",");
  Serial.print("Angulo_Y Cotovelo:");
  Serial.println(Angulo_cotovelo_Y);

  /*Serial.print("Angulo_X Cotovelo: ");
  Serial.println(jointOffsetX);

  Serial.print("Angulo_Y Cotovelo: ");
  Serial.print(jointOffsetY);*/

 /* Serial.print("Aceleração_X(g) MPU1: ");
  Serial.print(AccX_1);

  Serial.print("Aceleração_Y(g) MPU1: ");
  Serial.print(AccY_1);

  Serial.print("Aceleração_Z(g)MPU1: ");
  Serial.print(AccZ_1);

  Serial.print("Aceleração_X(g) MPU2: ");
  Serial.print(AccX_2);

  Serial.print("Aceleração_Y(g) MPU2: ");
  Serial.print(AccY_2);

  Serial.print("Aceleração_Z(g)MPU2: ");
  Serial.println(AccZ_2);

  while(micros() - LoopTimer < 4000);
  LoopTimer = micros();*/
  
}


void calibra_cotovelo() {
  Serial.println("Calibrando cotovelo...");

  for (int i = 0; i < 200; i++) {

    acelerometro_e_giroscopio (MPU1, Gyro_X_1, Gyro_Y_1, Gyro_Z_1, AccX_1, AccY_1, AccZ_1, calibra_Acc_X_1, calibra_Acc_Y_1, calibra_Acc_Z_1, Angulo_X_1, Angulo_Y_1); //chama a função que coleta os dados do giroscópio e acelerometro

      Gyro_X_1 -= Calibra_Gyro_X_1; // irá realizar a calibração do valor coletado pelo sensor
      Gyro_Y_1 -= Calibra_Gyro_Y_1;
      Gyro_Z_1 -= Calibra_Gyro_Z_1;

    acelerometro_e_giroscopio (MPU2, Gyro_X_2, Gyro_Y_2, Gyro_Z_2, AccX_2, AccY_2, AccZ_2, calibra_Acc_X_2, calibra_Acc_Y_2, calibra_Acc_Z_2, Angulo_X_2, Angulo_Y_2);

      Gyro_X_2 -= Calibra_Gyro_X_2; // irá realizar a calibração do valor coletado pelo sensor
      Gyro_Y_2 -= Calibra_Gyro_Y_2;
      Gyro_Z_2 -= Calibra_Gyro_Z_2;

    Kalman_1d (KalmanAngX_1, KalmanUncertaintyAngX_1, Gyro_X_1, Angulo_X_1);  //Utilização da função de filtro de Kalman para o angulo X
      KalmanAngX_1 = Kalman1DOOutput[0]; // define o angulo X após o filtro de Kalman
      KalmanUncertaintyAngX_1 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

    Kalman_1d (KalmanAngY_1, KalmanUncertaintyAngY_1, Gyro_Y_1, Angulo_Y_1);  //Utilização da função de filtro de Kalman para o angulo Y
      KalmanAngY_1 = Kalman1DOOutput[0]; // define o angulo Y após o filtro de Kalman
      KalmanUncertaintyAngY_1 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

    Kalman_1d (KalmanAngX_2, KalmanUncertaintyAngX_2, Gyro_X_2, Angulo_X_2);  //Utilização da função de filtro de Kalman para o angulo X
      KalmanAngX_2 = Kalman1DOOutput[0]; // define o angulo X após o filtro de Kalman
      KalmanUncertaintyAngX_2 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

    Kalman_1d (KalmanAngY_2, KalmanUncertaintyAngY_2, Gyro_Y_2, Angulo_Y_2);  //Utilização da função de filtro de Kalman para o angulo Y
      KalmanAngY_2 = Kalman1DOOutput[0]; // define o angulo Y após o filtro de Kalman
      KalmanUncertaintyAngY_2 = Kalman1DOOutput[1]; //define a incerteza do ângulo após o filtro de Kalman

    jointOffsetX += ( KalmanAngX_1 - KalmanAngX_2 );
    jointOffsetY += ( KalmanAngY_1 - KalmanAngY_2 );

    delay(5);
  }

  jointOffsetX /= 200;
  jointOffsetY /= 200;

  Serial.println("Calibração do cotovelo finalizada");
}

void acelerometro_e_giroscopio (int MPU, float &Gyro_X, float &Gyro_Y, float &Gyro_Z, float &AccX, float &AccY, float &AccZ, float &calibra_Acc_X, float &calibra_Acc_Y, float &calibra_Acc_Z, float &Angulo_X, float &Angulo_Y){ // função para a coleta de dados do acelerometro e giroscópio
  
  // acelerometro
  
  Wire.beginTransmission(MPU); //realiza a inicialização da conexão I2C com o MPU-6050

  Wire.write(0x1A); // pela documentação, o local 1A ativa a função de lowfilter para o giroscópio e para o acelerometro
  Wire.write(0x05); // realiza a configuração do filtro passa-baixa, que, nesse caso, está configurado para eliminar uma banda de 10Hz
  Wire.endTransmission(); 

  Wire.beginTransmission(MPU);
  Wire.write(0x1C); // local onde os dados do acelerometro ficam armazenado no MPU-6050. O resultado é gravado em uma configuração de bit menos significativo.
  Wire.write(0x00); //  Essa linha configura que a coleta será de 2g (0x00 = 2g 0x02 = 4g 0x10 = 8g)
  Wire.endTransmission();

  Wire.beginTransmission(MPU);
  Wire.write(0x3B); // os dados, coletados pelo acelerometro, são gravados nos registradores hexadecimal 3B, 3C...3F e 40
  Wire.endTransmission();

  Wire.requestFrom(MPU, 6); // possibilita a coleta dos dados de todos os registradores do acelerometro

  int16_t RawAccelX = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente X
  int16_t RawAccelY = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente Y
  int16_t RawAccelZ = Wire.read()<<8 | Wire.read(); // realiza a leitura do acelerometro para a componente Z


  // giroscópio

  Wire.beginTransmission(MPU);
  Wire.write(0x1B); // local de ativação do giroscópio no MPU-6050. O resultado é gravado em uma configuração de bit menos significativo.
  Wire.write(0x8); //  Essa linha configura para uma taxa de coleta de 65.5 LSB/º/s 
  Wire.endTransmission();

  Wire.beginTransmission(MPU);
  Wire.write(0x43); // os dados, coletados pelo giroscópio, são gravados nos registradores hexadecimal 43 à 48
  Wire.endTransmission();

  Wire.requestFrom(MPU, 6); // possibilita a coleta dos dados de tod os os registradores do giroscópio

  int16_t RawGyroX = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente X
  int16_t RawGyroY = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Y
  int16_t RawGyroZ = Wire.read()<<8 | Wire.read(); // realiza a leitura do giroscópio para a componente Z


  // converte os valores para leitura 
  Gyro_X = (float) RawGyroX/65.5; // está sendo dividido por 65.5 pois a taxa de coleta é na casa de 65.5LBS/º/s
  Gyro_Y = (float) RawGyroY/65.5;
  Gyro_Z = (float) RawGyroZ/65.5;

  AccX = (float) RawAccelX/16384 + calibra_Acc_X; // como foi utilizado a coleta da aceleração em 2g, isto é, uma sensibilidade de coleta de 16384 LSB/g
  AccY = (float) RawAccelY/16384 + calibra_Acc_Y; // o valor -0.02 é para calibrar o sensor
  AccZ = (float) RawAccelZ/16384 + calibra_Acc_Z;

  // calcula o angulo gerado na movimentação do MPU
  Angulo_X = atan(AccY/ sqrt(AccX*AccX + AccZ*AccZ)) * 1/(3.142/180); // A multiplicação por 1/(pi*180) é para transformar o ângulo gerado da função arcTan do arduino de rad para º
  Angulo_Y = atan(AccX / sqrt(AccY*AccY + AccZ*AccZ)) * 1/(3.142/180);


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

void Calibra_giroscopio(){
  Serial.println ("Calibração em andamento para o MPU 1");
  for (Calibra_Numero = 0; Calibra_Numero < Interacao_Total; Calibra_Numero ++){ //Irá coletar 2000 interações do giroscópio para gerar a calibração do sensor
    acelerometro_e_giroscopio (MPU1, Gyro_X_1, Gyro_Y_1, Gyro_Z_1, AccX_1, AccY_1, AccZ_1, calibra_Acc_X_1, calibra_Acc_Y_1, calibra_Acc_Z_1, Angulo_X_1, Angulo_Y_1);
    Calibra_Gyro_X_1 += Gyro_X_1;
    Calibra_Gyro_Y_1 += Gyro_Y_1;
    Calibra_Gyro_Z_1 += Gyro_Z_1;
    delay(1);

  } // irá tomar 2s para realizar a calibração do sensor e com isso o sensor deve ficar estacionário

  Serial.println ("Calibração finalizada para o MPU 1");
  
  Calibra_Gyro_X_1 /= Interacao_Total; //irá gerar a média dos valores para ter o valor que irá calibrar o sensor
  Calibra_Gyro_Y_1 /= Interacao_Total;
  Calibra_Gyro_Z_1 /= Interacao_Total;
  LoopTimer = micros();

  Serial.println ("Calibração em andamento para o MPU 2");
  for (Calibra_Numero = 0; Calibra_Numero < Interacao_Total; Calibra_Numero ++){ //Irá coletar 2000 interações do giroscópio para gerar a calibração do sensor
    acelerometro_e_giroscopio (MPU2, Gyro_X_2, Gyro_Y_2, Gyro_Z_2, AccX_2, AccY_2, AccZ_2, calibra_Acc_X_2, calibra_Acc_Y_2, calibra_Acc_Z_2, Angulo_X_2, Angulo_Y_2);
    Calibra_Gyro_X_2 += Gyro_X_2;
    Calibra_Gyro_Y_2 += Gyro_Y_2;
    Calibra_Gyro_Z_2 += Gyro_Z_2;
    delay(1);

  } // irá tomar 2s para realizar a calibração do sensor e com isso o sensor deve ficar estacionário

  Serial.println ("Calibração finalizada para o MPU 2");
  
  Calibra_Gyro_X_2 /= Interacao_Total; //irá gerar a média dos valores para ter o valor que irá calibrar o sensor
  Calibra_Gyro_Y_2 /= Interacao_Total;
  Calibra_Gyro_Z_2 /= Interacao_Total;
  LoopTimer = micros();
}
