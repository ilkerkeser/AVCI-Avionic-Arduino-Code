#include <Adafruit_BME280.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_I2CDevice.h>
#include <Adafruit_SPIDevice.h>
#include <SimpleKalmanFilter.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <TinyGPS++.h>

#define RFD900A_SERIAL Serial1 // Define which serial port your RFD900A is connected to

static const uint32_t GPSBaud = 9600;

/* Defines Begin */
#define k_SEALEVEL      1013.25     // BMP sea level pressure
#define k_OVERSAMP      3           // BMP pressure oversampling
#define k_DELAY         500         //Monitoring delay
#define k_ADCBATDELAY 30000
/* Defines End */

/*User Defined Functions BEGIN */
void v_ErrorHandler(void);
void v_bme280_Init(void);
void v_bme280_Read(void);
void v_bno055_Init(void);
void v_bno055_Read(void);
void v_kalmanFilt_Opr(void);
void v_showReadings(void);
void v_createData_Pack(void);
void v_sendMessage(void);


// Global defined struct to store all sensor data
struct s_ControllerData
{
  /*BME280 data variables*/
  float d_cdTemp;
  float d_cdPres;
  float d_cdSAlt;
  float d_cdRAlt;
  float d_cdHumi;
  /*BNO055 data variables*/
  /*Angles from BNO055*/
  float f_angleX;
  float f_angleY;
  float f_angleZ;  
  float d_cdAccX;
  float d_cdAccY;
  float d_cdAccZ;
  float d_cdGyrX;
  float d_cdGyrY;
  float d_cdGyrZ;
  float d_cdMagX;
  float d_cdMagY;
  float d_cdMagZ;
  /*GPS data variables*/
  //Date variable
  float d_cdDateYear;
  float d_cdDateMonth;
  float d_cdDateDay;
  //Time variable
  float d_cdTimeHour;
  float d_cdTimeMinute;
  float d_cdTimeSecond;
  //Latitude - Longitude
  float d_cdLati;
  float d_cdLong;
  float d_cdGAlt; //altitude
  int i_cdSatN;   //number satellites
  float d_cdGSpd;   //gps knots GPS speed
  //Filter data variables
  float d_cdFSAl;
  float d_cdFRAl;
  float d_cdFAcX;
  float d_cdFAcY;
  float d_cdFAcZ;
  float d_cdFGyX;
  float d_cdFGyY;
  float d_cdFGyZ;
  //Battery data
  int i_cdBatS;
} s_controllerData;

File myFile;
TinyGPSPlus gps;// The TinyGPS++ object
Adafruit_BME280 bme;
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire); 
SimpleKalmanFilter relAltiKalmanFilter(1, 1, 0.01);
SimpleKalmanFilter seaAltiKalmanFilter(1, 1, 0.01);
SimpleKalmanFilter accXKalmanFilter(1, 1, 0.01);
SimpleKalmanFilter accYKalmanFilter(1, 1, 0.01);
SimpleKalmanFilter accZKalmanFilter(1, 1, 0.01);
SimpleKalmanFilter gyrXKalmanFilter(1, 1, 0.01);
SimpleKalmanFilter gyrYKalmanFilter(1, 1, 0.01);
SimpleKalmanFilter gyrZKalmanFilter(1, 1, 0.01);



/* Global Variables BEGIN */
uint8_t c_ign1_status =0;
uint8_t c_ign2_status =0;
uint32_t dw_curTime;
uint32_t dw_relTime;
uint32_t dw_relTimeADC;
uint32_t dw_relTimeMsg;
uint8_t c_bmeStatus;                  //BME280 status flag
float d_initPress, d_initTemp;       //BME280 global variables
int i_imuStatus;                      //BNO055 status flag
char c_startChar = '$';
char c_datBegChar = '#';
char c_stopChar = '!';
String ac_dataPack;
/* Global Variables END */


void setup(void){
  /* Serial Monitoring Configuration BEGIN */
  Serial.begin(115200);
  while(!Serial) 
  {
    Serial.print("Başlatılamadı");
    delay(20);
  }

  v_sdcard_init();
  
  /* Telemetry UART Configuration BEGIN */
  RFD900A_SERIAL.begin(19200); // Initialize the RFD900A serial port with appropriate baud rate
  /* Telemetry UART Configuration END */

  /* GPS UART Configuration BEGIN */
  Serial2.begin(9600);
  /* GPS UART Configuration END */

  /*BME initilazing begin*/
  v_bme280_Init();
  /*BME initilazing end*/

  /*BNO055 initilazing begin*/
  v_bno055_init();
  /*BNO055 initilazing end*/

  
  v_first_ign_str();

  v_second_ign_str();
}

void loop(void){
  /*BME reading begin*/
  v_bme280_Read();
  /*BME reading end*/

  /*BNO055 reading begin*/
  v_bno055_Read();
  /*BNO055 reading end*/

  /* Battery Reading BEGIN */
  v_Bat_Read();
  /* Battery Reading END */

  /*Kalman Filtering BEGIN */
  v_kalmanFilt_Opr();
  /* Kalman Filtering END */
  
  v_ignition1();

  v_ignition2();

  GPS_GetInfo();

  /* Monitoring The Data BEGIN */
  //v_showReadings();
  /* Monitoring The Data END */

  /* Sending Message BEGIN */
  v_sendMessage();
  /* Sending Message END */

  /*Write data to SD Card BEGIN*/
  v_write_SDCard_Data();
  /*Write data to SD Card END*/
}

void v_sdcard_init(void){
    // SD kartı yeniden başlat
  if (!SD.begin(53)) {
    Serial.println("SD kart yeniden başlatılamadı!");
    return;
  }

  //Dosyayı aç
  myFile = SD.open("Roket.txt",FILE_WRITE);

}

void v_write_SDCard_Data(void){

  //Dosyayı aç
  myFile = SD.open("Roket.txt",FILE_WRITE);

  //Verileri dosyaya yaz.
  if(myFile){
    myFile.println(ac_dataPack);
    myFile.close();
  }else{
    Serial.println("Datalar kaydedilmedi.");
  }

  //Kaydedildikten sonra 250ms bekle
  delay(50);
}

void v_ErrorHandler(void)
{
  while(1)
  {
    //DO NOTHING
  }
}

// Initializes BME280
void v_bme280_Init(void)
{
  if (!bme.begin(0x77,&Wire)) 
  {
    v_ErrorHandler();
  }


  d_initTemp = bme.readTemperature();

  if(d_initTemp != 0){
    delay(d_initTemp);
    d_initPress = bme.readPressure()/100.0;
  }

}

// Read data from BME280
void v_bme280_Read(void)
{
  //Get Temparature
  s_controllerData.d_cdTemp = bme.readTemperature();

  //Get Pressure
  s_controllerData.d_cdPres = bme.readPressure();

  //Get altitude Sea level
  s_controllerData.d_cdSAlt = bme.readAltitude(k_SEALEVEL);
  
  //Get altitude relative altitude
  s_controllerData.d_cdRAlt = bme.readAltitude(d_initPress);

  //Get humidity
  s_controllerData.d_cdHumi = bme.readHumidity();
  
}

void v_bno055_init(void){
  if(!bno.begin()){
    Serial.print("No BNO055 detected");
    v_ErrorHandler();
  }
  delay(1000);
}

void v_bno055_Read(void){
  sensors_event_t accelerometerData,magnetometerData,gyroData,orientation;
  bno.getEvent(&orientation,Adafruit_BNO055::VECTOR_EULER);
  bno.getEvent(&accelerometerData, Adafruit_BNO055::VECTOR_ACCELEROMETER);
  bno.getEvent(&magnetometerData, Adafruit_BNO055::VECTOR_MAGNETOMETER);
  bno.getEvent(&gyroData,Adafruit_BNO055::VECTOR_GYROSCOPE);

  v_calculate_event(&orientation);
  v_calculate_event(&accelerometerData);
  v_calculate_event(&magnetometerData);
  v_calculate_event(&gyroData);
  
  uint8_t system, gyro, accel, mag = 0;
  bno.getCalibration(&system, &gyro, &accel, &mag);
}

void v_calculate_event(sensors_event_t *event){
  if(event->type == SENSOR_TYPE_ACCELEROMETER){
    s_controllerData.d_cdAccX = event->acceleration.x;
    s_controllerData.d_cdAccY = event->acceleration.y;
    s_controllerData.d_cdAccZ = event->acceleration.z;
  }
  else if(event->type == SENSOR_TYPE_GYROSCOPE){
    s_controllerData.d_cdGyrX = event->gyro.x;
    s_controllerData.d_cdGyrY = event->gyro.y;
    s_controllerData.d_cdGyrZ = event->gyro.z;
  }
  else if(event->type == SENSOR_TYPE_MAGNETIC_FIELD){
    s_controllerData.d_cdMagX = event->magnetic.x;
    s_controllerData.d_cdMagY = event->magnetic.y;
    s_controllerData.d_cdMagZ = event->magnetic.z;
  }
  else if(event->type == SENSOR_TYPE_ORIENTATION){
    s_controllerData.f_angleX = event->orientation.x;
    s_controllerData.f_angleY = event->orientation.y;
    s_controllerData.f_angleZ = event->orientation.z;
  }
}


// Prints all read data
void v_showReadings(void)
{
  dw_curTime = millis();
  if(dw_curTime >= dw_relTime){
    
    //BME280 datas
    Serial.print("Temperature = ");
    Serial.print(s_controllerData.d_cdTemp,2);
    Serial.println(" C");
    Serial.print("Pressure = ");
    Serial.print(s_controllerData.d_cdPres,2);
    Serial.println(" hPa");
    Serial.print("Sea Level Altitude = ");
    Serial.print(s_controllerData.d_cdSAlt,2);
    Serial.println(" m");
    Serial.print("Relative Altitude = ");
    Serial.print(s_controllerData.d_cdRAlt,2);
    Serial.println(" m");

    //BNO055 datas
    Serial.print("Acceleration X = ");
    Serial.print(s_controllerData.d_cdAccX,6);
    Serial.println(" m/s^2");
    Serial.print("Acceleration Y = ");
    Serial.print(s_controllerData.d_cdAccY,6);
    Serial.println(" m/s^2");
    Serial.print("Acceleration Z = ");
    Serial.print(s_controllerData.d_cdAccZ,6);
    Serial.println(" m/s^2");
    Serial.print("Gyro X = ");
    Serial.print(s_controllerData.d_cdGyrX,6);
    Serial.println(" radian");
    Serial.print("Gyro Y = ");
    Serial.print(s_controllerData.d_cdGyrY,6);
    Serial.println(" radian");
    Serial.print("Gyro Z = ");
    Serial.print(s_controllerData.d_cdGyrZ,6);
    Serial.println(" radian");
    Serial.print("Magneto X = ");
    Serial.print(s_controllerData.d_cdMagX,6);
    Serial.println(" uT");
    Serial.print("Magneto Y = ");
    Serial.print(s_controllerData.d_cdMagY,6);
    Serial.println(" uT");
    Serial.print("Magneto Z = ");
    Serial.print(s_controllerData.d_cdMagZ,6);
    Serial.println(" uT");   

    //Angles (yaw, pitch, roll)

    
    //GPS variables
    Serial.print("Lat = ");
    Serial.print(s_controllerData.d_cdLati,8);
    Serial.println("");
    Serial.print("Lon = ");
    Serial.print(s_controllerData.d_cdLong,8);
    Serial.println("");

    Serial.print("Filtered Sea Level Altitude = ");
    Serial.print(s_controllerData.d_cdFSAl,2);
    Serial.println(" m");
    Serial.print("Filtered Relative Altitude = ");
    Serial.print(s_controllerData.d_cdFRAl,2);
    Serial.println(" m");

    //Filtered Datas
    Serial.print("Filtered Acceleration X = ");
    Serial.print(s_controllerData.d_cdFAcX,6);
    Serial.println(" m/s^2");
    Serial.print("Filtered Acceleration Y = ");
    Serial.print(s_controllerData.d_cdFAcY,6);
    Serial.println(" m/s^2");
    Serial.print("Filtered Acceleration Z = ");
    Serial.print(s_controllerData.d_cdFAcZ,6);
    Serial.println(" m/s^2");
    Serial.print("Filtered Gyro X = ");
    Serial.print(s_controllerData.d_cdFGyX,6);
    Serial.println(" radian");
    Serial.print("Filtered Gyro Y = ");
    Serial.print(s_controllerData.d_cdFGyY,6);
    Serial.println(" radian");
    Serial.print("Filtered Gyro Z = ");
    Serial.print(s_controllerData.d_cdFGyZ,6);
    Serial.println(" radian");

    
    //BME280 datas
    RFD900A_SERIAL.print("Temperature = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdTemp,2);
    RFD900A_SERIAL.println(" C");
    RFD900A_SERIAL.print("Pressure = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdPres,2);
    RFD900A_SERIAL.println(" hPa");
    RFD900A_SERIAL.print("Sea Level Altitude = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdSAlt,2);
    RFD900A_SERIAL.println(" m");
    RFD900A_SERIAL.print("Relative Altitude = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdRAlt,2);
    RFD900A_SERIAL.println(" m");

    //BNO055 datas
    RFD900A_SERIAL.print("Acceleration X = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdAccX,6);
    RFD900A_SERIAL.println(" m/s^2");
    RFD900A_SERIAL.print("Acceleration Y = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdAccY,6);
    RFD900A_SERIAL.println(" m/s^2");
    RFD900A_SERIAL.print("Acceleration Z = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdAccZ,6);
    RFD900A_SERIAL.println(" m/s^2");
    RFD900A_SERIAL.print("Gyro X = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdGyrX,6);
    RFD900A_SERIAL.println(" radian");
    RFD900A_SERIAL.print("Gyro Y = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdGyrY,6);
    RFD900A_SERIAL.println(" radian");
    RFD900A_SERIAL.print("Gyro Z = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdGyrZ,6);
    RFD900A_SERIAL.println(" radian");
    RFD900A_SERIAL.print("Magneto X = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdMagX,6);
    RFD900A_SERIAL.println(" uT");
    RFD900A_SERIAL.print("Magneto Y = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdMagY,6);
    RFD900A_SERIAL.println(" uT");
    RFD900A_SERIAL.print("Magneto Z = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdMagZ,6);
    RFD900A_SERIAL.println(" uT");   

    //Angles (yaw, pitch, roll)

    
    //GPS variables
    RFD900A_SERIAL.print("Lat = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdLati,8);
    RFD900A_SERIAL.println("");
    RFD900A_SERIAL.print("Lon = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdLong,8);
    RFD900A_SERIAL.println("");

    RFD900A_SERIAL.print("Filtered Sea Level Altitude = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFSAl,2);
    RFD900A_SERIAL.println(" m");
    RFD900A_SERIAL.print("Filtered Relative Altitude = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFRAl,2);
    RFD900A_SERIAL.println(" m");

    RFD900A_SERIAL.print("Sattelite number value : ");
    RFD900A_SERIAL.print(s_controllerData.i_cdSatN);
    RFD900A_SERIAL.println(" ");


    //Filtered Datas
    RFD900A_SERIAL.print("Filtered Acceleration X = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFAcX,6);
    RFD900A_SERIAL.println(" m/s^2");
    RFD900A_SERIAL.print("Filtered Acceleration Y = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFAcY,6);
    RFD900A_SERIAL.println(" m/s^2");
    RFD900A_SERIAL.print("Filtered Acceleration Z = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFAcZ,6);
    RFD900A_SERIAL.println(" m/s^2");
    RFD900A_SERIAL.print("Filtered Gyro X = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFGyX,6);
    RFD900A_SERIAL.println(" radian");
    RFD900A_SERIAL.print("Filtered Gyro Y = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFGyY,6);
    RFD900A_SERIAL.println(" radian");
    RFD900A_SERIAL.print("Filtered Gyro Z = ");
    RFD900A_SERIAL.print(s_controllerData.d_cdFGyZ,6);
    RFD900A_SERIAL.println(" radian");



    //Serial.println(ac_dataPack);
    dw_relTime = dw_curTime + k_DELAY;
  }
   
}

void v_first_ign_str(void)
{
  digitalWrite(47, LOW);
}

void v_second_ign_str(void)
{
  digitalWrite(44, LOW);
}

void v_ignition1(void){

  if(s_controllerData.d_cdFRAl >= 5000.0f){
    if(abs(s_controllerData.f_angleZ) >=130){ //duruma göre X açısına da bakılabilir
      if(c_ign1_status ==0){
        c_ign1_status = 1;
        digitalWrite(47,HIGH); //Ignition 1 is happanned pin D46
        Serial.println("Birinci ayrılma gerçekleşti");        
      }

    }
  }
}

void v_ignition2(void){
  if(c_ign1_status == 1){

    if(s_controllerData.d_cdFRAl <= 500){

      if(c_ign2_status == 0){
          c_ign2_status = 1;
          digitalWrite(44,HIGH);
          Serial.println("İkinci ayrılma gerçekleşti"); //Ignition 2 is happanned pin D44

      }
    }
  }
}

void GPS_GetInfo(){
    while (Serial2.available() > 0)
      gps.encode(Serial2.read());

    if (gps.location.isUpdated()){
      //Latitude - Longitude
      s_controllerData.d_cdLati = gps.location.lat();
      s_controllerData.d_cdLong = gps.location.lng();
      //GPS Date  
      s_controllerData.d_cdDateYear = gps.date.year();
      s_controllerData.d_cdDateMonth = gps.date.month();
      s_controllerData.d_cdDateDay = gps.date.day();
      //GPS time 
      s_controllerData.d_cdTimeHour = gps.time.hour();
      s_controllerData.d_cdTimeMinute = gps.time.minute();
      s_controllerData.d_cdTimeSecond = gps.time.second();
      //Altitude
      s_controllerData.d_cdGAlt = gps.altitude.meters();
      //GPS speed
      s_controllerData.d_cdGSpd = gps.speed.kmph();
      //Number of satellite
      s_controllerData.i_cdSatN = gps.satellites.value();
  }

}

/* ADC Battery BEGIN */
void v_Bat_Read(void)
{
  dw_curTime = millis();
  if(dw_curTime >= dw_relTimeADC)
  {
  //uint16_t aw_temp[5];
  //uint16_t w_temp;
  //aw_temp[0] = analogRead(A1);
  //aw_temp[1] = analogRead(A1);
  //aw_temp[2] = analogRead(A1);
  //aw_temp[3] = analogRead(A1);
  //aw_temp[4] = analogRead(A1);
  /*16.8V Full -> 1.52V after divider*/
  /*14.4V Empty -> 1.30V after divider*/
  /*10 bit resolution 1024*/
  /*Full -> 300 */
  /*Empty -> 250*/
  /* differance 50*/
  //w_temp = aw_temp[0];
  //for(int i=0 ; i<5 ; i++)
  //{
  //  if(aw_temp[i] < w_temp)
  //  {
  //    w_temp = aw_temp[i];
  //  }
  //}
  //if(w_temp >= 250)
  //{
  //  w_temp = (300 - w_temp)*2;
  //}
  //else
  //{
  //  w_temp = 0;
  //}
  s_controllerData.i_cdBatS = 0;

  dw_relTimeADC = dw_curTime + k_ADCBATDELAY;
  }
}
/* ADC Battery END */

void v_kalmanFilt_Opr(void)
{
  s_controllerData.d_cdFRAl = relAltiKalmanFilter.updateEstimate(s_controllerData.d_cdRAlt);
  s_controllerData.d_cdFSAl = seaAltiKalmanFilter.updateEstimate(s_controllerData.d_cdSAlt);

  s_controllerData.d_cdFAcX = accXKalmanFilter.updateEstimate(s_controllerData.d_cdAccX);
  s_controllerData.d_cdFAcY = accYKalmanFilter.updateEstimate(s_controllerData.d_cdAccY);
  s_controllerData.d_cdFAcZ = accZKalmanFilter.updateEstimate(s_controllerData.d_cdAccZ);

  s_controllerData.d_cdFGyX = gyrXKalmanFilter.updateEstimate(s_controllerData.d_cdGyrX);
  s_controllerData.d_cdFGyY = gyrYKalmanFilter.updateEstimate(s_controllerData.d_cdGyrY);
  s_controllerData.d_cdFGyZ = gyrZKalmanFilter.updateEstimate(s_controllerData.d_cdGyrZ);
}

void v_createData_Pack(void){

  String ac_Temp = String(s_controllerData.d_cdTemp,2);
  String ac_TempPack = c_datBegChar + ac_Temp;

  String ac_Humi = String(s_controllerData.d_cdHumi,0);
  String ac_HumiPack = c_datBegChar + ac_Humi;

  String ac_Pres = String(s_controllerData.d_cdPres,2);
  String ac_PresPack = c_datBegChar + ac_Pres;

  String ac_FRAl = String(s_controllerData.d_cdFRAl,2);
  String ac_FRAlPack = c_datBegChar + ac_FRAl;

  String ac_FSAk = String(s_controllerData.d_cdFSAl,2);
  String ac_FSAkPack = c_datBegChar + ac_FSAk;

  String ac_FAcX = String(s_controllerData.d_cdFAcX,2);
  String ac_FAcXPack = c_datBegChar + ac_FAcX;

  String ac_FAcY = String(s_controllerData.d_cdFAcY,2);
  String ac_FAcYPack = c_datBegChar + ac_FAcY;

  String ac_FAcZ = String(s_controllerData.d_cdFAcZ,2);
  String ac_FAcZPack = c_datBegChar + ac_FAcZ;

  String ac_FGyX = String(s_controllerData.d_cdFGyX,6);
  String ac_FGyXPack = c_datBegChar + ac_FGyX;

  String ac_FGyY = String(s_controllerData.d_cdFGyY,6);
  String ac_FGyYPack = c_datBegChar + ac_FGyY;

  String ac_FGyZ = String(s_controllerData.d_cdFGyZ,6);
  String ac_FGyZPack = c_datBegChar + ac_FGyZ;

  String ac_AngX = String(s_controllerData.f_angleX,2);
  String ac_AngXPack = c_datBegChar + ac_AngX;

  String ac_AngY = String(s_controllerData.f_angleY,2);
  String ac_AngYPack = c_datBegChar + ac_AngY;

  String ac_AngZ = String(s_controllerData.f_angleZ,2);
  String ac_AngZPack = c_datBegChar + ac_AngZ;

  String ac_Lati = String(s_controllerData.d_cdLati,8);
  String ac_LatiPack = c_datBegChar + ac_Lati;

  String ac_Long = String(s_controllerData.d_cdLong,8);
  String ac_LongPack = c_datBegChar + ac_Long;

  String ac_GAlt = String(s_controllerData.d_cdGAlt);
  String ac_GAltPack = c_datBegChar + ac_GAlt;

  String ac_BatS = String(s_controllerData.i_cdBatS);
  String ac_BatSPack = c_datBegChar + ac_BatS;
  
  String ac_IgnSPack = c_datBegChar + String(c_ign1_status) + c_datBegChar + String(c_ign2_status);

  ac_dataPack = c_startChar + ac_TempPack + ac_HumiPack + ac_PresPack + ac_FRAlPack + ac_FSAkPack
                + ac_FAcXPack + ac_FAcYPack + ac_FAcZPack + ac_FGyXPack
                + ac_FGyYPack + ac_FGyZPack + ac_AngXPack + ac_AngYPack + ac_AngZPack  
                + ac_LatiPack + ac_LongPack + ac_GAltPack
                + ac_IgnSPack + ac_BatSPack + c_stopChar;

}

void v_sendMessage(void)
{
  dw_curTime = millis();
  if(dw_curTime >= dw_relTimeMsg)
  {
    v_createData_Pack();
    //Serail1.print for sending the data pack with telemetry
    RFD900A_SERIAL.println(ac_dataPack);
    dw_relTimeMsg = dw_curTime + k_DELAY;
  }
}