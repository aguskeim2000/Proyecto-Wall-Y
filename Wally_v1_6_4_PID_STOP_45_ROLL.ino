/*
  Wally v1.6.4 - PARADA PID confirmada, corte ROLL +/-45 grados + CONDUCCION MANUAL:
  DFPlayer: seleccion TF, conteos SD total (0x48) y carpeta 01 (0x4E),
  prueba /mp3/0001.mp3 (0x12), errores microSD en UART; no lee nombres ni audio fisico.
   MPU + RCWL-9610A + SG90 + DFPlayer + TB6612FNG.
  Distancia real en cm en el telefono (GPIO TRIG/ECHO).
  Compatible con ESP32 DevKit clasica usando Arduino-ESP32.
  Librerias incluidas: WiFi.h, WebServer.h, Wire.h (DFPlayer por UART, sin biblioteca externa)

  MPU: VCC 3V3, GND GND, SDA GPIO21, SCL GPIO22, AD0 GND.
  RCWL-9610A: VCC 3V3, GND GND, TRIG GPIO18, ECHO GPIO19.
  DFPlayer Mini: VCC 5V regulados, GND comun, RX desde GPIO14 por 1k, TX a GPIO13.
  Altavoz 8 ohm 0.5W SPK1/SPK2. microSD FAT32 <=32GB: /01/001.mp3 o /mp3/0001.mp3 (rutas diferentes).
  SG90: naranja/amarillo (senal) GPIO23; rojo 5V regulados EXTERNOS; marron GND comun.
  En el RCWL-9610A deben estar abiertos los puentes M1 y M2
  (modo GPIO TRIG/ECHO, no I2C ni UART).

  STBY en LOW al detener: el driver queda deshabilitado. Tras PARADA, control manual requiere re-habilitarse. PWM A/B 0..255.
  PID de equilibrio de 100 Hz sobre ROLL (giroscopio X) por defecto; Kp/Ki/Kd ajustables por WiFi.
  Durante el PID, flechas arriba/abajo ajustan suavemente el angulo objetivo,
  flechas izquierda/derecha mezclan PWM diferencial para girar.
  Al soltar flechas, PID permanece activo y retorna a objetivo vertical.
  Las ordenes manuales caducan tras 400 ms sin nuevas tramas Wi-Fi.
  Solo se activa desde la app. Al encender, motores detenidos.
  No asegura equilibrio fisico sin ajustar ganancias, sentido de motores y orientacion MPU.
  Antes de colocar el robot en el suelo verifica el sentido de giro y la orientacion del MPU.
  SEGURIDAD: primeras pruebas con ruedas levantadas; parada por inclinacion de +/-45 grados,
  lecturas IMU perdidas y orden PARADA. Calibrar en pose vertical de equilibrio.
  ANGULO, GIRO y DISTANCIA son REALES si hay lectura valida.
  No se simula el MPU ni la distancia. Los valores de PWM indicados son ordenes de salida.
  Si el ultrasónico no recibe eco, se muestra -- y no 0 cm.
  SERVO: NO inicializa LEDC hasta una orden manual/aleatoria desde el telefono.
  Desde el telefono: Centrar 90, manual, aleatorio o apagar senal PWM.
  IMPORTANTE: apagar PWM NO desconecta los 5 V fisicos del servo.
  El angulo mostrado es el ORDENADO, no una medicion de posicion real.

  1. Instala "esp32 by Espressif Systems" en Arduino IDE.
  2. Selecciona la placa ESP32 Dev Module (si aplica a tu placa).
  3. Carga este programa con un cable USB de datos.
  4. Conecta el telefono a la red Wally-ESP32.
  5. Abre http://192.168.4.1 en el navegador.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>
#include <esp_arduino_version.h>

const char* AP_NAME = "Wally-ESP32";
const char* AP_PASSWORD = "Arturitu";  // Cambiar antes de usar fuera de casa.
WebServer server(80);

// ---- DFPlayer Mini por UART2 (sin bibliotecas externas) ----
// GPIO14 (TX ESP32) -- resistencia 1k -- RX DFPlayer
// GPIO13 (RX ESP32) ------------------- TX DFPlayer
// VCC DFPlayer: 5 V REGULADOS, GND comun. Parlante entre SPK1 y SPK2.
// Las pistas detectables van en /01/001.mp3 ... /01/255.mp3 (microSD FAT32).
HardwareSerial mp3Serial(2);
constexpr int MP3_RX_ESP = 13;
constexpr int MP3_TX_ESP = 14;
constexpr uint8_t MP3_VOLUME_MAX = 30; // ATENCION: 30 puede danar un altavoz de 0,5 W
bool mp3Initialized = false;
uint8_t mp3Volume = 8; // Volumen moderado de diagnostico; evitar valores altos con parlante 0,5 W
uint16_t mp3Track = 1;
uint16_t mp3AlertTrack = 2; // /01/002.mp3 por defecto
bool proximityAlertArmed = true; // usado ahora como indicación de proximidad confirmada
uint32_t mp3LastAlertMs = 0;
constexpr uint32_t MP3_ALERT_REPEAT_MS = 5000UL; // repetir cada 5 s si sigue a menos de 10 cm
uint8_t proximityNearCount = 0;
uint8_t proximityFarCount = 0;
constexpr float MP3_TRIGGER_CM = 10.0f;
constexpr float MP3_REARM_CM = 13.0f;
String mp3Action = "Sin reproducir";
uint32_t mp3BootMs = 0;
int16_t mp3FolderCount = -1; // -1 = sin respuesta, no afirmar que hay cero pistas
int32_t mp3TotalCount = -1; // 0x48: total de ficheros de audio en la microSD (-1 = desconocido)
uint16_t mp3PlaybackStatus = 0xFFFF; // 0x42: 0x0200/01/02 TF (stop/play/pause) si compatible
bool mp3CardOnlineEvent = false;
bool mp3SdReadFailure = false; // error 0x40, codigo 8 (fallo de lectura de SD)
uint32_t mp3StartupScanAtMs = 0; // permite que el DFPlayer monte la tarjeta antes de consultar
bool mp3HasResponse = false;
uint32_t mp3LastRxMs = 0;
uint32_t mp3LastCommandMs = 0;
uint32_t mp3FramesOk = 0;
uint32_t mp3FramesInvalid = 0;
int mp3ErrorCode = -1;
uint8_t mp3LastResponseCmd = 0;
bool mp3CardPresentEvent = false;
bool mp3CardAbsentEvent = false;
String mp3DiagMessage = "Esperando respuesta UART del DFPlayer";
uint32_t mp3ScanSentMs = 0;
uint8_t mp3RxFrame[10];
uint8_t mp3RxPos = 0;
void mp3Send(uint8_t cmd, uint16_t param = 0);
void mp3RequestTracks() {
  if (!mp3Initialized) return;
  mp3FolderCount=-1;
  mp3TotalCount=-1;
  mp3PlaybackStatus=0xFFFF;
  mp3ScanSentMs=millis();
  // Contadores independientes: 0x48 para la tarjeta completa; 0x4E para /01.
  // No confundir que /01 no exista con que la tarjeta microSD este ausente.
  mp3Send(0x48, 0);
  mp3Send(0x4E, 1);
  mp3Send(0x42, 0); // Estado del reproductor/fuente actual, segun clon.
}
void mp3PlayTrack(uint16_t track) {
  // DFPlayer playFolder: /01/001.mp3 .. /01/255.mp3
  mp3Send(0x0F, (uint16_t)((1 << 8) | (track & 255)));
}
void mp3PlayMp3Folder(uint16_t track) {
  // DFPlayer playMp3Folder: /mp3/0001.mp3 .. /mp3/9999.mp3 (0x12).
  mp3Send(0x12, track);
}
String mp3ErrorText(int code) {
  switch(code) {
    case 1: return "modulo ocupado/inicializando";
    case 2: return "modulo en reposo";
    case 3: return "orden UART incompleta";
    case 4: return "checksum de orden incorrecto";
    case 5: return "pista o carpeta fuera de rango";
    case 6: return "pista no encontrada";
    case 8: return "FALLO DE LECTURA DE MICROSD (revisar FAT32, contactos y alimentacion)";
    default: return "no identificado";
  }
}

// Trama DFPlayer de 10 bytes; checksum = complemento a dos de bytes 1..6.
// Cola de comandos para evitar enviar varias ordenes UART en el mismo instante.
struct Mp3Pending { uint8_t cmd; uint16_t param; };
Mp3Pending mp3Queue[16];
uint8_t mp3Head=0,mp3Tail=0;
uint32_t mp3LastTxMs=0;
void mp3ProcessTx(){
  if(mp3Head==mp3Tail) return;
  if(mp3LastTxMs!=0 && millis()-mp3LastTxMs<180UL) return;
  const Mp3Pending packet=mp3Queue[mp3Tail];
  mp3Tail=(mp3Tail+1)%16;
  const uint8_t cmd=packet.cmd;
  const uint16_t param=packet.param;
  const uint8_t hi = (uint8_t)(param >> 8);
  const uint8_t lo = (uint8_t)(param & 0xff);
  const uint16_t sum = (uint16_t)(0xFF + 0x06 + cmd + 0x00 + hi + lo);
  const uint16_t checksum = (uint16_t)(0 - sum);
  const uint8_t frame[10] = {0x7E, 0xFF, 0x06, cmd, 0x00, hi, lo,
                             (uint8_t)(checksum >> 8), (uint8_t)checksum, 0xEF};
  const size_t sent = mp3Serial.write(frame, sizeof(frame));
  Serial.printf("[DFPLAYER TX] cmd=0x%02X param=%u bytes=%u\n",
                cmd, (unsigned)param, (unsigned)sent);
  if (sent != sizeof(frame)) Serial.println("[DFPLAYER ERROR] UART envio incompleto");
  mp3LastCommandMs=millis();
  mp3LastTxMs=millis();
}
void mp3Send(uint8_t cmd, uint16_t param) {
  const uint8_t next=(mp3Head+1)%16;
  if(next==mp3Tail){
    Serial.println("[MP3] Cola llena: orden descartada");
    mp3DiagMessage="Cola UART llena";
    return;
  }
  mp3Queue[mp3Head]={cmd,param};
  mp3Head=next;
}

void mp3Update() {
  if (!mp3Initialized && millis()-mp3BootMs >= 3500UL) {
    // Dar tiempo al lector a montar la SD. La cola deja >=180 ms entre ordenes.
    mp3Initialized=true; // UART configurada != tarjeta reconocida
    mp3Send(0x09, 0x0002); // seleccionar dispositivo TF/microSD
    mp3Send(0x06, mp3Volume);
    mp3StartupScanAtMs=millis()+1200UL; // consultar DESPUES de cambiar de fuente
    Serial.println("[MP3] Fuente TF solicitada. Esperando montaje microSD para leer archivos...");
  }
  if (mp3Initialized && mp3StartupScanAtMs &&
      (int32_t)(millis()-mp3StartupScanAtMs)>=0) {
    mp3StartupScanAtMs=0;
    mp3RequestTracks();
    Serial.println("[MP3] Escaneo: 0x48 total SD + 0x4E carpeta /01 + 0x42 estado TF");
  }
  mp3ProcessTx();
  // Parser no bloqueante de tramas DFPlayer de 10 bytes con checksum.
  while (mp3Serial.available()) {
    uint8_t b=(uint8_t)mp3Serial.read();
    if (mp3RxPos==0 && b!=0x7E) continue;
    mp3RxFrame[mp3RxPos++]=b;
    if (mp3RxPos==2 && b!=0xFF) {mp3RxPos=0;continue;}
    if (mp3RxPos==3 && b!=0x06) {mp3RxPos=0;continue;}
    if (mp3RxPos==10) {
      uint16_t total=0;
      for (int i=1;i<=6;i++) total += mp3RxFrame[i];
      uint16_t expected=(uint16_t)(0-total);
      uint16_t given=((uint16_t)mp3RxFrame[7]<<8)|mp3RxFrame[8];
      if (mp3RxFrame[9]==0xEF && expected==given) {
        uint8_t cmd=mp3RxFrame[3];
        uint16_t value=((uint16_t)mp3RxFrame[5]<<8)|mp3RxFrame[6];
        mp3HasResponse=true; mp3LastRxMs=millis(); mp3FramesOk++;
        mp3LastResponseCmd=cmd;
        if(cmd==0x3A || cmd==0x3C) {
          mp3CardPresentEvent=true; mp3CardOnlineEvent=(cmd==0x3C);
          mp3CardAbsentEvent=false; mp3SdReadFailure=false;
        }
        if(cmd==0x3B) {
          mp3CardAbsentEvent=true; mp3CardPresentEvent=false;
          mp3CardOnlineEvent=false; mp3TotalCount=-1; mp3FolderCount=-1;
        }
        if(cmd==0x3F) { // normalmente es evento espontaneo de arranque, NO consulta
          if(value & 0x0002) {mp3CardOnlineEvent=true;mp3CardAbsentEvent=false;}
        }
        if(cmd==0x48 && mp3ScanSentMs!=0) {
          mp3TotalCount=value;
          mp3SdReadFailure=false;
          Serial.printf("[MP3 MICROSD] Total informado: %ld archivos de audio\n",(long)mp3TotalCount);
        }
        if(cmd==0x4E && mp3ScanSentMs!=0) {
          mp3FolderCount=(value<=255)?(int16_t)value:-1;
          Serial.printf("[MP3 MICROSD] Carpeta /01: %d archivos (no lista nombres)\n",mp3FolderCount);
        }
        if(cmd==0x42) {
          mp3PlaybackStatus=value;
          Serial.printf("[MP3 MICROSD] Estado fuente/reproduccion: 0x%04X\n",value);
        }
        if(cmd==0x40) {
          mp3ErrorCode=value;
          if (value==8) mp3SdReadFailure=true;
          mp3DiagMessage="Error " + String(value) + ": " + mp3ErrorText(value);
          Serial.printf("[MP3 ERROR] Codigo %u: %s\n",value,mp3ErrorText(value).c_str());
        } else if(cmd==0x48 || cmd==0x4E || cmd==0x42) {
          mp3DiagMessage="Respuesta microSD cmd=0x" + String(cmd,HEX) + " valor=" + String(value);
        } else {
          mp3DiagMessage="Respuesta DFPlayer (cmd 0x" + String(cmd,HEX) + ")";
        }
        Serial.printf("[MP3 RX] cmd=0x%02X valor=%u\n",cmd,value);
      }
      else {mp3FramesInvalid++; Serial.println("[MP3] Trama UART invalida (checksum o terminador)");}
      mp3RxPos=0;
    }
  }
}

// Alerta repetitiva: tras 2 lecturas consecutivas <10 cm, reproduce
// /01/NNN.mp3 y vuelve a enviarla cada 5 s MIENTRAS haya medidas validas
// recientes inferiores a 10 cm. Dos lecturas >=10 cm reinician el ciclo.
// No depende de que el objeto se aleje a 13 cm para reactivarse.
void updateProximityAudio(float cm) {
  if (cm < MP3_TRIGGER_CM) {
    proximityNearCount = (uint8_t)min(2, (int)proximityNearCount + 1);
    proximityFarCount = 0;
    proximityAlertArmed = false;
    const uint32_t now = millis();
    if (proximityNearCount >= 2 && mp3Initialized &&
        (mp3LastAlertMs == 0 || (uint32_t)(now - mp3LastAlertMs) >= MP3_ALERT_REPEAT_MS)) {
      mp3LastAlertMs = now;
      mp3PlayTrack(mp3AlertTrack);
      mp3Action = "Alerta repetida: pista " + String(mp3AlertTrack);
      Serial.printf("[ALERTA] %.1f cm: /01/%03u.mp3 (cada 5 s)\n", cm, mp3AlertTrack);
    }
  } else {
    proximityNearCount = 0;
    proximityFarCount = 0;
    proximityAlertArmed = true;
    mp3LastAlertMs = 0;
  }
}

// ---- TB6612FNG: PWM actualizado a GPIO33 y GPIO17 (verificar cableado) ----
constexpr uint8_t MOTOR_PWMA=33, MOTOR_PWMB=17, MOTOR_STBY=16;
constexpr uint8_t MOTOR_AIN1=25, MOTOR_AIN2=26;
constexpr uint8_t MOTOR_BIN1=27, MOTOR_BIN2=32;
constexpr uint8_t MOTOR_PWM_CHANNEL_A=4, MOTOR_PWM_CHANNEL_B=5;
uint8_t motorPwmSettingA=90, motorPwmSettingB=90; // valores configurables 0..255
constexpr uint32_t MOTOR_TIMEOUT_MS=400;
bool motorPwmReady=false;
bool motorArmed=false; // se habilita automaticamente al finalizar setup()
uint32_t motorPulseEndMs=0; // final de prueba breve disparada con un toque
uint8_t motorLeftPwm=0, motorRightPwm=0;

void setMotorPwm(uint8_t l, uint8_t r) {
  motorLeftPwm=l; motorRightPwm=r;
  if(!motorPwmReady) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PWMA,l); ledcWrite(MOTOR_PWMB,r);
#else
  ledcWrite(MOTOR_PWM_CHANNEL_A,l);ledcWrite(MOTOR_PWM_CHANNEL_B,r);
#endif
}
void stopMotorHardware(){
  setMotorPwm(0,0);
  digitalWrite(MOTOR_AIN1,LOW);digitalWrite(MOTOR_AIN2,LOW);
  digitalWrite(MOTOR_BIN1,LOW);digitalWrite(MOTOR_BIN2,LOW);
  digitalWrite(MOTOR_STBY,LOW); // fallo seguro: driver deshabilitado hasta nuevo comando valido
}
void initializeMotors(){
  pinMode(MOTOR_STBY,OUTPUT);digitalWrite(MOTOR_STBY,LOW);
  pinMode(MOTOR_AIN1,OUTPUT);pinMode(MOTOR_AIN2,OUTPUT);
  pinMode(MOTOR_BIN1,OUTPUT);pinMode(MOTOR_BIN2,OUTPUT);
  // poner PWMA/PWMB bajo PWM, sin girar los motores al iniciar
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  const bool okA=ledcAttach(MOTOR_PWMA,1200,8);
  const bool okB=ledcAttach(MOTOR_PWMB,1200,8);
  motorPwmReady=okA&&okB;
#else
  const bool okA=ledcSetup(MOTOR_PWM_CHANNEL_A,1200,8)>0;
  const bool okB=ledcSetup(MOTOR_PWM_CHANNEL_B,1200,8)>0;
  if(okA)ledcAttachPin(MOTOR_PWMA,MOTOR_PWM_CHANNEL_A);
  if(okB)ledcAttachPin(MOTOR_PWMB,MOTOR_PWM_CHANNEL_B);
  motorPwmReady=okA&&okB;
#endif
  stopMotorHardware();
  Serial.printf("[TB6612] PWMA=%d PWMB=%d STBY=%d AIN1=%d AIN2=%d BIN1=%d BIN2=%d. Motores inicializados con STBY LOW y PWM 0.\n",MOTOR_PWMA,MOTOR_PWMB,MOTOR_STBY,MOTOR_AIN1,MOTOR_AIN2,MOTOR_BIN1,MOTOR_BIN2);
}
void updateMotorHardware(); // implementada tras estados de interfaz

// Estados de INTERFAZ: no conectados aun a los actuadores.
String operationMode = "reposo";     // reposo, manual, linea, explorar
String movement = "detenido";        // movimiento manual o sentido mostrado en telemetria
bool balanceEnabled = false; // PID desactivado por defecto; requiere boton ACTIVAR
bool tiltUseRoll = true;  // ROLL por defecto: giro X. Puede seleccionarse Pitch desde la web.
bool tiltInvertDirection = false; // invertir signo del eje de inclinacion seleccionado
float pidTargetDeg = 0.0f;  // posicion vertical objetivo, relativa al cero calibrado
float pidKp = 10.0f;       // PWM por grado. VALOR INICIAL SOLO PARA ENSAYOS
float pidKi = 0.0f;        // PWM/(grado*s); empezar con Ki=0
float pidKd = 0.8f;        // PWM/(grado/s); derivada directamente del giróscopo
uint8_t pidMinPwm = 0;    // superar zona muerta, si hace falta, despues de probar
uint8_t pidMaxPwm = 120;  // limitacion conservadora; se puede ajustar desde la app
constexpr float PID_MAX_TILT_DEG = 45.0f; // corte automatico +/-45 grados de ROLL relativo a la vertical calibrada
constexpr float PID_ARM_MAX_TILT_DEG = 8.0f;
constexpr uint32_t PID_IMU_STALE_MS = 100UL; // fallo de sensor: desactivar inmediatamente
constexpr int PID_PWM_MAX_STEP = 25; // limita cambio de PWM por muestra (~10 ms)
// Una peticion HTTP puede retrasar UNA muestra. No desarmar por un solo retraso:
// soltar PWM durante esa muestra; 4 retrasos consecutivos implican fallo del control.
constexpr float PID_SAMPLE_GAP_LIMIT_S = 0.050f;
// Ante una muestra retrasada, se pone PWM a cero sin desarmar el PID.
// La perdida real de datos sigue protegida por PID_IMU_STALE_MS.
uint8_t pidSlowSamples = 0; // contador informativo, no desarma por retrasos aislados
uint32_t pidCycles = 0;
float pidIntegral = 0.0f;
float pidOutput = 0.0f;
float pidError = 0.0f;
float pidRate = 0.0f;
uint32_t pidLastSampleUs = 0;
uint32_t pidSeenSampleNumber = 0;
// Ajustes de conduccion. Son referencias al PID, no comandos PWM abiertos.
float driveLeanDeg = 1.0f;          // +/- grados solicitados al pulsar arriba/abajo
uint8_t driveTurnPwm = 12;         // mezcla diferencial al girar
bool driveInvertForward = false;   // invertir el sentido de avance, independiente de la correccion
bool driveInvertTurn = false;      // invertir izquierda/derecha segun conexion de motores
constexpr float DRIVE_TILT_SLEW_DEG_S = 6.0f; // rampa del objetivo angular
constexpr int DRIVE_TURN_PWM_STEP = 6;        // rampa de giro, unidades/iteracion (~10 ms)
String driveCommand = "detenido";
float driveTiltAppliedDeg = 0.0f;
int driveTurnAppliedPwm = 0;
int pidPrevLeftSignedPwm = 0;
int pidPrevRightSignedPwm = 0;
String autoState = "PID desactivado";
void resetPID(){
  pidIntegral=0;pidOutput=0;pidError=0;pidRate=0;
  pidLastSampleUs=0;
  pidSlowSamples=0;pidCycles=0;
  pidPrevLeftSignedPwm=0;pidPrevRightSignedPwm=0;
  driveTiltAppliedDeg=0;driveTurnAppliedPwm=0;
  driveCommand="detenido";
}
void stopPID(const String& reason){
  balanceEnabled=false;
  resetPID();
  movement="detenido";
  motorPulseEndMs=0;
  autoState=reason;
  stopMotorHardware();
}
// PARADA ENCLAVADA: no permite que solicitudes de movimiento pendientes
// reactiven los motores; requieren una nueva activacion PID o habilitar manual.
void latchMotorStop(const String& reason){
  motorArmed=false;
  stopPID(reason);
  operationMode="reposo";
  stopMotorHardware();
}

// Servo SG90 con PWM por hardware (sin instalar bibliotecas externas).
// GPIO23 no interfiere con I2C (21/22) ni ultrasonico (18/19).
constexpr uint8_t SERVO_PIN = 23;
constexpr uint32_t SERVO_FREQUENCY_HZ = 50;
constexpr uint8_t SERVO_PWM_BITS = 16;
constexpr uint16_t SERVO_MIN_PULSE_US = 1000; // rango conservador para prueba
constexpr uint16_t SERVO_MAX_PULSE_US = 2000; // evita forzar extremos de SG90
constexpr int SERVO_MANUAL_MIN = 10; // extremos restringidos para proteger topes
constexpr int SERVO_MANUAL_MAX = 170;
constexpr int SERVO_RANDOM_MIN = 20;
constexpr int SERVO_RANDOM_MAX = 160;
constexpr uint32_t SERVO_STEP_PERIOD_MS = 20;
constexpr int SERVO_STEP_DEG = 2; // transicion suave: hasta 2 grados / 20 ms
#if ESP_ARDUINO_VERSION_MAJOR < 3
constexpr uint8_t SERVO_LEDC_CHANNEL = 6; // API antigua: reservar este canal
#endif
bool servoReady = false;
bool servoOutputEnabled = false; // Sin pulsos en el arranque.
int servoTarget = 90;
int servoApplied = 90; // posicion enviada, NO retroalimentacion fisica
bool servoRandom = false;
uint32_t servoLastStepMs = 0;
uint32_t servoNextRandomMs = 0;

void writeServoPosition(int degrees) {
  if (!servoReady || !servoOutputEnabled) return;
  degrees = constrain(degrees, 0, 180);
  const uint32_t pulseUs = SERVO_MIN_PULSE_US +
    ((uint32_t)degrees * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180UL;
  // 50 Hz -> periodo 20 000 us. Duty de 16 bits: 0..65535.
  const uint32_t duty = (pulseUs * 65535UL + 10000UL) / 20000UL;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_LEDC_CHANNEL, duty);
#endif
}

void servoPwmEnable(bool enable) {
  if (!servoReady) return;
  servoOutputEnabled = enable;
  if (enable) {
    writeServoPosition(servoApplied);
    servoLastStepMs = millis();
    Serial.println("[SERVO] Senal PWM habilitada por orden del telefono.");
  } else {
    // Duty 0: dejamos de enviar pulsos de posicion. El cable rojo
    // sigue alimentando el servo: NO es un corte electrico.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(SERVO_PIN, 0);
#else
    ledcWrite(SERVO_LEDC_CHANNEL, 0);
#endif
    Serial.println("[SERVO] Senal PWM apagada; servo aun puede recibir 5V.");
  }
}

void initializeServo() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  servoReady = ledcAttach(SERVO_PIN, SERVO_FREQUENCY_HZ, SERVO_PWM_BITS);
#else
  const double freq = ledcSetup(SERVO_LEDC_CHANNEL, SERVO_FREQUENCY_HZ, SERVO_PWM_BITS);
  if (freq > 0.0) {
    ledcAttachPin(SERVO_PIN, SERVO_LEDC_CHANNEL);
    servoReady = true;
  }
#endif
  if (servoReady) {
    servoTarget = servoApplied = 90;
    servoPwmEnable(false);
    Serial.println("SG90: configurado tras pulsar control del telefono; senal apagada.");
  } else {
    Serial.println("ERROR: no se pudo configurar PWM del servo en GPIO23.");
  }
}

void updateServo() {
  if (!servoReady || !servoOutputEnabled) return;
  const uint32_t now = millis();
  if (servoRandom && (int32_t)(now - servoNextRandomMs) >= 0) {
    servoTarget = (int)random(SERVO_RANDOM_MIN, SERVO_RANDOM_MAX + 1);
    servoNextRandomMs = now + (uint32_t)random(2000, 3601);
    Serial.printf("[SERVO] Aleatorio: nuevo objetivo %d grados\n", servoTarget);
  }
  if ((uint32_t)(now - servoLastStepMs) >= SERVO_STEP_PERIOD_MS) {
    servoLastStepMs = now;
    const int previousPosition = servoApplied;
    if (servoApplied < servoTarget) servoApplied = min(servoTarget, servoApplied + SERVO_STEP_DEG);
    else if (servoApplied > servoTarget) servoApplied = max(servoTarget, servoApplied - SERVO_STEP_DEG);
    if (servoApplied != previousPosition) {
      writeServoPosition(servoApplied);
    }
  }
}

String lastEvent = "Panel listo";
unsigned long lastMoveMessage = 0;

void updateMotorHardware(){
  if(balanceEnabled) return; // PID escribe PWM/direccion directamente, no sobreescribirlo
  const bool pulseActive = motorPulseEndMs != 0 && (int32_t)(motorPulseEndMs - millis()) > 0;
  const bool holdActive = (millis()-lastMoveMessage <= MOTOR_TIMEOUT_MS);
  if(!pulseActive && motorPulseEndMs != 0) {motorPulseEndMs=0;movement="detenido";}
  if(!motorArmed || !motorPwmReady || movement=="detenido" || (!pulseActive && !holdActive)){
    if(!pulseActive && !holdActive) movement="detenido";
    stopMotorHardware();return;
  }
  int left=0,right=0;
  if(movement=="adelante"){left=1;right=1;}
  else if(movement=="atras"){left=-1;right=-1;}
  else if(movement=="izquierda"){left=-1;right=1;}
  else if(movement=="derecha"){left=1;right=-1;}
  else if(movement=="soloA"){left=1;right=0;}
  else if(movement=="soloB"){left=0;right=1;}
  else {stopMotorHardware();return;}
  digitalWrite(MOTOR_STBY,HIGH);
  digitalWrite(MOTOR_AIN1,left>0?HIGH:LOW);
  digitalWrite(MOTOR_AIN2,left<0?HIGH:LOW);
  digitalWrite(MOTOR_BIN1,right>0?HIGH:LOW);
  digitalWrite(MOTOR_BIN2,right<0?HIGH:LOW);
  setMotorPwm(left!=0?motorPwmSettingA:0,right!=0?motorPwmSettingB:0);
}



// ------- MPU-6050 / MPU-6500 / MPU-9250 / MPU-9255 -------
// Accel +/- 2 g, giro +/- 250 grados/s: mismas escalas en estos modelos.
constexpr uint8_t MPU_ADDR = 0x68; // AD0 conectado a GND
constexpr int MPU_SDA = 21;
constexpr int MPU_SCL = 22;
constexpr uint32_t IMU_PERIOD_US = 10000; // 100 Hz
constexpr uint16_t CAL_SAMPLES = 200;       // 2 s quieto

bool imuOnline = false, imuCalibrated = false, imuCalibrating = false;
uint8_t imuWho = 0;
String imuModel = "Sin detectar";
unsigned long lastImuProbeMs = 0;
uint32_t lastImuUs = 0;
uint8_t imuReadErrors = 0;
uint16_t calibN = 0;
float sumGx=0, sumGy=0, sumGz=0;
float sumAx=0, sumAy=0, sumAz=0;
float biasGx=0, biasGy=0, biasGz=0;
float zeroPitch=0, zeroRoll=0;
float filteredPitch=0, filteredRoll=0;
float ax=0, ay=0, az=0;      // aceleracion en g
float gx=0, gy=0, gz=0;      // velocidad angular compensada, en grados/s
float pitch=0, roll=0;       // angulos respecto a pose de calibracion
uint32_t imuSampleNumber = 0; // incrementa solo tras una lectura calibrada y valida
uint32_t imuLastGoodMs = 0;

// -------- Sensor ultrasonico RCWL-9610A, GPIO TRIG / ECHO --------
// Medicion no bloqueante: interrupcion en ECHO. No usamos pulseIn(),
// para que el programa siga atendiendo el MPU y la interfaz Wi-Fi.
constexpr uint8_t ULTRA_TRIG_PIN = 18;
constexpr uint8_t ULTRA_ECHO_PIN = 19;
constexpr uint32_t ULTRA_PERIOD_US = 90000UL;  // ~11 lecturas/s (>= 60 ms)
constexpr uint32_t ULTRA_TIMEOUT_US = 30000UL;
constexpr float SOUND_CM_PER_US = 0.0343f;     // ~20 C, ida y vuelta / 2
constexpr float ULTRA_MIN_CM = 2.0f;
constexpr float ULTRA_MAX_CM = 450.0f;
constexpr float OBSTACLE_ALERT_CM = 20.0f;

volatile bool ultraCaptureEnabled = false;
volatile bool ultraEchoReady = false;
volatile uint32_t ultraEchoRiseUs = 0;
volatile uint32_t ultraEchoWidthUs = 0;

bool ultraWaiting = false;
bool ultraValid = false;
uint32_t ultraPingStartUs = 0;
uint32_t ultraLastPingUs = 0;
uint32_t ultraLastValidMs = 0;
float ultraDistanceCm = NAN;
const char* ultraStatus = "Esperando primera lectura";
uint32_t ultraLastPulseUs = 0;
uint32_t ultraOkCount = 0;
uint32_t ultraTimeoutCount = 0;
uint32_t ultraTrigCount = 0;
uint32_t ultraHighRetryCount = 0;

void IRAM_ATTR onUltrasonicEchoChange() {
  if (!ultraCaptureEnabled) return;
  const uint32_t now = micros();
  if (digitalRead(ULTRA_ECHO_PIN) == HIGH) {
    ultraEchoRiseUs = now;
  } else if (ultraEchoRiseUs != 0 && !ultraEchoReady) {
    ultraEchoWidthUs = (uint32_t)(now - ultraEchoRiseUs);
    ultraEchoReady = true;
  }
}

// Dispara una medicion nueva. Nunca deja TRIG permanentemente en HIGH.
void sendUltraTrigger() {
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRA_TRIG_PIN, HIGH);
  delayMicroseconds(12);
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  ++ultraTrigCount;
}

void updateUltrasonic() {
  const uint32_t now = micros();
  // El RCWL-9610A sigue midiendo aunque el SG90 este en movimiento.
  // La cadencia y los reintentos son independientes del servo.
  // Si el sensor gira, algunas lecturas pueden ser inestables.
  if (ultraWaiting) {
    uint32_t pulseUs = 0;
    bool ready = false;
    noInterrupts();
    if (ultraEchoReady) {
      ready = true;
      pulseUs = ultraEchoWidthUs;
      ultraEchoReady = false;
    }
    if (ready) ultraCaptureEnabled = false;
    interrupts();

    if (ready) {
      ultraWaiting = false;
      ultraLastPulseUs = pulseUs;
      const float cm = pulseUs * SOUND_CM_PER_US / 2.0f;
      if (cm >= ULTRA_MIN_CM && cm <= ULTRA_MAX_CM) {
        ultraDistanceCm = cm;
        ultraValid = true;
        ultraOkCount++;
        ultraLastValidMs = millis();
        updateProximityAudio(cm);
        ultraStatus = (cm < OBSTACLE_ALERT_CM) ? "Obstaculo cercano" : "Lectura correcta";
      } else {
        ultraDistanceCm = NAN;
        ultraValid = false;
        ultraStatus = "Lectura fuera de rango";
      }
    } else if ((uint32_t)(now - ultraPingStartUs) >= ULTRA_TIMEOUT_US) {
      noInterrupts();
      ultraCaptureEnabled = false;
      ultraEchoReady = false;
      interrupts();
      ultraWaiting = false;
      ultraDistanceCm = NAN;
      ultraValid = false;
      ultraTimeoutCount++;
      ultraStatus = "Sin eco / tiempo agotado";
    }
  }

  // Intentar una nueva medicion con cadencia de 90 ms.
  // Etapa 4.8: diagnosticar ECHO HIGH y recuperar sin bloquear el servo.
  // Si ECHO sigue alto, esperamos retorno a LOW, pero NO
  // inventamos una distancia; solo una transicion LOW -> HIGH -> LOW
  // permite calcular una medicion valida.
  if (!ultraWaiting && (uint32_t)(now - ultraLastPingUs) >= ULTRA_PERIOD_US) {
    const bool highBeforeTrigger = digitalRead(ULTRA_ECHO_PIN) == HIGH;
    noInterrupts();
    ultraEchoRiseUs = 0;
    ultraEchoWidthUs = 0;
    ultraEchoReady = false;
    ultraCaptureEnabled = !highBeforeTrigger;
    interrupts();
    ultraLastPingUs = now;
    if (highBeforeTrigger) {
      ultraDistanceCm = NAN;
      ultraValid = false;
      ultraWaiting = false;
      ++ultraHighRetryCount;
      ultraStatus = "ECHO permanece HIGH: comprobar alimentacion y cable ECHO";
      // Con ECHO en HIGH, otro TRIG no produce una medicion fiable.
      // Reintentar cuando regrese a LOW, sin detener el servo.
      return;
    }
    ultraWaiting = true;
    ultraPingStartUs = now;
    sendUltraTrigger();
  }
}

bool mpuReadBytes(uint8_t reg, uint8_t* out, uint8_t length) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, length, true) != length) return false;
  for (uint8_t i=0; i<length; ++i) out[i]=(uint8_t)Wire.read();
  return true;
}
bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission(true)==0;
}
String chipName(uint8_t who) {
  switch (who) {
    case 0x68: return "MPU-6050 / MPU-9150";
    case 0x70: return "MPU-6500";
    case 0x71: return "MPU-9250";
    case 0x73: return "MPU-9255";
    default: return "Modelo no reconocido";
  }
}
void startImuCalibration() {
  if(balanceEnabled) latchMotorStop("PARADA PID: recalibracion del MPU");
  imuCalibrated=false;
  imuCalibrating=true;
  calibN=0;
  sumGx=sumGy=sumGz=0;
  sumAx=sumAy=sumAz=0;
  lastEvent="Calibrando IMU: mantenga el robot inmovil";
}
bool initializeImu() {
  uint8_t who=0;
  if (!mpuReadBytes(0x75,&who,1)) return false;
  imuWho=who;
  imuModel=chipName(who);
  if (who!=0x68 && who!=0x70 && who!=0x71 && who!=0x73) {
    Serial.printf("IMU con WHO_AM_I desconocido: 0x%02X\n",who);
    return false;
  }
  // Despertar IMU, usar PLL si esta disponible, filtros DLPF basicos.
  if (!mpuWrite(0x6B,0x01) || !mpuWrite(0x1B,0x00) ||
      !mpuWrite(0x1C,0x00) || !mpuWrite(0x1A,0x03)) return false;
  delay(15);
  imuOnline=true;imuReadErrors=0;
  lastImuUs=micros();
  startImuCalibration();
  Serial.printf("IMU detectada: %s | 0x%02X | I2C 0x68\n",imuModel.c_str(),imuWho);
  return true;
}
void updateImu() {
  uint32_t now=micros();
  if ((uint32_t)(now-lastImuUs)<IMU_PERIOD_US) return;
  float dt=(uint32_t)(now-lastImuUs)*1.0e-6f;
  if (dt>0.05f || dt<=0) dt=0.01f;
  lastImuUs=now;
  if (!imuOnline) {
    unsigned long ms=millis();
    if (ms-lastImuProbeMs>=1500UL) {
      lastImuProbeMs=ms;
      if (!initializeImu()) {
        imuCalibrated=false;
        if (imuModel=="Sin detectar") lastEvent="IMU no detectada: revise cables 3V3/GND/SDA/SCL/AD0";
      }
    }
    return;
  }
  uint8_t bytes[14];
  if (!mpuReadBytes(0x3B,bytes,14)) {
    if (++imuReadErrors>=4) {
      imuOnline=false;
      imuCalibrated=false;
      imuCalibrating=false;
      lastEvent="Se perdio la comunicacion con la IMU";
      Serial.println("ERROR: se perdio conexion I2C con la IMU");
    }
    return;
  }
  imuReadErrors=0;
  imuLastGoodMs=millis();
  auto signed16 = [&](int i) -> int16_t {
    return (int16_t)((uint16_t(bytes[i])<<8) | uint16_t(bytes[i+1]));
  };
  ax=signed16(0)/16384.0f;
  ay=signed16(2)/16384.0f;
  az=signed16(4)/16384.0f;
  float rgx=signed16(8)/131.0f;
  float rgy=signed16(10)/131.0f;
  float rgz=signed16(12)/131.0f;

  if (imuCalibrating) {
    sumAx+=ax;sumAy+=ay;sumAz+=az;
    sumGx+=rgx;sumGy+=rgy;sumGz+=rgz;
    ++calibN;
    if (calibN>=CAL_SAMPLES) {
      biasGx=sumGx/calibN;
      biasGy=sumGy/calibN;
      biasGz=sumGz/calibN;
      float refAx=sumAx/calibN, refAy=sumAy/calibN, refAz=sumAz/calibN;
      zeroPitch=atan2f(-refAx,sqrtf(refAy*refAy+refAz*refAz))*RAD_TO_DEG;
      zeroRoll=atan2f(refAy,refAz)*RAD_TO_DEG;
      filteredPitch=zeroPitch;filteredRoll=zeroRoll;
      pitch=0;roll=0;
      imuCalibrating=false;imuCalibrated=true;
      lastEvent="IMU calibrada: inclinacion en vivo";
      Serial.printf("Calibracion terminada. Bias gyro X/Y/Z: %.3f %.3f %.3f\n",biasGx,biasGy,biasGz);
    }
    return;
  }
  gx=rgx-biasGx;
  gy=rgy-biasGy;
  gz=rgz-biasGz;
  float accelPitch=atan2f(-ax,sqrtf(ay*ay+az*az))*RAD_TO_DEG;
  float accelRoll=atan2f(ay,az)*RAD_TO_DEG;
  // Filtro complementario (montaje horizontal Z arriba; recalibrar pose cero).
  const float alpha=0.98f;
  filteredPitch=alpha*(filteredPitch+gy*dt)+(1-alpha)*accelPitch;
  filteredRoll=alpha*(filteredRoll+gx*dt)+(1-alpha)*accelRoll;
  pitch=filteredPitch-zeroPitch;
  roll=filteredRoll-zeroRoll;
  ++imuSampleNumber;
}

// Razón específica por la que el controlador no puede activarse.
// Se expone en /api/status para que la interfaz NO parezca ignorar el botón.
String pidActivationBlockReason() {
  if (balanceEnabled) return "";
  if (!motorPwmReady) return "PWM de motores no inicializado; revisar TB6612 y GPIO";
  if (!imuOnline) return "MPU no detectado: revisar alimentación, SDA21 y SCL22";
  if (imuCalibrating) return "MPU calibrando: esperar 2 segundos con el robot inmovil";
  if (!imuCalibrated) return "MPU sin calibrar: pulsar Recalibrar IMU";
  if ((uint32_t)(millis()-imuLastGoodMs)>PID_IMU_STALE_MS)
    return "No hay una lectura reciente del MPU; revisar el sensor I2C";
  const float sign=tiltInvertDirection?-1.0f:1.0f;
  const float angle=sign*(tiltUseRoll?roll:pitch);
  const float rate=sign*(tiltUseRoll?gx:gy);
  if (!isfinite(angle) || !isfinite(rate)) return "Inclinacion o giro invalido del MPU";
  if (fabsf(angle-pidTargetDeg)>PID_ARM_MAX_TILT_DEG) {
    return String("Inclinacion ")+String(angle,1)+" grados: acerca el robot al cero calibrado (limite +/-8 grados)";
  }
  if (fabsf(rate)>80.0f) return "Robot en movimiento: mantenlo quieto para activar PID";
  return "";
}

// -------- Control PID de equilibrio, ejecutado por cada muestra valida del MPU (~100 Hz) --------
// Se usa el giro medido por el giroscopio para D, evitando derivar ruido del acelerometro.
// Signo elegido: angulo positivo -> motor hacia "adelante". Si corrige al reves,
// marcar "Invertir sentido" en panel (prueba primero con ruedas levantadas).
// AVISO: solo regula angulo; sin encoders no corrige desplazamiento/deriva a largo plazo.
void updatePIDControl(){
  if(!balanceEnabled) return;
  if(!imuOnline || !imuCalibrated || imuCalibrating || !motorPwmReady ||
     (uint32_t)(millis()-imuLastGoodMs)>PID_IMU_STALE_MS){
    latchMotorStop("PARADA PID: IMU sin lecturas recientes o PWM no disponible");
    Serial.println("[PID] Parada de seguridad: datos del MPU perdidos");
    return;
  }
  if(pidSeenSampleNumber==imuSampleNumber) return; // un calculo por lectura, no por loop()
  pidSeenSampleNumber=imuSampleNumber;
  const uint32_t sampleUs=lastImuUs;
  const float dt=pidLastSampleUs==0 ? 0.01f : (uint32_t)(sampleUs-pidLastSampleUs)*1e-6f;
  pidLastSampleUs=sampleUs;
  const float sign=tiltInvertDirection ? -1.0f : 1.0f;
  const float angle=sign*(tiltUseRoll ? roll : pitch);
  const float angleRate=sign*(tiltUseRoll ? gx : gy);
  // Comprobar la caida ANTES de procesar dt. El umbral se mide desde
  // la vertical calibrada, no desde la consigna de marcha.
  if(!isfinite(angle) || !isfinite(angleRate) || fabsf(angle)>=PID_MAX_TILT_DEG){
    const String cause=!isfinite(angle)||!isfinite(angleRate)
        ? "PARADA PID: angulo o velocidad angular invalida"
        : String("PARADA PID: inclinacion alcanzo +/-45 grados (")+String(angle,1)+" grados)";
    latchMotorStop(cause);
    lastEvent=cause;
    Serial.printf("[PID] PARADA SEGURIDAD: angulo=%.2f grados\n",angle);
    return;
  }
  if(dt<0.003f || dt>PID_SAMPLE_GAP_LIMIT_S){
    // WiFi/servicios pueden retrasar una muestra. PWM=0 mientras se recupera,
    // pero NO se cambia balanceEnabled: se reanuda con la proxima muestra valida.
    stopMotorHardware();
    pidPrevLeftSignedPwm=0;
    pidPrevRightSignedPwm=0;
    pidIntegral=0;
    if(pidSlowSamples<255) ++pidSlowSamples;
    autoState="PID ACTIVO: esperando una muestra del MPU a tiempo (PWM=0)";
    return;
  }
  pidSlowSamples=0;
  ++pidCycles;

  // Si se pierde Wi-Fi o el usuario suelta la flecha, vuelve al equilibrio sin marcha.
  const uint32_t nowMs=millis();
  if(driveCommand!="detenido" && (uint32_t)(nowMs-lastMoveMessage)>MOTOR_TIMEOUT_MS){
    driveCommand="detenido";
  }
  int longitudinal=0;
  int yaw=0;
  if(driveCommand=="adelante") longitudinal=1;
  else if(driveCommand=="atras") longitudinal=-1;
  else if(driveCommand=="derecha") yaw=1;
  else if(driveCommand=="izquierda") yaw=-1;
  if(driveInvertForward) longitudinal=-longitudinal;
  if(driveInvertTurn) yaw=-yaw;

  // Rampa de referencia: evita pasar instantaneamente de equilibrio a una inclinacion.
  const float desiredTilt=longitudinal*driveLeanDeg;
  const float maxTiltStep=DRIVE_TILT_SLEW_DEG_S*dt;
  driveTiltAppliedDeg += constrain(desiredTilt-driveTiltAppliedDeg,-maxTiltStep,maxTiltStep);
  const float targetAngle=pidTargetDeg+driveTiltAppliedDeg;

  // Giro diferencial con rampa, permite pivotar mientras se sigue equilibrando.
  const int desiredYaw=yaw*(int)driveTurnPwm;
  const int yawDelta=constrain(desiredYaw-driveTurnAppliedPwm,
                               -DRIVE_TURN_PWM_STEP,DRIVE_TURN_PWM_STEP);
  driveTurnAppliedPwm+=yawDelta;

  // PID de angulo. D viene directamente del giroscopio para reducir ruido.
  const float error=angle-targetAngle;
  pidError=error;
  pidRate=angleRate;
  float preOutput=pidKp*error + pidKi*pidIntegral + pidKd*angleRate;

  // Anti-windup al saturar salida de equilibrio.
  const bool saturatedInErrorDirection =
      (preOutput>=pidMaxPwm && error>0) || (preOutput<=-pidMaxPwm && error<0);
  if(pidKi<=0.00001f){
    pidIntegral=0;
  } else if(!saturatedInErrorDirection){
    pidIntegral += error*dt;
    const float integralLimit=40.0f/pidKi;
    pidIntegral=constrain(pidIntegral,-integralLimit,integralLimit);
  }
  preOutput=pidKp*error + pidKi*pidIntegral + pidKd*angleRate;
  pidOutput=constrain(preOutput,-(float)pidMaxPwm,(float)pidMaxPwm);

  // Mezcla: PWM_A = equilibrio + giro; PWM_B = equilibrio - giro.
  // Saturacion POR MOTOR para respetar el limite de seguridad configurado.
  const float mixedA=constrain(pidOutput+(float)driveTurnAppliedPwm,
                              -(float)pidMaxPwm,(float)pidMaxPwm);
  const float mixedB=constrain(pidOutput-(float)driveTurnAppliedPwm,
                              -(float)pidMaxPwm,(float)pidMaxPwm);
  int desiredA=(int)lroundf(mixedA);
  int desiredB=(int)lroundf(mixedB);
  if(desiredA!=0 && abs(desiredA)<pidMinPwm)
    desiredA=desiredA>0?pidMinPwm:-(int)pidMinPwm;
  if(desiredB!=0 && abs(desiredB)<pidMinPwm)
    desiredB=desiredB>0?pidMinPwm:-(int)pidMinPwm;

  // Limites de variacion independientes por motor (arranque/inversion suaves).
  const int cmdA=constrain(desiredA,
       pidPrevLeftSignedPwm-PID_PWM_MAX_STEP,
       pidPrevLeftSignedPwm+PID_PWM_MAX_STEP);
  const int cmdB=constrain(desiredB,
       pidPrevRightSignedPwm-PID_PWM_MAX_STEP,
       pidPrevRightSignedPwm+PID_PWM_MAX_STEP);
  pidPrevLeftSignedPwm=cmdA;
  pidPrevRightSignedPwm=cmdB;

  // Poner PWM a cero ANTES de invertir polaridad logica de un motor.
  setMotorPwm(0,0);
  digitalWrite(MOTOR_STBY,HIGH);
  digitalWrite(MOTOR_AIN1,cmdA>0?HIGH:LOW);
  digitalWrite(MOTOR_AIN2,cmdA<0?HIGH:LOW);
  digitalWrite(MOTOR_BIN1,cmdB>0?HIGH:LOW);
  digitalWrite(MOTOR_BIN2,cmdB<0?HIGH:LOW);
  setMotorPwm((uint8_t)abs(cmdA),(uint8_t)abs(cmdB));
  movement=driveCommand;
  if(driveCommand=="detenido") autoState="PID equilibrando (sin marcha)";
  else autoState=String("PID + manual: ")+driveCommand;

}

const char INDEX_HTML[] PROGMEM = R"BALANCE_HTML(
<!doctype html>
<html lang="es">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover"/>
<meta name="theme-color" content="#101a28"/>
<title>Wally v1.6.4 | PID Roll + PARADA segura 45°</title>
<style>
:root { color-scheme:dark; --bg:#0b1320; --panel:#152233; --panel2:#192b3e; --line:#314457; --text:#ecf4fb; --muted:#9fb1c1; --mint:#55e4bc; --amber:#ffd17c; --red:#ff7d86; }
*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 10% 0%,#17314a 0%,#0b1320 42%);color:var(--text);font:15px/1.45 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
main{max-width:1050px;padding:22px 16px 52px;margin:auto}h1{font-size:28px;letter-spacing:-.8px;margin:2px 0}h2{margin:0 0 13px;font-size:16px}p{margin:0}.sub{color:var(--muted);font-size:13px}.head{display:flex;justify-content:space-between;align-items:center;gap:14px;flex-wrap:wrap;margin-bottom:12px}.brand{display:flex;align-items:center;gap:13px}.logo{border-radius:15px;background:#20354c;border:1px solid #3a5267;padding:13px;font-size:24px}
.tag{display:inline-flex;align-items:center;gap:7px;border-radius:999px;border:1px solid #37516a;background:#20344a;padding:7px 10px;font-size:12px;color:#dcebf4}.dot{width:8px;height:8px;border-radius:50%;background:var(--mint);display:inline-block}.dot.red{background:var(--red)}
.warning{background:#372d20;border:1px solid #795c31;border-radius:12px;padding:11px 14px;color:#ffe2ac;font-size:13px;margin:16px 0}.warning.off{background:#192f38;border-color:#36647b;color:#bce3f4}
.metrics{display:grid;grid-template-columns:repeat(4,1fr);gap:11px}.card{border:1px solid var(--line);background:linear-gradient(160deg,#17273a,#111d2c);border-radius:16px;padding:16px;min-width:0;box-shadow:0 6px 22px #00000015}.metric-name{color:var(--muted);font-size:12px}.metric-value{font-size:26px;font-weight:740;margin:9px 0 3px;letter-spacing:-.8px;font-variant-numeric:tabular-nums}.metric-foot{color:#9bb0bf;font-size:11px}
.layout{display:grid;grid-template-columns:minmax(0,1.3fr) minmax(280px,1fr);gap:12px;margin-top:12px}.stack{display:flex;flex-direction:column;gap:12px}.chart{width:100%;height:160px;display:block}.linebox{display:flex;gap:10px;margin:13px 0;align-items:center;justify-content:center}.sensor{width:62px;height:49px;border-radius:11px;background:#223549;border:1px solid #3c546a;display:grid;place-items:center;color:var(--muted);font-size:12px}.sensor.active{background:#174839;border-color:#38b990;color:#bfffe7}.pair{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:8px 0}.mini{font-size:12px;color:var(--muted)}.number{font-weight:650;font-variant-numeric:tabular-nums}
.buttons{display:grid;grid-template-columns:repeat(2,1fr);gap:8px}button{border:1px solid #3a5269;background:#24384e;border-radius:10px;color:var(--text);padding:11px 9px;cursor:pointer;font:600 13px system-ui;touch-action:manipulation}button:active{transform:scale(.98)}button:hover{background:#2e4861}button.selected{background:#145647;border-color:#3ecaa0;color:#cffff1}button.danger{background:#5a2d36;border-color:#d66e7f;color:#ffe5e8}button:disabled{opacity:.5;cursor:not-allowed}.dpad{display:grid;grid-template-columns:repeat(3,65px);grid-template-rows:repeat(3,51px);gap:7px;justify-content:center;user-select:none;-webkit-user-select:none}.dpad button{font-size:21px;touch-action:none}.up{grid-area:1/2}.left{grid-area:2/1}.center{grid-area:2/2}.right{grid-area:2/3}.down{grid-area:3/2}
.inputs{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}label{display:block;color:var(--muted);font-size:12px}input[type=number]{width:100%;margin-top:5px;background:#0c1827;border:1px solid #3a5269;border-radius:9px;padding:10px;color:var(--text);font:inherit}input[type=range]{width:100%;accent-color:var(--mint)}.small-btn{padding:9px 13px}.sep{border:0;border-top:1px solid var(--line);margin:15px 0}.foot{color:#7c94a7;font-size:12px;margin-top:18px}.event{color:var(--mint);font-weight:600}.bar{height:9px;border-radius:12px;background:#314457;overflow:hidden}.fill{height:100%;width:0;background:linear-gradient(90deg,#20a88d,#55e4bc);transition:width .3s}
@media (max-width:680px){h1{font-size:23px}.metrics{grid-template-columns:repeat(2,minmax(0,1fr))}.layout{grid-template-columns:1fr}.metric-value{font-size:24px}.card{padding:14px}.dpad{grid-template-columns:repeat(3,72px)}}

.servo-panel{margin:0 0 16px;border-color:#347d79;background:linear-gradient(130deg,#163b3e,#172539 70%)}
.servo-head{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:16px}
.servo-head h2{font-size:19px;margin:0 0 4px}.servo-grid{display:grid;grid-template-columns:1fr 1fr;gap:20px}
.servo-degrees{font-size:28px;color:var(--mint);font-variant-numeric:tabular-nums}
.servo-panel input[type=range]{height:34px;cursor:pointer}
.servo-exact{display:flex;align-items:end;gap:8px;margin:13px 0}.servo-exact label{flex:1}.servo-exact input{width:82px!important;margin-top:0!important}.servo-exact button{white-space:nowrap}
.servo-buttons{margin-bottom:13px}.servo-buttons button{min-height:48px}
@media(max-width:680px){.servo-grid{grid-template-columns:1fr;gap:14px}.servo-panel{margin-bottom:13px}}
</style>
</head>
<body>
<main>
  <header class="head">
    <div class="brand"><div class="logo">⚙</div><div><h1>Wally</h1><p class="sub">ESP32 · v1.6.4 · PID Roll continuo · corte a ±45°</p></div></div>
    <div class="tag"><span class="dot" id="statusDot"></span><span id="connection">Conectando...</span></div>
  </header>
  <div class="warning off" id="warning">Esperando datos del MPU y ultrasónico. TB6612 habilitado; motores detenidos al iniciar.</div>


  <section class="card servo-panel" id="servoControl">
    <div class="servo-head">
      <div>
        <h2>🎛️ Control del servo SG90</h2>
        <p class="sub">Gíralo manualmente o activa movimientos aleatorios desde tu teléfono.</p>
      </div>
      <span class="tag" id="servoModeLabel">En espera</span>
    </div>
    <div class="servo-grid">
      <div>
        <div class="pair"><label for="servo">Ángulo deseado</label><strong class="servo-degrees" id="servoValue">90°</strong></div>
        <input id="servo" type="range" min="10" max="170" step="1" value="90"
          onpointerdown="servoEditing=true" onpointerup="servoEditing=false" onpointercancel="servoEditing=false"
          oninput="servoSliderInput(this.value)" onchange="servoSliderCommit(this.value)"/>
        <div class="pair mini"><span>10°</span><span>90° (centro)</span><span>170°</span></div>
        <div class="servo-exact">
          <label for="servoNumber">Valor exacto (°)</label>
          <input id="servoNumber" type="number" min="10" max="170" step="1" value="90"/>
          <button onclick="sendExactServo()">Mover</button>
        </div>
        <p class="sub">El deslizador envía posiciones al servo por GPIO 23. El movimiento es progresivo.</p>
      </div>
      <div>
        <div class="buttons servo-buttons">
          <button onclick="sendExactServoValue(90)">↔ Centrar 90°</button>
          <button id="servoRandomButton" onclick="servoMode('aleatorio')">🔀 Iniciar aleatorio</button>
          <button id="servoStopButton" onclick="servoMode('manual')">⏸ Detener aleatorio</button>
          <button class="danger" onclick="servoMode('off')">◼ Apagar señal PWM</button>
        </div>
        <div class="pair"><span class="mini">Ángulo ordenado (sin sensor de posición)</span><span class="number" id="servoApplied">--</span></div>
        <div class="pair"><span class="mini">Señal de control</span><span class="number" id="servoHwStatus">En espera</span></div>
        <p class="sub" id="servoNotice" aria-live="polite">El servo no se inicializa hasta que pulses un control. El modo aleatorio cambia de objetivo cada 2–3,6 segundos. Apagar PWM no corta la alimentación.</p>
      </div>
    </div>
  </section>

  <section class="metrics">
    <div class="card"><div class="metric-name">Inclinación · Roll</div><div id="angle" class="metric-value">--</div><div class="metric-foot">Roll real (eje X), relativo a calibración</div></div>
    <div class="card"><div class="metric-name">Distancia</div><div id="distance" class="metric-value">--</div><div class="metric-foot">cm · lectura real del RCWL-9610A</div></div>
  </section>

  <section class="layout">
    <div class="stack">
      <article class="card">
        <div class="pair"><h2>Roll en vivo (MPU, eje X)</h2><span class="mini">Gráfico Roll ±8° (dato numérico sin recorte)</span></div>
        <svg class="chart" viewBox="0 0 600 160" preserveAspectRatio="none" aria-label="Gráfico de Roll en grados">
          <line x1="0" y1="30" x2="600" y2="30" stroke="#314457" stroke-dasharray="4 6"/>
          <line x1="0" y1="80" x2="600" y2="80" stroke="#476078" stroke-dasharray="4 6"/>
          <line x1="0" y1="130" x2="600" y2="130" stroke="#314457" stroke-dasharray="4 6"/>
          <polyline id="trace" fill="none" stroke="#55e4bc" stroke-width="3" stroke-linejoin="round" stroke-linecap="round" points=""/>
        </svg>
        <div class="pair"><span class="mini">Velocidad angular X (°/s)</span><span class="number" id="omega">--</span></div>
        <div class="pair"><span class="mini">Pitch · eje Y (referencia)</span><span class="number" id="pitch">--</span></div>
        <div class="pair"><span class="mini">Control PID</span><span class="number" id="balanceLabel">Desactivado</span></div>
      </article>
      <article class="card">
        <div class="pair"><h2>Sensor inercial (MPU)</h2><span class="mini" id="imuStatus">Sin detectar</span></div>
        <div class="pair"><span class="mini">Modelo / WHO_AM_I</span><span class="number" id="imuModel">--</span></div>
        <div class="pair"><span class="mini">Aceleración X · Y · Z (g)</span><span class="number" id="accelValues">--</span></div>
        <div class="pair"><span class="mini">Giroscopio X · Y · Z (°/s)</span><span class="number" id="gyroValues">--</span></div>
        <div class="pair"><span class="mini">Calibración</span><span class="number" id="calProgress">--</span></div>
        <button id="calibrate" class="small-btn" onclick="command('calibrate')">Recalibrar IMU</button>
        <p class="sub" style="margin-top:9px">Calibra inmóvil durante 2 segundos, con el robot EN SU POSICIÓN VERTICAL DE EQUILIBRIO. Verifica que ROLL cambie al inclinarlo hacia adelante y atrás; si no, revisa el montaje o selecciona Pitch.</p>
      </article>
      <article class="card">
        <div class="pair"><h2>Sensor ultrasónico (RCWL-9610A)</h2><span class="mini">TRIG 18 · ECHO 19</span></div>
        <div class="pair"><span class="mini">Estado de medición</span><span class="number" id="ultraStatus">--</span></div>
        <div class="pair"><span class="mini">Alerta de proximidad (menos de 10 cm)</span><span class="number" id="ultraAlert">--</span></div>
        <div class="pair"><span class="mini">Nivel actual ECHO (GPIO19)</span><span class="number" id="ultraEcho">--</span></div>
        <div class="pair"><span class="mini">Última duración ECHO</span><span class="number" id="ultraPulse">--</span></div>
        <div class="pair"><span class="mini">Mediciones válidas / timeouts</span><span class="number" id="ultraCounts">--</span></div>
        <div class="pair"><span class="mini">Pulsos TRIG enviados / ciclos con ECHO alto</span><span class="number" id="ultraRetries">--</span></div>
        <button class="small-btn" onclick="command('ultraReset')">Reintentar lectura ultrasónica</button>
        <p class="sub">El RCWL-9610A mide de forma independiente del SG90, aproximadamente cada 90 ms. Si ECHO queda en HIGH, espera su retorno a LOW sin bloquear la app ni el servo. Si el fallo aparece solo cuando el servo gira, revisa la fuente de 5 V y la tierra común. Usa 5 V suficientes para el servo y GND común.</p>
      </article>
      <article class="card">
        <h2>Estado de la ESP32 <span class="mini">(lecturas reales)</span></h2>
        <div class="pair"><span class="mini">Clientes conectados</span><span class="number" id="clients">--</span></div>
        <div class="pair"><span class="mini">Tiempo encendida</span><span class="number" id="uptime">--</span></div>
        <div class="pair"><span class="mini">Memoria libre</span><span class="number" id="heap">--</span></div>
        <div class="pair"><span class="mini">Último evento</span><span class="event" id="event">--</span></div>
      </article>
    </div>

    <div class="stack">
      <article class="card" id="autoControl">
        <h2>PID + conducción manual · ~100 Hz</h2>
        <p class="sub">El PID usa Roll (giroscopio X) por defecto. Arriba/abajo ajustan la referencia; izquierda/derecha mezclan PWM diferencial. Requiere IMU calibrada y robot cerca de la vertical.</p>
        <div class="pair"><label for="pidSetpoint">Posición objetivo relativa al cero (°)</label>
          <input type="number" id="pidSetpoint" min="-5" max="5" step="0.1" value="0" style="max-width:100px"/></div>
        <label style="display:block;margin:10px 0">Eje de inclinación adelante/atrás
          <select id="tiltAxis" style="width:100%;margin-top:6px;background:#0c1827;color:#ecf4fb;border:1px solid #3a5269;padding:10px;border-radius:8px">
            <option value="roll" selected>Roll (velocidad giroscópica X) · predeterminado</option>
            <option value="pitch">Pitch (velocidad giroscópica Y)</option>
          </select>
        </label>
        <label style="display:block;margin:10px 0"><input type="checkbox" id="invertTilt"/> Invertir sentido de corrección (si las ruedas giran al revés)</label>
        <button onclick="saveTiltSettings()">Guardar eje, objetivo e inversión</button>
        <div class="pair"><label for="pidKp">Kp · proporcional (PWM/°)</label><input type="number" id="pidKp" min="0" max="100" step="0.5" value="10" style="max-width:96px"/></div>
        <div class="pair"><label for="pidKi">Ki · integral (PWM/(°·s))</label><input type="number" id="pidKi" min="0" max="50" step="0.1" value="0" style="max-width:96px"/></div>
        <div class="pair"><label for="pidKd">Kd · derivativa (PWM/(°/s))</label><input type="number" id="pidKd" min="0" max="20" step="0.1" value="0.8" style="max-width:96px"/></div>
        <div class="pair"><label for="pidMinPwm">PWM mínimo (zona muerta)</label><input type="number" id="pidMinPwm" min="0" max="255" step="1" value="0" style="max-width:96px"/></div>
        <div class="pair"><label for="pidMaxPwm">PWM máximo (límite de seguridad)</label><input type="number" id="pidMaxPwm" min="1" max="255" step="1" value="120" style="max-width:96px"/></div>
        <button onclick="savePidSettings()">Guardar Kp, Ki, Kd y límites PWM</button>
        <div class="pair"><span class="mini">Ángulo utilizado para el control</span><span class="number" id="effectiveTilt">--</span></div>
        <div class="pair"><span class="mini">Error de inclinación</span><span class="number" id="pidErrorLabel">--</span></div>
        <div class="pair"><span class="mini">Velocidad angular utilizada</span><span class="number" id="pidRateLabel">--</span></div>
        <div class="pair"><span class="mini">Salida PID (con signo)</span><span class="number" id="pidOutputLabel">--</span></div>
        <div class="pair"><span class="mini">Objetivo de marcha aplicado</span><span class="number" id="driveTiltState">--</span></div>
        <div class="pair"><span class="mini">Giro diferencial aplicado</span><span class="number" id="driveTurnState">--</span></div>
        <div class="pair"><span class="mini">PWM aplicado A / B</span><span class="number" id="effectivePwm">--</span></div>
        <div class="buttons" style="margin-top:10px">
          <button type="button" id="balanceButton" onclick="requestPIDActivation()">Activar PID</button>
          <button type="button" class="danger" id="pidStopButton" onclick="requestPIDDeactivation()">DESACTIVAR PID / PARADA</button>
        </div>
        <p class="sub" id="pidButtonFeedback" aria-live="assertive" style="margin-top:8px;font-weight:600">Activar y desactivar PID confirman la orden con el estado real de la ESP32.</p>
        <div class="pair"><span class="mini">Estado del PID</span><span class="number" id="autoState">Desactivado</span></div>
        <div class="pair"><span class="mini">Activación / diagnóstico</span><span class="number" id="pidActivation">Esperando sensor</span></div>
        <div class="pair"><span class="mini">Ciclos PID procesados</span><span class="number" id="pidCycles">0</span></div>
        <p class="sub">SEGURIDAD: ruedas levantadas para primeras pruebas. El PID sigue activo incluso al alcanzar el objetivo (PWM=0 si no necesita corrección); reanuda las correcciones ante cualquier desviación. PARADA automática al alcanzar ±45° de Roll, si falla la IMU o por desactivación manual. Los retrasos aislados del lazo ponen temporalmente PWM=0 sin desarmar el PID. Tras una parada de seguridad, reactivar conscientemente. Ganancias sin sintonizar.</p>
      </article>
      <article class="card">
        <h2>Conducción manual con PID</h2>
        <p class="sub">Con PID activo, las flechas permiten conducir sin desactivar el equilibrio. Con PID apagado, el mismo pad funciona como control directo de motores.</p>
        <div class="pair"><label for="driveLean">Inclinación de avance (0–4°)</label><input id="driveLean" type="number" min="0" max="4" step="0.1" value="1.0" style="max-width:100px"></div>
        <div class="pair"><label for="driveTurn">Potencia de giro diferencial (0–70 PWM)</label><input id="driveTurn" type="number" min="0" max="70" step="1" value="12" style="max-width:100px"></div>
        <label style="display:block;margin:7px 0"><input type="checkbox" id="driveInvertForward"/> Invertir avance/retroceso</label>
        <label style="display:block;margin:7px 0"><input type="checkbox" id="driveInvertTurn"/> Invertir izquierda/derecha</label>
        <button onclick="saveDriveSettings()">Guardar ajustes de conducción</button>
        <p class="sub">Ajusta la marcha con el PID desactivado. Empieza con inclinación 0.5–1° y giro 10–15 PWM, luego aumenta gradualmente.</p>
        <div class="pair"><label for="motorInputA">PWM motor A</label><input id="motorInputA" type="number" min="0" max="255" step="1" value="90" style="max-width:105px"></div>
        <input id="motorSliderA" type="range" min="0" max="255" value="90" style="width:100%">
        <div class="pair"><label for="motorInputB">PWM motor B</label><input id="motorInputB" type="number" min="0" max="255" step="1" value="90" style="max-width:105px"></div>
        <input id="motorSliderB" type="range" min="0" max="255" value="90" style="width:100%">
        <button onclick="applyMotorPwm()">Aplicar PWM A y B</button>
        <p class="sub">Estos PWM independientes son SOLO para control directo con PID apagado. Con PID activo prevalece la mezcla de equilibrio y giro.</p>
        <button type="button" onclick="command('motorArm',{value:'1'})">Habilitar control manual (tras PARADA)</button>
        <p class="sub">Después de PARADA, el manejo manual se bloquea. Solo este botón vuelve a permitir las flechas en modo directo; nunca reactiva el PID.</p>
        <div class="dpad">
          <button class="up" data-move="adelante">↑</button>
          <button class="left" data-move="izquierda">←</button>
          <button class="center" onclick="command('move',{value:'detenido'})">■</button>
          <button class="right" data-move="derecha">→</button>
          <button class="down" data-move="atras">↓</button>
        </div>
        <p class="sub" style="margin-top:10px;text-align:center">Mantén una flecha para avanzar o girar. Al soltarla, el PID permanece activo y vuelve al objetivo. ■ libera la marcha (NO detiene el PID). DESACTIVAR PID / PARADA corta motores, baja STBY y bloquea el control manual hasta habilitarlo explícitamente. Sin Wi-Fi, la marcha caduca en 400 ms.</p>
        <div class="buttons">
          <button onclick="command('motorPulse',{value:'adelante'})">Probar avance 0,8 s</button>
          <button onclick="command('motorPulse',{value:'atras'})">Probar retroceso 0,8 s</button>
          <button onclick="command('motorPulse',{value:'izquierda'})">Probar izquierda 0,8 s</button>
          <button onclick="command('motorPulse',{value:'derecha'})">Probar derecha 0,8 s</button>
          <button onclick="command('motorSingle',{value:'soloA'})">Probar SOLO motor A (1,2 s)</button>
          <button onclick="command('motorSingle',{value:'soloB'})">Probar SOLO motor B (1,2 s)</button>
        </div>
        <p class="sub">Los botones de prueba temporizada SOLO funcionan con PID apagado. Comprueba VM bajo carga y compatibilidad con motores; primeras pruebas con ruedas elevadas.</p>
      </article>
      <article class="card" id="diagnosticsPanel">
        <h2>🛠 Diagnóstico de componentes</h2>
        <p class="sub">Estados medidos por software. La conexión física y voltajes no pueden verificarse sin instrumentos.</p>
        <div class="pair"><span class="mini">MPU / I2C</span><span class="number" id="diagImu">--</span></div>
        <div class="pair"><span class="mini">Ultrasónico TRIG/ECHO</span><span class="number" id="diagUltra">--</span></div>
        <div class="pair"><span class="mini">Servo / PWM</span><span class="number" id="diagServo">--</span></div>
        <div class="pair"><span class="mini">TB6612FNG / PWM</span><span class="number" id="diagMotor">--</span></div>
        <div class="pair"><span class="mini">PWM solicitado A/B</span><span class="number" id="diagMotorPwm">--</span></div>
        <div class="pair"><span class="mini">STBY solicitado</span><span class="number" id="diagStby">--</span></div>
        <div class="pair"><span class="mini">DFPlayer / UART</span><span class="number" id="diagMp3">--</span></div>
        <div class="pair"><span class="mini">Wi-Fi / Memoria</span><span class="number" id="diagSystem">--</span></div>
        <p class="sub" id="diagAdvice">Cargando diagnósticos...</p>
      </article>
      <article class="card" id="mp3Panel">
        <h2>🔊 Reproductor DFPlayer Mini</h2>
        <p class="sub">Formato: microSD FAT32 (hasta 32 GB), con /01/001.mp3 o /mp3/0001.mp3. Son dos modos de reproducción distintos. La ESP32 puede solicitar conteos, pero NO leer el directorio ni verificar nombres individuales.</p>
        <div class="inputs" style="margin-top:12px">
          <label>Pista (001–255)
            <input id="mp3Track" type="number" min="1" max="255" step="1" value="1"/>
          </label>
          <label>Volumen MP3 (0–30; precaución con altavoz de 0,5 W)
            <input id="mp3Volume" type="number" min="0" max="30" step="1" value="8"/>
          </label>
        </div>
        <div class="pair"><span class="mini">Total en microSD (consulta 0x48)</span><span class="number" id="mp3Total">Sin respuesta</span></div>
        <div class="pair"><span class="mini">Estado microSD</span><strong id="mp3CardState">Sin diagnóstico</strong></div>
        <p class="sub" style="margin-top:10px">Cantidad en carpeta /01 (consulta 0x4E): <strong id="mp3Detected">Sin consultar</strong></p>
        <label>Elegir pista detectada
          <select id="mp3Available" onchange="mp3ChooseDetected()"><option value="">Esperando lectura...</option></select>
        </label>
        <button onclick="mp3Scan()">↻ Buscar pistas disponibles</button>
        <div class="buttons" style="margin-top:12px">
          <button onclick="mp3Play()">▶ Reproducir archivo</button>
          <button onclick="command('audioPause')">⏸ Pausar</button>
          <button onclick="command('audioResume')">⏯ Continuar</button>
          <button class="danger" onclick="command('audioStop')">■ Detener</button>
          <button onclick="mp3SetVolume()">Aplicar volumen</button>
        </div>
        <p class="sub">Alerta automática: tras dos lecturas válidas bajo 10 cm, repite el MP3 cada 5 segundos mientras el objeto siga cerca. Se reinicia al medir 10 cm o más.</p>
        <button onclick="mp3SetAlertTrack()">Usar numero para alerta (&lt;10 cm)</button>
        <div class="pair"><span class="mini">Pista de alerta</span><span class="number" id="mp3AlertTrackStatus">002.mp3</span></div>
        <div class="pair"><span class="mini">Estado de alerta</span><span class="number" id="mp3ArmedStatus">Si</span></div>
        <p class="sub" id="mp3Notice" style="margin-top:10px">Pendiente de conectar. Se enviarán órdenes a GPIO 14/13; la reproducción no está verificada por el ESP32.</p>
        <div class="pair"><span class="mini">Respuesta UART DFPlayer</span><span class="number" id="mp3UartStatus">--</span></div>
        <div class="pair"><span class="mini">Última orden MP3</span><span class="number" id="mp3State">--</span></div>
        <div class="pair"><span class="mini">Diagnóstico DFPlayer</span><span class="number" id="mp3Diagnostic">Sin evaluar</span></div>
        <div class="pair"><span class="mini">Tramas válidas / inválidas</span><span class="number" id="mp3Frames">--</span></div>
        <div class="pair"><span class="mini">Código de error informado</span><span class="number" id="mp3Error">--</span></div>
        <div class="button-row">
          <button onclick="command('audioDiagnose')">Diagnosticar DFPlayer y microSD</button>
          <button onclick="mp3TestFolder()">Probar /01/001.mp3 (aplica volumen)</button>
          <button onclick="mp3TestIndex()">Prueba alternativa: pista 1 por indice</button>
          <button onclick="mp3TestMp3Folder()">Probar /mp3/0001.mp3</button>
          <button onclick="command('audioReinit')">Reintentar montaje microSD</button>
        </div>
        <p class="sub">Si la carpeta /01 da cero, revisa tambien el total SD: pueden existir archivos en otra carpeta. La pista por indice depende del orden de copia. Un conteo cero, o sin respuesta, no demuestra por si solo SD ausente en todos los clones. Monitor serie: 115200 baudios, mensajes [MP3 MICROSD] y [MP3 ERROR].</p>
      </article>
    </div>
  </section>
  <p class="foot">Wally v1.6.4 PID Roll + STOP a 45° + microSD · Ultrasonido activo incluso durante movimientos SG90 · TB6612FNG con prueba manual · Servo con alimentación separada de 5 V y GND común.</p>
<p id="commandResult" class="sub" aria-live="polite">Esperando órdenes…</p>
</main>
<script>
const el=id=>document.getElementById(id);
let state=null, history=[], holdTimer=null, isHolding=false, servoEditing=false;
let servoSendTimer=null, servoIgnoreUntil=0;
let servoCommandQueue=Promise.resolve(); // ordenes del servo secuenciales
let servoGeneration=0, statusBusy=false, mp3TrackEdited=false, mp3VolumeEdited=false, lastFolderCount=null;
let pidRequestBusy=false; // Bloquea solo solicitudes duplicadas mientras llega la confirmacion.
let pidStopRequestBusy=false; // No permitir que el usuario confunda STOP con fin de una llamada HTTP.
function servoSliderInput(value){
  el('servoValue').textContent=value+'°';
  el('servoNumber').value=value;
  servoIgnoreUntil=Date.now()+1000;
  clearTimeout(servoSendTimer);
  const generation=servoGeneration;
  servoSendTimer=setTimeout(()=>{if(generation===servoGeneration)queueServoAngle(value);},160);
}
function servoSliderCommit(value){
  clearTimeout(servoSendTimer);
  servoIgnoreUntil=Date.now()+1000;
  queueServoAngle(value);
}
function sendExactServoValue(n){
  el('servoNumber').value=n;
  sendExactServo();
}
function sendExactServo(){
  const n=Number(el('servoNumber').value);
  if(!Number.isInteger(n)||n<10||n>170){
    el('servoNotice').textContent='Introduce un ángulo entero entre 10° y 170°.';
    return;
  }
  servoIgnoreUntil=Date.now()+1000;
  el('servo').value=n;
  el('servoValue').textContent=n+'°';
  queueServoAngle(n);
}
function queueServoAngle(value){
  const angle=String(value), generation=servoGeneration;
  servoCommandQueue=servoCommandQueue.catch(()=>{}).then(()=>{
    if(generation!==servoGeneration)return;
    return command('servo',{value:angle});
  });
  return servoCommandQueue;
}
function servoMode(value){
  ++servoGeneration;
  clearTimeout(servoSendTimer);
  servoCommandQueue=servoCommandQueue.catch(()=>{}).then(()=>command('servoMode',{value}));
  return servoCommandQueue;
}

function applyMotorPwm(){
  const a=Number(el('motorInputA').value), b=Number(el('motorInputB').value);
  if(!Number.isInteger(a)||a<0||a>255||!Number.isInteger(b)||b<0||b>255){
    el('commandResult').textContent='PWM A y B deben ser enteros entre 0 y 255';return;
  }
  command('motorPwm',{a:String(a),b:String(b)});
}
for(const key of ['A','B']){
  const inp=el('motorInput'+key), slider=el('motorSlider'+key);
  slider.addEventListener('input',()=>{inp.value=slider.value;});
  inp.addEventListener('input',()=>{slider.value=inp.value;});
}
async function command(action, data={}) {
  const params=new URLSearchParams({action,...data});
  try {
    const response=await fetch('/api/command',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:params});
    if(!response.ok){ const err=await response.json().catch(()=>({error:'HTTP '+response.status})); throw Error(err.error||'Comando rechazado'); }
    el('commandResult').textContent='✔ '+action+' recibido a las '+new Date().toLocaleTimeString();
    console.info('[Wally]', action, data);
    // Refrescar inmediatamente, no esperar al siguiente sondeo.
    await update();
    if(action==='servo' || action==='servoMode')el('servoNotice').textContent='Orden recibida por ESP32. '+(action==='servo'?'Posición objetivo: '+data.value+'°.':'Modo: '+data.value+'.');
    if(action.startsWith('audio'))el('mp3Notice').textContent='Orden MP3 enviada por ESP32 (no confirma sonido físico): '+action+(data.value?' '+data.value:'')+'.';
    return true;
  } catch(e){ console.warn(e); el('commandResult').textContent='ERROR '+action+': '+e.message; el('event').textContent='ERROR '+action+': '+e.message; if(action==='servo'||action==='servoMode')el('servoNotice').textContent='Error: '+e.message; if(action.startsWith('audio'))el('mp3Notice').textContent='Error MP3: '+e.message; return false; }
}
function mp3ChooseDetected(){
  const n=el('mp3Available').value;
  if(n){el('mp3Track').value=n;mp3TrackEdited=true;}
}
function mp3Scan(){
  lastFolderCount=null;
  el('mp3Detected').textContent='Consultando módulo...';
  command('audioScan');
}
function mp3Play(){
  const n=Number(el('mp3Track').value);
  if(!Number.isInteger(n)||n<1||n>255){el('mp3Notice').textContent='Número inválido: debe ser de 1 a 255.';return;}
  command('audioPlay',{value:String(n)}).then(ok=>{if(ok)mp3TrackEdited=false;});
}
function mp3SetAlertTrack(){
  const n=Number(el('mp3Track').value);
  if(!Number.isInteger(n)||n<1||n>255){el('mp3Notice').textContent='Numero invalido: 1 a 255';return;}
  command('audioAlertTrack',{value:String(n)});
}
function mp3TestFolder(){
  const n=Number(el('mp3Volume').value);
  if(!Number.isInteger(n)||n<1||n>30){el('mp3Notice').textContent='Para probar audio: volumen entre 1 y 30; comienza por 8.';return;}
  command('audioTest',{value:String(n)}).then(ok=>{if(ok)mp3VolumeEdited=false;});
}
function mp3TestMp3Folder(){
  const n=Number(el('mp3Volume').value);
  if(!Number.isInteger(n)||n<1||n>30){el('mp3Notice').textContent='Volumen de prueba: 1 a 30; empieza en 8.';return;}
  command('audioTestMp3Folder',{value:String(n)}).then(ok=>{if(ok)mp3VolumeEdited=false;});
}
function mp3TestIndex(){
  const n=Number(el('mp3Volume').value);
  if(!Number.isInteger(n)||n<1||n>30){el('mp3Notice').textContent='Para probar audio: volumen entre 1 y 30; comienza por 8.';return;}
  command('audioTestIndex',{value:String(n)}).then(ok=>{if(ok)mp3VolumeEdited=false;});
}
function mp3SetVolume(){
  const n=Number(el('mp3Volume').value);
  if(!Number.isInteger(n)||n<0||n>30){el('mp3Notice').textContent='Volumen permitido: 0 a 30.';return;}
  command('audioVolume',{value:String(n)}).then(ok=>{if(ok)mp3VolumeEdited=false;});
}
// Peticion directa del boton: confirma envio, rechazo y estado real del firmware.
// No se confunde una respuesta HTTP aceptada con un PID efectivamente funcionando.
async function requestPIDActivation(){
  if(pidRequestBusy)return;
  const button=el('balanceButton'), info=el('pidButtonFeedback');
  if(state?.balance){
    info.textContent='El PID ya esta activado. Usa DESACTIVAR PID / PARADA para detenerlo.';
    info.style.color='var(--mint)';
    return;
  }
  pidRequestBusy=true;
  button.disabled=true;
  button.textContent='Activando PID...';
  info.textContent='Boton presionado: enviando orden al ESP32...';
  info.style.color='var(--amber)';
  const controller=new AbortController();
  const timeout=setTimeout(()=>controller.abort(),5000);
  try{
    const response=await fetch('/api/command',{
      method:'POST',
      headers:{'Content-Type':'application/x-www-form-urlencoded'},
      body:new URLSearchParams({action:'balance',value:'1'}),
      cache:'no-store',signal:controller.signal
    });
    const reply=await response.json().catch(()=>({}));
    if(!response.ok || reply.ok!==true){
      throw Error(reply.error||('La ESP32 rechazo la orden (HTTP '+response.status+')'));
    }
    info.textContent='Orden aceptada por la ESP32. Verificando si el PID sigue activo...';
    // Confirma el valor del firmware, no solo que el servidor respondio 200.
    const statusResponse=await fetch('/api/status?pid_check='+Date.now(),{
      cache:'no-store',signal:controller.signal
    });
    if(!statusResponse.ok)throw Error('No se pudo verificar el estado PID (HTTP '+statusResponse.status+')');
    const checked=await statusResponse.json();
    state=checked; // Actualizar tambien el estado del boton antes del siguiente sondeo.
    if(checked.balance===true){
      info.textContent='PID ACTIVADO en la ESP32. Eje: '+(checked.tiltAxis==='roll'?'Roll':'Pitch')+
        '. Ciclos ejecutados: '+checked.pidCycles+'.';
      info.style.color='var(--mint)';
      el('commandResult').textContent='PID activado y confirmado por la ESP32.';
    }else{
      const reason=checked.autoState||checked.pidActivation||'Consultar diagnostico del MPU';
      info.textContent='La ESP32 recibio la orden, pero el PID se detuvo: '+reason;
      info.style.color='var(--red)';
      el('commandResult').textContent=info.textContent;
    }
  }catch(err){
    const reason=err.name==='AbortError'?'La ESP32 no respondio en 5 segundos':err.message;
    info.textContent='PID NO ACTIVADO: '+reason;
    info.style.color='var(--red)';
    el('commandResult').textContent=info.textContent;
    console.error('[PID boton]',err);
  }finally{
    clearTimeout(timeout);
    pidRequestBusy=false;
    button.disabled=state?.balance===true;
    button.textContent=state?.balance?'PID ACTIVO':'Activar PID';
    // El sondeo periodico actualiza el estado, pero nunca borra este diagnostico.
  }
}
// PARADA separada y confirmada: el boton nunca depende del estado local de la UI.
// Corta tambien la repeticion del pad sin emitir un MOVE adicional.
function cancelHoldForPidStop(){
  if(holdTimer){clearInterval(holdTimer);holdTimer=null;}
  isHolding=false;
}
async function requestPIDDeactivation(){
  cancelHoldForPidStop();
  if(pidStopRequestBusy)return;
  pidStopRequestBusy=true;
  const button=el('pidStopButton'),info=el('pidButtonFeedback');
  button.textContent='Deteniendo motores...';
  info.textContent='PARADA solicitada: cortando PID y motores...';
  info.style.color='var(--amber)';
  const controller=new AbortController();
  const timeout=setTimeout(()=>controller.abort(),5000);
  try{
    const response=await fetch('/api/command',{
      method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},
      body:new URLSearchParams({action:'stop'}),cache:'no-store',signal:controller.signal
    });
    const reply=await response.json().catch(()=>({}));
    if(!response.ok||reply.ok!==true)
      throw Error(reply.error||('ESP32 no acepto PARADA (HTTP '+response.status+')'));
    const check=await fetch('/api/status?stop_check='+Date.now(),{
      cache:'no-store',signal:controller.signal
    });
    if(!check.ok)throw Error('No fue posible verificar PARADA (HTTP '+check.status+')');
    const verified=await check.json();
    state=verified;
    render(verified);
    if(verified.balance===false && Number(verified.motorPwmA)===0 &&
        Number(verified.motorPwmB)===0 && verified.motorArmed===false){
      info.textContent='PID DESACTIVADO confirmado: motores PWM A/B=0 y control manual bloqueado.';
      info.style.color='var(--mint)';
      el('commandResult').textContent='PARADA confirmada por la ESP32.';
    }else{
      throw Error('PARADA NO CONFIRMADA. Estado PID='+verified.balance+
        ', PWM='+verified.motorPwmA+'/'+verified.motorPwmB+', habilitado='+verified.motorArmed);
    }
  }catch(err){
    const reason=err.name==='AbortError'?'Tiempo agotado esperando confirmacion de ESP32':err.message;
    info.textContent='No se pudo confirmar PARADA: '+reason+'. Si los motores siguen activos, corta la alimentacion de motores.';
    info.style.color='var(--red)';
    el('commandResult').textContent=info.textContent;
    console.error('[PID PARADA]',err);
  }finally{
    clearTimeout(timeout);
    pidStopRequestBusy=false;
    button.textContent='DESACTIVAR PID / PARADA';
  }
}
function toggleBalance(){if(state?.balance)requestPIDDeactivation();else requestPIDActivation();}
function saveTiltSettings(){
  const target=Number(el('pidSetpoint').value);
  if(!Number.isFinite(target)||target < -5||target>5){el('commandResult').textContent='Objetivo permitido: -5° a +5°';return;}
  command('tiltSettings',{value:String(target),invert:el('invertTilt').checked?'1':'0',axis:el('tiltAxis').value});
}
function savePidSettings(){
  const ids=['pidKp','pidKi','pidKd','pidMinPwm','pidMaxPwm'];
  const vals=ids.map(id=>Number(el(id).value));
  if(vals.some(x=>!Number.isFinite(x))||vals[0]<0||vals[0]>100||vals[1]<0||vals[1]>50||
      vals[2]<0||vals[2]>20||!Number.isInteger(vals[3])||!Number.isInteger(vals[4])||
      vals[3]<0||vals[4]>255||vals[4]<1||vals[3]>vals[4]){
    el('commandResult').textContent='Kp 0..100, Ki 0..50, Kd 0..20, PWM min 0..máx y máx 1..255';return;
  }
  command('pidSettings',{kp:String(vals[0]),ki:String(vals[1]),kd:String(vals[2]),
    min:String(vals[3]),max:String(vals[4])});
}
function saveDriveSettings(){
  const lean=Number(el('driveLean').value),turn=Number(el('driveTurn').value);
  if(!Number.isFinite(lean)||lean<0||lean>4||!Number.isInteger(turn)||turn<0||turn>70){
    el('commandResult').textContent='Inclinación 0 a 4°, giro PWM entero de 0 a 70';return;
  }
  command('driveSettings',{lean:String(lean),turn:String(turn),
    invertForward:el('driveInvertForward').checked?'1':'0',
    invertTurn:el('driveInvertTurn').checked?'1':'0'});
}
function setMode(value){command('mode',{value});}
function format(value,digits=1,suffix=''){return value===null||value===undefined?'--':Number(value).toFixed(digits)+suffix;}
function chart(angle){
  if(angle===null){history=[];el('trace').setAttribute('points','');return;}
  history.push(angle);if(history.length>65)history.shift();
  const points=history.map((v,i)=>{
    const x=(i/64)*600; const y=80-Math.max(-8,Math.min(8,v))*6.25;
    return x.toFixed(1)+','+y.toFixed(1);
  }).join(' ');
  el('trace').setAttribute('points',points);
}
function render(s){
  state=s;
  el('connection').textContent='ESP32 conectada';el('statusDot').classList.remove('red');
  const warning=el('warning');warning.classList.toggle('off',s.imuOnline && s.ultraValid);
  warning.textContent=!s.imuOnline
    ? 'MPU NO DETECTADO: revisa 3V3/GND/SDA21/SCL22/AD0. Ultrasonido: '+s.ultraStatus+'. Corrección automática desactivada.'
    : (s.imuCalibrating?'CALIBRANDO MPU: mantenlo inmóvil. ':'MPU REAL conectado. ')
      + 'Distancia: '+s.ultraStatus+'. PWM servo: '+(s.servoOutputEnabled?(s.servoRandom?'aleatorio':'manual'):'apagado')+'. Motores '+(s.motorArmed?'habilitados':'deshabilitados')+'.';
  el('angle').textContent=format(s.angle,1,'°');
  el('distance').textContent=format(s.distance,1,' cm');
  el('ultraStatus').textContent=s.ultraStatus;
  el('ultraEcho').textContent=s.ultraEchoHigh?'ALTO (3,3 V)':'BAJO (0 V)';
  el('ultraPulse').textContent=s.ultraLastPulseUs?s.ultraLastPulseUs+' µs':'--';
  el('ultraCounts').textContent=s.ultraOkCount+' / '+s.ultraTimeoutCount;
  el('ultraRetries').textContent=s.ultraTrigCount+' / '+s.ultraHighRetryCount;
  el('ultraAlert').textContent=!s.ultraValid?'Sin dato':(s.obstacleNear?'⚠ Objeto cercano':'Despejado');
  el('ultraAlert').style.color=s.obstacleNear?'var(--amber)':'var(--text)';
  el('omega').textContent=format(s.omega,1,' °/s'); el('balanceLabel').textContent=s.balance?'PID activo':'Desactivado';
  el('pitch').textContent=format(s.pitch,1,'°');
  el('imuStatus').textContent=s.imuCalibrating?'Calibrando…':(s.imuCalibrated?'Conectado':'Sin lecturas');
  el('imuModel').textContent=s.imuModel+(s.imuWho===null?'':(' · 0x'+s.imuWho.toString(16).toUpperCase().padStart(2,'0')));
  el('accelValues').textContent=s.accel===null?'--':s.accel.map(v=>Number(v).toFixed(2)).join(' · ');
  el('gyroValues').textContent=s.gyro===null?'--':s.gyro.map(v=>Number(v).toFixed(1)).join(' · ');
  el('calProgress').textContent=s.imuCalibrating?s.imuCalProgress+' %':(s.imuCalibrated?'Lista':'Pendiente');
  el('calibrate').disabled=!s.imuOnline||s.imuCalibrating;
  if(document.activeElement!==el('motorInputA') && document.activeElement!==el('motorSliderA')) {
    el('motorInputA').value=s.motorSettingA;el('motorSliderA').value=s.motorSettingA;
  }
  if(document.activeElement!==el('motorInputB') && document.activeElement!==el('motorSliderB')) {
    el('motorInputB').value=s.motorSettingB;el('motorSliderB').value=s.motorSettingB;
  }
  el('autoState').textContent=s.autoState+' · '+s.movement;
  el('effectiveTilt').textContent=Number(s.effectiveTilt).toFixed(1)+'°';
  el('pidErrorLabel').textContent=Number(s.pidError).toFixed(2)+'°';
  el('pidRateLabel').textContent=Number(s.pidRate).toFixed(1)+' °/s';
  el('pidOutputLabel').textContent=Number(s.pidOutput).toFixed(1)+' / 255';
  el('driveTiltState').textContent=Number(s.driveTiltApplied).toFixed(2)+'°';
  el('driveTurnState').textContent=Number(s.driveTurnApplied).toFixed(0)+' PWM';
  el('effectivePwm').textContent=s.motorPwmA+' / '+s.motorPwmB;
  if(document.activeElement!==el('tiltAxis'))el('tiltAxis').value=s.tiltAxis;
  el('clients').textContent=s.clients; el('uptime').textContent=Math.floor(s.uptime/60)+' min '+s.uptime%60+' s';
  el('heap').textContent=Math.round(s.heap/1024)+' KB'; el('event').textContent=s.event;

  el('balanceButton').textContent=pidRequestBusy?'Activando PID...':(s.balance?'PID ACTIVO':'Activar PID');
  el('balanceButton').disabled=pidRequestBusy||s.balance;
  el('autoState').textContent=s.autoState;
  el('pidActivation').textContent=s.balance?'PID activado y controlando':s.pidActivation;
  el('pidActivation').style.color=(s.balance||s.pidReady)?'var(--mint)':'var(--amber)';
  el('pidCycles').textContent=s.pidCycles;
  if(!s.balance && !pidRequestBusy && !pidStopRequestBusy &&
     typeof s.autoState==='string' && s.autoState.startsWith('PARADA PID:')){
    el('pidButtonFeedback').textContent=s.autoState+'; se requiere nueva activacion manual.';
    el('pidButtonFeedback').style.color='var(--red)';
  }
  const fields={pidSetpoint:s.pidTarget,kp:null,pidKp:s.pidKp,pidKi:s.pidKi,pidKd:s.pidKd,pidMinPwm:s.pidMinPwm,pidMaxPwm:s.pidMaxPwm};
  for(const key of ['pidSetpoint','pidKp','pidKi','pidKd','pidMinPwm','pidMaxPwm']){
    if(document.activeElement!==el(key))el(key).value=fields[key];
  }
  if(document.activeElement!==el('invertTilt'))el('invertTilt').checked=s.tiltInvert;
  if(document.activeElement!==el('driveLean'))el('driveLean').value=s.driveLean;
  if(document.activeElement!==el('driveTurn'))el('driveTurn').value=s.driveTurn;
  if(document.activeElement!==el('driveInvertForward'))el('driveInvertForward').checked=s.driveInvertForward;
  if(document.activeElement!==el('driveInvertTurn'))el('driveInvertTurn').checked=s.driveInvertTurn;
  if(!servoEditing && Date.now()>servoIgnoreUntil){el('servo').value=s.servo;el('servoValue').textContent=s.servo+'°';if(document.activeElement!==el('servoNumber'))el('servoNumber').value=s.servo;}
  el('servoApplied').textContent=s.servoReady?s.servoApplied+'°':'--';
  el('servoModeLabel').textContent=!s.servoOutputEnabled?'En espera':(s.servoRandom?'Aleatorio':'Manual');
  el('servoHwStatus').textContent=!s.servoReady?'Sin iniciar (hasta 1ª orden)':(s.servoOutputEnabled?'PWM activo · GPIO 23':'PWM apagado · GPIO 23');
  el('servoRandomButton').classList.toggle('selected',s.servoRandom);
  el('servoStopButton').disabled=!s.servoRandom;
  el('servo').disabled=false;
  el('mp3State').textContent=s.mp3Action;
  el('diagImu').textContent=s.imuOnline?(s.imuCalibrated?'OK - lectura disponible':'Detectado; calibración pendiente'):'FALLO: sin respuesta I2C';
  el('diagUltra').textContent=s.ultraValid?'OK: '+s.distance+' cm':(s.ultraEchoHigh?'ADVERTENCIA: ECHO HIGH':'Sin distancia válida: '+s.ultraStatus);
  el('diagServo').textContent=!s.servoReady?'PWM no iniciado':s.servoOutputEnabled?'PWM generado (movimiento no verificable)':'PWM desactivado';
  el('diagMotor').textContent=!s.motorPwmReady?'FALLO: PWM no inicializado':(s.balance?'PID de equilibrio activo':'Motor preparado');
  el('diagMotorPwm').textContent=(s.motorPwmA??'--')+' / '+(s.motorPwmB??'--')+' de 255';
  el('diagStby').textContent=s.motorStbyRequested?'HIGH (driver habilitado)':'LOW (driver deshabilitado)';
  el('diagMp3').textContent=s.mp3HasResponse?'UART responde; SD: '+(s.mp3TotalCount>0?'pistas detectadas':s.mp3SdReadFailure?'error de lectura':'sin confirmar'):'Sin respuesta UART';
  el('diagSystem').textContent=s.clients+' cliente(s), '+Math.round(s.heap/1024)+' KB libres';
  el('diagAdvice').textContent=!s.mp3HasResponse?'DFPlayer sin respuesta: verifica 5 V, GND y cableado UART GPIO13/14.':
    s.mp3SdReadFailure?'DFPlayer error 8: lectura microSD fallida. Revisa FAT32, contactos, fuente 5 V y prueba otra tarjeta.':
    s.mp3ErrorCode===6?'DFPlayer error 6: archivo no encontrado. Prueba /01/001.mp3 o /mp3/0001.mp3 según modo.':
    'Para diagnosticar SD consulta total (0x48) y carpeta /01 (0x4E); prueba ambos formatos de carpetas.';
  el('mp3Frames').textContent=s.mp3FramesOk+' / '+s.mp3FramesInvalid;
  const errorLabels={1:'ocupado',2:'reposo',3:'UART incompleta',4:'checksum',5:'fuera de rango',6:'archivo ausente',8:'ERROR de lectura de microSD'};
  el('mp3Error').textContent=s.mp3ErrorCode<0?'Ninguno recibido':s.mp3ErrorCode+' — '+(errorLabels[s.mp3ErrorCode]||'no identificado');
  el('mp3Total').textContent=s.mp3TotalCount<0?'Sin respuesta al 0x48':s.mp3TotalCount+' archivo(s) informados';
  el('mp3CardState').textContent=s.mp3SdReadFailure?'Error de lectura microSD (código 8)':
     s.mp3CardAbsentEvent?'Tarjeta extraída (evento)':
     s.mp3TotalCount>0?'Lectura de conteo SD recibida':
     s.mp3FolderCount>0?'Carpeta /01 informa archivos':
     s.mp3TotalCount===0?'Respuesta SD: 0 archivos (verifica estructura)':
     s.mp3CardOnlineEvent?'Módulo informó SD disponible, sin conteo confirmado':
     'SD sin confirmar (UART y SD son distintos)';
  el('mp3Diagnostic').textContent=s.mp3SdReadFailure?'Fallo de lectura microSD':(!s.mp3HasResponse?'Sin respuesta UART':(s.mp3FolderCount<0?'UART sí; carpeta /01 sin conteo confirmado':s.mp3FolderCount+' pista(s) informadas en /01'));
  el('mp3UartStatus').textContent=s.mp3HasResponse?'Recibida':'Sin respuesta: revisar 5 V, GND, RX/TX, microSD';
  if(s.mp3FolderCount!==lastFolderCount){
    lastFolderCount=s.mp3FolderCount;
    const select=el('mp3Available');select.replaceChildren();
    if(Number.isInteger(s.mp3FolderCount) && s.mp3FolderCount>=0){
      const count=s.mp3FolderCount;
      el('mp3Detected').textContent=count+' pistas informadas por el DFPlayer';
      const first=document.createElement('option');first.value='';first.textContent='Selecciona pista';select.appendChild(first);
      for(let i=1;i<=count;i++){
        const o=document.createElement('option');o.value=i;o.textContent=String(i).padStart(3,'0')+'.mp3';select.appendChild(o);
      }
    }else{
      el('mp3Detected').textContent='Sin respuesta o carpeta no compatible. Usa número manual.';
      const o=document.createElement('option');o.value='';o.textContent='No disponible';select.appendChild(o);
    }
  }
  el('mp3AlertTrackStatus').textContent=String(s.mp3AlertTrack).padStart(3,'0')+'.mp3';
  el('mp3ArmedStatus').textContent=s.mp3AlertArmed?'Esperando objeto':'Alerta periódica activa (<10 cm)';
  if(!mp3TrackEdited && document.activeElement!==el('mp3Track'))el('mp3Track').value=s.mp3Track;
  if(!mp3VolumeEdited && document.activeElement!==el('mp3Volume'))el('mp3Volume').value=s.mp3Volume;

  chart(s.roll);
}
async function update(){
  if(statusBusy)return;
  statusBusy=true;
  try{
    const response=await fetch('/api/status',{cache:'no-store'});
    if(!response.ok)throw Error('HTTP '+response.status);
    render(await response.json());
  }catch(e){el('connection').textContent='Sin conexión';el('statusDot').classList.add('red');}
  finally{statusBusy=false;}
}
function stopHold(){
  if(holdTimer){clearInterval(holdTimer);holdTimer=null;}
  if(isHolding){isHolding=false;command('move',{value:'detenido'});}
}
document.querySelectorAll('[data-move]').forEach(button=>{
  button.addEventListener('pointerdown',e=>{
    e.preventDefault();stopHold();isHolding=true;
    const val=button.dataset.move;
    try{button.setPointerCapture(e.pointerId);}catch(_e){}
    command('move',{value:val});
    holdTimer=setInterval(()=>{if(isHolding)command('move',{value:val});},170);
  });
  ['pointerup','pointercancel','lostpointercapture'].forEach(name=>button.addEventListener(name,stopHold));
});
window.addEventListener('blur',stopHold);
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopHold();});
el('mp3Track').addEventListener('input',()=>{mp3TrackEdited=true;});
el('mp3Volume').addEventListener('input',()=>{mp3VolumeEdited=true;});
update();setInterval(update,650);
</script>
</body>
</html>
)BALANCE_HTML";

// Solo acepta ordenes cortas sin textos arbitrarios.
void sendOk() {
  server.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}
void rejectCommand(const char* message) {
  server.send(400, "application/json; charset=utf-8", String("{\"error\":\"") + message + "\"}");
}
bool isOneOf(const String& value, const char* a, const char* b, const char* c = nullptr, const char* d = nullptr) {
  return value == a || value == b || (c && value == c) || (d && value == d);
}
bool parseBounded(const String& txt, float& result, float low, float high) {
  if (txt.length() == 0 || txt.length() > 12) return false;
  for (unsigned int i=0;i<txt.length();i++) {
    char c=txt[i];
    if (!((c>='0'&&c<='9')||c=='.'||c=='-'||c=='+')) return false;
  }
  float value=txt.toFloat();
  if (!isfinite(value) || value < low || value > high) return false;
  result=value; return true;
}

void handleCommand() {
  const String action=server.arg("action");
  const String value=server.arg("value");
  if(action=="move"||action=="motorPulse"||action=="motorSingle"||action=="motorPwm"||action=="stop") Serial.printf("[HTTP MOTOR] action=%s value=%s\n", action.c_str(),value.c_str());

  if (action == "stop") {
    // Parada inmediata y enclavada: no reactivar con peticiones MOVE en vuelo.
    latchMotorStop("PID desactivado por PARADA manual");
    lastEvent="PARADA confirmada: PID OFF, motores PWM=0, STBY=LOW";
    Serial.println("[PID] PARADA manual: PID OFF, motores deshabilitados");
  } else if (action == "motorArm") {
    if (!isOneOf(value,"0","1")) {rejectCommand("Valor motorArm invalido");return;}
    if (value=="1" && !motorPwmReady) {rejectCommand("PWM de motores no inicializado");return;}
    if(value=="0"){
      latchMotorStop("Control manual de motores deshabilitado");
      lastEvent="Motores manuales deshabilitados";
    }else{
      stopPID("PID detenido: cambio a control manual de motores");
      motorArmed=true;
      operationMode="manual";
      movement="detenido"; motorPulseEndMs=0;stopMotorHardware();
      lastEvent="Motores MANUALES habilitados por el usuario; PWM=0 hasta pulsar flechas";
    }
    Serial.printf("[MOTOR] Habilitar=%d, Modo=%s, PWM listo=%d\n",motorArmed,operationMode.c_str(),motorPwmReady);
  } else if (action == "balance") {
    if (!isOneOf(value,"0","1")) {rejectCommand("Valor invalido");return;}
    if(value=="0"){
      latchMotorStop("PID desactivado por usuario");
      lastEvent="PID desactivado: motores detenidos y salida manual bloqueada";
      Serial.println("[PID] Desactivado por usuario");
    } else {
      const String blocker=pidActivationBlockReason();
      if(blocker.length()){
        autoState=String("PID NO ACTIVADO: ")+blocker;
        lastEvent=autoState;
        Serial.printf("[PID] Activacion rechazada: %s\n",blocker.c_str());
        rejectCommand(blocker.c_str());return;
      }
      // Congelar modo servo aleatorio para evitar cambios bruscos del centro de masa.
      servoRandom=false;
      servoTarget=servoApplied;
      movement="detenido";motorPulseEndMs=0;stopMotorHardware();
      resetPID();
      lastMoveMessage=millis();
      pidSeenSampleNumber=imuSampleNumber; // espera una muestra nueva del MPU
      motorArmed=true; // Se permite salida SOLO del PID tras una nueva activacion.
      operationMode="manual";
      balanceEnabled=true;
      autoState="PID activo: esperando muestra del MPU";
      lastEvent="Equilibrio PID ACTIVADO";
      Serial.printf("[PID] ARMADO eje=%s objetivo=%.2f Kp=%.2f Ki=%.2f Kd=%.2f PWM=%u..%u\n",
        tiltUseRoll?"ROLL":"PITCH",pidTargetDeg,pidKp,pidKi,pidKd,pidMinPwm,pidMaxPwm);
    }
  } else if (action == "tiltSettings") {
    if(balanceEnabled){rejectCommand("Deten el PID antes de cambiar el eje u objetivo");return;}
    float target;
    if(!parseBounded(value,target,-5,5)) {rejectCommand("Objetivo permitido: -5 a 5 grados");return;}
    const String invert=server.arg("invert");
    const String axis=server.arg("axis");
    if(!isOneOf(invert,"0","1") || (axis!="pitch" && axis!="roll")){
      rejectCommand("Eje o inversion invalidos");return;
    }
    pidTargetDeg=target;
    tiltUseRoll=(axis=="roll");
    tiltInvertDirection=(invert=="1");
    resetPID();
    lastEvent="PID: objetivo/eje/inversion guardados";
    Serial.printf("[PID] Objetivo=%.2f eje=%s invertido=%d\n",
      pidTargetDeg,tiltUseRoll?"ROLL":"PITCH",tiltInvertDirection);
  } else if (action == "pidSettings") {
    if(balanceEnabled){rejectCommand("Deten el PID antes de cambiar ganancias");return;}
    float kp,ki,kd,pmin,pmax;
    if(!parseBounded(server.arg("kp"),kp,0,100) ||
       !parseBounded(server.arg("ki"),ki,0,50) ||
       !parseBounded(server.arg("kd"),kd,0,20) ||
       !parseBounded(server.arg("min"),pmin,0,255) ||
       !parseBounded(server.arg("max"),pmax,1,255) ||
       pmin!=floorf(pmin)||pmax!=floorf(pmax)||pmin>pmax){
       rejectCommand("Ganancias o limites PWM fuera de rango");return;
    }
    pidKp=kp;pidKi=ki;pidKd=kd;
    pidMinPwm=(uint8_t)pmin;pidMaxPwm=(uint8_t)pmax;
    resetPID();
    lastEvent="Ganancias PID actualizadas";
    Serial.printf("[PID] Kp=%.3f Ki=%.3f Kd=%.3f PWM min=%u max=%u\n",
      pidKp,pidKi,pidKd,pidMinPwm,pidMaxPwm);
  } else if (action == "driveSettings") {
    if(balanceEnabled){rejectCommand("Desactiva PID antes de configurar la conduccion");return;}
    float lean,turn;
    const String invF=server.arg("invertForward"),invT=server.arg("invertTurn");
    if(!parseBounded(server.arg("lean"),lean,0,4) ||
       !parseBounded(server.arg("turn"),turn,0,70) || turn!=floorf(turn) ||
       !isOneOf(invF,"0","1") || !isOneOf(invT,"0","1")){
      rejectCommand("Marcha: inclinacion 0..4, giro entero 0..70, inversion 0/1");return;
    }
    driveLeanDeg=lean;driveTurnPwm=(uint8_t)turn;
    driveInvertForward=(invF=="1");driveInvertTurn=(invT=="1");
    lastEvent="Conduccion guardada: inclinacion "+String(driveLeanDeg,1)+" deg, giro PWM "+String(driveTurnPwm);
  } else if (action == "mode") {
    if (!isOneOf(value,"reposo","manual","linea","explorar")) {rejectCommand("Modo invalido");return;}
    
    stopPID("PID detenido por cambio de modo");
    operationMode=value; movement="detenido";motorPulseEndMs=0;stopMotorHardware();lastEvent="Modo actualizado";
  } else if (action == "move") {
    if (!isOneOf(value,"detenido","adelante","atras","izquierda") && value!="derecha") {rejectCommand("Movimiento invalido");return;}
    // Una pulsacion pendiente del pad NO puede rearmar motores tras PARADA.
    if(!balanceEnabled && !motorArmed && value!="detenido"){
      rejectCommand("Motores detenidos por seguridad. Pulsa Habilitar control manual o Activar PID");return;
    }
    lastMoveMessage=millis();
    if(balanceEnabled){
      // NO desactivar PID; reinterpretar flecha como referencia de marcha/giro.
      driveCommand=value;
      movement=value;
      if(value=="detenido") lastEvent="Marcha liberada, PID mantiene equilibrio";
      else lastEvent=String("PID + conduccion: ")+value;
    }else{
      motorPulseEndMs=0;
      movement=value;
      operationMode="manual";
      if(value=="detenido")stopMotorHardware();
    }
  } else if (action == "motorPwm") {
    float pA, pB;
    if (!parseBounded(server.arg("a"),pA,0,255) || !parseBounded(server.arg("b"),pB,0,255)
        || pA!=(int)pA || pB!=(int)pB) {rejectCommand("PWM A y B deben ser enteros entre 0 y 255");return;}
    motorPwmSettingA=(uint8_t)pA;
    motorPwmSettingB=(uint8_t)pB;
    lastEvent="PWM A="+String(motorPwmSettingA)+" B="+String(motorPwmSettingB);
    Serial.printf("[PWM] A=%u/255 B=%u/255\n", motorPwmSettingA,motorPwmSettingB);
    updateMotorHardware();
  } else if (action == "motorPulse") {
    if (!motorArmed) {rejectCommand("Motores detenidos. Habilita control manual primero");return;}
    if (!motorPwmReady) {rejectCommand("PWM del TB6612 no inicializado");return;}
    if (!isOneOf(value,"adelante","atras","izquierda") && value!="derecha") {rejectCommand("Direccion invalida");return;}
    if(balanceEnabled){rejectCommand("Prueba temporizada no disponible con PID activo. Usa las flechas");return;}
    stopPID("Prueba manual con PID apagado"); movement=value; lastMoveMessage=millis();motorPulseEndMs=millis()+800UL;
    lastEvent="Prueba motores por 0,8 s: "+value;
    Serial.printf("[MOTOR] Orden %s; STBY=1, PWM A=%u B=%u/255; VM sin medicion\n",value.c_str(),motorPwmSettingA,motorPwmSettingB);
  } else if (action == "motorSingle") {
    if (!motorArmed) {rejectCommand("Motores detenidos. Habilita control manual primero");return;}
    if (!motorPwmReady) {rejectCommand("PWM del TB6612 no inicializado");return;}
    if (value!="soloA" && value!="soloB") {rejectCommand("Motor invalido");return;}
    if(balanceEnabled){rejectCommand("Prueba individual no disponible con PID activo");return;}
    stopPID("Prueba individual con PID apagado"); movement=value; lastMoveMessage=millis(); motorPulseEndMs=millis()+1200UL;
    lastEvent="Prueba individual 1,2 s: "+value+" | VM debe medirse bajo carga";
    Serial.printf("[MOTOR] Canal %s; STBY=1, PWM=%u/255 durante 1200 ms\n",value.c_str(),value=="soloA"?motorPwmSettingA:motorPwmSettingB);
  } else if (action == "ultraReset") {
    noInterrupts();
    ultraCaptureEnabled=false;
    ultraEchoReady=false;
    ultraEchoRiseUs=0;
    ultraEchoWidthUs=0;
    interrupts();
    ultraWaiting=false;
    ultraValid=false;
    ultraDistanceCm=NAN;
    ultraStatus="Reinicio logico solicitado; esperando pulso TRIG";
    ultraLastPingUs=micros()-ULTRA_PERIOD_US;
    lastEvent="Reinicio logico del sensor ultrasonico";
  } else if (action == "servo") {
    float a;
    if (!parseBounded(value,a,SERVO_MANUAL_MIN,SERVO_MANUAL_MAX)) {rejectCommand("Angulo fuera del rango 10 a 170");return;}
    if (!servoReady) initializeServo();
    if (!servoReady) {rejectCommand("Servo: no fue posible iniciar PWM en GPIO23");return;}
    servoRandom = false;
    if (!servoOutputEnabled) servoPwmEnable(true);
    servoTarget = (int)roundf(a);
    lastEvent = "Servo: angulo manual actualizado";
    Serial.printf("[SERVO] Manual: objetivo %d grados\n",servoTarget);
  } else if (action == "servoMode") {
    if (value == "aleatorio") {
      if (!servoReady) initializeServo();
      if (!servoReady) {rejectCommand("Servo: no fue posible iniciar PWM en GPIO23");return;}
      if (!servoOutputEnabled) servoPwmEnable(true);
      servoRandom = true;
      servoNextRandomMs = millis(); // elegir objetivo inmediatamente
      lastEvent = "Servo: barrido aleatorio activado";
    } else if (value == "manual") {
      servoRandom = false;
      servoTarget = servoApplied; // mantener posicion comandada, si PWM activo
      lastEvent = "Servo: giro aleatorio detenido";
    } else if (value == "off") {
      servoRandom = false;
      servoTarget = servoApplied;
      servoPwmEnable(false);
      lastEvent = "Servo PWM apagado para diagnostico ultrasónico";
    } else {rejectCommand("Modo de servo invalido");return;}
  } else if (action == "audioDiagnose") {
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    mp3RequestTracks();
    lastEvent="Consultando archivos de la microSD (0x48), carpeta /01 (0x4E) y estado (0x42)";
  } else if (action == "audioReinit") {
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    mp3SdReadFailure=false; mp3ErrorCode=-1;
    mp3TotalCount=-1; mp3FolderCount=-1; mp3PlaybackStatus=0xFFFF;
    mp3Send(0x09,0x0002); // TF; algunos clones vuelven a montar la tarjeta
    mp3StartupScanAtMs=millis()+1200UL; // evita consultar mientras se monta
    lastEvent="Reintentando seleccion/montaje TF. La consulta se hara despues.";
  } else if (action == "audioTest" || action == "audioTestIndex" || action == "audioTestMp3Folder") {
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    float requestedVolume;
    if (!parseBounded(value, requestedVolume, 1, MP3_VOLUME_MAX) ||
        floorf(requestedVolume) != requestedVolume) {
      rejectCommand("Volumen de prueba fuera del rango 1 a 30"); return;
    }
    mp3Volume = (uint8_t)requestedVolume;
    mp3Send(0x06, mp3Volume);
    if (action == "audioTest") {
      mp3PlayTrack(1); // Carpeta /01/001.mp3
      mp3Action="Prueba de /01/001.mp3 (cmd 0x0F, volumen " + String(mp3Volume) + ")";
    } else if (action == "audioTestMp3Folder") {
      mp3PlayMp3Folder(1); // /mp3/0001.mp3 (4 digitos)
      mp3Action="Prueba de /mp3/0001.mp3 (cmd 0x12, volumen " + String(mp3Volume) + ")";
    } else {
      mp3Send(0x03, 1); // Primer archivo del indice interno de la microSD
      mp3Action="Prueba por indice 1 (cmd 0x03, volumen " + String(mp3Volume) + ")";
    }
    Serial.printf("[DFPLAYER PRUEBA] %s\n", mp3Action.c_str());
    lastEvent=mp3Action;
  } else if (action == "audioScan") {
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    mp3RequestTracks();
    lastEvent="Consultando archivos totales de microSD y de carpeta /01";
  } else if (action == "audioPlay") {
    float requested;
    if (!parseBounded(value, requested, 1, 255) || floorf(requested) != requested) {
      rejectCommand("Pista invalida: 1 a 255"); return;
    }
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando; espera 3 segundos");return;}
    mp3Track = (uint16_t)requested;
    mp3Send(0x06, mp3Volume); // Asegurar volumen guardado antes de reproducir
    mp3PlayTrack(mp3Track); // reproducir /01/NNN.mp3
    mp3Action = "Reproducir pista " + String(mp3Track);
    lastEvent = "Orden enviada al DFPlayer: " + mp3Action;
  } else if (action == "audioAlertTrack") {
    float requested;
    if (!parseBounded(value, requested, 1, 255) || floorf(requested) != requested) {
      rejectCommand("Pista de alerta invalida: 1 a 255"); return;
    }
    mp3AlertTrack = (uint16_t)requested;
    lastEvent = "Pista de alerta elegida: /01/" + String(mp3AlertTrack) + ".mp3";
  } else if (action == "audioPause") {
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    mp3Send(0x0E); mp3Action="Pausa solicitada"; lastEvent=mp3Action;
  } else if (action == "audioResume") {
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    mp3Send(0x0D); mp3Action="Continuar solicitado"; lastEvent=mp3Action;
  } else if (action == "audioStop") {
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    mp3Send(0x16); mp3Action="Detener solicitado"; lastEvent=mp3Action;
  } else if (action == "audioVolume") {
    float requested;
    if (!parseBounded(value, requested, 0, MP3_VOLUME_MAX) || floorf(requested) != requested) {
      rejectCommand("Volumen fuera del rango 0 a 30");return;
    }
    if (!mp3Initialized) {rejectCommand("DFPlayer iniciando");return;}
    mp3Volume = (uint8_t)requested;
    mp3Send(0x06, mp3Volume);
    mp3Action="Volumen solicitado " + String(mp3Volume);
    lastEvent=mp3Action;
  } else if (action == "calibrate") {
    if (!imuOnline) {rejectCommand("IMU no detectada");return;}
    if (imuCalibrating) {rejectCommand("Calibracion en curso");return;}
    startImuCalibration();
  } else {
    rejectCommand("Accion desconocida");return;
  }
  sendOk();
}

void handleStatus() {
  String s;
  s.reserve(2600);
  s += "{\"version\":\"1.6.4 PID STOP45 ROLL+microSD\"";
  s += ",\"motorArmed\":";s+=(motorArmed?"true":"false");
  s += ",\"balance\":";s+=(balanceEnabled?"true":"false");
  const String pidBlock=pidActivationBlockReason();
  s += ",\"pidReady\":";s+=(pidBlock.length()==0?"true":"false");
  s += ",\"pidActivation\":\"";s+=(balanceEnabled?"PID activo":(pidBlock.length()?pidBlock:"Listo para activar"));s+="\"";
  s += ",\"pidCycles\":"+String(pidCycles);
  s += ",\"pidTarget\":"+String(pidTargetDeg,2);
  s += ",\"pidKp\":"+String(pidKp,2);
  s += ",\"pidKi\":"+String(pidKi,3);
  s += ",\"pidKd\":"+String(pidKd,3);
  s += ",\"pidMinPwm\":"+String(pidMinPwm);
  s += ",\"pidMaxPwm\":"+String(pidMaxPwm);
  s += ",\"pidOutput\":"+String(pidOutput,2);
  s += ",\"pidError\":"+String(pidError,2);
  s += ",\"pidRate\":"+String(pidRate,2);
  s += ",\"driveCommand\":\""+driveCommand+"\"";
  s += ",\"driveLean\":"+String(driveLeanDeg,2);
  s += ",\"driveTurn\":"+String(driveTurnPwm);
  s += ",\"driveInvertForward\":";s+=(driveInvertForward?"true":"false");
  s += ",\"driveInvertTurn\":";s+=(driveInvertTurn?"true":"false");
  s += ",\"driveTiltApplied\":"+String(driveTiltAppliedDeg,2);
  s += ",\"driveTurnApplied\":"+String(driveTurnAppliedPwm);
  s += ",\"tiltInvert\":";s+=(tiltInvertDirection?"true":"false");
  s += ",\"autoState\":\""+autoState+"\"";
  s += ",\"mode\":\""+operationMode+"\"";
  s += ",\"movement\":\""+movement+"\"";
  s += ",\"mp3FolderCount\":"+String(mp3FolderCount);
  s += ",\"mp3TotalCount\":"+String(mp3TotalCount);
  s += ",\"mp3PlaybackStatus\":"+String(mp3PlaybackStatus);
  s += ",\"mp3SdReadFailure\":"; s += (mp3SdReadFailure ? "true" : "false");
  s += ",\"mp3CardOnlineEvent\":"; s += (mp3CardOnlineEvent ? "true" : "false");
  s += ",\"mp3HasResponse\":";s+=(mp3HasResponse?"true":"false");
  s += ",\"mp3LastRxAgeMs\":";s+=(mp3HasResponse?String(millis()-mp3LastRxMs):String("null"));
  s += ",\"mp3FramesOk\":"+String(mp3FramesOk);
  s += ",\"mp3FramesInvalid\":"+String(mp3FramesInvalid);
  s += ",\"mp3ErrorCode\":"+String(mp3ErrorCode);
  s += ",\"mp3LastResponseCmd\":"+String(mp3LastResponseCmd);
  s += ",\"mp3ScanAgeMs\":"+(mp3ScanSentMs?String(millis()-mp3ScanSentMs):String("null"));
  s += ",\"mp3CardPresentEvent\":";s+=(mp3CardPresentEvent?"true":"false");
  s += ",\"mp3CardAbsentEvent\":";s+=(mp3CardAbsentEvent?"true":"false");
  s += ",\"mp3Track\":"+String(mp3Track);
  s += ",\"mp3Volume\":"+String(mp3Volume);
  s += ",\"mp3AlertTrack\":"+String(mp3AlertTrack);
  s += ",\"mp3AlertArmed\":";s+=(proximityAlertArmed?"true":"false");
  s += ",\"mp3Action\":\""+mp3Action+"\"";
  s += ",\"servo\":"+String(servoTarget);
  s += ",\"servoApplied\":"+String(servoApplied);
  s += ",\"motorPwmReady\":";s+=(motorPwmReady?"true":"false");
  s += ",\"tiltAxis\":\""+String(tiltUseRoll?"roll":"pitch")+"\"";
  const float effectiveTilt = tiltInvertDirection ? -(tiltUseRoll?roll:pitch) : (tiltUseRoll?roll:pitch);
  s += ",\"effectiveTilt\":"+String(effectiveTilt,2);
  s += ",\"motorSettingA\":"+String(motorPwmSettingA);
  s += ",\"motorSettingB\":"+String(motorPwmSettingB);
  s += ",\"motorPwmA\":"+String(motorLeftPwm);
  s += ",\"motorPwmB\":"+String(motorRightPwm);
  s += ",\"motorStbyRequested\":";s+=(digitalRead(MOTOR_STBY)==HIGH?"true":"false"); // estado REAL STBY
  s += ",\"servoReady\":";s+=(servoReady?"true":"false");
  s += ",\"servoOutputEnabled\":";s+=(servoOutputEnabled?"true":"false");
  s += ",\"servoRandom\":";s+=(servoRandom?"true":"false");
  s += ",\"clients\":"+String(WiFi.softAPgetStationNum());
  s += ",\"uptime\":"+String(millis()/1000UL);
  s += ",\"heap\":"+String(ESP.getFreeHeap());
  s += ",\"event\":\""+lastEvent+"\"";
  s += ",\"imuOnline\":";s+=(imuOnline?"true":"false");
  s += ",\"imuCalibrated\":";s+=(imuCalibrated?"true":"false");
  s += ",\"imuCalibrating\":";s+=(imuCalibrating?"true":"false");
  s += ",\"imuCalProgress\":"+String((int)(100.0f*calibN/CAL_SAMPLES));
  s += ",\"imuModel\":\""+imuModel+"\"";
  s += ",\"imuWho\":";s+=(imuWho?String(imuWho):String("null"));
  const bool validImu=imuOnline && imuCalibrated && !imuCalibrating;
  s += ",\"angle\":";s+=(validImu?String(roll,2):String("null")); // dato principal = ROLL
  s += ",\"roll\":";s+=(validImu?String(roll,2):String("null"));
  s += ",\"pitch\":";s+=(validImu?String(pitch,2):String("null"));
  s += ",\"omega\":";s+=(validImu?String(gx,2):String("null")); // giro X para Roll
  s += ",\"accel\":";
  if(validImu){s+="["+String(ax,3)+","+String(ay,3)+","+String(az,3)+"]";}else{s+="null";}
  s += ",\"gyro\":";
  if(validImu){s+="["+String(gx,2)+","+String(gy,2)+","+String(gz,2)+"]";}else{s+="null";}
  s += ",\"distance\":";s+=(ultraValid?String(ultraDistanceCm,1):String("null"));
  s += ",\"ultraValid\":";s+=(ultraValid?"true":"false");
  s += ",\"obstacleNear\":";s+=((ultraValid && ultraDistanceCm<OBSTACLE_ALERT_CM)?"true":"false");
  s += ",\"ultraStatus\":\"";s+=ultraStatus;s+="\"";
  s += ",\"ultraEchoHigh\":";s+=(digitalRead(ULTRA_ECHO_PIN)==HIGH?"true":"false");
  s += ",\"ultraLastPulseUs\":"+String(ultraLastPulseUs);
  s += ",\"ultraOkCount\":"+String(ultraOkCount);
  s += ",\"ultraTimeoutCount\":"+String(ultraTimeoutCount);
  s += ",\"ultraTrigCount\":"+String(ultraTrigCount);
  s += ",\"ultraHighRetryCount\":"+String(ultraHighRetryCount);
  s += ",\"pwmL\":"+String(motorLeftPwm);
  s += ",\"pwmR\":"+String(motorRightPwm);
  s += "}";
  server.sendHeader("Cache-Control", "no-store, max-age=0");
  server.send(200,"application/json; charset=utf-8",s);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  // Iniciar Wi-Fi ANTES de perifericos: permite diagnosticar fallos de arranque.
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  bool wifiOk = WiFi.softAP(AP_NAME, AP_PASSWORD, 1, false, 4);
  if (!wifiOk) {
    Serial.println("[WIFI] Primer intento fallo; reintentando en 1 segundo...");
    WiFi.softAPdisconnect(true);
    delay(1000);
    WiFi.mode(WIFI_AP);
    wifiOk = WiFi.softAP(AP_NAME, AP_PASSWORD, 1, false, 4);
  }
  Serial.printf("[WIFI] AP=%s | SSID=%s | IP=%s\n",
                wifiOk ? "ACTIVO" : "ERROR", AP_NAME,
                WiFi.softAPIP().toString().c_str());
  if (!wifiOk) Serial.println("[WIFI] Revisar reinicios y alimentacion");

  initializeMotors();
  // Motores habilitados logicamente desde el arranque; sin giro hasta recibir orden.
  motorArmed = motorPwmReady;
  operationMode = "manual";
  movement = "detenido";
  motorPulseEndMs = 0;
  stopMotorHardware(); // STBY LOW; PWM=0 mientras no haya orden
  Serial.printf("[MOTOR] STBY=LOW; PWM A=%u, B=%u; detenidos al iniciar\n",motorPwmSettingA,motorPwmSettingB);
  mp3Serial.begin(9600, SERIAL_8N1, MP3_RX_ESP, MP3_TX_ESP);
  mp3BootMs = millis(); // no usamos delay: MPU y ultrasonico siguen activos
  Serial.println("DFPlayer: ESP32 RX13<-TX modulo, TX14->1k->RX modulo. Alimentar 5V regulados.");

  pinMode(ULTRA_TRIG_PIN, OUTPUT);
  digitalWrite(ULTRA_TRIG_PIN, LOW);
  pinMode(ULTRA_ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ULTRA_ECHO_PIN), onUltrasonicEchoChange, CHANGE);
  Serial.println("Ultrasonico: TRIG GPIO18, ECHO GPIO19, alimentacion 3V3");
  randomSeed(esp_random());
  Serial.println("SG90: NO se inicializa LEDC/PWM hasta una orden desde el telefono.");
  Wire.begin(MPU_SDA, MPU_SCL, 100000);
  lastImuUs=micros();
  if (!initializeImu()) {
    imuOnline=false;
    Serial.println("AVISO: IMU no detectada o no compatible en 0x68. Se reintentara.");
  }
  // AP iniciado al comienzo de setup(), antes de sensores y motores.
  auto servePanel=[](){
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.send_P(200,"text/html; charset=utf-8",INDEX_HTML);
  };
  server.on("/",HTTP_GET,servePanel);
  server.on("/servo",HTTP_GET,servePanel);
  server.on("/api/status",HTTP_GET,handleStatus);
  server.on("/api/command",HTTP_POST,handleCommand);
  server.onNotFound([](){server.send(404,"text/plain","Ruta no encontrada");});
  server.begin();
  Serial.println("\n=== Wally v1.6.4 · PID Roll + STOP manual + corte +/-45 grados ===");
  Serial.print("Wi-Fi: ");Serial.println(AP_NAME);
  Serial.print("Direccion: http://");Serial.println(WiFi.softAPIP());
  Serial.println("Lecturas reales: IMU, distancia (cm). GPIO23 LEDC sin inicializar.");
  Serial.println("Prueba: mover el servo y comprobar que contador TRIG sigue aumentando.");
}

void loop() {
  // Priorizar el muestreo y el PID ANTES de las tareas Wi-Fi/MP3/servo.
  updateImu();
  updatePIDControl();
  mp3Update();
  updateUltrasonic();
  updateServo();
  server.handleClient();
  updateMotorHardware();
  // Mostrar diagnóstico una vez por segundo sin saturar el monitor serie.
  static uint32_t lastReportMs = 0;
  if (millis() - lastReportMs >= 1000UL) {
    lastReportMs = millis();
    if(balanceEnabled) Serial.printf("[PID+MANUAL] eje=%s angle=%.2f error=%.2f gyro=%.1f OUT=%.1f drive=%s tilt=%.2f turn=%d PWM=%u/%u\n",
       tiltUseRoll?"ROLL":"PITCH",tiltUseRoll?roll:pitch,pidError,pidRate,pidOutput,
       driveCommand.c_str(),driveTiltAppliedDeg,driveTurnAppliedPwm,motorLeftPwm,motorRightPwm);
    if (ultraValid) Serial.printf("[RCWL-9610A] Distancia: %.1f cm\n", ultraDistanceCm);
    else Serial.printf("[RCWL-9610A] %s | ECHO:%s | TRIG:%lu | reintentos HIGH:%lu | timeouts:%lu\n",
      ultraStatus, digitalRead(ULTRA_ECHO_PIN)==HIGH?"HIGH":"LOW",
      (unsigned long)ultraTrigCount,
      (unsigned long)ultraHighRetryCount,
      (unsigned long)ultraTimeoutCount);
  }
  // Caducidad de comandos manuales si el telefono deja de enviar pulsaciones.
  if(!balanceEnabled && movement!="detenido" && motorPulseEndMs==0 && millis()-lastMoveMessage>MOTOR_TIMEOUT_MS){movement="detenido";stopMotorHardware();}
  delay(2);
}
