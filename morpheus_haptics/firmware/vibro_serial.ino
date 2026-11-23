/*
vibro_serial.ino - Drives the 12-motor haptic band
*/

/*Motors on the board*/
const int VM0 = 2;
const int VM1 = 3;
const int VM2 = 4;
const int VM3 = 5;
const int VM4 = 6;
const int VM5 = 7;
const int VM6 = 8;
const int VM7 = 9;
const int VM8 = 10;
const int VM9 = 11;
const int VM10 = 12;
const int VM11 = 13;

const int motors[12] = {VM0, VM1, VM2, VM3, VM4, VM5, VM6, VM7, VM8, VM9, VM10, VM11};

/*Wasn't sure about exact settings so these might need to be tuned*/
const float MAX_RANGE_M = 0.07;       
const float FULL_STRENGTH_M = 0.01;   
const float NO_DIRECTION_M = 0.001;   
const int MIN_STRENGTH = 80;          
const int MAX_STRENGTH = 255;
const unsigned long TIMEOUT_MS = 300;

const int BUFFER_SIZE = 40;    

bool motorsOn = false;
unsigned long lastCommandMs = 0;

/*Set up the motors*/
void setup()
{
  Serial.begin(115200);
  for (int i = 0; i < 12; i++) {
    pinMode(motors[i], OUTPUT);
  }

  vibro_motor(0, 0, 0);
}

/*Given unit vector, control the appropriate motors*/
void vibro_motor(float x, float y, int magnitude){

  for (int i = 0; i < 12; i++) {
    float angle = i * 2 * PI / 12;
    float dot = cos(angle) * x + sin(angle) * y;

    if (dot < 0){
      dot = 0;
    }

    analogWrite(motors[i], dot * magnitude);
  }
}

void stop_motors()
{
  vibro_motor(0, 0, 0);
  motorsOn = false;
}

/*Reads the number at text. Returns false if there isn't one*/
bool read_number(const char* text, float& value)
{
  char* end;
  value = strtod(text, &end);
  return end != text;
}

/*Pulls the values out of <M, Y, Z>. Returns false if the text is malformed*/
bool parse_command(const char* text, char& mode, float& y, float& z)
{
  const char* modeText = strstr(text, "M:");
  const char* yText = strstr(text, "Y:");
  const char* zText = strstr(text, "Z:");

  if (modeText == NULL || yText == NULL || zText == NULL) {
    return false;
  }

  mode = modeText[2];

  if (mode < '0' || mode > '4') {
    return false;
  }

  return read_number(yText + 2, y) && read_number(zText + 2, z);
}

/*Turns a parsed command into motor output*/
void apply_command(char mode, float y, float z)
{
  
  if (fabs(y) >= MAX_RANGE_M) y = 0;
  if (fabs(z) >= MAX_RANGE_M) z = 0;

  float distance = sqrt(y * y + z * z);

  if (mode == '0' || distance < NO_DIRECTION_M || distance >= MAX_RANGE_M) {
    stop_motors();
    return;
  }

  
  float closeness = (MAX_RANGE_M - distance) / (MAX_RANGE_M - FULL_STRENGTH_M);

  closeness = constrain(closeness, 0.0, 1.0);

  int strength = MIN_STRENGTH + closeness * (MAX_STRENGTH - MIN_STRENGTH);


  vibro_motor(y / distance, z / distance, strength);
  motorsOn = true;
}

/*Collects characters between < and > without making the loop wait for them*/
void read_serial()
{
  static char buffer[BUFFER_SIZE];
  static int length = 0;
  static bool inCommand = false;

  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '<') {
      inCommand = true;
      length = 0;
    } else if (!inCommand) {
    } else if (c == '>') {
      inCommand = false;
      buffer[length] = '\0';

      char mode;
      float y, z;
      if (parse_command(buffer, mode, y, z)) {
        lastCommandMs = millis();
        apply_command(mode, y, z);
      }
    } else if (length < BUFFER_SIZE - 1) {
      buffer[length] = c;
      length++;
    } else {
      inCommand = false;
    }
  }
}

void loop()
{
  read_serial();

  if (motorsOn && millis() - lastCommandMs > TIMEOUT_MS) {
    stop_motors();
  }
}
