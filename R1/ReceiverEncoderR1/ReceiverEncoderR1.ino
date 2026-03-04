// ================= UART =================
#define RXD2 5
#define TXD2 4

float rpm[10];

// buffer untuk satu baris data
char rxBuffer[150];
int bufferIndex = 0;

void setup() {

  Serial.begin(115200);
  while(!Serial);   // beri waktu USB aktif

  Serial2.setRX(5);
  Serial2.setTX(4);
  Serial2.begin(115200);
  Serial.println("Receiver Ready");
}

void loop() {

  if (Serial2.available()) {

    char c = Serial2.read();

    if (c == '\n') {

      rxBuffer[bufferIndex] = '\0';

      if (bufferIndex > 4) {   // minimal panjang valid

        parseRPM(rxBuffer);
      }

      bufferIndex = 0;
    }
    else if (c != '\r') {  // abaikan carriage return

      if (bufferIndex < sizeof(rxBuffer) - 1) {
        rxBuffer[bufferIndex++] = c;
      }
      else {
        bufferIndex = 0;  // reset kalau overflow
      }
    }
  }
}


// ================= PARSE FUNCTION =================
void parseRPM(char *data) {

  // cek header
  if (strncmp(data, "RPM ", 4) != 0) {
    return;  // bukan data RPM
  }

  // lewati "RPM "
  char *ptr = data + 4;

  int index = 0;
  char *token = strtok(ptr, ",");

  while (token != NULL && index < 10) {

    rpm[index] = atof(token);   // atau atoi kalau integer
    token = strtok(NULL, ",");
    index++;
  }

  // tampilkan hasil
  Serial.println("Received RPM:");

  for (int i = 0; i < 10; i++) {

  Serial.print(i);
  Serial.print(": ");
  Serial.print(rpm[i]);
  Serial.print(", ");
  }

  Serial.println();
}