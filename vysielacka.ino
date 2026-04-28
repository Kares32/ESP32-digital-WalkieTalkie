/*V50*/

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <driver/i2s.h>

#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_SS   4
#define LORA_RST  33
#define LORA_DIO0 32

#define I2S_WS    25
#define I2S_BCK   26
#define I2S_SDIN  34
#define I2S_SDOUT 27

#define PIN_PTT      22
#define PIN_AMP_SD   14
#define PIN_VIBRATOR 21
#define LED_GREEN    16
#define LED_YELLOW   5

#define HARDWARE_SAMPLE_RATE 16000 
#define LORA_PKT_SIZE        240
#define I2S_PORT             I2S_NUM_0
#define BUFFER_SIZE          36000

uint8_t *audioBuffer;
int bufferIndex = 0;
bool isReceiving = false;
unsigned long lastPacketTime = 0;


void setupI2S() {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX),
    .sample_rate = HARDWARE_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT, 
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false
  };
  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_BCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_SDOUT,
    .data_in_num = I2S_SDIN
  };
  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
}

void playAudio() {
  if (bufferIndex > 0) {
    Serial.print(">>> PREHRAVAM AUDIO: ");
    Serial.print(bufferIndex);
    Serial.println(" bajtov <<<");

    digitalWrite(PIN_AMP_SD, HIGH); 
    delay(150); 

    int pos = 0;
    while (pos < bufferIndex) {
      int32_t outBuf[256]; // Buffer pre zdvojnasobene data
      int toWrite = min(64, bufferIndex - pos);
      
      for (int i = 0; i < toWrite; i++) {
        // Hlasitost << 22 aby to v ziadnom pripade nechrcalo
        int32_t sample = ((int32_t)audioBuffer[pos + i] - 128) << 22; 
        

        outBuf[i * 4]     = sample; // Frame 1 Lavy
        outBuf[i * 4 + 1] = sample; // Frame 1 Pravy
        outBuf[i * 4 + 2] = sample; // Frame 2 Lavy
        outBuf[i * 4 + 3] = sample; // Frame 2 Pravy
      }
      
      size_t bytes_written;
      // 1 vzorka = 16 bajtov (2 framy * 2 kanaly * 4 bajty)
      i2s_write(I2S_PORT, outBuf, toWrite * 16, &bytes_written, portMAX_DELAY);
      pos += toWrite;
    }

    i2s_zero_dma_buffer(I2S_PORT);
    digitalWrite(PIN_AMP_SD, LOW); // Uspime zosilnovac
  }

  bufferIndex = 0;
  isReceiving = false;
  digitalWrite(LED_YELLOW, LOW);
  Serial.println("--- PREHRAVANIE UKONCENE ---");
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PTT, INPUT_PULLUP);
  pinMode(PIN_AMP_SD, OUTPUT);
  pinMode(PIN_VIBRATOR, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);

  digitalWrite(PIN_AMP_SD, LOW);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(PIN_VIBRATOR, LOW);

  audioBuffer = (uint8_t*)malloc(BUFFER_SIZE);
  if (!audioBuffer) while(1);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(433E6)) while(1);

  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(250E3);

  setupI2S(); 

  Serial.println("=========================================");
  Serial.println("=== Vyielacka READY ===");
  Serial.println("=========================================");
}

void loop() {
  if (digitalRead(PIN_PTT) == LOW) {
    digitalWrite(LED_YELLOW, HIGH);
    digitalWrite(PIN_AMP_SD, LOW); 
    i2s_zero_dma_buffer(I2S_PORT); 
    bufferIndex = 0;
    delay(50);

    Serial.println("--- NAHRAVAM (Hovor cisto a drz PTT) ---");
    
    float dc_last_in = 0;
    float dc_last_out = 0;
    bool first_sample = true;

    while (digitalRead(PIN_PTT) == LOW && bufferIndex < BUFFER_SIZE) {
      int32_t rawBuf[128]; // 64 stereo vzoriek
      size_t bytes_read;
      i2s_read(I2S_PORT, rawBuf, sizeof(rawBuf), &bytes_read, portMAX_DELAY);
      int frames = bytes_read / 8; // 8 bajtov na stereo ramec

      for (int i = 0; i < frames; i++) {
        // Berieme kazdu DRUHU vzorku, aby sme to zmensili z 16kHz na 8kHz pre LoRu
        if (i % 2 == 0 && bufferIndex < BUFFER_SIZE) {
            
            // Bezpecne zlucenie oboch kanalov
            int32_t L = rawBuf[i * 2] >> 16;
            int32_t R = rawBuf[i * 2 + 1] >> 16;
            float in_val = (float)(L + R); 
            
            if (first_sample) {
                dc_last_in = in_val;
                dc_last_out = 0;
                first_sample = false;
            }
            
            
            float out_val = in_val - dc_last_in + 0.995 * dc_last_out;
            dc_last_in = in_val;
            dc_last_out = out_val;
            
            int32_t corrected = (int32_t)out_val; 
            
            // 8-bit kompresia bez osekavania vln!
            int32_t compressed = corrected >> 8; 
            
            if (compressed > 127)  compressed = 127;
            if (compressed < -128) compressed = -128;
            audioBuffer[bufferIndex++] = compressed + 128;
        }
      }
    }

    Serial.printf("Nahrate: %d bajtov.\n", bufferIndex);
    
    Serial.println("Odosielam...");
    for (int i = 0; i < bufferIndex; i += LORA_PKT_SIZE) {
      int chunkSize = min(LORA_PKT_SIZE, bufferIndex - i);
      LoRa.beginPacket();
      LoRa.write(0x01);
      LoRa.write(&audioBuffer[i], chunkSize);
      LoRa.endPacket();
      delay(15); 
    }

    // Odoslanie ukoncovacich paketov (poistka)
    for (int k = 0; k < 5; k++) {
      LoRa.beginPacket();
      LoRa.write(0xFF);
      LoRa.endPacket();
      delay(20);
    }

    bufferIndex = 0;
    i2s_zero_dma_buffer(I2S_PORT); // Vycisti I2S po ukonceni
    digitalWrite(LED_YELLOW, LOW);
    Serial.println("--- ODOSLANE ---");
  }

  // --- RX MODE ---
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    uint8_t header = LoRa.read();

    if (header == 0x01) {
      if (!isReceiving) {
        isReceiving = true;
        bufferIndex = 0;
        digitalWrite(LED_YELLOW, HIGH);
      }
      lastPacketTime = millis();
      int bytesToRead = packetSize - 1;
      int bytesRead = 0;
      while (LoRa.available() && bytesRead < bytesToRead && bufferIndex < BUFFER_SIZE) {
        audioBuffer[bufferIndex++] = LoRa.read();
        bytesRead++;
      }
    }
    else if (header == 0xFF && isReceiving) {
      playAudio();
    }
  }

  if (isReceiving && (millis() - lastPacketTime > 1500)) {
    playAudio();
  }
}
