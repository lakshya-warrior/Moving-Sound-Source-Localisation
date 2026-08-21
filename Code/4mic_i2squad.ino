#include <Audio.h>
#include <Wire.h>
#include <SPI.h>

// Audio setup for quad I2S input
AudioInputI2SQuad       i2s_quad;
AudioRecordQueue        queue1, queue2, queue3, queue4;
AudioConnection         patchCord1(i2s_quad, 0, queue1, 0);
AudioConnection         patchCord2(i2s_quad, 1, queue2, 0);
AudioConnection         patchCord3(i2s_quad, 2, queue3, 0);
AudioConnection         patchCord4(i2s_quad, 3, queue4, 0);

// Packet structure
#pragma pack(push, 1)
struct AudioPacket {
  uint32_t timestamp;
  int16_t mic1[128];
  int16_t mic2[128];
  int16_t mic3[128];
  int16_t mic4[128];
};
#pragma pack(pop)

AudioPacket packet;

void setup() {
  Serial.begin(2000000);  // 2 Mbps
  while (!Serial);        // Wait for USB serial

  AudioMemory(60);
  queue1.begin();
  queue2.begin();
  queue3.begin();
  queue4.begin();

  packet.timestamp = 0;
}

void loop() {
  unsigned long startTime = micros();

  // Step 2: Send for 4 seconds
  while (micros() - startTime < 4000) {
    if (queue1.available() && queue2.available() &&
        queue3.available() && queue4.available()) {
      
      // Fill packet with audio data
      memcpy(packet.mic1, queue1.readBuffer(), 256);
      memcpy(packet.mic2, queue2.readBuffer(), 256);
      memcpy(packet.mic3, queue3.readBuffer(), 256);
      memcpy(packet.mic4, queue4.readBuffer(), 256);
      
      queue1.freeBuffer();
      queue2.freeBuffer();
      queue3.freeBuffer();
      queue4.freeBuffer();
      
      // Send packet
      packet.timestamp = millis();
      Serial.write((byte*)&packet, sizeof(packet));
    }
  }

  // Optional: clear any input junk before listening again
  while (Serial.available()) Serial.read();  // Clear input buffer
}


