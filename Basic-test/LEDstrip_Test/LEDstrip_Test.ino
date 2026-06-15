#include <FastLED.h>

#define LED_PIN     5
#define NUM_LEDS    35
#define BRIGHTNESS  85
#define LED_TYPE    WS2812B
#define COLOR_ORDER GRB
CRGB leds[NUM_LEDS];


void setup() {
 FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
  
  // TAMBAHKAN BARIS INI: Batasi arus maksimal ke 500mA (0.5A) 
  // FastLED otomatis akan meredupkan LED jika tarikan arusnya melebihi 500mA
  FastLED.setMaxPowerInVoltsAndMilliamps(5, 500); 
  
  FastLED.setBrightness(BRIGHTNESS); 
  FastLED.clear(); FastLED.show();
}

void loop() {
  // put your main code here, to run repeatedly:
      uint8_t wave = beatsin8(40, 50, 255);
      fill_solid(leds, NUM_LEDS, CHSV(160, 255, wave)); // Cyan wave saat disetir Nav2
      FastLED.show();
      delay(20);
}
