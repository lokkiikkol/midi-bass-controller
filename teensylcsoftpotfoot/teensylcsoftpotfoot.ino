#include <Arduino.h>
#include <MIDI.h>
//#include <elapsedMillis.h>
#include <WS2812Serial.h>

MIDI_CREATE_INSTANCE(HardwareSerial, Serial2, MIDI); //rx pin 9 tx pin 10

#define OLED_RESET U8X8_PIN_NONE  // Reset pin
#define OLED_SDA 5
#define OLED_SCL 6
#define SOFTPOT  22

#define OFF    0x000000
#define RED    0x090000
#define GREEN  0x000802
#define BLUE   0x000008
#define YELLOW 0x050600
#define WHITE  0x060606

int softpot_lookup[72] {
30,126,225,314,430,520,
618,690,780,858,934,1001,
1065,1130,1190,1255,1307,
1369,1419,1465,1511,1552,
1604,1644,1688,1716,1758,
1798,1834,1870,1900,1930,
1962,1990,2026,2052,2086,
2115,2139,2163,2190,2219,
2241,2266,2283,2310,2333,
2352,2374,2388,2408,2432,
2453,2471,2492,2510,2524,
2541,2560,2581,2599,2613,
2626,2639,2650,2665,2684,
2703,2720,2730,2743,2755
};

// How many leds in your strip?


const int numled = 72;
const int pin = 24;

byte drawingMemory[numled*3];         //  3 bytes per LED
DMAMEM byte displayMemory[numled*12]; // 12 bytes per LED

WS2812Serial leds(numled, displayMemory, drawingMemory, pin, WS2812_GRB);



//U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, OLED_RESET, OLED_SCL, OLED_SDA);
//U8G2_SH1106_72X40_WISE_F_HW_I2C u8g2(U8G2_R0,U8X8_PIN_NONE,6,5);
/*int width = 72;
int height = 40;
int xOffset = 28;  // = (132-w)/2
int yOffset = 24;  // = (64-h)/2
*/
int color[9] {BLUE,RED,YELLOW,GREEN,BLUE,RED,YELLOW,GREEN,WHITE};
//watch out, snap-back on channel 6 is only an example
byte led_pos[10] {0,0,0,0,0,0,35,0,0,0};
byte midi_val[10] {0,0,0,0,0,0,63,0,0,0};
int fx_nr = 0;
int led = 0;
int midi_linear = 0;
int old_led = 0;
int old_midi = 128;
int pos = 0;
int diff = 0;
bool fill = 0;
bool touched = 0;

elapsedMillis thin = 0;
elapsedMillis debounce = 0;
/*void handle_oled(int nr) {
 
  u8g2.clearBuffer();
  
  //char buffer[20];
 // snprintf(buffer, sizeof(buffer), "%d", c);
 // u8g2.drawStr(xOffset + 0, yOffset + 20, buffer);
 switch (nr) {
  case 0:
  u8g2.drawStr(xOffset + 0, yOffset + 35,"REV");
 break;
 default:
 u8g2.drawStr(xOffset + 0, yOffset + 35,"NON");
 break;
 }
  u8g2.sendBuffer();
} */


void setup(void) {
  pinMode(17,INPUT_DISABLE);
  pinMode(22,INPUT_DISABLE);
  analogReadResolution(12);
    usbMIDI.begin();
    MIDI.begin();
    MIDI.turnThruOff();
  // Serial.begin(9600);
     leds.begin();
     for (int i=0;i<numled;i++) {
      leds.setPixel(i,OFF);
  }
  leds.show();
   //test LED strip 
/*for (int i=0; i < NUM_LEDS; i++) {
leds[i] = CRGB(50,0,0);
FastLED.show();
delay(100);
leds[i] = CRGB(0,0,0);
FastLED.show();
delay(100);
} */

  //u8g2.begin();
  //u8g2.setContrast(255);     // set contrast to maximum
  //u8g2.setBusClock(400000);  //400kHz I2C
  //u8g2.setFont(u8g2_font_osb26_tf);
 // handle_oled(0);
}

void loop(void) {
  if (MIDI.read())                // Is there a MIDI message incoming ?
    {
        switch(MIDI.getType())      // Get the type of the message we caught
        {
            case midi::ControlChange:       // If it is a ControlChange
                if(MIDI.getData1() == 7) {
                  //save old position before changing fx_nr
                  led_pos[fx_nr] = led;
                  midi_val[fx_nr] = midi_linear;
                  //turn off current led
                  leds.setPixel(led,OFF);
                  leds.show();
                  fx_nr = MIDI.getData2();
                  //change if you need more then 8 fx
                  if (fx_nr > 8) fx_nr = 8;
                  //recall new led position
                  led = led_pos[fx_nr];
                  leds.setPixel(led,color[fx_nr]);
                  leds.show();
                  midi_linear = midi_val[fx_nr];
                  // not needed in slave mode on irfoot pedal
                //  MIDI.sendControlChange(12, midi_linear, 1);
                  usbMIDI.sendControlChange(12,midi_linear,1);
                  old_midi = midi_linear;
                  old_led = led;
                //  handle_oled(fx_nr);
                }  
                break;
            // See the online reference for other message types
            default:
                break;
        }
    }

      if (usbMIDI.read())                // Is there a MIDI message incoming ?
    {
        switch(usbMIDI.getType())      // Get the type of the message we caught
        {
            case midi::ControlChange:       // If it is a ControlChange
                if(usbMIDI.getData1() == 7) {
                  //save old position before changing fx_nr
                  led_pos[fx_nr] = led;
                  midi_val[fx_nr] = midi_linear;
                  //turn off current led
                  leds.setPixel(led,OFF);
                  leds.show();
                  fx_nr = usbMIDI.getData2();
                  //recall new led position
                  led = led_pos[fx_nr];
                  leds.setPixel(led,color[fx_nr]);
                  leds.show();
                  old_led = led;
                  midi_linear = midi_val[fx_nr];
                  // not needed if in slave mode
              //    MIDI.sendControlChange(12, midi_linear, 1);
                  usbMIDI.sendControlChange(12,midi_linear,1);
                  old_midi = midi_linear;
                //  handle_oled(fx_nr);
                }  
                break;
            // See the online reference for other message types
            default:
                break;
        }
    }
    
int reading =   analogRead(SOFTPOT);
/*for (byte i=0; i<12; i++) {
  read_array[i] = analogRead(SOFTPOT);
}
std::sort(read_array, read_array + read_n);
int reading = 0;
for (byte i=0; i<3; i++) {
  reading = read_array[i] + reading;
}
reading = reading / 3; */
//sort by size here, disregard highest 6 values or something..


if (thin >= 6) { // only send midi every 3ms
   
for (byte j=0; j<72; j++) {
    if ((reading > 3200)) {
    if (touched) {  
      touched = 0;
      debounce = 0;
      //example for snap back on release:
      if (fx_nr == 6) {
        led = 35;
        leds.setPixel(led,color[fx_nr]);
        leds.setPixel(old_led,OFF);
        leds.show();
        old_led = led;
        MIDI.sendControlChange(12, 63, 1);
        usbMIDI.sendControlChange(12,63,1);
        old_midi = midi_linear;
      }
    }
 
      break;
    }
  
  if ((reading <= softpot_lookup[j]) && (debounce > 100)) {

 if (touched) { 
 if ((old_led - j) > -2) led = j;
 else led = old_led;
 } else {
  led = j;
 }
 if (j) {
 diff = softpot_lookup[led] - softpot_lookup[led-1];

  pos = reading - softpot_lookup[led-1];
 if (pos > (diff/2)) fill = 1;
 else fill = 0;
 
 }

 midi_linear = (((led*2) + fill)*8)/9 ;
  touched = 1;
   break;
  }
  }

if (led > 71) led = 71;
if (led<0) led = 0;
if (old_led != led) {

leds.setPixel(led,color[fx_nr]);

leds.setPixel(old_led,OFF);
leds.show();
old_led = led;
}
if (midi_linear > 127) midi_linear = 127;
if (midi_linear < 0) midi_linear = 0;
if (midi_linear != old_midi) {

MIDI.sendControlChange(12, midi_linear, 1);
usbMIDI.sendControlChange(12,midi_linear,1);
old_midi = midi_linear;
}

thin = 0;

}
}