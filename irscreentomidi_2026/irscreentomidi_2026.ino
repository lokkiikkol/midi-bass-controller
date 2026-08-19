// irscreen touch as a foot controller for xy (two parameters)
//usable led-pins
//   Teensy 4.0:  1, 8, 14, 17, 20, 24, 29, 39
//free from those: 20,24,29,39


#include "USBHost_t36.h"
#include <WS2812Serial.h>
#include <MIDI.h>

#define BUTTON_1 2
#define BUTTON_2 3
#define BUTTON_3 4
#define BUTTON_4 5
#define BUTTON_5 6
#define BUTTON_6 14
#define BUTTON_7 15
#define BUTTON_8 16
#define BUTTON_9 17

#define LED_TEMPO 7


#define OFF    0x000000
#define RED    0x090000
#define GREEN  0x000802
#define BLUE   0x000008
#define YELLOW 0x050600
#define WHITE  0x060606
#define PINK   0x050005
#define TOGGLE 0x070200
#define TOGGLE2 0x000707

#define TOGGLE_CC 27 //start of all the toggle cc's 
#define MAX_VAL 100 //maximum value for the toggle and onset cc's ("volume")
#define MAX_CHANNEL 11 //maximum instrument sends to control...
#define MAX_FX_CHANNELS 2 //how many different fx channels you can use (how many different sets of the controls to different fx you can send)
#define DEBUG 1

#define DEBOUNCE_TIME 120

const int numled = 97 + 18 + 21; //97 for x-y position, 18 for side-display, 21 for the switchstates (only 5 used for buttons others for alternative functions)
#define BT1_LED  numled - 1
#define BT2_LED  numled - 6
#define BT3_LED  numled - 11
#define BT4_LED  numled - 16
#define BT5_LED  numled - 21
const int button_Led[5] {BT1_LED,BT2_LED,BT3_LED,BT4_LED,BT5_LED};
const int led_pin = 8;
byte drawingMemory[numled*3];         //  3 bytes per LED
DMAMEM byte displayMemory[numled*12];
WS2812Serial leds_ws(numled, displayMemory, drawingMemory, led_pin, WS2812_GRB);

const int led_hor = 54;
const int led_ver = 43;
MIDI_CREATE_INSTANCE(HardwareSerial, Serial1, MIDI1);
MIDI_CREATE_INSTANCE(HardwareSerial,Serial5, MIDI2); // pin 20 for tx pin 21 for rx
USBHost myusb;
USBHub hub1(myusb);
USBHub hub2(myusb);
USBHIDParser hid1(myusb);
USBHIDParser hid2(myusb);
USBHIDParser hid3(myusb);
USBHIDParser hid4(myusb);
USBHIDParser hid5(myusb);
MouseController mouse1(myusb);



USBDriver *drivers[] = {&hub1, &hub2, &hid1, &hid2, &hid3, &hid4, &hid5};
#define CNT_DEVICES (sizeof(drivers)/sizeof(drivers[0]))
const char * driver_names[CNT_DEVICES] = {"Hub1","Hub2", "HID1" , "HID2", "HID3", "HID4", "HID5"};
bool driver_active[CNT_DEVICES] = {false, false, false, false};

// Lets also look at HID Input devices
USBHIDInput *hiddrivers[] = {&mouse1};
#define CNT_HIDDEVICES (sizeof(hiddrivers)/sizeof(hiddrivers[0]))
const char * hid_driver_names[CNT_DEVICES] = {"Mouse1"};
bool hid_driver_active[CNT_DEVICES] = {false, false};



bool mouse_active = 0;
bool mouse_old = 0;
int old_y[5][MAX_FX_CHANNELS] = {0,0,0,0,0,0,0,0,0,0};
int old_x[5][MAX_FX_CHANNELS] = {0,0,0,0,0,0,0,0,0,0};
int led_old_y[5][MAX_FX_CHANNELS] = {42,42,42,42,42,42,42,42,42,42};
int led_old_x[5][MAX_FX_CHANNELS] = {0,0,0,0,0,0,0,0,0,0};
uint8_t div_lookup[8] = {5,14,101,20,108,25,30,72};
int toggle_color[MAX_FX_CHANNELS] {TOGGLE,TOGGLE2};
elapsedMillis timer = 0;
elapsedMillis debug;
unsigned int debug_count = 0;


//buttons
const int button_Pin[9] {BUTTON_1,BUTTON_2,BUTTON_3,BUTTON_4,BUTTON_5,BUTTON_6,BUTTON_7,BUTTON_8,BUTTON_9};
bool button_Status[9] {0,0,0,0,0,0,0,0,0};
bool button_Old[9] {1,1,1,1,1,1,1,1,1};
elapsedMillis button_Debounce[9] {0,0,0,0,0,0,0,0,0};
bool button_Toggle[5][MAX_FX_CHANNELS][MAX_CHANNEL] = {}; //lower row of buttons
bool toggle_Actions[4] {0,0,0,0}; //upper row of buttons...
uint8_t fx_nr = 0;
uint8_t old_fx = 0;
//tap stuff
int tap_count = 0;
elapsedMillis tap_time = 0;
elapsedMillis tapresettime = 3000;
elapsedMillis led_tempo_timer = 0;
unsigned int led_tempo = 1000;
bool tap_lit = 0;

//stuff coming from the midibass
int current_channel = 0;
int momentary_channel = 0;
int old_channel = 0;
//set midi channel for all the fx params that you send, switched by button6 in upper row
int fx_channel = 0;
//combine fx_nr and fx_channel into a variable to determine softpot-control
int softpot_channel = 0;
void setup()
{
  while (!Serial && millis() < 1200) ; // wait for Arduino Serial Monitor
 
   MIDI1.begin(MIDI_CHANNEL_OMNI);
   MIDI1.turnThruOff();
   MIDI2.begin(MIDI_CHANNEL_OMNI);
   MIDI2.turnThruOff();
  myusb.begin();

 
  pinMode(13,INPUT_DISABLE);
  for (uint8_t i = 0; i < 9; i++) {
  pinMode(button_Pin[i],INPUT_PULLUP);
  }
  pinMode(LED_TEMPO,OUTPUT);
  leds_ws.begin();
  for (uint8_t i = 0; i < numled; i++) {
    leds_ws.setPixel(i,OFF);
  }
  //fx channel "1" on startup indicated by pink light in right row...
 leds_ws.setPixel(97,PINK);
leds_ws.show();



for (uint8_t i = 0; i < 5; i++) {
  for (uint8_t j = 0; j < MAX_CHANNEL; j++) {
    for (uint8_t k = 0; k < MAX_FX_CHANNELS; k++) {
      button_Toggle[i][k][j] = 0;
    //  button_Toggle[i][k][j] = 0;
    }
  }
}
    for (uint8_t i = 0; i < CNT_DEVICES; i++) {
    if (*drivers[i] != driver_active[i]) {
      if (driver_active[i]) {
        Serial.printf("*** Device %s - disconnected ***\n", driver_names[i]);
        driver_active[i] = false;
      } else {
        Serial.printf("*** Device %s %x:%x - connected ***\n", driver_names[i], drivers[i]->idVendor(), drivers[i]->idProduct());
        driver_active[i] = true;

        const uint8_t *psz = drivers[i]->manufacturer();
        if (psz && *psz) Serial.printf("  manufacturer: %s\n", psz);
        psz = drivers[i]->product();
        if (psz && *psz) Serial.printf("  product: %s\n", psz);
        psz = drivers[i]->serialNumber();
        if (psz && *psz) Serial.printf("  Serial: %s\n", psz);
      }
    }
  }

  for (uint8_t i = 0; i < CNT_HIDDEVICES; i++) {
    if (*hiddrivers[i] != hid_driver_active[i]) {
      if (hid_driver_active[i]) {
        Serial.printf("*** HID Device %s - disconnected ***\n", hid_driver_names[i]);
        hid_driver_active[i] = false;
      } else {
        Serial.printf("*** HID Device %s %x:%x - connected ***\n", hid_driver_names[i], hiddrivers[i]->idVendor(), hiddrivers[i]->idProduct());
        hid_driver_active[i] = true;

        const uint8_t *psz = hiddrivers[i]->manufacturer();
        if (psz && *psz) Serial.printf("  manufacturer: %s\n", psz);
        psz = hiddrivers[i]->product();
        if (psz && *psz) Serial.printf("  product: %s\n", psz);
        psz = hiddrivers[i]->serialNumber();
        if (psz && *psz) Serial.printf("  Serial: %s\n", psz);
        // Note: with some keyboards there is an issue that they don't output in boot protocol mode
        // and may not work.  The above code can try to force the keyboard into boot mode, but there
        // are issues with doing this blindly with combo devices like wireless keyboard/mouse, which
        // may cause the mouse to not work.  Note: the above id is in the builtin list of
        // vendor IDs that are already forced
        #if 0  // In list in older, newer code should support the N Key rollover directly
     
        #endif
      }
    }
  }
}


void loop()
{
   myusb.Task();
  if (MIDI2.read()) {
     byte data1 = MIDI2.getData1();
byte data2 = MIDI2.getData2();
byte type = MIDI2.getType();
byte channel = MIDI2.getChannel();
if ((type == 0xB0) && (data1 == 12)) {
  switch (softpot_channel) {
    case 0:
    usbMIDI.sendControlChange(74,data2,11);
    break;
    case 1:
    usbMIDI.sendControlChange(75,data2,11);
    break;
    case 2:
    usbMIDI.sendControlChange(76,data2,11);
    break;
    case 3:
    usbMIDI.sendControlChange(77,data2,11);
    break;
    case 4:
    break;
    case 5:
    break;
    case 6:
    break;
    case 7:
    usbMIDI.sendControlChange(92,data2,16);
    break;
    case 8:
    usbMIDI.sendControlChange(95,data2,11);
    default:
    break;
  }
  
  }
  }
  if(usbMIDI.read()) {
      uint8_t type =       usbMIDI.getType();
      uint8_t data1 =       usbMIDI.getData1();
      uint8_t data2 =       usbMIDI.getData2();
      uint8_t channel =     usbMIDI.getChannel();
      uint8_t cable =       usbMIDI.getCable();
    
    if ((type == 0xB0) && (data1 == 6)) {
      current_channel = data2 - 2;
      if (current_channel < 0) current_channel = 0;
      if (current_channel >= MAX_CHANNEL) current_channel = MAX_CHANNEL - 1;
      //do something with that channel info, switch some fx controls etc...
      if (current_channel != old_channel) {
        leds_ws.setPixel(numled-1-21-current_channel,PINK);
        leds_ws.setPixel(numled-1-21-old_channel,OFF);
        leds_ws.show();
        for (uint8_t i=0;i<4;i++) { //button 5 has no led since it is only used for tap-tempo...
          for (uint8_t j=0;j<MAX_FX_CHANNELS;j++) {
        if (button_Toggle[i][j][current_channel] == 1) {
          leds_ws.setPixel(button_Led[i]-j,toggle_color[j]);
        } else {
          leds_ws.setPixel(button_Led[i]-j,OFF);
        }
        }
        }
if (fx_nr == 0) {
              for (uint8_t i=0;i<5;i++) { 
    leds_ws.setPixel(led_old_y[i][fx_channel],OFF);
      leds_ws.setPixel(led_old_x[i][fx_channel] + led_ver,OFF);
    }
if (current_channel < 10) {
  leds_ws.setPixel(led_old_y[0][fx_channel],BLUE);
 leds_ws.setPixel(led_old_x[0][fx_channel] + led_ver,BLUE);

  MIDI2.sendControlChange(7,0 + 4*fx_channel,1);
   softpot_channel = 0 + 4*fx_channel;
}
else {
  leds_ws.setPixel(led_old_y[4][0],WHITE);
  leds_ws.setPixel(led_old_x[4][0] + led_ver,WHITE);
MIDI2.sendControlChange(7,8,1);
     softpot_channel = 8;
} 
}
        leds_ws.show();
        old_channel = current_channel;
      }
    }
  }


 /*  debug_count = debug_count + 1;
  if (debug >= 1000) {
    Serial.println(debug_count);
    debug_count = 0;
    debug = 0;
  } */
//blink tempo led
  if (led_tempo_timer < (led_tempo/2) && !tap_lit) {
   digitalWrite(LED_TEMPO,HIGH);
    tap_lit = 1;
  } else if (led_tempo_timer < led_tempo && tap_lit) {
  digitalWrite(LED_TEMPO,LOW);
    tap_lit = 0;
  } else if (led_tempo_timer >= led_tempo) {
    led_tempo_timer = 0;
  }
  //read buttons
  for (uint8_t i=0;i<9;i++) {
  button_Status[i] = digitalRead(button_Pin[i]);
  }
//start of button1
  if (!button_Status[0] && button_Old[0]) {
    if (button_Debounce[0] > DEBOUNCE_TIME) {
      for (uint8_t i=0;i<5;i++) { 
    leds_ws.setPixel(led_old_y[i][fx_channel],OFF);
      leds_ws.setPixel(led_old_x[i][fx_channel] + led_ver,OFF);
    }
if (current_channel < 10) {
  leds_ws.setPixel(led_old_y[0][fx_channel],BLUE);
 leds_ws.setPixel(led_old_x[0][fx_channel] + led_ver,BLUE);
}
else {
  leds_ws.setPixel(led_old_y[4][0],WHITE);
  leds_ws.setPixel(led_old_x[4][0] + led_ver,WHITE);
}   
    leds_ws.show();
   if (fx_nr == 0) {
   if (!button_Toggle[fx_nr][fx_channel][current_channel]) { 
    button_Toggle[fx_nr][fx_channel][current_channel] = 1;
 /*   unsigned char S_array_freeze_on[] = {                         // MIDI SYSEX or command array data
  0xF0, 0x00, 0x20, 0x32, 0x32, //prefix
  0x2F, 0x66, 0x78, 0x2F, //fx
  0x31, //fx number (1 to 4)
  0x2F, 0x70, 0x61, 0x72, 0x2F, //par
  0x31, 0x33, //parameter number 0x31 for some delays 0x32 for others apparently...
  0x20,
  0x4F, 0x4E, //(delay time 3 0 0 0 (s ts hs ms))
  0xF7 //suffix
};
const int S_size_freeze_on = sizeof(S_array_freeze_on) / sizeof(char);
 MIDI1.sendSysEx(S_size_freeze_on,S_array_freeze_on); */
if (current_channel < 10) usbMIDI.sendControlChange(TOGGLE_CC + (current_channel*4),MAX_VAL,fx_channel + 1);
else usbMIDI.sendControlChange(TOGGLE_CC + (current_channel*4) + 4,MAX_VAL,fx_channel + 1); //send vox-fx toggle outside the "normal" cc range for fx switching (hence the +4)
    //turn on/off an fx or maybe tap
    leds_ws.setPixel(button_Led[0]-fx_channel,toggle_color[fx_channel]);
    if (current_channel == 10) leds_ws.setPixel(button_Led[0] - (2 + fx_channel),PINK);
    leds_ws.show();
    }
    else {
  /*     unsigned char S_array_freeze_off[] = {                         // MIDI SYSEX or command array data
  0xF0, 0x00, 0x20, 0x32, 0x32, //prefix
  0x2F, 0x66, 0x78, 0x2F, //fx
  0x31, //fx number (1 to 4)
  0x2F, 0x70, 0x61, 0x72, 0x2F, //par
  0x31, 0x33, //parameter number 0x31 for some delays 0x32 for others apparently...
  0x20,
  0x4F, 0x46, 0x46, //(delay time 3 0 0 0 (s ts hs ms))
  0xF7 //suffix
};
const int S_size_freeze_off = sizeof(S_array_freeze_off) / sizeof(char);
 MIDI1.sendSysEx(S_size_freeze_off,S_array_freeze_off); */
   //turn on/off an fx or maybe tap
      button_Toggle[fx_nr][fx_channel][current_channel] = 0;
 if (current_channel < 10) usbMIDI.sendControlChange(TOGGLE_CC + (current_channel*4),0,fx_channel + 1);
 else usbMIDI.sendControlChange(TOGGLE_CC + (current_channel*4) + 4,0,fx_channel + 1);//send vox-fx toggle outside the "normal" cc range for fx switching (hence the +4)
      leds_ws.setPixel(button_Led[0]-fx_channel,OFF);
      if (current_channel == 10) leds_ws.setPixel(button_Led[0] - (2 + fx_channel),OFF);
    leds_ws.show();
    }
    usbMIDI.sendControlChange(18,127,fx_channel + 1);
    }
     fx_nr = 0;
   if (current_channel < 10) { 
    MIDI2.sendControlChange(7,0 + 4*fx_channel,1);
     softpot_channel = 0 + 4*fx_channel;
   } else {
MIDI2.sendControlChange(7,8,1);
     softpot_channel = 8;
   }
#ifdef DEBUG
   Serial.println("button 1 ");
 #endif
  
    button_Debounce[0] = 0;
    } else button_Status[0] = 1;
  }

    if (button_Status[0] && !button_Old[0]) {
    if (button_Debounce[0] > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button1 released");
   #endif
    //do something when released
    usbMIDI.sendControlChange(18,0,fx_channel + 1);
    button_Debounce[0] = 0;
    } else button_Status[0] = 0;
  }
  button_Old[0] = button_Status[0];
  //end of button1

//start of button2
  if (!button_Status[1] && button_Old[1]) {
    if (button_Debounce[1] > DEBOUNCE_TIME) {
      for (uint8_t i=0;i<5;i++) { 
    leds_ws.setPixel(led_old_y[i][fx_channel],OFF);
      leds_ws.setPixel(led_old_x[i][fx_channel] + led_ver,OFF);
    }
leds_ws.setPixel(led_old_y[1][fx_channel],RED);
      leds_ws.setPixel(led_old_x[1][fx_channel] + led_ver,RED);
      
    leds_ws.show();
   if (fx_nr == 1) { 
   if (!button_Toggle[fx_nr][fx_channel][current_channel]) { 
    button_Toggle[fx_nr][fx_channel][current_channel] = 1;
    usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),MAX_VAL,fx_channel + 1);
    leds_ws.setPixel(button_Led[1]-fx_channel,toggle_color[fx_channel]);
    leds_ws.show();
    //turn on/off an fx or maybe tap
    }
    else {
      usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),0,fx_channel + 1);
   //turn on/off an fx or maybe tap
      button_Toggle[fx_nr][fx_channel][current_channel] = 0;
      leds_ws.setPixel(button_Led[1]-fx_channel,OFF);
    leds_ws.show();
      
    }
    usbMIDI.sendControlChange(20,127,fx_channel + 1);
   }

fx_nr = 1;
 MIDI2.sendControlChange(7,1 + 4*fx_channel,1);
 softpot_channel = 1 + 4*fx_channel;
#ifdef DEBUG
   Serial.println("button 2");
 #endif
  
    button_Debounce[1] = 0;
    } else button_Status[1] = 1;
  }

    if (button_Status[1] && !button_Old[1]) {
    if (button_Debounce[1] > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button2 released");
   #endif
   usbMIDI.sendControlChange(20,0,fx_channel + 1);
    //do something when released
    button_Debounce[1] = 0;
    } else button_Status[1] = 0;
  }
  button_Old[1] = button_Status[1];
  //end of button2

//start of button3
  if (!button_Status[2] && button_Old[2]) {
    if (button_Debounce[2] > DEBOUNCE_TIME) {
      for (uint8_t i=0;i<5;i++) { 
    leds_ws.setPixel(led_old_y[i][fx_channel],OFF);
      leds_ws.setPixel(led_old_x[i][fx_channel] + led_ver,OFF);
    }
leds_ws.setPixel(led_old_y[2][fx_channel],YELLOW);
      leds_ws.setPixel(led_old_x[2][fx_channel] + led_ver,YELLOW);
      
    leds_ws.show();
   if (fx_nr == 2) {
   if (!button_Toggle[fx_nr][fx_channel][current_channel]) {
    if (fx_channel == 1) {
 button_Toggle[fx_nr][fx_channel][current_channel] = 1;
     usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),MAX_VAL,fx_channel + 1);
     leds_ws.setPixel(button_Led[2]-fx_channel,toggle_color[fx_channel]);
    leds_ws.show();
    }
    }
    else {
       if (fx_channel == 1) {
 usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),0,fx_channel + 1);
   //turn on/off an fx or maybe tap
      button_Toggle[fx_nr][fx_channel][current_channel] = 0;
      leds_ws.setPixel(button_Led[2]-fx_channel,OFF);
    leds_ws.show();
       }
    }
    usbMIDI.sendControlChange(22,127,fx_channel + 1);
    
   if(fx_channel ==0 ) { //usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),MAX_VAL,fx_channel + 1); //also open the matrix at that slot to record into grainer
    leds_ws.setPixel(button_Led[2]-fx_channel,toggle_color[fx_channel]);
    leds_ws.show();
   }
   }
    fx_nr = 2;
     MIDI2.sendControlChange(7,2 + 4*fx_channel,1);
     softpot_channel = 2 + 4*fx_channel;
#ifdef DEBUG
   Serial.println("button 3");
 #endif
  
    button_Debounce[2] = 0;
    } else button_Status[2] = 1;
  }

    if (button_Status[2] && !button_Old[2]) {
    if (button_Debounce[2] > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button3 released");
   #endif
   usbMIDI.sendControlChange(22,0,fx_channel + 1);
   
   if(fx_channel == 0) { //usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),0,fx_channel + 1); //also close the matrix slot 
  
      leds_ws.setPixel(button_Led[2]-fx_channel,OFF);
      leds_ws.show();
   }
    //do something when released
    button_Debounce[2] = 0;
    } else button_Status[2] = 0;
  }
  button_Old[2] = button_Status[2];
  //end of button3
  
  //start of button4
  if (!button_Status[3] && button_Old[3]) {
    if (button_Debounce[3] > DEBOUNCE_TIME) {
      for (uint8_t i=0;i<5;i++) { 
    leds_ws.setPixel(led_old_y[i][fx_channel],OFF);
      leds_ws.setPixel(led_old_x[i][fx_channel] + led_ver,OFF);
    }
leds_ws.setPixel(led_old_y[3][fx_channel],GREEN);
      leds_ws.setPixel(led_old_x[3][fx_channel] + led_ver,GREEN);
      
    leds_ws.show();
   if (fx_nr ==3) {
   if (!button_Toggle[fx_nr][fx_channel][current_channel]) { 
    button_Toggle[fx_nr][fx_channel][current_channel] = 1;
     usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),MAX_VAL,fx_channel + 1);
     leds_ws.setPixel(button_Led[3]-fx_channel,toggle_color[fx_channel]);
    leds_ws.show();
    //turn on/off an fx or maybe tap
    }
    else {
       usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4),0,fx_channel + 1);
   //turn on/off an fx or maybe tap
      button_Toggle[fx_nr][fx_channel][current_channel] = 0;
      leds_ws.setPixel(button_Led[3]-fx_channel,OFF);
    leds_ws.show();
    }
     usbMIDI.sendControlChange(24,127,fx_channel + 1);
    }
     fx_nr = 3;
      MIDI2.sendControlChange(7,3 + 4*fx_channel,1);
      softpot_channel = 3 + 4*fx_channel;
#ifdef DEBUG
   Serial.println("button 4");
 #endif
   button_Debounce[3] = 0;
    }
   else button_Status[3] = 1;
    } 
  

    if (button_Status[3] && !button_Old[3]) {
    if (button_Debounce[3] > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button4 released");
   #endif
    usbMIDI.sendControlChange(24,0,fx_channel + 1);
    
    //do something when released
    button_Debounce[3] = 0;
    } else button_Status[3] = 0;
  }
  button_Old[3] = button_Status[3];
  //end of button4

  //button5
      if (!button_Status[4] && button_Old[4]) {
    if (button_Debounce[4] > DEBOUNCE_TIME) {

     
      #ifdef DEBUG
    Serial.println("button5");
    #endif
    //send tap to element on macbook/macmini
   //   usbMIDI.sendControlChange(88,127,1);
      usbMIDI.sendNoteOn(88,127,16);
  if (tapresettime > 3000) { 
     // tapresettime = 0;
      tap_count = 0;
    }
    if (!tap_count) { tap_time = 0;
    tapresettime = 0;
    }
    tap_count = tap_count + 1;
    if (tap_count == 1) tapresettime = 0;
    if (tap_count == 2) tapresettime = 0;
    if (tap_count == 3) {
float tempo = (float)tap_time / 2.0;
      float bpm = (60000.0/tempo);
      #ifdef DEBUG
      Serial.println(tempo);
      Serial.println(bpm);
      #endif

      if (tempo < 1) tempo = 0;
      if (tempo > 3000) tempo = 3000;
      int sendtempo = (int)tempo;
      usbMIDI.sendPitchBend(sendtempo,1,3);
      led_tempo = sendtempo;
      led_tempo_timer = 0;

       tapresettime = 0;
    }
    if (tap_count == 4) tapresettime = 0;
    
    if (tap_count == 5) {
      float tempo = (float)tap_time / 4.0;
      float bpm = (60000.0/tempo);
      #ifdef DEBUG
      Serial.println(tempo);
      Serial.println(bpm);
      #endif
      if (tempo < 1) tempo = 0;
      if (tempo > 3000) tempo = 3000;
      int sendtempo = (int)tempo;
      usbMIDI.sendPitchBend(sendtempo,1,3);
      led_tempo = sendtempo;
      led_tempo_timer = 0;

      tap_time = 7000;
      tap_count = 0;
    }
    button_Debounce[4] = 0;
    } else button_Status[4] = 1;
  }

    if (button_Status[4] && !button_Old[4]) {
    if (button_Debounce[4] > DEBOUNCE_TIME) {
      #ifdef DEBUG
    Serial.println("button5 released");
    #endif
   //  usbMIDI.sendControlChange(88,0,1);
     usbMIDI.sendNoteOff(88,0,16);
    //do something when released
    button_Debounce[4] = 0;
    } else button_Status[4] = 0;
  }
  button_Old[4] = button_Status[4];
  //end of button5

//start of button 6
      if (!button_Status[5] && button_Old[5]) {
    if (button_Debounce[5] > DEBOUNCE_TIME) {   
      #ifdef DEBUG
    Serial.println("button6");
    #endif 
       if (!toggle_Actions[0]) { 
    toggle_Actions[0] = 1;
                  for (uint8_t i=0;i<5;i++) { 
    leds_ws.setPixel(led_old_y[i][fx_channel],OFF);
      leds_ws.setPixel(led_old_x[i][fx_channel] + led_ver,OFF);
    }
 fx_channel = 1;
 leds_ws.setPixel(98,PINK);
 leds_ws.setPixel(97,OFF);
if (fx_nr == 0) { 
  if (current_channel < 10) {
  leds_ws.setPixel(led_old_y[0][fx_channel],BLUE);
 leds_ws.setPixel(led_old_x[0][fx_channel] + led_ver,BLUE);
} else {
  leds_ws.setPixel(led_old_y[4][0],WHITE);
  leds_ws.setPixel(led_old_x[4][0] + led_ver,WHITE);
} 
}
if (fx_nr == 1) {
  leds_ws.setPixel(led_old_y[1][fx_channel],RED);
 leds_ws.setPixel(led_old_x[1][fx_channel] + led_ver,RED);
}
if (fx_nr == 2) {
  leds_ws.setPixel(led_old_y[2][fx_channel],YELLOW);
 leds_ws.setPixel(led_old_x[2][fx_channel] + led_ver,YELLOW);
}
if (fx_nr == 3) {
  leds_ws.setPixel(led_old_y[3][fx_channel],GREEN);
 leds_ws.setPixel(led_old_x[3][fx_channel] + led_ver,GREEN);
}
leds_ws.show();
     #ifdef DEBUG
    Serial.println("fx_set = 2");
    #endif 
    //turn on/off an fx or maybe tap
    }
    else {
                       for (uint8_t i=0;i<5;i++) { 
    leds_ws.setPixel(led_old_y[i][fx_channel],OFF);
      leds_ws.setPixel(led_old_x[i][fx_channel] + led_ver,OFF);
    }
      fx_channel = 0;
      leds_ws.setPixel(98,OFF);
 leds_ws.setPixel(97,PINK);
if (fx_nr == 0) {

      if (current_channel < 10) {
  leds_ws.setPixel(led_old_y[0][fx_channel],BLUE);
 leds_ws.setPixel(led_old_x[0][fx_channel] + led_ver,BLUE);
} else {
  leds_ws.setPixel(led_old_y[4][0],WHITE);
  leds_ws.setPixel(led_old_x[4][0] + led_ver,WHITE);
} 
}
if (fx_nr == 1) {
  leds_ws.setPixel(led_old_y[1][fx_channel],RED);
 leds_ws.setPixel(led_old_x[1][fx_channel] + led_ver,RED);
}
if (fx_nr == 2) {
  leds_ws.setPixel(led_old_y[2][fx_channel],YELLOW);
 leds_ws.setPixel(led_old_x[2][fx_channel] + led_ver,YELLOW);
}
if (fx_nr == 3) {
  leds_ws.setPixel(led_old_y[3][fx_channel],GREEN);
 leds_ws.setPixel(led_old_x[3][fx_channel] + led_ver,GREEN);
}
leds_ws.show();
      toggle_Actions[0] = 0; 
       #ifdef DEBUG
    Serial.println("fx_set = 1");
    #endif 
    }
    //do something when pressed
    button_Debounce[5] = 0;
    } else button_Status[5] = 1;
  }
  
    if (button_Status[5] && !button_Old[5]) {
    if (button_Debounce[5] > DEBOUNCE_TIME) {
      #ifdef DEBUG
    Serial.println("button6 released");
    #endif
    //do something when released
    button_Debounce[5] = 0;
    } else button_Status[5] = 0;
  }
  button_Old[5] = button_Status[5];
  //end of button6

//start of button 7
      if (!button_Status[6] && button_Old[6]) {
    if (button_Debounce[6] > DEBOUNCE_TIME) {   
      #ifdef DEBUG
    Serial.println("button7");
    #endif 
       if (!toggle_Actions[1]) { 
    toggle_Actions[1] = 1;
     usbMIDI.sendControlChange(89,127,fx_channel + 1);
     #ifdef DEBUG
    Serial.println("button 7 toggle on");
    #endif 
    //turn on/off an fx or maybe tap
    }
    else {
   
      toggle_Actions[1] = 0; 
       usbMIDI.sendControlChange(89,0,fx_channel + 1);
       #ifdef DEBUG
    Serial.println("button 7 toggle off");
    #endif 
    }
    //do something when pressed
     usbMIDI.sendControlChange(90,127,fx_channel + 1);
    button_Debounce[6] = 0;
    } else button_Status[6] = 1;
  }
  
    if (button_Status[6] && !button_Old[6]) {
    if (button_Debounce[6] > DEBOUNCE_TIME) {
      #ifdef DEBUG
    Serial.println("button7 released");
    #endif
    //do something when released
     usbMIDI.sendControlChange(90,0,fx_channel + 1);
    button_Debounce[6] = 0;
    } else button_Status[6] = 0;
  }
  button_Old[6] = button_Status[6];
  //end of button7

//start of button 8
      if (!button_Status[7] && button_Old[7]) {
    if (button_Debounce[7] > DEBOUNCE_TIME) {   
      #ifdef DEBUG
    Serial.println("button8");
    #endif 
       if (!toggle_Actions[2]) { 
    toggle_Actions[2] = 1;
     usbMIDI.sendControlChange(91,127,fx_channel + 1);
     #ifdef DEBUG
    Serial.println("button 8 toggle on");
    #endif 
    //turn on/off an fx or maybe tap
    }
    else {
      
      toggle_Actions[2] = 0; 
       usbMIDI.sendControlChange(91,0,fx_channel + 1);
       #ifdef DEBUG
    Serial.println("button 8 toggle off");
    #endif 
    }
    //do something when pressed
     usbMIDI.sendControlChange(92,127,fx_channel + 1);
    button_Debounce[7] = 0;
    } else button_Status[7] = 1;
  }
  
    if (button_Status[7] && !button_Old[7]) {
    if (button_Debounce[7] > DEBOUNCE_TIME) {
      #ifdef DEBUG
    Serial.println("button8 released");
    #endif
    //do something when released
     usbMIDI.sendControlChange(92,0,fx_channel + 1);
    button_Debounce[7] = 0;
    } else button_Status[7] = 0;
  }
  button_Old[7] = button_Status[7];
  //end of button8

//start of button 9
      if (!button_Status[8] && button_Old[8]) {
    if (button_Debounce[8] > DEBOUNCE_TIME) {   
      #ifdef DEBUG
    Serial.println("button9");
    #endif 
       if (!toggle_Actions[3]) { 
         usbMIDI.sendControlChange(93,127,fx_channel + 1);
    toggle_Actions[3] = 1;
     #ifdef DEBUG
    Serial.println("button 9 toggle on");
    #endif 
    //turn on/off an fx or maybe tap
    }
    else {
      toggle_Actions[3] = 0; 
       usbMIDI.sendControlChange(93,0,fx_channel + 1);
       #ifdef DEBUG
    Serial.println("button 9 toggle off");
    #endif 
    }
    //do something when pressed
     usbMIDI.sendControlChange(94,127,fx_channel + 1);
    button_Debounce[8] = 0;
    } else button_Status[8] = 1;
  }
  
    if (button_Status[8] && !button_Old[8]) {
    if (button_Debounce[8] > DEBOUNCE_TIME) {
      #ifdef DEBUG
    Serial.println("button9 released");
    #endif
    //do something when released
     usbMIDI.sendControlChange(94,0,fx_channel + 1);
    button_Debounce[8] = 0;
    } else button_Status[8] = 0;
  }
  button_Old[8] = button_Status[8];
  //end of button9

  myusb.Task();

    if (mouse1.available()) {
      if (old_fx != fx_nr) {
        mouse_old = 0;
      }
      mouse_active = 1;
      if (mouse_active != mouse_old) {
      if (old_fx != fx_nr) {
        if (button_Toggle[old_fx][fx_channel][momentary_channel] == 0)  usbMIDI.sendControlChange(TOGGLE_CC + old_fx + (momentary_channel*4),0,fx_channel + 1);
        old_fx = fx_nr;
      }
    //  usbMIDI.sendControlChange(3 + fx_nr,MAX_VAL,1);
      momentary_channel = current_channel;
      
      if ((current_channel < 10)) usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4) ,MAX_VAL,fx_channel + 1);
      else if (fx_nr) usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4) ,MAX_VAL,fx_channel + 1);
      if (fx_nr == 2) usbMIDI.sendControlChange(TOGGLE_CC + fx_nr,MAX_VAL,fx_channel + 1);
      
      mouse_old = 1;
      }
    timer = 0;

   /* Serial.print("mouseX = ");
    Serial.print(mouse1.getMouseX());
    Serial.print(",  mouseY = ");
    Serial.print(mouse1.getMouseY());
    Serial.println();
    */
    int mouse_y = 32768 - mouse1.getMouseY();
    int mouse_x = 32768 - mouse1.getMouseX();
    int midi_y = 127 - (mouse_y>>8);
    int midi_x = (mouse_x>>8);
    int led_y = mouse_y / 762;
    int led_x = mouse_x / 607;
    mouse1.mouseDataClear();

    if (fx_nr == 0) {
    if (midi_y != old_y[0][fx_channel]) {
    //   MIDI1.sendControlChange(27,midi_y,1);
   if (current_channel < 10) usbMIDI.sendControlChange(8,midi_y,fx_channel + 1);
  else usbMIDI.sendControlChange(TOGGLE_CC + (current_channel*4) + 5,midi_y,fx_channel + 1);
    }
    old_y[0][fx_channel] = midi_y;

      if (midi_x != old_x[0][fx_channel]) {

if (current_channel < 10) usbMIDI.sendControlChange(9,midi_x,fx_channel + 1);
else usbMIDI.sendControlChange(TOGGLE_CC + (current_channel*4) + 6,midi_x,fx_channel + 1);
    }
    old_x[0][fx_channel] = midi_x;
    if (current_channel < 10) {
    if (led_y != led_old_y[0][fx_channel]) {
    leds_ws.setPixel(led_old_y[4][0],OFF); //delete after proper change implementation all following as well...
    leds_ws.setPixel(led_y,BLUE);
    leds_ws.setPixel(led_old_y[0][fx_channel],OFF);
    leds_ws.show();
    }
    led_old_y[0][fx_channel] = led_y;

      if (led_x != led_old_x[0][fx_channel]) {
        leds_ws.setPixel(led_old_x[4][0] + led_ver,OFF);
         leds_ws.setPixel(led_x + led_ver,BLUE);
    leds_ws.setPixel(led_old_x[0][fx_channel] + led_ver,OFF);
    leds_ws.show();

    }
    led_old_x[0][fx_channel] = led_x;
    } else {
       if (led_y != led_old_y[4][0]) {
    leds_ws.setPixel(led_old_y[0][fx_channel],OFF);
    leds_ws.setPixel(led_y,WHITE);
    leds_ws.setPixel(led_old_y[4][0],OFF);
    leds_ws.show();
    }
    led_old_y[4][0] = led_y;

      if (led_x != led_old_x[4][0]) {
    leds_ws.setPixel(led_old_x[0][fx_channel] + led_ver,OFF);       
         leds_ws.setPixel(led_x + led_ver,WHITE);
    leds_ws.setPixel(led_old_x[4][0] + led_ver,OFF);
    leds_ws.show();

    }
    led_old_x[4][0] = led_x;
    }
    }

    if (fx_nr == 1) {
     if (midi_y != old_y[1][fx_channel]) {
    usbMIDI.sendControlChange(10,midi_y,fx_channel + 1);
    }
    old_y[1][fx_channel] = midi_y;

      if (midi_x != old_x[1][fx_channel]) {
usbMIDI.sendControlChange(11,midi_x,fx_channel + 1);
    }
    old_x[1][fx_channel] = midi_x;

    if (led_y != led_old_y[1][fx_channel]) {
    
    leds_ws.setPixel(led_y,RED);
    leds_ws.setPixel(led_old_y[1][fx_channel],OFF);
    leds_ws.show();
    }
    led_old_y[1][fx_channel] = led_y;

      if (led_x != led_old_x[1][fx_channel]) {
         leds_ws.setPixel(led_x + led_ver,RED);
    leds_ws.setPixel(led_old_x[1][fx_channel] + led_ver,OFF);
    leds_ws.show();

    }
    led_old_x[1][fx_channel] = led_x; 
    }

     if (fx_nr == 2) {
     if (midi_y != old_y[2][fx_channel]) {
    usbMIDI.sendControlChange(12,midi_y,fx_channel + 1);
    }
    old_y[2][fx_channel] = midi_y;

      if (midi_x != old_x[2][fx_channel]) {
usbMIDI.sendControlChange(13,midi_x,fx_channel + 1);
    }
    old_x[2][fx_channel] = midi_x;

    if (led_y != led_old_y[2][fx_channel]) {
    
    leds_ws.setPixel(led_y,YELLOW);
    leds_ws.setPixel(led_old_y[2][fx_channel],OFF);
    leds_ws.show();
    }
    led_old_y[2][fx_channel] = led_y;

      if (led_x != led_old_x[2][fx_channel]) {
         leds_ws.setPixel(led_x + led_ver,YELLOW);
    leds_ws.setPixel(led_old_x[2][fx_channel] + led_ver,OFF);
    leds_ws.show();

    }
    led_old_x[2][fx_channel] = led_x; 
    }

        if (fx_nr == 3) {
     if (midi_y != old_y[3][fx_channel]) {
  
    usbMIDI.sendControlChange(14,midi_y,fx_channel + 1);
    }
    old_y[3][fx_channel] = midi_y;
    uint8_t delay_div_x = midi_x / 16;
    // divide midi value by 16 to get 8 values used to set the delay divisor in valhalla freqecho...
    //use the lookup table to set the corresponding midi value
    // 0-11 free
    // 12-16 1/64
    //101 1/32t
    //17-22 1/32
    //108 1/16t
    //23-27 1/16
    //113 1/8t
    //28-33 1/8
      if (midi_x != old_x[3][fx_channel]) {
      //   MIDI1.sendControlChange(28,midi_x,1);
if (fx_channel == 0) usbMIDI.sendControlChange(15,div_lookup[delay_div_x],fx_channel + 1);
else usbMIDI.sendControlChange(15,midi_x,fx_channel + 1);
    }
    old_x[3][fx_channel] = midi_x;

    if (led_y != led_old_y[3][fx_channel]) {
    
    leds_ws.setPixel(led_y,GREEN);
    leds_ws.setPixel(led_old_y[3][fx_channel],OFF);
    leds_ws.show();
    }
    led_old_y[3][fx_channel] = led_y;

      if (led_x != led_old_x[3][fx_channel]) {
         leds_ws.setPixel(led_x + led_ver,GREEN);
    leds_ws.setPixel(led_old_x[3][fx_channel] + led_ver,OFF);
    leds_ws.show();

    }
    led_old_x[3][fx_channel] = led_x; 
    }

    /**    if (fx_nr == 4) {
     if (midi_y != old_y[4]) {
    usbMIDI.sendControlChange(16,midi_y,fx_channel + 1);
    }
    old_y[4] = midi_y;

      if (midi_x != old_x[4]) {
usbMIDI.sendControlChange(17,midi_x,fx_channel + 1);
    }
    old_x[4] = midi_x;

    if (led_y != led_old_y[4]) {
    
    leds_ws.setPixel(led_y,WHITE);
    leds_ws.setPixel(led_old_y[4],OFF);
    leds_ws.show();
    }
    led_old_y[4] = led_y;

      if (led_x != led_old_x[4]) {
    leds_ws.setPixel(led_x + led_ver,WHITE);
    leds_ws.setPixel(led_old_x[4] + led_ver,OFF);
    leds_ws.show();

    }
    led_old_x[4] = led_x; 
    } */

  } else if (timer > 20) { //the infrared frame refreshes at around 20ms 
    mouse_active = 0;
    if (mouse_active != mouse_old) {
    
  //  usbMIDI.sendControlChange(3+fx_nr,0,1);
    
    if ((button_Toggle[fx_nr][fx_channel][momentary_channel] == 0) && (current_channel < 10))  usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (momentary_channel*4),0,fx_channel + 1);
    else if ((button_Toggle[fx_nr][fx_channel][momentary_channel] == 0) && fx_nr) usbMIDI.sendControlChange(TOGGLE_CC + fx_nr + (current_channel*4) ,0,fx_channel + 1);
    if ((fx_nr == 2) && !fx_channel) usbMIDI.sendControlChange(TOGGLE_CC + fx_nr,0,fx_channel + 1);
    mouse_old = mouse_active;
    }
  }

}
 







