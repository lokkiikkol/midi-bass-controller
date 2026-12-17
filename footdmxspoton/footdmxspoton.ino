//receiving from teensy lc on serial6 pin 25

//cpu speed 600 mhz and fast instead of fastest increases stability?


#include <MIDI.h>        // access to serial (5 pin DIN) MIDI
#include <USBHost_t36.h> // access to USB MIDI devices (plugged into 2nd USB port)
#include <EEPROM.h>
#include <EncoderTool.h>
using namespace EncoderTool;
//#include <WS2812Serial.h>


//includes for OLEDs
//#include <i2c_driver_wire.h> //Library for I2C interface
#include <U8x8lib.h>
#ifdef U8X8_HAVE_HW_SPI
#include <SPI.h>
#endif
#include <Wire.h>
extern void leds_update();
extern void led_color(unsigned int num, unsigned int rgb);
extern void led_color(unsigned int num, unsigned char red, unsigned char green, unsigned char blue);
extern void led_channel(unsigned int num, unsigned int val);
#define OFF    0x000000
#define RED    0xFF0000
#define GREEN  0x00FF00
#define BLUE   0x0000FF
#define YELLOW 0xFFFF00
#define PINK   0xFF1088
#define ORANGE 0xE05800
#define WHITE  0xFFFFFF

#define BUTTON_1 39
#define BUTTON_2 38
#define BUTTON_3 37
#define BUTTON_4 36
#define BUTTON_5 23
#define BUTTON_6 41
#define BUTTON_7 40
#define DEBOUNCE_TIME 120


U8X8_SH1106_128X64_NONAME_HW_I2C OLED1(/* reset=*/ U8X8_PIN_NONE, /* clock=*/ 19, /* data=*/ 18);
U8X8_SH1106_128X64_NONAME_HW_I2C OLED2(/* reset=*/ U8X8_PIN_NONE, /* clock=*/ 19, /* data=*/ 18);
#define DEBUG
// Create the Serial MIDI ports
MIDI_CREATE_INSTANCE(HardwareSerial, Serial8, MIDI1);
MIDI_CREATE_INSTANCE(HardwareSerial, Serial3, MIDI2);
MIDI_CREATE_INSTANCE(HardwareSerial, Serial4, MIDI3);
MIDI_CREATE_INSTANCE(HardwareSerial, Serial5, MIDI4);
MIDI_CREATE_INSTANCE(HardwareSerial, Serial6, MIDI5);

//midi::MidiInterface &SerialMidiList[6] = {MIDI1, MIDI2, MIDI3, MIDI4, MIDI5, MIDI6};

//button variables
int button_Pin[7] {BUTTON_1,BUTTON_2,BUTTON_3,BUTTON_4,BUTTON_5,BUTTON_6,BUTTON_7};
bool button_Status[7] {0,0,0,0,0,0,0};
bool button_Old[7] {1,1,1,1,1,1,1};
elapsedMillis button_Debounce[7] {0,0,0,0,0,0,0};
bool button3_toggle = 0;
bool button4_toggle = 1;
bool button6_toggle = 0;
bool button7_toggle = 0;
bool fx_mode = 0; //use buttons for fx or bass things...
uint8_t vox_fx = 0;
bool autotune = 1;
bool granular = 0;
bool channel5_on = 0;
elapsedMillis button5_timer = 0;
//tap time variables
int tap_count = 0;
elapsedMillis tap_time = 0;
elapsedMillis tapresettime = 3000;
elapsedMillis led_tempo_timer = 0;
unsigned int led_tempo = 1000;
elapsedMicros send_midiclock;
elapsedMillis clock_timer;
unsigned int midi_clock;
bool tap_lit = 0;
//expression pedal
int reading_count = 0;
int old_pedal = 0;
elapsedMillis moving_pedal;
//usb synth devices

int pulse2 = -1;
int keysaxo = -1;
int minitaur = -1;
int axodub = -1;
int irfoot = -1;
int nymphes = -1;
int tooro = -1;
//int blofeld = -1;

//control vocal fx stuff, variables
int current_note = 0;
int root_note = 3;
int scale_mode = 0; // 0 = minor 1 = major 2 = other scales...
int scale_button = 0;
bool send_scale = 0;

//send channel to irfootpedal to switch fx variables
byte old_channel = 0;
byte ir_channel = 0;
byte old_ir = 0; 

//program changes implementation
byte pc_nr = 0;
/*bool chroma_chromatic[12] {
  1,1,1,1,1,1,1,1,1,1,1,1
};
bool chroma_harmmin[12] {
  1,0,1,1,0,1,0,1,1,0,0,1
};
bool chroma_blues[12] {
  1,0,0,1,0,1,1,1,0,0,1,0
};
bool chroma_majpenta[12] {
  1,0,1,0,1,0,0,1,0,1,0,0
};
bool chroma_minpenta[12] {
  1,0,0,1,0,1,0,1,0,0,1,0
};
bool chroma_whole[12] {
  1,0,1,0,1,0,1,0,1,0,1,0
};

bool chroma_dim[12] {
  1,0,0,1,0,0,1,0,0,1,0,0
};

bool chroma_augm[12] {
  1,0,0,0,1,0,0,0,1,0,0,0
};

bool chroma_major[12] {
  1,0,1,0,1,1,0,1,0,1,0,1
};

bool chroma_melmin[12] {
1,0,1,1,0,1,0,1,0,1,0,1
}; */

/*uint8_t waves_at_root[12] {
2, 12, 20, 41, 48, 53, 60, 78, 95, 105, 120, 127
}; */
uint8_t waves_hy_root[12] {
  65, 78, 95, 105, 120, 127, 2, 12, 20, 35, 48, 55
};
const char note1[]= "C ";
const char note2[]= "C#";
const char note3[]= "D ";
const char note4[]= "Eb";
const char note5[]= "E ";
const char note6[]= "F ";
const char note7[]= "F#";
const char note8[]= "G ";
const char note9[]= "Ab";
const char note10[]= "A ";
const char note11[]= "Bb";
const char note12[]= "B ";

const char* const disp_root[] = {note1, note2, note3, note4, note5, note6, note7, note8, note9, note10, note11, note12};
//usb midibass controller
int midibass = -1;

//dmx color routing for cheap thomann light, reordering midi aftertouch to matching colors ...
//3= blue 2= green 1= red 4= white
//change these next 5 lines of variables to rearrange for other dmx networks...
uint8_t dmx_aftertouch[4] {3,2,1,4};
uint8_t dmx_stringpressure[4] {7,6,5,8};
//int dmx_pitches[4] {12,11,10,13};
int dmx_pressure = 10;
int dmx_pitch = 9;
int dmx_tilt = 13;
//fixed dmx values for the LED'strips and my two lights
uint8_t fixed_dmx_aftertouch[4] {3,2,1,4};
uint8_t fixed_dmx_stringpressure[4] {7,6,5,8};
//int dmx_pitches[4] {12,11,10,13};
int fixed_dmx_pressure = 10;
int fixed_dmx_pitch = 9;
int fixed_dmx_tilt = 13;
//receive dmx config from the midibass (tablet)
int target_dmx = 0;
int channel_dmx = 0;
//dmx variables

uint8_t dmx_note = 0;
int dmx_bend = 0;
//handle on screen boot messages...
elapsedMillis boottime;
elapsedMillis runtime_val = 0;
elapsedMillis debug = 0;
int debug_count = 0;
int state = 0;
// Create the ports for USB devices plugged into Teensy's 2nd USB port (via hubs)
USBHost myusb;
USBHub hub1(myusb);
USBHub hub2(myusb);


MIDIDevice_BigBuffer midi01(myusb);
MIDIDevice_BigBuffer midi02(myusb);
MIDIDevice_BigBuffer midi03(myusb);
MIDIDevice_BigBuffer midi04(myusb);
MIDIDevice_BigBuffer midi05(myusb);
MIDIDevice_BigBuffer midi06(myusb);
MIDIDevice_BigBuffer midi07(myusb);
MIDIDevice_BigBuffer midi08(myusb);




MIDIDevice_BigBuffer * midilist[8] = {
  &midi01, &midi02, &midi03, &midi04, &midi05, &midi06, &midi07, &midi08
};
//USBDriver * drivers[] = {&hub1, &hub2,&hid1, &hid2,&hid3, &hid4, &hid5};

//encoder
Encoder encoder;
int pin_Button_Enc = 4;
bool button_Status_Enc = 0;
bool button_Old_Enc = 1;
uint8_t menu_status = 0;
elapsedMillis button_Debounce_Enc = 0;
long old_enc = -999;

//variables to handle the attached footboard functions (MIDI5.read)

uint8_t pc_mode = 0;
bool granular_reset = 0;




/*unsigned char S_array[] = {                         // MIDI SYSEX or command array data
  0xF0, 0x00, 0x20, 0x32, 0x32, //prefix
  0x2F, 0x66, 0x78, 0x2F, //fx
  0x30, //fx number (1 to 4)
  0x2F, 0x70, 0x61, 0x72, 0x2F, //par
  0x30, 0x31, //parameter number 0x31 for some delays 0x32 for others apparently...
  0x20,
  0x33, 0x30, 0x30, 0x30, //(delay time 3 0 0 0 (s ts hs ms))
  0xF7 //suffix
};
//
const int     S_size = sizeof(S_array) / sizeof(char);  // MIDI SYSEX or command array size         
*/
void setup() {
  encoder.begin(2,3);
  encoder.setLimits(0,6,1);
  Wire.setSDA(18);
  Wire.setSCL(19);
  OLED1.setI2CAddress(0x3C * 2);        //<- SOLVED it works
  OLED2.setI2CAddress(0x3D * 2);   
   OLED1.begin();
  OLED1.setPowerSave(0);
  OLED1.setFont(u8x8_font_pxplusibmcgathin_r);
  OLED1.drawString(0,3,"----------------");
  OLED1.drawString(0,5,"----------------");

  OLED2.begin();
  OLED2.setPowerSave(0);
  OLED2.setFont(u8x8_font_pxplusibmcgathin_r);
 OLED2.drawString(0,3,"----------------");
 OLED2.drawString(0,4,"Enum Devices");
  OLED2.drawString(0,5,"----------------");
  while (!Serial && millis() < 1200) {
   OLED1.drawString(0,4,"Booting...");
  };

   OLED1.clear();
   OLED1.drawString(0,3,"----------------");
  OLED1.drawString(0,5,"----------------");

  for (int i=0; i<13; i++) {
  pinMode(i,INPUT_DISABLE);
  }
  for (int i=25; i<34; i++) {
  pinMode(i,INPUT_DISABLE);
  }
   for (int i=36; i<55; i++) {
  pinMode(i,INPUT_DISABLE);
  }
  pinMode(22,INPUT_DISABLE);   
  pinMode(23,INPUT_DISABLE);
  #ifdef DEBUG
  Serial.begin(115200);
  #endif
  
  pinMode(BUTTON_1,INPUT_PULLUP);
  pinMode(BUTTON_2,INPUT_PULLUP);
  pinMode(BUTTON_3,INPUT_PULLUP);
  pinMode(BUTTON_4,INPUT_PULLUP);
  pinMode(BUTTON_5,INPUT_PULLUP);
  pinMode(BUTTON_6,INPUT_PULLUP);
  pinMode(BUTTON_7,INPUT_PULLUP);
  //encoder button
  pinMode(pin_Button_Enc, INPUT_PULLUP);
  //encoder pins
  pinMode(2,INPUT_PULLUP);
  pinMode(3,INPUT_PULLUP);
  //int enc = myEnc.read();
  //if (enc != 0) myEnc.write(0);
  
  //read saved dmx values...
  for (int i=0;i<4;i++) {
         dmx_aftertouch[i] = EEPROM.read(i);
        dmx_stringpressure[i] = EEPROM.read(i+4);
       }
              dmx_pressure = EEPROM.read(8);
              dmx_pitch = EEPROM.read(9);
              dmx_tilt = EEPROM.read(10);
  
  //pinMode(A8,INPUT);
  MIDI1.begin(MIDI_CHANNEL_OMNI);
  MIDI2.begin(MIDI_CHANNEL_OMNI);
  MIDI3.begin(MIDI_CHANNEL_OMNI);
  MIDI4.begin(MIDI_CHANNEL_OMNI);
  MIDI5.begin(MIDI_CHANNEL_OMNI);
 // Serial6.begin(250000);
  // Wait 3.5 seconds before turning on USB Host.  If connected USB devices
  // use too much power, Teensy at least completes USB enumeration, which
  // makes isolating the power issue easier.
  
  #ifdef DEBUG
  Serial.println("Booting...");
   #endif
   boottime = 0;
   while (boottime < 300) {
    if (boottime < 100)  {
      if (!state) OLED1.drawString(0,4,"W");
      state = 1;
   } else if (boottime < 200)  {
      if (state == 1)  OLED1.drawString(0,4,"WA");
      state = 2;
   } else if (boottime < 300) {
      if (state == 2)  OLED1.drawString(0,4,"WAI");
      state = 3;
   }
   }

   
  // OLED1.drawString(0,0,"Booting");
 // delay(3500);
 // 
 //usbMIDI.begin();
 myusb.begin();
// delay(100);
 boottime = 0; 
  //wait another 3 seconds before enumerating the devices, hopefully by now they have settled.
  
  while (boottime < 1100) {
  //  myusb.Task();
    if (boottime < 100) {
     if (state == 3)  OLED1.drawString(0,4,"WAIT");
      state = 4;
    } else if (boottime < 200) {
      if (state == 4) OLED1.drawString(0,4,"WAITI");
      state = 5;
    } else if (boottime < 300) {
      if (state == 5) OLED1.drawString(0,4,"WAITIN");
      state = 6;
    } else if (boottime < 400) {
      if (state == 6) OLED1.drawString(0,4,"WAITING");
      state = 7;
    } else if (boottime < 500)  {
      if (state == 7) OLED1.drawString(0,4,"WAITING.");
      state = 8;
    } else if (boottime < 600)  {
       if (state == 8)OLED1.drawString(0,4,"WAITING..");
      state = 9;
    } else if (boottime < 700)  {
       if (state == 9)OLED1.drawString(0,4,"WAITING...");
      state = 10;
    } else if (boottime < 800) {
      if (state == 10) OLED1.drawString(0,4,"WAITING....");
      state = 11;
    } else if (boottime < 900)  {
      if (state == 11) OLED1.drawString(0,4,"WAITING.....");
      state = 12;
    } else if (boottime < 1000){
      if (state == 12) OLED1.drawString(0,4,"WAITING......");
      state = 13;
    }
  }
  OLED1.clear();
  OLED1.setFont(u8x8_font_pxplusibmcgathin_r);
  OLED1.drawString(0,0,"::::CONNECTED:::");
  OLED1.drawString(0,1,"----------------");
  OLED2.clear();
  OLED2.setFont(u8x8_font_pxplusibmcgathin_r);
  OLED2.drawString(0,0,"::USB-DEVICES:::");
  OLED2.drawString(0,1,"----------------");
  delay(500);
//delay(10000);
Serial.println("");
Serial.println("------------NEW START--------------");
OLED1.setFont(u8x8_font_pxplusibmcgathin_r);

uint32_t usb_start = millis();

while (millis() - usb_start < 5000) {
  
for (int i=0; i<8; i++) {
 myusb.Task();
if (i < 4) {
  if (midilist[i]->manufacturer() != NULL && midilist[i]->serialNumber() != NULL) {
  //  #ifdef DEBUG
     Serial.println("-----------------------------------"); 
     Serial.print("Serial:"); 
     Serial.println((char*)midilist[i]->serialNumber());
     Serial.print("ProductID:"); 
     Serial.println(midilist[i]->idProduct());
     Serial.println("-----------------------------------"); 
   //  #endif
     
    
     if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"003600433435511733353932")) {//Axoloti for qunexus/vocoder serial
     #ifdef DEBUG
      Serial.println("here is axovocoder");
      
       #endif
       
     if (keysaxo == -1) {  OLED1.drawString(0,i+2,"AxoVox");
       OLED1.drawString(9,i+2,String(i).c_str());
     }
      keysaxo = i;
     
     }
   /* if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"208435693656")) {//dreadbox nymphes
     #ifdef DEBUG
      Serial.println("here is nymphes");
      
       #endif
       
       OLED1.drawString(0,i+2,"Nymphes");
       OLED1.drawString(9,i+2,String(i).c_str());
      nymphes = i;
     
     } */
     if (midilist[i]->idProduct() == 22) {
      #ifdef DEBUG
      Serial.println("here is Pulse2");
      
       #endif
       if (pulse2 == -1) {  OLED1.drawString(0,i+2,"Pulse2");
       OLED1.drawString(9,i+2,String(i).c_str());
       }
      pulse2 = i;
   
     }

 if (midilist[i]->idProduct() == 22336) {
      #ifdef DEBUG
      Serial.println("here is Tooro");
      
       #endif
       if (tooro == -1) {  OLED1.drawString(0,i+2,"Tooro");
       OLED1.drawString(9,i+2,String(i).c_str());
       }
      tooro = i;
   
     }
 /*  if (midilist[i]->idProduct() == 19) {
     #ifdef DEBUG
      Serial.println("here is Blofeld");
      
       #endif
     OLED1.drawString(0,i+2,"Blofeld");
       OLED1.drawString(10,i+2,String(i).c_str());
    blofeld = i;
   } */

    /*   if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"325B346C3030")) {//typhon dreadbox
     #ifdef DEBUG
      Serial.println("here is typhon dreadbox");
       #endif
      dreadbox = i;
     
     } */

  

        if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"12209010")) {//midibass
       #ifdef DEBUG
      Serial.println("here is MIDIBASS!!");
       #endif
      if (midibass == -1) {   OLED1.drawString(0,i+2,"M-Bass");
       OLED1.drawString(9,i+2,String(i).c_str());
      }
      midibass = i;
     
     }

      if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"14237260")) {//irfoot
       #ifdef DEBUG
      Serial.println("here is IRFOOT!!");
       #endif
       if (irfoot == -1) {  OLED1.drawString(0,i+2,"IR-Foot");
       OLED1.drawString(9,i+2,String(i).c_str());
       }
      irfoot = i;
     
     }

  if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"003500323532470532323631")) {//Axoloti for "serum" sounds
  #ifdef DEBUG
      Serial.println("here is axodub");
       #endif
      if (axodub == -1) {   OLED1.drawString(0,i+2,"AxoDub");
       OLED1.drawString(9,i+2,String(i).c_str());
      }
      axodub = i;
    
     }
 
if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"MTc537ef")) {//moog minitaur
#ifdef DEBUG
      Serial.println("here is the minitaur");
      #endif
      if (axodub == -1) {  OLED1.drawString(0,i+2,"Minitaur");
      OLED1.drawString(9,i+2,String(i).c_str());
      }
      minitaur = i;
      
     }
  }
  }  else  { //show on second display
  if (midilist[i]->manufacturer() != NULL && midilist[i]->serialNumber() != NULL) {
  //  #ifdef DEBUG
     Serial.println("-----------------------------------"); 
     Serial.print("Serial:"); 
     Serial.println((char*)midilist[i]->serialNumber());
     Serial.print("ProductID:"); 
     Serial.println(midilist[i]->idProduct());
     Serial.println("-----------------------------------"); 
   //  #endif
     
    
     if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"003600433435511733353932")) {//Axoloti for qunexus/vocoder serial
     #ifdef DEBUG
      Serial.println("here is axovocoder");
      
       #endif
       
      if (keysaxo == -1) {   OLED2.drawString(0,i-2,"AxoVox");
       OLED2.drawString(9,i-2,String(i).c_str());
      }
      keysaxo = i;
     
     }
   /* if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"208435693656")) {//dreadbox nymphes
     #ifdef DEBUG
      Serial.println("here is nymphes");
      
       #endif
       
       OLED2.drawString(0,i-2,"Nymphes");
       OLED2.drawString(9,i-2,String(i).c_str());
      nymphes = i;
     
     } */
     if (midilist[i]->idProduct() == 22) {
      #ifdef DEBUG
      Serial.println("here is Pulse2");
      
       #endif
      if (pulse2 == -1) {   OLED2.drawString(0,i-2,"Pulse2");
       OLED2.drawString(9,i-2,String(i).c_str());
      }
      pulse2 = i;
   
     }
   if (midilist[i]->idProduct() == 22336) {
      #ifdef DEBUG
      Serial.println("here is Tooro");
      
       #endif
     if (tooro == -1) {    OLED2.drawString(0,i-2,"Tooro");
       OLED2.drawString(9,i-2,String(i).c_str());
     }
      tooro = i;
   
     }

 /*  if (midilist[i]->idProduct() == 19) {
     #ifdef DEBUG
      Serial.println("here is Blofeld");
      
       #endif
     OLED1.drawString(0,i+2,"Blofeld");
       OLED1.drawString(10,i+2,String(i).c_str());
    blofeld = i;
   } */

    /*   if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"325B346C3030")) {//typhon dreadbox
     #ifdef DEBUG
      Serial.println("here is typhon dreadbox");
       #endif
      dreadbox = i;
     
     } */

  

        if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"12209010")) {//midibass
       #ifdef DEBUG
      Serial.println("here is MIDIBASS!!");
       #endif
       if (midibass == -1) {  OLED2.drawString(0,i-2,"M-Bass");
       OLED2.drawString(9,i-2,String(i).c_str());
       }
      midibass = i;
     
     }

      if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"14237260")) {//irfoot
       #ifdef DEBUG
      Serial.println("here is IRFOOT!!");
       #endif
      if (irfoot == -1) {   OLED2.drawString(0,i-2,"IR-Foot");
       OLED2.drawString(9,i-2,String(i).c_str());
      }
      irfoot = i;
     
     }

  if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"003500323532470532323631")) {//Axoloti for "serum" sounds
  #ifdef DEBUG
      Serial.println("here is axodub");
       #endif
      if (axodub == -1) {   OLED2.drawString(0,i-2,"AxoDub");
       OLED2.drawString(9,i-2,String(i).c_str());
      }
      axodub = i;
    
     }
 
if (!strcmp(reinterpret_cast<const char *>(midilist[i]->serialNumber()),"MTc537ef")) {//moog minitaur
#ifdef DEBUG
      Serial.println("here is the minitaur");
      #endif
      if (minitaur == -1) {  OLED2.drawString(0,i-2,"Minitaur");
      OLED2.drawString(9,i-2,String(i).c_str());
      }
      minitaur = i;
      
     }
  }
  }
  
 // delay(10);
  }
}

  
Serial.println("------------Finished------------");





if (pulse2 >= 0) midilist[pulse2]->sendProgramChange(0,6);
  // delay(1);
   if (axodub >= 0 ) midilist[axodub]->sendProgramChange(0,1);
   // delay(1);
   if (minitaur >= 0)  midilist[minitaur]->sendProgramChange(1,8);
   if (tooro >= 0) {
    //setup töörö for MPE mode with one lower zone and 15 channels
    midilist[tooro]->sendControlChange(121,0,1);
    midilist[tooro]->sendControlChange(100,6,1);
    midilist[tooro]->sendControlChange(101,0,1);
    midilist[tooro]->sendControlChange(6,15,1);
//set master pitchbend to 12 semitones...
  //  midilist[tooro]->sendControlChange(121,0,1);
    midilist[tooro]->sendControlChange(100,0,1);
    midilist[tooro]->sendControlChange(101,0,1);
    midilist[tooro]->sendControlChange(6,12,1);
     midilist[tooro]->sendControlChange(100,127,1);
    midilist[tooro]->sendControlChange(101,127,1);
     midilist[tooro]->sendProgramChange(0,1);
   }
   //send to dreadbox typhon...
  MIDI1.sendProgramChange(0,9);
  //send to connected computer
//usbMIDI.sendProgramChange(0,1);
 /*  if (blofeld >= 0) {
    midilist[blofeld]->sendControlChange(0,127,6);
    midilist[blofeld]->sendControlChange(32,127,6);
     midilist[blofeld]->sendProgramChange(0,6); 
   } */
   delay(1500);
    OLED1.clear();
    OLED2.clear();
    OLED1.setFont(u8x8_font_profont29_2x3_f);
    OLED2.setFont(u8x8_font_profont29_2x3_f);
    OLED2.drawString(0,0,"BS");
    OLED1.drawString(5,0,"min");
    OLED2.drawString(12,0,"HW");
    OLED2.drawString(5,0,"4SY");
    OLED1.drawString(14,0,"a"); //autotune is on per default
    

}


void loop() { 
 /*debug_count = debug_count + 1;
  if (debug >= 1000) {
    Serial.println(debug_count);
    debug_count = 0;
    debug = 0;
  } */
  

 /* if (led_tempo_timer < (led_tempo/2)) {
    if (!tap_lit) {
 leds_ws.setPixel(17,0x000404);
 leds_ws.show();
    tap_lit = 1;
    }
  } else if (led_tempo_timer < led_tempo) {
    if (tap_lit) {
leds_ws.setPixel(17,0x000000);
 leds_ws.show();
    tap_lit = 0;
    }
  }
   if (led_tempo_timer >= led_tempo) {
    led_tempo_timer = 0;
  } */
  //get encoder value
  
  if (encoder.valueChanged()) {
  if (menu_status == 1) { 
  int enc_reading = encoder.getValue();
  if (enc_reading == 0) {
    OLED1.drawString(0,0,"::::::EXIT?:::::");
    OLED1.drawString(0,1+old_enc," ");
  }
  if (old_enc == 0) {
    OLED1.drawString(0,0,"::::::MENU::::::");
  }
  if (enc_reading > 0) {
  if (old_enc) OLED1.drawString(0,1+old_enc," ");
      OLED1.drawString(0,1+enc_reading,"-");
  }
      old_enc = enc_reading;
     } 
#ifdef DEBUG
    Serial.println(encoder.getValue());
  #endif
   // scroll the menu
  
    //red low intensity
  }

  button_Status_Enc = digitalReadFast(pin_Button_Enc);
    //debounce logic and actions for the encoder button
      if (!button_Status_Enc && button_Old_Enc) {
    if (button_Debounce_Enc > DEBOUNCE_TIME) {
    #ifdef DEBUG
    Serial.println("button_enc pressed");
    #endif
    //just an example
   // myEnc.write(0);
    if (menu_status == 0) {
      //set encoder value to one to start menu
     encoder.setValue(1);
     old_enc = 1;
      OLED1.clear();
  OLED1.setFont(u8x8_font_pxplusibmcgathin_r);
  OLED1.drawString(0,0,"::::::MENU::::::");
  OLED1.drawString(0,1,"----------------");
  OLED1.drawString(1,2,"DMX-SETUP");
  OLED1.drawString(1,3,"RESCAN USB");
  //draw the cursor to position zero of the menu
  OLED1.drawString(0,2,"-");
      Serial.println("menu on");
      menu_status = 1;
    } else if ((old_enc == 0) && (menu_status == 1)) {
      //restore the old display... clear the menu, rewrite all 
      OLED1.clear();
      OLED1.setFont(u8x8_font_profont29_2x3_f);
       switch (scale_mode) {
          case 0:
          OLED1.drawString(5,0,"min");
          break;
          case 1:
          OLED1.drawString(5,0,"maj");
          break;
          case 2:
          OLED1.drawString(5,0,"spc");
          break;
        }
        enum {BufSize=4};
        char buf[BufSize];
            snprintf (buf, BufSize, "%02d", pc_nr + 1);
        OLED1.drawString(0,0,buf);
      /*  switch (fx_mode) {
          case 0:
          OLED2.drawString(0,0,"BS");
          break;
          case 1:
          OLED2.drawString(0,0,"FX");
          break;
        } */

        OLED1.drawString(0,5,disp_root[root_note]);

        if (vox_fx == 0) 
        { 
          OLED1.drawString(12,0," ");
        }
        else  { 
          OLED1.drawString(12,0,"V");
        }

        //scale handling display section bit overcomplicated i know...

        switch (scale_button) {
      
      case 62:
      switch (scale_mode) {
        case 0: //harmonic minor scale
        
         OLED1.drawString(6,5,"harm");
         
        break;
        case 1: //major scale
    
         OLED1.drawString(6,5,"majr");
 
        break;
        case 2: //chromatic  
     
        
         OLED1.drawString(6,5,"chro");
  
        break;
      }
      break;
      case 63:
      switch (scale_mode) {
        case 0: //dorian
        
         OLED1.drawString(6,5,"dori");

        break;
        case 1: //lydian scale
      
         OLED1.drawString(6,5,"lydi");
       
        break;
        case 2: //wholetone 
      
        
         OLED1.drawString(6,5,"whtn");
       
        break;
      }
      break;
      case 64:
      switch (scale_mode) {
        case 0: //minor penta
      
         OLED1.drawString(6,5,"minP");
   
        break;
        case 1: //major penta
    
         OLED1.drawString(6,5,"majP");
 
        break;
        case 2: //diminished half-step lower

         OLED1.drawString(6,5,"dim-");

        break;
      }
      break;
      case 65:
      switch (scale_mode) {
        case 0: //blues minor
       
         OLED1.drawString(6,5,"blue");
         
       
        break;
        case 1: //blues major
       
         OLED1.drawString(6,5,"mBlu");
        
        break;
        case 2: //diminished half-step higher
    
        
         OLED1.drawString(6,5,"dim+");
         
        break;
      }
      break;
           case 66:
      switch (scale_mode) {
        case 0: //alteriert (melodic minor 7th)
      
         OLED1.drawString(6,5,"altr");
    
        break;
        case 1: //harmonic minor 5th
       
         OLED1.drawString(6,5,"b913");
       
        break;
        case 2: //augmented
       
         OLED1.drawString(6,5,"augm");

        break;
      }
      break;
      switch (scale_mode) {
        case 0: //phrygian
         OLED1.drawString(6,5,"phry");
       
        break;
        case 1: //mixolydian
     
      
         OLED1.drawString(6,5,"mixo");
      
        break;
        case 2: //diminished on root (+1 because scale is off on plugin side)
        
         OLED1.drawString(6,5,"dimi");
    
        break;
      }
      break;
      }
      if (autotune == 1) {
          
          OLED1.drawString(14,0,"a");

        } else {
          
          OLED1.drawString(14,0," ");
        }
      Serial.println("menu off");
      menu_status = 0;
    }

    button_Debounce_Enc = 0;
    } else button_Status_Enc = 1;
  }

    if (button_Status_Enc && !button_Old_Enc) {
    if (button_Debounce_Enc > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button enc released");
   #endif
    //do something when released
    button_Debounce_Enc = 0;
    } else button_Status_Enc = 0;
  }
  button_Old_Enc = button_Status_Enc;
/*
  //read analog input (expression pedal)
  int pedal = analogRead(A8);
  if (pedal > 950) pedal = 0;
  pedal = constrain(pedal,2,900);
  
  if (abs(old_pedal - pedal) > 20) {
    moving_pedal = 0;
    
  }
  if ((moving_pedal < 500) && (abs(old_pedal - pedal) > 8) ) {
   
    int midi_pedal = map(pedal,2,900,0,127);
    usbMIDI.sendControlChange(89,midi_pedal,1,3);
   // Serial.println(pedal);
     old_pedal = pedal;
  }
 */
  //read the 7 buttons
  if (!menu_status) { //only allow for button actions when config menu is disabled
  for (int i=0;i<7;i++) {
  button_Status[i] = digitalReadFast(button_Pin[i]);
  }
//button 1  
if (!button_Status[0] && button_Old[0]) {
    if (button_Debounce[0] > DEBOUNCE_TIME) {
  // usbMIDI.sendNoteOn(60 + root_note,127,15,2);
   usbMIDI.sendNoteOn(60 + root_note,15,16,0);
   /*    if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(123,127,1); 
    }*/
   // OLED1.drawString(0,5,"PANIC");
   
    #ifdef DEBUG
   Serial.println("note on for a noise");
 #endif
  
    button_Debounce[0] = 0;
    } else button_Status[0] = 1;
  }

    if (button_Status[0] && !button_Old[0]) {
    if (button_Debounce[0] > DEBOUNCE_TIME) {
    //  usbMIDI.sendNoteOff(60 + root_note,127,15,2);
       usbMIDI.sendNoteOff(60 + root_note,15,16,0);
   //   OLED1.drawString(0,5,"     ");
      #ifdef DEBUG
   Serial.println("button1 released");
   #endif
    //do something when released
    button_Debounce[0] = 0;
    } else button_Status[0] = 0;
  }
  button_Old[0] = button_Status[0];
  //end of button1

  //debounce logic and actions for the 7 buttons
  //button 7
      if (!button_Status[6] && button_Old[6]) {
    if (button_Debounce[6] > DEBOUNCE_TIME) {
      //send tap to element on macbook
    //  if (!fx_mode) usbMIDI.sendControlChange(88,50,1,3);
    //  
    if (!fx_mode) {
      if (!button7_toggle) {
      if (keysaxo >= 0) midilist[keysaxo]->sendControlChange(101,127,1,1); //turn on backing "vocals" in element
      //vox_fx = 20;
        button7_toggle = 1;
      } else {
       if (keysaxo >= 0) midilist[keysaxo]->sendControlChange(101,0,1,1); //turn them off
      // vox_fx = 0;
        button7_toggle = 0;
      }
    } else {
      //usbMIDI.sendNoteOn(60 + root_note,127,16,2);
      usbMIDI.sendNoteOn(60 + root_note,16,16,0);
    }
      #ifdef DEBUG
    Serial.println("taptempo button1 pressed ");
    #endif
  /*  if (!fx_mode) {
    if (tapresettime > 3000) { 
     // tapresettime = 0;
      tap_count = 0;
    }
    if (!tap_count) { 
      tap_time = 0;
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
      led_tempo = sendtempo;
      led_tempo_timer = 0;
      // set value of FX number in SYSEX buffer
      S_array[9] = 0x32; //fx slot 2
      S_array[16] = 0x32; // which parameter to change, depending on the delay type this varies (0x31 or 0x32)
      // set value of Ftime into SYSEX buffer
      S_array[18] = 0x30 + sendtempo / 1000;
      S_array[19] = 0x30 + (sendtempo - (sendtempo/1000) * 1000) / 100;
      S_array[20] = 0x30 + (sendtempo - (sendtempo/100) * 100) / 10;
      S_array[21] = 0x30 + (sendtempo - (sendtempo/10) * 10);
    

      MIDI4.sendSysEx(S_size,S_array);
       tapresettime = 0;
       clock_timer = 0;
        midi_clock = (sendtempo*1000) / 24;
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
      led_tempo = sendtempo;
      led_tempo_timer = 0;
      // set value of FX number in SYSEX buffer
      S_array[9] = 0x32; //fx slot 2
      S_array[16] = 0x32; // which parameter to change, depending on the delay type this varies (0x31 or 0x32)
      // set value of Ftime into SYSEX buffer
      S_array[18] = 0x30 + sendtempo / 1000;
      S_array[19] = 0x30 + (sendtempo - (sendtempo/1000) * 1000) / 100;
      S_array[20] = 0x30 + (sendtempo - (sendtempo/100) * 100) / 10;
      S_array[21] = 0x30 + (sendtempo - (sendtempo/10) * 10);
    

      MIDI4.sendSysEx(S_size,S_array);
      tap_time = 7000;
      tap_count = 0;
      clock_timer = 0;
        midi_clock = (sendtempo*1000) / 24;
    }
    } */
    button_Debounce[6] = 0;
    } else button_Status[6] = 1;
  }

    if (button_Status[6] && !button_Old[6]) {
    if (button_Debounce[6] > DEBOUNCE_TIME) {
      #ifdef DEBUG
    Serial.println("button7 released");
    #endif
   if (fx_mode) {
    //usbMIDI.sendNoteOff(60 + root_note,127,16,2);
     usbMIDI.sendNoteOff(60 + root_note,16,16,0);
   }
    //do something when released
    button_Debounce[6] = 0;
    } else button_Status[6] = 0;
  }
  button_Old[6] = button_Status[6];
  //end of button7

//button2
      if (!button_Status[1] && button_Old[1]) {
    if (button_Debounce[1] > DEBOUNCE_TIME) {
   if (!fx_mode) {
   /**    if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(123,127,1); 
    } **/
    if (pulse2 >= 0) {
      midilist[pulse2]->sendControlChange(123,127,6); 
    }
      if (axodub >= 0) {
      midilist[axodub]->sendControlChange(123,127,7); 
    }
   if (minitaur >= 0) {
      midilist[minitaur]->sendControlChange(123,127,8); 
    }
    MIDI1.sendControlChange(123,127,9);
    
      usbMIDI.sendControlChange(123,127,1); 
   
    OLED2.drawString(0,5,"PNC");
   } else {
   // usbMIDI.sendNoteOn(60 + root_note,127,13,2);
    usbMIDI.sendNoteOn(60 + root_note,13,16,0);
   }
    #ifdef DEBUG
   Serial.println("sending all note offs...(button2)");
 #endif
  
    button_Debounce[1] = 0;
    } else button_Status[1] = 1;
  }

    if (button_Status[1] && !button_Old[1]) {
    if (button_Debounce[1] > DEBOUNCE_TIME) {
      if (!fx_mode) OLED2.drawString(0,5,"   ");
      else { 
      //  usbMIDI.sendNoteOff(60 + root_note,127,13,2);
       usbMIDI.sendNoteOff(60 + root_note,13,16,0);
      }
      #ifdef DEBUG
   Serial.println("button2 released");
   #endif
    //do something when released
    button_Debounce[1] = 0;
    } else button_Status[1] = 0;
  }
  button_Old[1] = button_Status[1];
  //end of button2

//button3
      if (!button_Status[2] && button_Old[2]) {
    if (button_Debounce[2] > DEBOUNCE_TIME) {
   if (!fx_mode) {
   if (!button3_toggle) {
       if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(125,127,1);
    
    }
   OLED2.drawString(12,0,"SW");
    button3_toggle = 1; 
    }
    else {
      if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(125,0,1); 
    }
     OLED2.drawString(12,0,"HW");
      button3_toggle = 0;
    }
   } else {
   // usbMIDI.sendNoteOn(60 + root_note,127,12,2);
   usbMIDI.sendNoteOn(60 + root_note,12,16,0);
   }
#ifdef DEBUG
   Serial.println("switch vst and hw synths mode...(button3)");
 #endif
  
    button_Debounce[2] = 0;
    } else button_Status[2] = 1;
  }

    if (button_Status[2] && !button_Old[2]) {
    if (button_Debounce[2] > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button3 released");
   #endif
    if (fx_mode) {
      //usbMIDI.sendNoteOff(60 + root_note,127,12,2);
       usbMIDI.sendNoteOff(60 + root_note,12,16,0);
    }
    button_Debounce[2] = 0;
    } else button_Status[2] = 0;
  }
  button_Old[2] = button_Status[2];
  //end of button3

//button4
      if (!button_Status[3] && button_Old[3]) {
    if (button_Debounce[3] > DEBOUNCE_TIME) {
  if (!fx_mode) {
   if (!button4_toggle) {
       if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(119,127,1); 
    }
    OLED2.drawString(5,0,"4SY");
    button4_toggle = 1; 
    }
    else {
      if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(119,0,1); 
    }
      button4_toggle = 0;
    if (!granular)  OLED2.drawString(5,0,"MPE");
    else OLED2.drawString(5,0,"GRN");
    }
  } else {
   // usbMIDI.sendNoteOn(60 + root_note,127,11,2);
    usbMIDI.sendNoteOn(60 + root_note,11,16,0);
  }
#ifdef DEBUG
   Serial.println("switch mpe and poly mode...(button4)");
 #endif
  
    button_Debounce[3] = 0;
    } else button_Status[3] = 1;
  }

    if (button_Status[3] && !button_Old[3]) {
    if (button_Debounce[3] > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button4 released");
   #endif
   if (fx_mode) {
    //usbMIDI.sendNoteOff(60 + root_note,127,11,2);
     usbMIDI.sendNoteOff(60 + root_note,11,16,0);
   }
    //do something when released
    button_Debounce[3] = 0;
    } else button_Status[3] = 0;
  }
  button_Old[3] = button_Status[3];
  //end of button4

  //button5
      if (!button_Status[4] && button_Old[4]) {
    if (button_Debounce[4] > DEBOUNCE_TIME) {
   if (!fx_mode) {
       if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(100,127,1); 
    }
    channel5_on = 1;
    OLED2.drawString(11,5,"&4");
    button5_timer = 0;
   } else {
   // usbMIDI.sendNoteOn(60 + root_note,127,10,2);
    usbMIDI.sendNoteOn(60 + root_note,10,16,0);
   }
    #ifdef DEBUG
   Serial.println("playchannel5...(button5)");
   #endif
 
  
    button_Debounce[4] = 0;
    } else button_Status[4] = 1;
  }

    if (button_Status[4] && !button_Old[4]) {
    if (button_Debounce[4] > DEBOUNCE_TIME) {
      #ifdef DEBUG
   Serial.println("button4 released");
   #endif
   if (!fx_mode) {
   if (button5_timer < 2000) { //presses over 2 seconds will latch the play5 channel...
    if (midibass >= 0){ 
   midilist[midibass]->sendControlChange(100,0,1); 
    }
    channel5_on = 0;
    OLED2.drawString(11,5,"  ");
     #ifdef DEBUG
   Serial.println("play 5 off");
   #endif
   }
   } else {
    //usbMIDI.sendNoteOff(60 + root_note,127,10,2);
     usbMIDI.sendNoteOff(60 + root_note,10,16,0);
   }
    //do something when released
    button_Debounce[4] = 0;
    } else button_Status[4] = 0;
  }
  button_Old[4] = button_Status[4];
  //end of button5

//button6
      if (!button_Status[5] && button_Old[5]) {
    if (button_Debounce[5] > DEBOUNCE_TIME) {
   if (!button6_toggle) {
   fx_mode = 1;
    button6_toggle = 1; 
    OLED2.drawString(0,0,"FX");
    }
    else {
      //do something
      button6_toggle = 0;
      fx_mode = 0;
      OLED2.drawString(0,0,"BS");
    }
#ifdef DEBUG
   Serial.println("switch bass and fx mode (button6)");
 #endif
  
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
}
   myusb.Task();


  while (usbMIDI.read()) {
     //ignore midi coming from the pc..
  }
 
 if(MIDI5.read()) {
      uint8_t type =       MIDI5.getType();
      uint8_t data1 =       MIDI5.getData1();
      uint8_t data2 =       MIDI5.getData2();
      uint8_t channel =     MIDI5.getChannel();
    if (!menu_status) { //only take action if not in the config menu
    if (type == 0x90 ) {
      bool press = 0;
          if ((pc_mode > 0) && (pc_mode < 3)) {
          if (data1 < 72) {
          pc_nr = data1 - 60 + (12*(pc_mode-1));
           if (midibass >= 0) midilist[midibass]->sendProgramChange(pc_nr,1);
         // send program change to synths here
         if (pulse2 >= 0) midilist[pulse2]->sendProgramChange(pc_nr,6);
  // delay(1);
   if (axodub >= 0 ) midilist[axodub]->sendProgramChange(pc_nr,1);
   // delay(1);
   if (minitaur >= 0)  midilist[minitaur]->sendProgramChange(pc_nr + 1,8);
   if (tooro >= 0) midilist[tooro]->sendProgramChange(pc_nr,1);
   //send to dreadbox typhon...
  MIDI1.sendProgramChange(pc_nr,9);
  //send to macmini...
usbMIDI.sendProgramChange(pc_nr,1);
enum {BufSize=4}; // If a is short use a smaller number, eg 5 or 6 
            char buf[BufSize];
            snprintf (buf, BufSize, "%02d", pc_nr + 1);
OLED1.drawString(0,0,buf);
          pc_mode = 0;
          OLED2.drawString(0,5,"   ");
          
        } /** else if (data1 == 72) {
          OLED2.drawString(0,5,"   ");
          pc_mode = 0;
        } */
        press = 1;
        } 
       if (!pc_mode && !press && (data1 < 72)) {
      switch (data1) {
      
       case 60: {
          if (root_note != current_note) {
          root_note = current_note;
          usbMIDI.sendControlChange(60,root_note,16,0);
          send_scale = 1;
          }
       }
          break;
        case 61: {
          scale_mode = scale_mode + 1;
        if (scale_mode > 2) scale_mode = 0;
        switch (scale_mode) {
          case 0:
          OLED1.drawString(5,0,"min");
          break;
          case 1:
          OLED1.drawString(5,0,"maj");
          break;
          case 2:
          OLED1.drawString(5,0,"spc");
          break;
        }
        } 
        break;  
        case 62:
        case 63:
        case 64:
        case 65:
        case 66:
        {
          scale_button = data1;
          send_scale = 1;
        }
        break;
        case 67:
        if (vox_fx == 0) 
        { 
          vox_fx = 20;
          OLED1.drawString(12,0,"V");
        }
        else  {
          vox_fx = 0;
          OLED1.drawString(12,0," ");
        }
        break;
        case 68:
        if (autotune == 0) {
          autotune = 1;
          usbMIDI.sendControlChange(90,127,1,3);
          OLED1.drawString(14,0,"a");

        } else {
          autotune = 0;
          usbMIDI.sendControlChange(90,0,1,3);
          OLED1.drawString(14,0," ");
        }
        break;
        case 69:
        //switch to granular mode, send all mpe data to port 2 instead of one
        // if you play a note while switching it will hang! (better solution would be to implement it on the bass...)
        //but the code is a real mess there and i am out of time for now...
        if (!granular) { 
          granular = 1;
        if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(119,0,1); 
    }
   // button4_toggle = 0;
    OLED2.drawString(5,0,"GRN");
    OLED2.drawString(7,5,"G");
        }
        else {
          granular = 0;
        if (!button4_toggle)  OLED2.drawString(5,0,"MPE");
        if (button4_toggle) {
          if (midibass >= 0){ 
    midilist[midibass]->sendControlChange(119,127,1); 
    }
          OLED2.drawString(5,0,"4SY");
        }
        OLED2.drawString(7,5," ");
        }
        break;
        case 70:
        if (!granular_reset) {
          usbMIDI.sendControlChange(91,127,1,3);
          OLED2.drawString(9,5,"R");
          granular_reset = 1;
        } else {
          usbMIDI.sendControlChange(91,0,1,3);
          OLED2.drawString(9,5," ");
          granular_reset = 0;
        }
        break;
        case 71:
        scale_button = data1;
          send_scale = 1;
       
        break;
         /* case 72:
        
          pc_mode = (pc_mode + 1) % 4;
          Serial.println(pc_mode);
          
           if (pc_mode == 1) {
            OLED2.drawString(0,5,"PG1");
          } else if (pc_mode == 2) {
            
            OLED2.drawString(0,5,"PG2");
          } 
          else if (pc_mode == 3) {
            
            OLED2.drawString(0,5,"VPG");
          } else if (pc_mode == 0) {
            
            OLED2.drawString(0,5,"   ");
          }
        
        break; */
        }
       }
       if ((pc_mode == 3) && (data1 < 72)) {
              if (data1 < 67) {
          int vpc_nr = data1 - 60;
usbMIDI.sendProgramChange(vpc_nr,2,3); //send program change on port 4 channel 2 for vocal fx changes
        pc_mode = 0;
        OLED2.drawString(0,5,"   ");
        }
          
        } else {
        switch (data1) {
         case 72:
        
          pc_mode = (pc_mode + 1) % 4;
          Serial.println(pc_mode);
          
           if (pc_mode == 1) {
            OLED2.drawString(0,5,"PG1");
          } else if (pc_mode == 2) {
            
            OLED2.drawString(0,5,"PG2");
          } else if (pc_mode == 3) {
            
            OLED2.drawString(0,5,"VPG");
          } else if (pc_mode == 0) {
            
            OLED2.drawString(0,5,"   ");
          }
        
        break;
        }
       }
    
      
    /*  switch (data1) {
        case 60:
        if (root_note != current_note) {
        root_note = current_note;

        }
        break;
        case 61:
        scale_mode = scale_mode + 1;
        if (scale_mode > 2) scale_mode = 0;
        switch (scale_mode) {
          case 0:
          OLED1.drawString(10,0,"min");
          break;
          case 1:
          OLED1.drawString(10,0,"maj");
          break;
          case 2:
          OLED1.drawString(10,0,"spc");
          break;
        }
        break;
      case 62:
      switch (scale_mode) {
        case 0: //harmonic minor scale
        usbMIDI.sendProgramChange(1,1,3);
      
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"harm");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
        case 1: //major scale
       
        usbMIDI.sendProgramChange(6,1,3);
      
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"majr");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
        case 2: //chromatic  
        usbMIDI.sendProgramChange(0,1,3);
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"chro");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
      }
      break;
      case 63:
      switch (scale_mode) {
        case 0: //dorian
        usbMIDI.sendProgramChange(6,1,3);
      /
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"dori");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[(root_note+10)%12],1,3);
        break;
        case 1: //lydian scale
       
        usbMIDI.sendProgramChange(11,1,3);
       
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"lydi");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
        case 2: //wholetone one semistep offset from the root_note to get dominant sounds..
        usbMIDI.sendProgramChange(5,1,3);
         
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"whtn");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[(root_note+1)%12],1,3);
        break;
      }
      break;
      case 64:
      switch (scale_mode) {
        case 0: //minor penta
        usbMIDI.sendProgramChange(4,1,3);
      
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"minP");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
        case 1: //major penta
       
        usbMIDI.sendProgramChange(3,1,3);
      
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"majP");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
        case 2: //diminished half-step lower
        usbMIDI.sendProgramChange(7,1,3);
        
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"dim-");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[(root_note+11)%12],1,3);
        break;
      }
      break;
      case 65:
      switch (scale_mode) {
        case 0: //blues minor
        usbMIDI.sendProgramChange(2,1,3);
     
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"blue");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
        case 1: //blues major
       
        usbMIDI.sendProgramChange(8,1,3);
     
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"mBlu");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[root_note],1,3);
        break;
        case 2: //diminished half-step higher
        usbMIDI.sendProgramChange(7,1,3);
          
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"dim+");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[(root_note+1)%12],1,3);
        break;
      }
      break;
           case 66:
      switch (scale_mode) {
        case 0: //alteriert (melodic minor 7th)
        usbMIDI.sendProgramChange(9,1,3);
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"altr");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[(root_note+8)%12],1,3);
        break;
        case 1: //harmonic minor 5th
       
        usbMIDI.sendProgramChange(1,1,3);
      
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"b913");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[(root_note)%12],1,3);
        break;
        case 2: //augmented
        usbMIDI.sendProgramChange(10,1,3);
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"augm");
         delay(5);
        usbMIDI.sendControlChange(6,waves_hy_root[(root_note)%12],1,3);
        break;
      }
      break;
      } */
    
    }
    if (type == 0x80) {
       switch (data1) {
        case 60:
        break;
        case 61:
        break;
        case 62:
        break;
        case 63:
        break;
        case 64:
        break;
        case 65:
        break;
        case 66:
        break;
      }
    }
   // int dmxChannel = (channel -1)*128 + data1;  
   // led_channel(dmxChannel, data2*2); 
  }
 }

  if (send_scale) {
       switch (scale_button) {
      
        case 61:
        scale_mode = scale_mode + 1;
        if (scale_mode > 2) scale_mode = 0;
        switch (scale_mode) {
          case 0:
          OLED1.drawString(5,0,"min");
          break;
          case 1:
          OLED1.drawString(5,0,"maj");
          break;
          case 2:
          OLED1.drawString(5,0,"spc");
          break;
        }
        break;
      case 62:
      switch (scale_mode) {
        case 0: //harmonic minor scale
        usbMIDI.sendControlChange(14,5,1,3);
      /*  for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_harmmin[i]*127,1,3);
         } */
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"harm");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 1: //major scale
       
        usbMIDI.sendControlChange(14,0,1,3);
      /*  for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_major[i]*127,1,3);
         } */
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"majr");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 2: //chromatic  
        usbMIDI.sendControlChange(14,8,1,3);
       /*  for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_chromatic[i]*127,1,3);
         }    */  
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"chro");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
      }
      break;
      case 63:
      switch (scale_mode) {
        case 0: //dorian
        usbMIDI.sendControlChange(14,6,1,3);
      /*  for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+10)%12),chroma_major[i]*127,1,3);
         } */
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"dori");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 1: //lydian scale
       
        usbMIDI.sendControlChange(14,9,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+7)%12),chroma_major[i]*127,1,3);
         } */
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"lydi");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 2: //wholetone 
        usbMIDI.sendControlChange(14,10,1,3);
        /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+1)%12),chroma_whole[i]*127,1,3);
         }     */  
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"whtn");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
      }
      break;
      case 64:
      switch (scale_mode) {
        case 0: //minor penta
        usbMIDI.sendControlChange(14,3,1,3);
      /*  for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_minpenta[i]*127,1,3);
         } */
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"minP");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 1: //major penta
       
        usbMIDI.sendControlChange(14,2,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_majpenta[i]*127,1,3);
         } */
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"majP");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 2: //diminished half-step lower
        usbMIDI.sendControlChange(14,12,1,3);
        /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+11)%12),chroma_dim[i]*127,1,3);
         }     */  
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"dim-");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
      }
      break;
      case 65:
      switch (scale_mode) {
        case 0: //blues minor
       usbMIDI.sendControlChange(14,13,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_blues[i]*127,1,3);
         } */
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"blue");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 1: //blues major
       
        usbMIDI.sendControlChange(14,14,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+9)%12),chroma_blues[i]*127,1,3);
         } */
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"mBlu");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 2: //diminished half-step higher
        usbMIDI.sendControlChange(14,11,1,3);
        /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+1)%12),chroma_dim[i]*127,1,3);
         }   */    
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"dim+");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
      }
      break;
           case 66:
      switch (scale_mode) {
        case 0: //altered (melodic minor 7th grade)
        usbMIDI.sendControlChange(14,15,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+8)%12),chroma_melmin[i]*127,1,3);
         } */
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"altr");
         
        usbMIDI.sendControlChange(6,(root_note+7)%12,1,3);
        break;
        case 1: //harmonic minor 5th
       
       usbMIDI.sendControlChange(14,16,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_harmmin[i]*127,1,3);
         } */
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"b913");
         
        usbMIDI.sendControlChange(6,(root_note+7)%12,1,3);
        break;
        case 2: //augmented
        usbMIDI.sendControlChange(14,17,1,3);
        /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_augm[i]*127,1,3);
         }     */ 
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"augm");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
      }
      break;

      case 71:
      switch (scale_mode) {
        case 0: //phrygian
        usbMIDI.sendControlChange(14,7,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i+8)%12),chroma_melmin[i]*127,1,3);
         } */
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"phry");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 1: //mixolydian
       
       usbMIDI.sendControlChange(14,4,1,3);
       /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_harmmin[i]*127,1,3);
         } */
       
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"mixo");
         
        usbMIDI.sendControlChange(6,root_note,1,3);
        break;
        case 2: //diminished on root (+1 because scale is off on plugin side)
        usbMIDI.sendControlChange(14,12,1,3);
        /* for (int i = 0; i<12; i++) {
        usbMIDI.sendControlChange(8+((root_note+i)%12),chroma_augm[i]*127,1,3);
         }     */ 
         OLED1.drawString(0,5,disp_root[root_note]);
         OLED1.drawString(6,5,"dimi");
         
        usbMIDI.sendControlChange(6,(root_note+1)%12,1,3);
        break;
      }
      break;

      }
      send_scale = 0;
  }

  if (midibass >= 0){
 if (midilist[midibass]->read()) {
      uint8_t type =       midilist[midibass]->getType();
      uint8_t data1 =      midilist[midibass]->getData1();
      uint8_t data2 =      midilist[midibass]->getData2();
      uint8_t channel =    midilist[midibass]->getChannel();
      uint8_t cable =      midilist[midibass]->getCable();
      uint8_t data1up =    data1; //put the midi noteon and off messages for typhon an octave higher (see below, leave others untouched, hence the copy here)
     // const uint8_t *sys = midilist[midibass]->getSysExArray();
      midi::MidiType mtype = (midi::MidiType)type;

      if (type != 0xC0) {
      if (!cable) {
        if (type == 0x90) {
  current_note = data1 % 12;
  data1up = data1 + 12;
  //calculate current channel to send to ir-footcontroller
  if ((channel != old_channel) && !vox_fx) {
    if ((channel > 9) && (channel < 14)) {
      ir_channel = channel - 3;
    } else if ((channel > 5) && (channel < 10)) {
      ir_channel = channel - 3;
    } else if ((channel > 1) && (channel < 6)) {
      ir_channel = 2;
     }
          old_channel = channel;
        } 
  }
  if (type == 0x80) {
    data1up = data1+ 12;
  }
 
          
          if (channel == 1) {
            sendToMacMini(type, data1, data2, channel, 0); 
           // if (axodub >= 0) midilist[axodub]->send(type, data1, data2, channel);
          }
          if (channel == 6) {
            if (pulse2 >= 0) midilist[pulse2]->send(type, data1, data2, channel);
            if (channel5_on) MIDI1.send(mtype, data1up, data2, 9);
             
              if ((type == 0xB0) && (data1 == 2)) {
                sendToMacMini(type, 1, data2, channel, 0);
                //remap breathcontrol to modwheel
             if (keysaxo >= 0) midilist[keysaxo]->send(type, 1, data2, 1); 
              } else {
              if (keysaxo >= 0) midilist[keysaxo]->send(type, data1, data2, 1);
                  sendToMacMini(type, data1, data2, channel, 0);
             }
          //  if (blofeld >= 0)  midilist[blofeld]->send(type, data1, data2, channel);
          }
          if (channel == 7) {
            if (axodub >= 0)  midilist[axodub]->send(type, data1, data2, channel);
            if (channel5_on) MIDI1.send(mtype, data1up, data2, 9);
           if ((type == 0xB0) && (data1 == 2)) {
                sendToMacMini(type, 1, data2, channel, 0);
                //remap breathcontrol to modwheel
             if (keysaxo >= 0) midilist[keysaxo]->send(type, 1, data2, 1); 
              } else {
              if (keysaxo >= 0) midilist[keysaxo]->send(type, data1, data2, 1);
                  sendToMacMini(type, data1, data2, channel, 0);
             }
          }
          if (channel == 8) {
            if (minitaur >= 0)  midilist[minitaur]->send(type, data1, data2, channel);
           
            if ((type == 0xB0) && (data1 == 33)) {
               //filter out lower nibble that is sent to minitaur (no 14bit for software synths)
            } else { 
              
            if ((type == 0xB0) && (data1 == 1)) {
              //remap fsr modwheel to aftertouch
            if (keysaxo >= 0) midilist[keysaxo]->send(0xD0, data2,0, 1); 
              sendToMacMini(type, 0xD0, data2, channel, 0);
               if (channel5_on) MIDI1.send(mtype, 0xD0, data2, 9);
            }
            else if ((type == 0xB0) && (data1 == 2)) {
               if (keysaxo >= 0)midilist[keysaxo]->send(type, 1, data2, 1); 
               sendToMacMini(type, 1, data2, channel, 0);
                if (channel5_on) MIDI1.send(mtype, 1, data2, 9);
              } else {
                 if (keysaxo >= 0)midilist[keysaxo]->send(type, data1, data2, 1);
                 sendToMacMini(type, data1, data2, channel, 0);
                  if (channel5_on) MIDI1.send(mtype, data1up, data2, 9);
              }
           
            }
          }
          if (channel == 9) { 
            //if (dreadbox < 11) midilist[dreadbox]->send(type, data1, data2, channel);
            MIDI1.send(mtype, data1up, data2, channel);
            
            
              if ((type == 0xB0) && (data1 == 2)) {
                //remap breathcontrol to modwheel
               if (keysaxo >= 0) midilist[keysaxo]->send(type, 1, data2, 1); 
               sendToMacMini(type, 1, data2, channel, 0);
              } else { 
               if (keysaxo >= 0) midilist[keysaxo]->send(type, data1, data2, 1);
                sendToMacMini(type, data1, data2, channel, 0);
              }
            
         
          }
          if (((channel > 0) && (channel < 6)) || (channel > 9)) {
          if (channel > 9) { 
            sendToMacMini(type, data1, data2, channel, 0);
             if (channel5_on) sendToMacMini(type, data1, data2, 14, 0);
             if (keysaxo >= 0) midilist[keysaxo]->send(type, data1, data2, 1);
       
          }
          if ((channel < 6) && !granular) sendToMacMini(type, data1, data2, channel, 0);
          if ((channel < 6) && granular) sendToMacMini(type, data1, data2, channel, 1);
          // channel 1-5 and 10-16
            if ((channel < 6) && (tooro >= 0) && !granular) { //mpe for nymphes, copy this section for other hardware mpe synths...
             /* if ((type == 0xB0) && (data1 == 74)) { //remap cc74 timbre to cc1 for nymphes
             midilist[nymphes]->send(type, 1, data2, channel);   
              } else midilist[nymphes]->send(type, data1, data2, channel);
            } */
            midilist[tooro]->send(type, data1, data2, channel);
          }
          }
       //------------------------------- dmx lightshow based on midi input--------------------------------------//
         if (type == 0xD0) {
          //aftertouch to lights... for now...
          if ((channel > 5) && (channel < 14)) {
          int lookup = (channel - 2) % 4;
        int dmxChannel =  dmx_aftertouch[lookup];
        int fixedChannel = fixed_dmx_aftertouch[lookup];
        int dmxBrightness = data1*3;
        if (dmxBrightness > 255) dmxBrightness = 255;
      //  Serial.println(dmxChannel);
      if (fixed_dmx_aftertouch[0] != dmx_aftertouch[0])led_channel(dmx_aftertouch[0],0);
      if (fixed_dmx_aftertouch[1] != dmx_aftertouch[1])led_channel(dmx_aftertouch[1],0);
      if (fixed_dmx_aftertouch[2] != dmx_aftertouch[2])led_channel(dmx_aftertouch[2],0);
      if (fixed_dmx_aftertouch[3] != dmx_aftertouch[3])led_channel(dmx_aftertouch[3],0);
      led_channel(fixed_dmx_aftertouch[0],0);
      led_channel(fixed_dmx_aftertouch[1],0);
      led_channel(fixed_dmx_aftertouch[2],0);
      led_channel(fixed_dmx_aftertouch[3],0);
      
    if (dmxChannel != fixedChannel) led_channel(dmxChannel, dmxBrightness); 
    led_channel(fixedChannel, dmxBrightness); 
          }
   
         }
          if (type == 0xB0) {
            if ((channel == 8) && (data1 == 1)) {
            int dmxBrightness = data2*3;
        if (dmxBrightness > 255) dmxBrightness = 255;
              if (fixed_dmx_aftertouch[0] != dmx_aftertouch[0])led_channel(dmx_aftertouch[0],0);
              if (fixed_dmx_aftertouch[1] != dmx_aftertouch[1])led_channel(dmx_aftertouch[1],0);
             // led_channel(dmx_aftertouch[2],0); //not needed because channel 3 is used anyways here
             if (fixed_dmx_aftertouch[3] != dmx_aftertouch[3]) led_channel(dmx_aftertouch[3],0);
             led_channel(fixed_dmx_aftertouch[0],0);
             led_channel(fixed_dmx_aftertouch[1],0);
             led_channel(fixed_dmx_aftertouch[3],0);
             if (fixed_dmx_aftertouch[2] != dmx_aftertouch[2]) led_channel(dmx_aftertouch[2],dmxBrightness);
              led_channel(dmx_aftertouch[2],dmxBrightness);
               //red for the minitaur (where aftertouch is remapped to modwheel)
            }
            if ((data1 == 1)) { //string pressure in mono sw dubmode
              if (channel > 9) {
              int lookup = (channel - 2) % 4;
        int dmxChannel =  dmx_stringpressure[lookup];
        int fixedChannel = fixed_dmx_stringpressure[lookup];
            int  dmxBrightness = data2*3;
              if (dmxBrightness > 255) dmxBrightness = 255;
            if (fixed_dmx_stringpressure[0] != dmx_stringpressure[0])  led_channel(dmx_stringpressure[0],0);
            if (fixed_dmx_stringpressure[1] != dmx_stringpressure[1])  led_channel(dmx_stringpressure[1],0);
            if (fixed_dmx_stringpressure[2] != dmx_stringpressure[2])  led_channel(dmx_stringpressure[2],0);
            if (fixed_dmx_stringpressure[3] != dmx_stringpressure[3])  led_channel(dmx_stringpressure[3],0);
              led_channel(dmx_stringpressure[0],0);
              led_channel(dmx_stringpressure[1],0);
              led_channel(dmx_stringpressure[2],0);
              led_channel(dmx_stringpressure[3],0);

              led_channel(dmxChannel, dmxBrightness);
              led_channel(fixedChannel,dmxBrightness);
              led_channel(dmx_pressure,dmxBrightness);
              led_channel(fixed_dmx_pressure,dmxBrightness);

            }
            }

             if ((data1 == 2)) { //breath control i.e. string pressure in hw synth mode
              if (channel > 5) {
               int lookup = (channel - 2) % 4;
        int dmxChannel =  dmx_stringpressure[lookup];
        int fixedChannel = fixed_dmx_stringpressure[lookup];
            int  dmxBrightness = data2*3;
              if (dmxBrightness > 255) dmxBrightness = 255;
              if (fixed_dmx_stringpressure[0] != dmx_stringpressure[0])  led_channel(dmx_stringpressure[0],0);
            if (fixed_dmx_stringpressure[1] != dmx_stringpressure[1])  led_channel(dmx_stringpressure[1],0);
            if (fixed_dmx_stringpressure[2] != dmx_stringpressure[2])  led_channel(dmx_stringpressure[2],0);
            if (fixed_dmx_stringpressure[3] != dmx_stringpressure[3])  led_channel(dmx_stringpressure[3],0);
              led_channel(dmx_stringpressure[0],0);
              led_channel(dmx_stringpressure[1],0);
              led_channel(dmx_stringpressure[2],0);
              led_channel(dmx_stringpressure[3],0);

              led_channel(dmxChannel, dmxBrightness);
              led_channel(fixedChannel,dmxBrightness);
              led_channel(dmx_pressure,dmxBrightness);
              led_channel(fixed_dmx_pressure,dmxBrightness);
              }
            }

            if ((data1 == 3)) { //acceleremoter tilt of neck
              if (channel > 5) {
              int dmxBrightness = 0;
            if (data2 > 90) dmxBrightness = (data2-90)*6;
              
              led_channel(dmx_tilt, dmxBrightness);
              led_channel(fixed_dmx_tilt, dmxBrightness);
            }   
            }
            if (data1 == 74) {
                   if ((channel > 1) && (channel < 6)) {
        int lookup = (channel - 2) % 4;
        int dmxChannel =  dmx_aftertouch[lookup];
        int fixedChannel = fixed_dmx_aftertouch[lookup];
        int dmxBrightness = data2*3;
        if (dmxBrightness > 255) dmxBrightness = 255;
    
      
    if (dmxChannel != fixedChannel) led_channel(dmxChannel, dmxBrightness); 
    led_channel(fixedChannel, dmxBrightness); 
          }
          }
          }

            if (type == 0x90) { //note on events
            if (channel > 5) {
           //  int lookup = (channel - 2) % 4;
      //  int dmxChannel =  dmx_pitches[lookup]; 
          //  if (!dmx_bend) led_channel(dmxChannel,data1); //only use 1-127 as midi notes
          if (!dmx_bend) { led_channel(dmx_pitch,data1);
            led_channel(fixed_dmx_pitch,data1);
          }
            dmx_note = data1;
            }
            }

            if (type == 0x80) { //note off events
        
            }

            if (type == 0xE0) { //pitchbend events
            if (channel > 5) {
            //  int lookup = (channel - 2) % 4;
      //  int dmxChannel =  dmx_pitches[lookup]; 
            dmx_bend = (data2 - 64) / 5;

           // led_channel(dmxChannel,dmx_note + dmx_bend);
           led_channel(dmx_pitch,dmx_note + dmx_bend);
           led_channel(fixed_dmx_pitch,dmx_note + dmx_bend);
            }
            }

//-------------------------end of DMX-----------------------------------------------------------//
      
      }
      else if (cable == 1) {
      if ((type == 0xB0) && (channel == 11)) {
        if ((data1 > 73) && (data1 < 84)) {
        sendToMacMini(type, data1, data2, channel, 3);    
        } else if ((data1 > 83) && (data1 < 88)) {
          switch (data1) {
            case 84:
            target_dmx = data2;
            break;
            case 85:
            channel_dmx = data2;
            break;
            case 86:
            led_channel(channel_dmx,data2*2);
            break;
            case 87:
            if (data2 == 127) {
              if (target_dmx<4) {
                dmx_aftertouch[target_dmx] = channel_dmx;
              } else if (target_dmx<8) {
                dmx_stringpressure[target_dmx-4] = channel_dmx;
              } else if (target_dmx == 8) {
                dmx_pressure = channel_dmx;

              } else if (target_dmx == 9) {
                dmx_pitch = channel_dmx;

              } else if (target_dmx == 10) {
                dmx_tilt = channel_dmx;
              }
              for (int i=0;i<4;i++) {
              EEPROM.write(i,dmx_aftertouch[i]);
              EEPROM.write(i+4,dmx_stringpressure[i]);
              }
              EEPROM.write(8,dmx_pressure);
              EEPROM.write(9,dmx_pitch);
              EEPROM.write(10,dmx_tilt);
              
            }
            break;
              }
              
            
      
        } else sendToMacMini(type, data1, data2, channel, 1);
      } else if (channel < 6) {
      sendToMacMini(type, data1, data2, channel, 0);
      } else sendToMacMini(type, data1, data2, channel, 1);
       //send all accordion data to the macmini on port 1
       if ((channel > 12) && (keysaxo >= 0)) {
          midilist[keysaxo]->send(type, data1, data2, channel);
          ir_channel = 11;
          old_channel = 11;
     //   MIDI2.send(mtype, data1, data2, channel);
        //  Serial.println(channel);
        //light up bytebeat with dmx as well...
        if (type == 0xB0) {
        
       if ((data1 > 10) && (data1 < 15)) {
        if (data2 == 0) {
          led_channel(data1-6, 0); 
          led_channel(data1-10, 0);
        }
       }  
       if ((data1 > 0) && (data1<9)) {
        if ((data1 % 2) == 0) {
          led_channel(data1/2,data2);
        } else {
          led_channel((data1/2)+ 5,data2);
        }
       }
       
     /**   int dmxBrightness = data2*2;
        if (dmxBrightness > 255) dmxBrightness = 255;
    
    led_channel(fixedChannel, dmxBrightness);  */
        }
       }
       if ((channel < 6) && (tooro >= 0)) {
        
        midilist[tooro]->send(type, data1, data2, channel);
       }
      } else if (cable == 2) {
//reroute to cable one, since only the first 5 channels are used there i think...
        sendToMacMini(type, data1, data2, channel, 1);
        if (tooro >= 0) midilist[tooro]->send(type, data1, data2, channel);
         if (type == 0x90) {
        if (!vox_fx) {
          ir_channel = 2; //change fx channel for footcontrol, if not in vox-mode
          old_channel = 2;
        }
         }
      }
 } else if (type == 0xC0) {
 /*  if (blofeld >= 0) {
    midilist[blofeld]->sendControlChange(0,127,6);
    midilist[blofeld]->sendControlChange(32,127,6);
     midilist[blofeld]->sendProgramChange(data1,6); 
   } */
   if (pulse2 >= 0) midilist[pulse2]->sendProgramChange(data1,6);
  // delay(1);
   if (axodub >= 0 ) midilist[axodub]->sendProgramChange(data1,1);
   // delay(1);
   if (minitaur >= 0)  midilist[minitaur]->sendProgramChange(data1 + 1,8);
   if (tooro >= 0) midilist[tooro]->sendProgramChange(data1,1);
   //send to dreadbox typhon...
  MIDI1.sendProgramChange(data1,9);
  //send to macmini...
usbMIDI.sendProgramChange(data1,1);
 } 
     // activity = true;
    }
  }
//handle incoming midi from the synths, there shouldn't be any, but in case there is this prevents the bufffers from filling up
/*if (pulse2 >= 0) {  
  while (midilist[pulse2]->read()) {
    //read and ignore incoming midi
  } 
}
if (keysaxo >= 0) {   
  while (midilist[keysaxo]->read()) {
    //read and ignore incoming midi
  }
}
if (minitaur >= 0){    
  while (midilist[minitaur]->read()) {
    //read and ignore incoming midi
  }
}
if (axodub >= 0){
   while (midilist[axodub]->read()) {
    //read and ignore incoming midi
  }
}
if (tooro >= 0){
    while (midilist[tooro]->read()) {
    //read and ignore incoming midi
  }
} */
 
  
if ((vox_fx == 20) && (vox_fx != old_channel)) {
          ir_channel = 12;
          old_channel = vox_fx;
        }
        if (ir_channel != old_ir) {
          if (irfoot >= 0){ //send channel info to the irfoot pedal to display currently played channel or "instrument" via led and select correct fx slot.
         midilist[irfoot]->sendControlChange(6,ir_channel,1,0);
        // Serial.println("vox mode trigger");
        }
         if (keysaxo >= 0){
          int cc_value = 0;
          switch (ir_channel) {
            
           case 0:
           break;
           case 1:
           break;
           case 2:
           break;
           case 3:
           cc_value = 0;
           break;
           case 4:
           cc_value = 25;
           break;
           case 5:
           cc_value = 44;
           break;
           case 6:
           cc_value = 65;
           break;
           case 7:
           cc_value = 85;
           break;
           case 8:
           cc_value = 107;
           break;
           case 9:
           cc_value = 65;
           break;
           case 10:
           cc_value = 44;
           break;
           case 11:
           cc_value = 25;
           break;
           case 12:
           break;
           default:
           break;
          } //send channel info to the irfoot pedal to display currently played channel or "instrument" via led and select correct fx slot.
         midilist[keysaxo]->sendControlChange(104,cc_value,1,0);
        // Serial.println("vox mode trigger");
        }
        old_ir = ir_channel;
        }
    if (irfoot >= 0){
 if (midilist[irfoot]->read()) {
      uint8_t type =       midilist[irfoot]->getType();
      uint8_t data1 =      midilist[irfoot]->getData1();
      uint8_t data2 =      midilist[irfoot]->getData2();
      uint8_t channel =    midilist[irfoot]->getChannel();
      uint8_t cable =      midilist[irfoot]->getCable();
     // const uint8_t *sys = midilist[midibass]->getSysExArray();    
     if (cable < 3)  sendToMacMini(type, data1, data2, channel, 3);
     if (cable == 3) {
      if (type == 0xE0) {
        int tempo_bend = ((data2 << 7) + data1) - 8192;
        led_tempo = tempo_bend;
        led_tempo_timer = 0;
        clock_timer = 0;
        midi_clock = (tempo_bend*1000) / 24;
      }
     }     
      }
    
 }


//update dmx--------------------------------------
  leds_update();

  if ((send_midiclock >= midi_clock) && (clock_timer < 1500)) {
    send_midiclock = 0;
    MIDI1.sendClock();
    //send clock via teensy port 4
   // usbMIDI.sendClock(3);
    if (tooro >= 0) {
    midilist[tooro]->sendRealTime(usbMIDI.Clock);
    }
  }
}


void sendToMacMini(byte type, byte data1, byte data2, byte channel, byte cable)
{
  if (type != midi::SystemExclusive) {
    usbMIDI.send(type, data1, data2, channel, cable);
  } else {
   // unsigned int SysExLength = data1 + data2 * 256;
   // usbMIDI.sendSysEx(SysExLength, sysexarray, true, cable);
  }
}


