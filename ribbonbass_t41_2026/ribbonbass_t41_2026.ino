/*
* Arduino Ribbon Synth MIDI controller
* ------------------------------------
* ©2014 Dean Miller
* ©2016-2018 Simon Iten many additions, 4 strings, 24 frets, fsr, channelmode, 
* midi message thinning, usb and din midi etc..
*/

/*
resistor values: 
-all buttons (3 buttons + up-down switch) with a pull-up to 3.3v: 3.3k value
-all softpots via 12k  resistors pull-ups
-fsr's (not under the strings) pull up: 4.7k
-fsr's under the strings 4.7k
-wheel to input 12k input to ground 15k
-i2c pull-ups 2.6k
-board size max: 9cm x 7cm
*/

//free accesible digital pins: 4-11 and 33-37

#pragma GCC optimize ("-O3")
//must be on top or else floats are not calculated correctly anymore...
#include <algorithm>
// algorithm must be on top of the inlcudes or it messes with teensy internal stuff 
#include <Arduino.h>
#include <EEPROM.h>

#include <U8x8lib.h>
#include <MIDI.h>        // access to serial (5 pin DIN) MIDI
#ifdef U8X8_HAVE_HW_SPI
#include <SPI.h>
#endif
#include <Wire.h>
#include <Trill.h>



// Create the ports for USB devices plugged into Teensy's 2nd USB port (via hubs)

//------- Constants -------//
#define DEBUG false
#define PIN_LED 13
// the 4 strings softpots
#define PIN_SOFTPOT_1 A0
#define PIN_SOFTPOT_2 A1
#define PIN_SOFTPOT_3 A2
#define PIN_SOFTPOT_4 A3
//the 4 fsrs under the strings
#define PIN_STRINGFSR_1 A6
#define PIN_STRINGFSR_2 A7
#define PIN_STRINGFSR_3 A8
#define PIN_STRINGFSR_4 A9
//the 4 fsr's
#define PIN_FSR_1 A10
#define PIN_FSR_2 A11
#define PIN_FSR_3 A12
#define PIN_FSR_4 A13
#define PIN_FSR_5 A14
//joystick
#define PIN_JOYSTICK_X A15
#define PIN_JOYSTICK_Y A4
//accelerometer
#define PIN_ACCEL_Y A16
#define PIN_VOL A5

//lfo wheel
#define PIN_WHEEL A17
//trill event pin
#define PIN_EVENT 12
#define PIN_EVENT1 7
#define PIN_EVENT2 8
//#define PIN_FSR_FOOT 29 //replace with midi fulllegato tapping command


#define PIN_OCTAVE_DOWN 28
#define PIN_OCTAVE_UP 29
#define PIN_BUTTON_FSR 30
#define PIN_BUTTON_PANIC 31
#define PIN_BUTTON_CHANNEL 32
#define PIN_BUTTON_LEFT 2
#define PIN_BUTTON_RIGHT 3

#define PIN_SDA 44
#define PIN_SCL 45

MIDI_CREATE_INSTANCE(HardwareSerial, Serial1, MIDI1);
//U8X8_SSD1306_128X32_UNIVISION_HW_I2C u8x8(/* reset=*/ U8X8_PIN_NONE, /* clock=*/ PIN_SCL, /* data=*/ PIN_SDA);
U8X8_SSD1306_128X32_UNIVISION_2ND_HW_I2C u8x8(/* reset=*/ U8X8_PIN_NONE);

#define DOWN 0
#define UP 1
#define FSRMODE 2
#define PANIC 3
#define CHANNELMODE 4
#define LEFT 5
#define RIGHT 6


#define NUM_STRINGS 4
//resistance to change note when finger position not precise...
#define PADDING 2

#define MINVELOCITY 60
//where does the channelmode start, default mode starts on channel 2  general modulation happens on channel one (kind of mpe))
#define CHANNEL_OFFSET 4
//addon channel in dubmode
#define ADD_ON_CHANNEL 14
//how long before a note stays on when you release the fsr in non-bowmode
#define ATTACK 200
//change together with attack, since it causes issues when it is lower then ATTACK above...
#define ATTACK_LEGATO 200
//which cc numbers are used to save settings and change the modes via midi.
#define SAVE_CC 115
#define CHANNELMODE_CC 119
#define FULLLEGATO_CC 118
#define OCTAVE_CC 117
#define FSR_SLAVE_CC 116
#define ALLMUTE_CC 123
#define BOWMODE_CC 114
#define DUMMY_CC 113
#define FSR_STRING_CC 74 //change to 74 for mpe timbre control...modwheel: 1 for oldschool multi timbral synths...
#define FSR_MONO_CC 1 //cc to send for string pressure in mono mode
//lowest open string to calculate midi note values on the neck
#define LOWEST_NOTE 4

//buttonpresstime (detect multiple presses, debounce)
#define BUTTON_PRESS 100
//thin out cc messages in milliseconds
#define CONTROL_RATE 10
//thin out aftertouch messages in milliseconds
#define AT_RATE 10
//thin out pitchbend in milliseconds
#define PB_RATE 10
//debounce fsr's to avoid double triggering fast passages, in msec
#define DEBOUNCE_ATTACK 16
//debounce fsr release to avoid double triggering
#define DEBOUNCE_RELEASE 16
//fretted and fretless behaviour
#define FRET_WIDTH 0.18

//string fsr threshold
#define STRING_FSR_TH 100

#define FRET_LOW_BOUND 50 //was 25
#define FRET_HIGH_BOUND 65 //was 75

#define FSR_ON 165 //on threshold (+ 20 for onset)
#define FSR_OFF 40 //don't go to low with that or fsr1 will stay on when not touched

#define ACCUM_READINGS 12
#define STABLEFRET 20

//maybe legato fix
#define RELEASE_TIME 30
//------ Global Variables ---------//

/*
fret defs stored in EEPROM for calibration purposes.
Lower output voltages from USB ports result in different values read from
SoftPots and wonky fret definitions.
*/
//uncomment next line to calibrate again and comment the fret_Defs const below
 int fret_Defs[4][27];

/*const int fret_Defs[4][27] {
{65535,1214,1189,1148,1106,1061,1015,966,918,871,824,770,718,662,611,557,504,452,396,342,289,241,191,134,81,18},
{0,1286,1259,1217,1175,1132,1089,1043,994,946,898,845,795,744,689,632,578,523,466,408,355,285,230,164,107,34},
{0,1258,1229,1189,1145,1101,1059,1012,963,916,868,818,767,715,662,609,554,497,442,381,332,270,214,148,90,25},
{0,1187,1155,1112,1070,1024,980,932,884,834,785,734,682,634,581,530,481,428,380,326,278,226,181,125,75,24}
 }; */
//attempt to have both, fretless slides and in tune notes in MPE

byte string_counter[4];
float fretless_array[4][21];
byte string_stable[4];
bool no_Bend = 0;
int add_bend_stick;


int map_fsr[] = {
  16383,16302,16221,16141,16061,15981,15902,15823,15744,15666,15589,15511,15434,15358,15282,15206,15131,15056,14981,14907,14833,14759,14686,14613,14541,14469,14397,14326,14255,14184,14114,14044,13974,13905,13836,13767,13699,13631,13563,13496,13429,13363,13296,13231,13165,13100,13035,12970,12906,12842,
12778,12715,12652,12589,12527,12464,12403,12341,12280,12219,12159,12098,12038,11979,11919,11860,11801,11743,11685,11627,11569,11512,11455,11398,11341,11285,11229,11173,11118,11063,11008,10954,10899,10845,10791,10738,10685,10632,10579,10527,10474,10422,10371,10319,10268,10217,10167,10116,10066,10016,
9966,9917,9868,9819,9770,9722,9674,9626,9578,9530,9483,9436,9389,9343,9297,9250,9205,9159,9114,9068,9023,8979,8934,8890,8846,8802,8758,8715,8672,8629,8586,8543,8501,8459,8417,8375,8334,8292,8251,8210,8170,8129,8089,8049,8009,7969,7930,7890,7851,7812,
7773,7735,7697,7658,7620,7583,7545,7508,7470,7433,7397,7360,7323,7287,7251,7215,7179,7144,7108,7073,7038,7003,6968,6934,6899,6865,6831,6797,6764,6730,6697,6663,6630,6598,6565,6532,6500,6468,6436,6404,6372,6340,6309,6278,6247,6216,6185,6154,6124,6093,
6063,6033,6003,5973,5944,5914,5885,5856,5827,5798,5769,5740,5712,5684,5655,5627,5600,5572,5544,5517,5489,5462,5435,5408,5381,5355,5328,5302,5275,5249,5223,5197,5171,5146,5120,5095,5070,5045,5020,4995,4970,4945,4921,4896,4872,4848,4824,4800,4776,4752,
4729,4705,4682,4659,4636,4613,4590,4567,4545,4522,4500,4477,4455,4433,4411,4389,4367,4346,4324,4303,4281,4260,4239,4218,4197,4176,4156,4135,4115,4094,4074,4054,4034,4014,3994,3974,3954,3935,3915,3896,3876,3857,3838,3819,3800,3781,3762,3744,3725,3707,
3688,3670,3652,3634,3616,3598,3580,3562,3545,3527,3510,3492,3475,3458,3440,3423,3406,3390,3373,3356,3339,3323,3306,3290,3274,3257,3241,3225,3209,3193,3177,3162,3146,3130,3115,3099,3084,3069,3054,3038,3023,3008,2993,2979,2964,2949,2935,2920,2906,2891,
2877,2863,2848,2834,2820,2806,2792,2778,2765,2751,2737,2724,2710,2697,2683,2670,2657,2644,2631,2618,2605,2592,2579,2566,2553,2541,2528,2516,2503,2491,2478,2466,2454,2442,2430,2417,2405,2394,2382,2370,2358,2346,2335,2323,2312,2300,2289,2278,2266,2255,
2244,2233,2222,2211,2200,2189,2178,2167,2156,2146,2135,2124,2114,2103,2093,2083,2072,2062,2052,2042,2031,2021,2011,2001,1992,1982,1972,1962,1952,1943,1933,1923,1914,1904,1895,1886,1876,1867,1858,1848,1839,1830,1821,1812,1803,1794,1785,1776,1768,1759,
1750,1741,1733,1724,1716,1707,1699,1690,1682,1674,1665,1657,1649,1641,1632,1624,1616,1608,1600,1592,1584,1577,1569,1561,1553,1546,1538,1530,1523,1515,1508,1500,1493,1485,1478,1471,1463,1456,1449,1442,1435,1427,1420,1413,1406,1399,1392,1386,1379,1372,
1365,1358,1351,1345,1338,1331,1325,1318,1312,1305,1299,1292,1286,1280,1273,1267,1261,1254,1248,1242,1236,1230,1224,1218,1212,1206,1200,1194,1188,1182,1176,1170,1164,1159,1153,1147,1141,1136,1130,1124,1119,1113,1108,1102,1097,1091,1086,1081,1075,1070,
1065,1059,1054,1049,1044,1039,1033,1028,1023,1018,1013,1008,1003,998,993,988,983,978,974,969,964,959,954,950,945,940,936,931,926,922,917,913,908,904,899,895,890,886,881,877,873,868,864,860,856,851,847,843,839,835,
830,826,822,818,814,810,806,802,798,794,790,786,782,778,775,771,767,763,759,756,752,748,744,741,737,733,730,726,723,719,715,712,708,705,701,698,694,691,687,684,681,677,674,671,667,664,661,657,654,651,
648,644,641,638,635,632,629,626,622,619,616,613,610,607,604,601,598,595,592,589,586,583,581,578,575,572,569,566,564,561,558,555,552,550,547,544,542,539,536,534,531,528,526,523,520,518,515,513,510,508,
505,503,500,498,495,493,490,488,485,483,481,478,476,474,471,469,467,464,462,460,457,455,453,451,448,446,444,442,440,437,435,433,431,429,427,425,422,420,418,416,414,412,410,408,406,404,402,400,398,396,
394,392,390,388,386,384,382,381,379,377,375,373,371,369,368,366,364,362,360,359,357,355,353,351,350,348,346,345,343,341,339,338,336,334,333,331,329,328,326,325,323,321,320,318,317,315,313,312,310,309,
307,306,304,303,301,300,298,297,295,294,292,291,290,288,287,285,284,282,281,280,278,277,275,274,273,271,270,269,267,266,265,263,262,261,260,258,257,256,254,253,252,251,249,248,247,246,245,243,242,241,
240,239,237,236,235,234,233,231,230,229,228,227,226,225,224,222,221,220,219,218,217,216,215,214,213,212,211,210,209,208,206,205,204,203,202,201,200,199,198,197,196,196,195,194,193,192,191,190,189,188,
187,186,185,184,183,182,181,181,180,179,178,177,176,175,174,174,173,172,171,170,169,168,168,167,166,165,164,163,163,162,161,160,159,159,158,157,156,156,155,154,153,152,152,151,150,149,149,148,147,147,
146,145,144,144,143,142,142,141,140,139,139,138,137,137,136,135,135,134,133,133,132,131,131,130,129,129,128,128,127,126,126,125,124,124,123,123,122,121,121,120,120,119,118,118,117,117,116,115,115,114,
114,113,113,112,111,111,110,
};

byte map_fsr_string[] = {
127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,127,126,126,125,125,124,
124,123,123,122,122,121,121,120,120,119,119,118,118,117,117,116,116,115,115,114,114,113,113,112,112,111,111,110,110,109,109,108,108,107,107,106,106,105,
105,104,104,103,103,102,102,101,101,100,100,
99,99,98,98,97,97,96,96,95,95,94,94,93,93,92,92,91,91,91,90,90,89,89,88,88,87,87,87,86,86,85,85,84,84,84,83,83,82,82,82,81,81,80,80,80,79,79,78,78,78,
77,77,76,76,76,75,75,75,74,74,73,73,73,72,72,72,71,71,71,70,70,70,69,69,69,68,68,68,67,67,67,66,66,66,65,65,65,64,64,64,63,63,63,62,62,62,61,61,61,61,
60,60,60,59,59,59,58,58,58,58,57,57,57,56,56,56,56,55,55,55,55,54,54,54,53,53,53,53,52,52,52,52,51,51,51,51,50,50,50,50,49,49,49,49,48,48,48,48,47,47,
47,47,46,46,46,46,46,45,45,45,45,44,44,44,44,44,43,43,43,43,43,42,42,42,42,41,41,41,41,41,40,40,40,40,40,39,39,39,39,39,38,38,38,38,38,38,37,37,37,37,
37,36,36,36,36,36,36,35,35,35,35,35,34,34,34,34,34,34,33,33,33,33,33,33,32,32,32,32,32,32,32,31,31,31,31,31,31,30,30,30,30,30,30,30,29,29,29,29,29,29,
29,28,28,28,28,28,28,28,27,27,27,27,27,27,27,26,26,26,26,26,26,26,26,25,25,25,25,25,25,25,25,24,24,24,24,24,24,24,24,24,23,23,23,23,23,23,23,23,22,22,
22,22,22,22,22,22,22,22,21,21,21,21,21,21,20,20,20,20,20,20,20,19,19,19,19,19,19,19,19,18,18,18,18,18,18,18,18,17,
17,17,17,17,17,17,17,17,16,16,16,16,16,16,16,16,16,16,16,16,15,15,15,15,15,15,15,15,15,15,15,15,15,15,14,14,14,14,14,14,14,14,14,14,14,14,14,
14,13,13,13,13,13,13,13,13,13,13,13,13,13,13,13,13,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,11,
11,11,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,8,8,8,8,8,8,
8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,6,6,
6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,
5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,
4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,2,2,2,2,2,2,2,2,2,2,
2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,
2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,1,1,1,1,1,1,1,
1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
1,1,1,1,1,1,1,1,1,1,
};



/*byte map_wheel[] {
  0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,2,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,6,6,6,7,7,8,8,8,9,9,10,10,10,11,11,
  12,12,13,13,14,14,15,15,16,16,17,18,19,19,20,20,21,22,23,23,24,25,26,27,27,28,29,30,31,32,33,34,35,36,37,38,39,40,
  41,43,44,45,46,47,49,50,51,53,54,55,57,59,60,62,64,65,67,68,71,73,74,76,78,81,83,85,88,90,92,95,97,100,103,105,109,
  112,115,119,122,126,127,127,127,127,127,127,127,126,126,126,126,126,126,125,125,125,125,125,124,124,124,124,124,124,
  123,123,123,123,123,123,122,122,122,122,122,121,121,121,121,121,121,120,120,120,120,120,119,119,119,119,119,118,118,
  118,118,118,117,117,117,117,117,116,116,116,116,116,115,115,115,115,115,114,114,114,114,113,113,113,113,113,112,112,
  112,112,111,111,111,111,111,110,110,110,110,110,109,109,109,109,108,108,108,108,107,107,107,107,106,106,106,106,105,
  105,105,105,104,104,104,104,103,103,103,103,102,102,102,102,101,101,101,101,100,100,100,100,99,99,99,98,98,98,98,97,
  97,97,96,96,96,96,95,95,95,94,94,94,94,93,93,93,92,92,92,91,91,91,91,90,90,90,89,89,89,88,88,88,88,87,87,87,86,86,86,
  85,85,85,84,84,84,83,83,83,82,82,82,81,81,81,80,80,80,79,79,79,78,78,78,77,77,77,76,76,75,75,75,74,74,74,73,73,72,72,
  72,71,71,71,70,70,69,69,69,68,68,68,67,67,66,66,66,65,65,64,64,64,63,63,62,62,62,61,61,60,60,60,59,59,58,58,57,57,56,
  56,56,55,55,54,54,53,53,53,52,52,51,51,50,50,49,49,48,48,48,47,47,46,46,45,45,44,44,43,43,42,42,41,41,40,40,39,39,38,
  38,37,37,36,36,35,35,34,34,33,33,32,32,31,31,30,30,29,28,28,27,27,26,26,25,25,24,23,23,22,22,21,21,20,19,19,18,18,17,
  17,16,15,15,14,14,13,12,12,11,11,10,9,9,8,7,7,6,6,5,4,4,3,2,2,1,0,0,0,0,0,0,0,0,0,
}; */

int map_wheel[] {
  0,3,5,10,20,30,40,60,80,100,128,
140,152,164,176,188,200,212,224,236,248,260,280,
300,325,350,384,
420,450,480,512,
540,570,600,640,
680,715,760,810,
855,900,960,1024,
1070,1120,1170,1220,1280,
1340,1400,1465,1536,
1600,1660,1720,1792,
1860,1920,1980,2048,
2140,2230,2330,2432,
2520,2610,2715,2816,
2910,3000,3100,3200,
3280,3380,3480,3584,
3700,3820,3950,4096,
4230,4360,4480,4608,
4725,4850,4985,5120,
5280,5440,5590,5760,
5910,6070,6230,6400,
6550,6710,6880,7040,
7250,7470,7690,7936,
8100,8250,8480,8704,
8950,9200,9450,9728,
9988,10270,10560,10880,
11200,11520,11840,12160,
12480,12800,13120,13440,
13888,14336,14784,15232,
15732,16100,
 16383, 16383,
 16383, 16382, 16382, 16381, 16379, 16378, 16376,
 16374, 16371, 16368, 16365, 16362, 16358, 16354,
 16350, 16345, 16340, 16335, 16330, 16324, 16318,
 16312, 16305, 16298, 16291, 16283, 16275, 16267,
 16259, 16250, 16241, 16232, 16222, 16213, 16202,
 16192, 16181, 16170, 16159, 16147, 16135, 16123,
 16111, 16098, 16085, 16072, 16058, 16044, 16030,
 16015, 16000, 15985, 15970, 15954, 15938, 15922,
 15906, 15889, 15872, 15854, 15837, 15819, 15801,
 15782, 15763, 15744, 15725, 15705, 15685, 15665,
 15644, 15624, 15603, 15581, 15560, 15538, 15515,
 15493, 15470, 15447, 15424, 15400, 15376, 15352,
 15328, 15303, 15278, 15253, 15227, 15202, 15176,
 15149, 15123, 15096, 15069, 15041, 15013, 14985,
 14957, 14929, 14900, 14871, 14842, 14812, 14782,
 14752, 14722, 14691, 14660, 14629, 14597, 14566,
 14534, 14501, 14469, 14436, 14403, 14370, 14336,
 14303, 14269, 14234, 14200, 14165, 14130, 14094,
 14059, 14023, 13987, 13951, 13914, 13877, 13840,
 13803, 13765, 13727, 13689, 13651, 13612, 13573,
 13534, 13495, 13456, 13416, 13376, 13335, 13295,
 13254, 13213, 13172, 13130, 13089, 13047, 13005,
 12962, 12919, 12877, 12833, 12790, 12747, 12703,
 12659, 12614, 12570, 12525, 12480, 12435, 12390,
 12344, 12298, 12252, 12206, 12159, 12113, 12066,
 12019, 11971, 11924, 11876, 11828, 11780, 11731,
 11682, 11634, 11585, 11535, 11486, 11436, 11386,
 11336, 11286, 11235, 11184, 11134, 11082, 11031,
 10980, 10928, 10876, 10824, 10772, 10719, 10666,
 10613, 10560, 10507, 10454, 10400, 10346, 10292,
 10238, 10184, 10129, 10074, 10019,  9964,  9909,
  9853,  9798,  9742,  9686,  9630,  9573,  9517,
  9460,  9403,  9346,  9289,  9232,  9174,  9116,
  9058,  9000,  8942,  8884,  8825,  8767,  8708,
  8649,  8590,  8530,  8471,  8411,  8352,  8292,
  8232,  8171,  8111,  8051,  7990,  7929,  7868,
  7807,  7746,  7685,  7623,  7561,  7500,  7438,
  7376,  7314,  7251,  7189,  7126,  7064,  7001,
  6938,  6875,  6811,  6748,  6685,  6621,  6558,
  6494,  6430,  6366,  6302,  6237,  6173,  6109,
  6044,  5979,  5914,  5849,  5784,  5719,  5654,
  5589,  5523,  5458,  5392,  5326,  5261,  5195,
  5129,  5063,  4996,  4930,  4864,  4797,  4731,
  4664,  4597,  4531,  4464,  4397,  4330,  4263,
  4195,  4128,  4061,  3993,  3926,  3858,  3791,
  3723,  3655,  3587,  3520,  3452,  3384,  3315,
  3247,  3179,  3111,  3043,  2974,  2906,  2837,
  2769,  2700,  2632,  2563,  2494,  2425,  2357,
  2288,  2219,  2150,  2081,  2012,  1943,  1874,
  1805,  1736,  1666,  1597,  1528,  1459,  1389,
  1320,  1251,  1181,  1112,  1043,   973,   904,
   834,   765,   695,   626,   556,   487,   417,
   348,   278,   209,   139,    70,     0 
};


int *wheel_mode = &map_wheel[0];
elapsedMillis wheel_tempo;
bool read_wheel = 0;

byte fsr_Touched[] = {false, false, false, false};
byte active_Note[] = {0,0,0,0};
//byte arp_Note[] = {0,0,0,0,0,0,0,0};
//byte active_Velo[] = {0,0,0,0};
int fsr_Vals[] = {0, 0, 0, 0};
int fsr_Read_Old[] = {0, 0, 0, 0};

byte fsr_Pins[] = {PIN_FSR_1, PIN_FSR_2, PIN_FSR_3, PIN_FSR_4};
int fsr_Init[] = {0, 0, 0, 0};

int soft_Pot_Vals[4];

int string_Fsr_Vals[4];
int string_Fsr_Old[4];
int string_Fsr_Mono_Old;
int string_Fsr_Init[4];
int string_Fsr_Midi[4];
int velocity = 80;

 byte soft_Pot_Pins[] = {PIN_SOFTPOT_1, PIN_SOFTPOT_2, PIN_SOFTPOT_3, PIN_SOFTPOT_4};
 byte string_Fsr_Pins[] = {PIN_STRINGFSR_1,PIN_STRINGFSR_2, PIN_STRINGFSR_3, PIN_STRINGFSR_4};
  bool string_fsr_active[] = {false, false, false, false};
//byte soft_Pot_Vals_Old[] = {0, 0, 0, 0};

byte fret_Touched[4];
float fretless[4];
float fretless_old[4];
bool stableNote[4];

byte note_Fretted[4];
byte string_Active[] = {false, false, false, false};
//debug to print to serial every 2 seconds
elapsedMillis debugsession;
elapsedMillis wheel_on;


//unsigned int calibration_Max[] = {630, 630, 630, 630};
 //int calibration_Min[4];

//add some legato enhancements
elapsedMillis note_off_timer[4];
bool note_released[4];

//octave offset
byte octave = 2;

//default offsets for the 4 strings
byte offsets[] = {28, 33, 38, 43};

//states of control buttons
byte button_States[7] = {false, false, false, false, false, false, false};
elapsedMillis button_debounce[7] = {0,0,0,0,0,0,0};
int stick_Zero_Y = 0;
int stick_Zero_X = 0;
// fifth fsr  mode, when off fifth fsr is fixed to fourth fsr sound otherwise dynamic (last hit fsr)
boolean fsr_Add_Slave_Mode = true;
//no need to press the fsr to trigger a note, simply press a finger on a softpot
boolean full_Legato_Mode = false;
// allows for 4 sounds to be triggered by the 4 fsr's.
boolean channel_Mode = true;
//dubmode adjustment
//byte dub_mode = 0;
bool dub_mode = 0;
byte old_dubmode = 20;
//toggle bowmode (hold sound only as long as fsr is touched) and regular mode (hold sound as long as string is pressed)
boolean bow_Mode = false;
// store which fsr has been hit in channelmode
byte c = 0;
byte old_c = 0;
byte old_c_arp = 0;


// play channel 5 with the others for layered mono-sounds
bool play_channel5 = 0;
bool noteon_channel5 = 0;

int y_Pos_old = 0;
int y_Pos2_old = 0;

//accelerometer
int accel_y_old = 0;
bool accel_reset = 0;
int vol_pot_old = 0;
int stick_x_old = 0;
int wheel_old = 0;


int stick_average = 0;
int stick_average_y = 0;
int accel_average_y = 0;
int vol_average = 0;

int wheel_average = 0;
int wheel_old_pos = 0;
int increasing = 0;
int decreasing = 0;
int moving = 0;
int wheel_counter = 0;

int wheel_stable = 0;
int wheel_max = 0;
int wheel_array[40];
bool wheel_off;
int wheel_offset = 0;
bool  reset_wheel = 0;
int wheel_whole_old = 0;



int attack_counter[] = {0,0,0,0};
byte running_byte = 0;
//midi in variables
byte state = 0;
byte save_Slot = 0;
byte status_Byte;
byte data_Byte1;
byte data_Byte2;

 byte button_read = 0;
 int button_count = 0;

 //make sure multimode program changes work on the blofeld!!
byte first_programchange = 0;

//joystick

bool is_Middle_stick_x = 0;
// thin control data a little
byte control_counter = 0;
elapsedMillis at_counter[] = {0,0,0,0};
elapsedMillis fsr_counter[] = {0,0,0,0,0};
elapsedMillis pb_counter[] = {0,0,0,0};
elapsedMillis ct_counter = 0;
elapsedMillis debounce_attack[5] {0,0,0,0,0};
elapsedMillis debounce_release[5] {0,0,0,0,0};
int fsr_Add_Init;
int fsr_Foot_Init;
//unsigned int fsr_Arp_Init;
byte fsr_Add_Touched = 0;
bool fsr_Foot_Touched = 0;
//bool fsr_Arp_Touched = 0;
int fsr_Add_Old = 0;
//int fsr_Arp_Old = 0;
int fsr_Foot_Old = 0;
elapsedMillis at_counter_add = 0;

byte arp_counter_add = 0;
//arpeggiator softpot and fsr stuff
 byte temp_active;
 byte arp_level;
 byte old_pos_arp;
 byte arp_pos;
 byte old_arp;
 //save the last four played notes for the "arpeggiator"
 //byte note_stack[] = {128,128,128,128};
 byte arp_count = 0; 


bool accordion_sustain = 0;

int old_bend[4] = {0,0,0,0};

const float pitchup_mpe = 8191.0f/48.0f;
const float pitchdown_mpe = 8192.0f/48.0f;
const float pitchup_norm = 8191.0f/12.0f;
const float pitchdown_norm = 8192.0f/12.0f;
elapsedMillis debug;
int fast_turn = 0;

//sustain via midi cc
bool sustain_mode = 1;
bool wheel_sustain = 1;
bool wheel_disable = 0;

//calculate lowest note from accordion-keyboard
byte note_stack_acc[16] {128,128,128,128,128,128,128,128,128,128,128,128,128,128,128,128};
byte note_counter_acc = 0;
byte note_max_acc_cc = 8;
byte lastlowestNote = 128;
byte basschannel_cc = 15;
elapsedMillis bass_length = 0;
bool bass_playing = 0;

int arp_Note[8] = {60,62,63,65,67,68,71,72};
int arp_n = sizeof(arp_Note) / sizeof(arp_Note[0]);
int arp_Order[8] = {60,62,63,65,67,68,71,72};
int arp_Order_acc[12] = {60,62,63,65,67,68,71,72,74,75,77,79};

int arp_Unique[8];
//bool tablet_Note[4] = {0,0,0,0};
bool acc_Note_status[30];
byte acc_Note_ch[30];
byte acc_cur_ch = 0;
byte arp_offsets[8] = {0,0,12,12,24,24,24,12};
bool calculate_arp = 1;
int trill_counter = 0;
bool trill_octave = 0;

elapsedMillis readTime;
elapsedMillis readTime1;
elapsedMillis readTime2;
// new trill stuff for ring

byte last_note = 0;
bool arp_note_playing = 0;
int old_pos = 33;
int divider = 225; //divider 225 = 8 notes, 299 = 6 notes
elapsedMillis touchRate;
elapsedMillis touchRate1;
elapsedMillis touchRate2;
Trill trillSensor;
boolean touchActive = false;
Trill trillSensor1;
Trill trillSensor2;
boolean touchActive1 = false;
boolean touchActive2 = false;

constexpr uint8_t speed = 0; // 0 to 3 (fast to slowest)
constexpr uint8_t bits = 11; // 9 to 16 bits

// Calibrate per sensor
constexpr auto maxLength = 3200;
constexpr auto maxFingerSize = 4000;

// Store state in array a maximum of 4 fingers is used per strip for midi output...
int t_state1[5];
int t_touchTrigger1[5];

int t_state2[5];
int t_touchTrigger2[5];
constexpr auto channel = 6; //mpe for trill strips starts at channel 6 since 2-5 are used for the strings
constexpr auto cc_channel = 16;
int masterlocation = 0;

constexpr auto maxMidiVal = 127;

byte mode = 2; //mode of the two trill bars, set via cc120 from the teensy lc for example

template <typename T> T linlin(T x, T in_min, T in_max, T out_min, T out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

int prevButtonState[2] = { 0 , 0 };
int trillButtonState[2];


int poly_acc = 0;
//--------- Setup ----------------//
void setup() {
  Wire1.setSDA(PIN_SDA);
  Wire1.setSCL(PIN_SCL);
u8x8.begin();
  u8x8.setPowerSave(0);
  
  u8x8.setFont(u8x8_font_lucasarts_scumm_subtitle_o_2x2_r);
  u8x8.drawString(2,2,".");
elapsedMillis boot = 0;

while (boot < 100);
  u8x8.drawString(2,2,"..");
  while (boot < 200);
  u8x8.drawString(2,2,"...");
while (boot < 300);
  u8x8.drawString(2,2,"....");
  while (boot < 400);
  u8x8.drawString(2,2,".....");
  while (boot < 500);
  u8x8.drawString(2,2,"......");
  while (boot < 600);
  u8x8.drawString(2,2,"*.....");
  while (boot < 700);
  u8x8.drawString(2,2,"**....");
  while (boot < 800);
  u8x8.drawString(2,2,"***...");
while (boot < 900);
  u8x8.drawString(2,2,"****..");
while (boot < 1000);
  u8x8.drawString(2,2,"*****.");
MIDI1.begin(MIDI_CHANNEL_OMNI);
//override midi serial baudrate for faster communication with the keybed
Serial1.begin(500000);
usbMIDI.begin();
MIDI1.turnThruOff();  

 // digitalWrite(PIN_LED, HIGH);
  //read hires fret definitions from EEPROM
//
  delay(100);
  for (byte i=0; i<NUM_STRINGS; i++) { 
   // fret_Defs[0][0] = 1225;
    
    for (byte j=0; j<26; j++){
   
byte byte1 = EEPROM.read((230 + j*2 + (52*i)));
byte  byte2 = EEPROM.read((230 + j*2 + (52*i) + 1));
   
        fret_Defs[i][j] = ((byte1 << 8) + byte2);
      //  Serial.println(fret_Defs[i][j]);
    }
   

 //   byte byte1 = EEPROM.read((230 + 26*2 + (52*i)));
//byte  byte2 = EEPROM.read((230 + 26*2 + (52*i) + 1));
   
    //    calibration_Min[i] = (byte1 << 8) + byte2;
      
     
  }
 /* for (byte i=0; i<NUM_STRINGS; i++) { 
  Serial.print("{");  
   for (byte j=0; j<26; j++){

Serial.print(fret_Defs[i][j]);
Serial.print(",");

delay(10);
  }
  Serial.println("}");
  }
Serial.println("non eeprom following");
    for (byte i=0; i<NUM_STRINGS; i++) { 
  Serial.print("{");  
   for (byte j=0; j<26; j++){

Serial.print(fret_Defs2[i][j]);
Serial.print(",");

delay(10);
  }
  Serial.println("}");
  } */
 /* for (byte j=26; j>0; j--) {
  Serial.println(fret_Defs[3][j]); 
 } */
//how many readings to average in one analogRead default is 4
//analog inputs on teensy 4 and 4.1 need to be disabled, otherwise they have a keeper resistor in place that messes up the readings
  pinMode(PIN_SOFTPOT_1,INPUT_DISABLE);
  pinMode(PIN_SOFTPOT_2,INPUT_DISABLE);
  pinMode(PIN_SOFTPOT_3,INPUT_DISABLE);
  pinMode(PIN_SOFTPOT_4,INPUT_DISABLE);

  pinMode(PIN_STRINGFSR_1,INPUT_DISABLE);
  pinMode(PIN_STRINGFSR_2,INPUT_DISABLE);
  pinMode(PIN_STRINGFSR_3,INPUT_DISABLE);
  pinMode(PIN_STRINGFSR_4,INPUT_DISABLE);

  pinMode(PIN_FSR_1,INPUT_DISABLE);
  pinMode(PIN_FSR_2,INPUT_DISABLE);
  pinMode(PIN_FSR_3,INPUT_DISABLE);
  pinMode(PIN_FSR_4,INPUT_DISABLE);
  pinMode(PIN_FSR_5,INPUT_DISABLE);

  pinMode(PIN_JOYSTICK_X,INPUT_DISABLE);
  pinMode(PIN_JOYSTICK_Y,INPUT_DISABLE);

  pinMode(PIN_ACCEL_Y,INPUT_DISABLE);
  pinMode(PIN_VOL,INPUT_DISABLE);

  pinMode(PIN_WHEEL,INPUT_DISABLE);



  //disable unused pins to save power (apparently)
  pinMode(4,INPUT_DISABLE);
  pinMode(5,INPUT_DISABLE);
  pinMode(6,INPUT_DISABLE);
  pinMode(7,INPUT_DISABLE);
  pinMode(8,INPUT_DISABLE);
  pinMode(9,INPUT_DISABLE);
  pinMode(10,INPUT_DISABLE);
  pinMode(11,INPUT_DISABLE);

  pinMode(33,INPUT_DISABLE);
  pinMode(34,INPUT_DISABLE);
  pinMode(35,INPUT_DISABLE);
  pinMode(36,INPUT_DISABLE);
  pinMode(37,INPUT_DISABLE);

  pinMode(42,INPUT_DISABLE);
  pinMode(43,INPUT_DISABLE);

  pinMode(46,INPUT_DISABLE);
  pinMode(47,INPUT_DISABLE);
  pinMode(48,INPUT_DISABLE);
  pinMode(49,INPUT_DISABLE);
  pinMode(50,INPUT_DISABLE);
  pinMode(51,INPUT_DISABLE);
  pinMode(52,INPUT_DISABLE);
  pinMode(53,INPUT_DISABLE);
  pinMode(54,INPUT_DISABLE);


  pinMode(PIN_BUTTON_PANIC, INPUT);  
  pinMode(PIN_BUTTON_FSR, INPUT);  
  pinMode(PIN_OCTAVE_UP, INPUT);  
  pinMode(PIN_OCTAVE_DOWN, INPUT);  
  pinMode(PIN_BUTTON_CHANNEL, INPUT); 
  pinMode(PIN_BUTTON_LEFT,INPUT);
  pinMode(PIN_BUTTON_RIGHT,INPUT);

  analogReadResolution(12);

 // pinMode(PIN_LED, OUTPUT);
 // while(millis() < 1200) {
    for (byte i=NUM_STRINGS; i--;){
      fsr_Init[i] = analogRead(fsr_Pins[i])>>2;
      string_Fsr_Init[i] = analogRead(string_Fsr_Pins[i])>>2;

    }
    fsr_Add_Init = analogRead(PIN_FSR_5)>>2;

    stick_Zero_Y = analogRead(PIN_JOYSTICK_Y)>>1;
    stick_Zero_X = analogRead(PIN_JOYSTICK_X)>>1;
    //calibrate accelerometer
    
  //  }
   delay(50);
   
  //clear the boot message..
  u8x8.clear();
  u8x8.setFont(u8x8_font_7x14B_1x2_f);
  //load first program on all synths
  loadSettings(0);
  //more settings to display
    u8x8.drawString(7,0,"DYN");
    u8x8.drawString(12,0,"PIZZ");

   
//usbMIDI.setHandleControlChange(OnControlChange) ;
 /* usbMIDI.sendProgramChange(0,1);
  
 usbMIDI.sendProgramChange(0,6);
  usbMIDI.sendProgramChange(0,8);
  usbMIDI.sendProgramChange(0,9); */
  

 
 //   digitalWrite(PIN_LED, LOW);
    //press leftmost (from above) button during startup to calibrate
   if ( digitalReadFast(PIN_BUTTON_CHANNEL) == LOW ) {
     
      u8x8.drawString(0,0,"Calibration:");
        calibrate();
  } 
  //write defaults to all program locations, overwriting everything
 /* if (digitalReadfast(PIN_BUTTON_FSR) == LOW && !button_States[BREATH]) {
    button_States[BREATH] = true;
    writeDefaults();
  } */
 
  if (!channel_Mode) u8x8.drawString(0,0,"MPE");
  else u8x8.drawString(0,0,"4SY");
  u8x8.drawString(0,50,"OCT:");
  enum {BufSize=4}; // If a is short use a smaller number, eg 5 or 6 
            char buf[BufSize];
            snprintf (buf, BufSize, "%d", octave);
        u8x8.drawString(4,50,buf);
if (!dub_mode) u8x8.drawString(7,50,"HW");
else u8x8.drawString(7,50,"SW");


      pinMode(PIN_EVENT, INPUT);
      //no external resistors for these two, since i added them later
      pinMode(PIN_EVENT1,INPUT_PULLDOWN);
      pinMode(PIN_EVENT2,INPUT_PULLDOWN);
      //trillSensor.begin();
      int ret = trillSensor.begin(Trill::TRILL_RING,0x38,&Wire1);
  if(ret != 0) {
    Serial.println("failed to initialise trillSensor");
    Serial.print("Error code: ");
    Serial.println(ret);
  }
       int ret1 = trillSensor1.begin(Trill::TRILL_BAR,0x20,&Wire1);
  if(ret1 != 0) {
    Serial.println("failed to initialise trillSensor1");
    Serial.print("Error code: ");
    Serial.println(ret1);
  }
         int ret2 = trillSensor2.begin(Trill::TRILL_BAR,0x21,&Wire1);
  if(ret2 != 0) {
    Serial.println("failed to initialise trillSensor2");
    Serial.print("Error code: ");
    Serial.println(ret2);
  }
  trillSensor1.setScanSettings(speed, bits);
  trillSensor2.setScanSettings(speed, bits);

    trillSensor.setScanSettings(0, 9);   
    delay(Trill::interCommandDelay);
    trillSensor.setPrescaler(2); 
     delay(Trill::interCommandDelay);  
     trillSensor.updateBaseline();
    delay(Trill::interCommandDelay);
 trillSensor.setAutoScanInterval(1);
    delay(Trill::interCommandDelay);
    trillSensor.updateBaseline();
    delay(Trill::interCommandDelay);

  //  trillSensor1.setPrescaler(2); 
     delay(Trill::interCommandDelay);  
     trillSensor1.updateBaseline();
    delay(Trill::interCommandDelay);
 trillSensor1.setAutoScanInterval(1);
    delay(Trill::interCommandDelay);
    trillSensor1.updateBaseline();
    delay(Trill::interCommandDelay);
trillSensor1.setNoiseThreshold(100);
  //  trillSensor2.setPrescaler(2); 
     delay(Trill::interCommandDelay);  
     trillSensor2.updateBaseline();
    delay(Trill::interCommandDelay);
 trillSensor2.setAutoScanInterval(1);
    delay(Trill::interCommandDelay);
    trillSensor2.updateBaseline();
    delay(Trill::interCommandDelay);
    trillSensor2.setNoiseThreshold(100);
//only for testing purposes, send midi to the teensy LC and change the keybed mode to P (program changes)
 //  MIDI1.sendControlChange(120,0,1);  
for (int i = 0; i < 5; i++) {
t_state1[i] = 0;
  t_touchTrigger1[i] = 0;

    t_state2[i] = 0;
  t_touchTrigger2[i] = 0;
}
}

//----------Main Loop---------------//
void loop() {
  //reset the trill bars touchtriggerstate
for (int i = 0; i < 5; i++) {
  t_touchTrigger1[i] = 0;
  t_touchTrigger2[i] = 0;
}
//elapsedMillis testtime = 0;
//beginning of trill
if (digitalReadFast(PIN_EVENT)) {
readTime = 0;
if (!string_Active[0] && !string_Active[1] && !string_Active[2] && !string_Active[3] && calculate_arp) {
 // reorder arpeggio with lowest note at bottom

std::sort(arp_Note, arp_Note + arp_n);
 for (int i = 0; i<int(sizeof(arp_Note)/sizeof(arp_Note[0])); i++) {
     arp_Order[i] = (arp_Note[i] % 12) + 60 + arp_offsets[i];
  // arp_Order[i] = arp_Note[i];
  // Serial.println(arp_Order[i]);
   
    }
   // Serial.println("-----------------");
 calculate_arp = 0; 
}
}

if (digitalReadFast(PIN_EVENT1)) {
if ((readTime1 > 30) && (readTime2 > 30)) {
     for (int i = 0; i<(int(sizeof(arp_Note)/sizeof(arp_Note[0]))); i++) {

  
     if ((i<4)) {
      arp_Order_acc[i] = (arp_Note[i] % 12);
    if (i<2)arp_Order_acc[i+4] = ((arp_Note[i]+1) % 12);
       
     } else {
      arp_Order_acc[i+2] = (arp_Note[i] % 12);
      if (i<6) arp_Order_acc[i+6] = ((arp_Note[i]+1) % 12);
     }
      
    // arp_Order_acc[i+8] = ((arp_Note[i]) % 12) + 12;
}
}
readTime1 = 0;
}
if (digitalReadFast(PIN_EVENT2)) {
if ((readTime1 > 30) && (readTime2 > 30)) {
     for (int i = 0; i<(int(sizeof(arp_Note)/sizeof(arp_Note[0]))); i++) {

  
     if ((i<4)) {
      arp_Order_acc[i] = (arp_Note[i] % 12);
    if (i<2)arp_Order_acc[i+4] = ((arp_Note[i]+1) % 12);
       
     } else {
      arp_Order_acc[i+2] = (arp_Note[i] % 12);
      if (i<6) arp_Order_acc[i+6] = ((arp_Note[i]+1) % 12);
     }
      
    // arp_Order_acc[i+8] = ((arp_Note[i]) % 12) + 12;
}
}
readTime2 = 0;
}
if (readTime < 30) {
  trillSensor.read(); 



    if(trillSensor.getNumTouches() > 0) {
      if (old_c_arp != c) {
           if (arp_note_playing) noteOff(1 + old_c_arp,last_note,0); 
           arp_note_playing = 0;
          }
 //   Serial.print("T");
 //   Serial.print(" ");
    for(int i = 0; i < trillSensor.getNumTouches(); i++) {
    //    Serial.print(trillSensor.touchLocation(i)/divider);
    int touchsize = trillSensor.touchSize(0);
        
        
        if (touchsize < 320) touchsize = 320;
        if (touchsize > 600) touchsize = 600;
        
        int aftertouch_ring = map(touchsize,320,600,2559,16383);

        int current_pos = trillSensor.touchLocation(0)/divider;
       // int aftertouch_ring = trillSensor.touchLocation(0);
      /* if (aftertouch_ring > 1800) aftertouch_ring = 3600 - aftertouch_ring;
        aftertouch_ring = map(aftertouch_ring,0,1800,0,16383);
        aftertouch_ring = constrain(aftertouch_ring,0,16383); */
        //int second_pos = trillSensor.touchLocation(1);
        if (touchRate > 10) {
          touchRate = 0;

          if (channel_Mode) aftertouchChange(1 + c + CHANNEL_OFFSET, aftertouch_ring);
          else aftertouchChange(1 + c , aftertouch_ring);
        }
        if (current_pos != old_pos) {
          if (!current_pos && (trill_counter > 13)) {
            trill_counter = 0;
            trill_octave = !trill_octave;
          }
          if (abs(current_pos - old_pos) == 1) {
            trill_counter++;
          }
         if ((current_pos & 1) == 1) {
          if (old_c_arp != c) {
           if (arp_note_playing) noteOff(1 + old_c_arp,last_note,0); 
           arp_note_playing = 0;
          } else {
       if (arp_note_playing) noteOff(1 + c,last_note,0);
        arp_note_playing = 0;
          }
      //  break;
        } else {
         if (old_c_arp != c) {  
        if (arp_note_playing) noteOff(1 + old_c_arp,last_note,0);
        arp_note_playing = 0;
         } else {
          if (arp_note_playing) noteOff(1 + c,last_note,0);
          arp_note_playing = 0;
         }
        noteOn(1 + c,arp_Order[current_pos>>1] + trill_octave*12,velocity);
        last_note = arp_Order[current_pos>>1] + trill_octave*12;
        arp_note_playing = 1;
        }
        old_pos = current_pos;
        }
      /* Serial.print(" ");
        Serial.print(trillSensor.touchSize(0));
    
        Serial.println(" "); */
    }
  //  Serial.println("");
    touchActive = true;
  }
  else if(touchActive) {
    if (old_c_arp != c) {
    if (arp_note_playing) noteOff(1 + old_c_arp,last_note,0);
    arp_note_playing = 0;
    } else {
      if (arp_note_playing) noteOff(1 + c,last_note,0);
    arp_note_playing = 0;
    }
    if (channel_Mode) aftertouchChange(1 + old_c + CHANNEL_OFFSET, 0);
    else  aftertouchChange(1 + old_c, 0);
    old_pos = 33;
    trill_counter = 0;
    trill_octave = 0;
    // Print a single line when touch goes off
   // Serial.print("T");
   // Serial.print(" ");
  //  Serial.println("0 0");
    touchActive = false;
  }
  old_c_arp = c;

    for(int b = 0; b < trillSensor.getNumButtons(); b++) {
  trillButtonState[b] = trillSensor.getButtonValue(b);
  if (trillButtonState[b] != prevButtonState[b]) {
    if (trillButtonState[b] > 200) {
      if (!b) divider = 299; //set trill arp to triplets
      if (b) divider = 225; //set trill arp to sixtheen notes
     // Serial.println(divider);
    }
  }
  }
}

if (readTime1 < 30) {
  trillSensor1.read();
    if (trillSensor1.getNumTouches() > 0) {
    for (size_t touchNum = 0; touchNum < trillSensor1.getNumTouches(); touchNum++) {
      if (touchNum < 4) { //only calculate a maximum of 4 touches per strip
      auto location = trillSensor1.touchLocation(touchNum);
      masterlocation = trillSensor1.touchLocation(0);
      auto touch = trillSensor1.touchSize(touchNum);

      t_touchTrigger1[touchNum] = 1;
      if (touchRate1 > 10) {
          touchRate1 = 0;
      sendTouch(touchNum, touch);
      }
      
      sendLocation(touchNum, location, masterlocation);
      

#if DEBUG
      auto normalizedLocation = static_cast<float>(location) / maxLength;
      auto normalizedTouch = static_cast<float>(touch) / maxFingerSize;
      Serial.print(touchNum);
      Serial.print(" ");
      Serial.print(location);
      Serial.print(" ");
      Serial.print(normalizedLocation);
      Serial.print(" ");
      Serial.print(touch);
      Serial.print(" ");
      Serial.print(normalizedTouch);
      Serial.println(" ");
#endif
    }
    }
    touchActive1 = true;
  } else if (touchActive1) {

#if DEBUG
    // Print a single line when touch goes off
    Serial.println("0 0");
#endif

    touchActive1 = false;
  }
    // Triggers
  for (size_t fingerNum = 0; fingerNum < 4; fingerNum++) {

    if (t_touchTrigger1[fingerNum] != t_state1[fingerNum]) {
      auto trigUp = (t_touchTrigger1[fingerNum] == 1) ? true : false;

      sendTrigger(fingerNum, trigUp);

#if DEBUG
      Serial.print("Touch ");
      Serial.print(fingerNum);
      Serial.print(" triggered.");
      Serial.print("state: ");
      Serial.println(t_touchTrigger1[fingerNum]);
#endif
    }

    t_state1[fingerNum] = t_touchTrigger1[fingerNum];
  }

}

if (readTime2 < 30) {
  trillSensor2.read();
      if (trillSensor2.getNumTouches() > 0) {
    for (size_t touchNum = 0; touchNum < trillSensor2.getNumTouches(); touchNum++) {
      if (touchNum < 4) { //only calculate a maximum of 4 touches per strip
      auto location = trillSensor2.touchLocation(touchNum);
      auto touch = trillSensor2.touchSize(touchNum);

      t_touchTrigger2[touchNum] = 1;
        if (touchRate2 > 10) {
          touchRate1 = 0;
      sendTouch(touchNum + 4, touch);
        }
      
      sendLocation(touchNum + 4, location, masterlocation);
    

#if DEBUG
      auto normalizedLocation = static_cast<float>(location) / maxLength;
      auto normalizedTouch = static_cast<float>(touch) / maxFingerSize;
      Serial.print(touchNum);
      Serial.print(" ");
      Serial.print(location);
      Serial.print(" ");
      Serial.print(normalizedLocation);
      Serial.print(" ");
      Serial.print(touch);
      Serial.print(" ");
      Serial.print(normalizedTouch);
      Serial.println(" ");
#endif
    }
    }
    touchActive2 = true;
  } else if (touchActive2) {

#if DEBUG
    // Print a single line when touch goes off
    Serial.println("0 0");
#endif

    touchActive2 = false;
  }
    // Triggers
  for (size_t fingerNum = 0; fingerNum < 4; fingerNum++) {

    if (t_touchTrigger2[fingerNum] != t_state2[fingerNum]) {
      auto trigUp = (t_touchTrigger2[fingerNum] == 1) ? true : false;

      sendTrigger(fingerNum + 4, trigUp);

#if DEBUG
      Serial.print("Touch ");
      Serial.print(fingerNum);
      Serial.print(" triggered.");
      Serial.print("state: ");
      Serial.println(t_touchTrigger2[fingerNum]);
#endif
    }

    t_state2[fingerNum] = t_touchTrigger2[fingerNum];
  }

}

//end of trill  
//------midi input from the trill accordion keyboard-----------//
//MIDI1.read();
//usbMIDI.read();
  if (MIDI1.read()) {
byte data1 = MIDI1.getData1();
byte data2 = MIDI1.getData2();
byte type = MIDI1.getType();
byte channel = MIDI1.getChannel();

//if ((channel < 2) || (channel > 14))
if (channel > 10) sendAccordion(type, data1,data2,channel);
else if (channel == 1) {
   if (type == 0xB0) {
      if (data1 == 120) {
        mode = data2;
        if (mode > 3) mode = 3;
      }
    }
       if (type == 0xC0) {
    byte program = data1;
    byte channel = data2;
   // save_Slot = program;
    //loadSettings(program);
    usbMIDI.sendProgramChange(program,1);
  }
}
/* else {
 
  if (type == midi::NoteOff) {
    acc_Note_status[data1 - 60] = 0;
  }
  if (type == midi::NoteOn) {
   
  //clever trick to check all elements of an array for a certain number, in this case zero.
  if (acc_Note_status[0]==0 && memcmp(acc_Note_status, acc_Note_status+1, 29*sizeof(acc_Note_status[0]) ) == 0) {
    //do the arp_Ordering if the keybed is touched after all notes had been released before...
   for (int i = 0; i<(int(sizeof(arp_Note)/sizeof(arp_Note[0]))); i++) {

  
     if ((i<4)) {
      arp_Order_acc[i] = (arp_Note[i] % 12);
    if (i<2)arp_Order_acc[i+4] = ((arp_Note[i]+1) % 12);
       
     } else {
      arp_Order_acc[i+2] = (arp_Note[i] % 12);
      if (i<6) arp_Order_acc[i+6] = ((arp_Note[i]+1) % 12);
     }
      
    // arp_Order_acc[i+8] = ((arp_Note[i]) % 12) + 12;
}
  }

    acc_Note_status[data1 - 60] = 1;
 
 
  } 
  
 if (type == midi::NoteOn) {
 /* acc_Note_ch[data1 - 60] = acc_cur_ch + 2;
  acc_cur_ch = acc_cur_ch + 1;
  if (acc_cur_ch > 3) acc_cur_ch = 0;
 // sendAccordion(type, arp_Order_acc[(data1 - 60)%12] + 36 + (12* (((data1 -60) / 12) + 1)) , data2, channel);
  sendAccordion(type, data1, data2, channel);
 } else if (type == midi::NoteOff) {
  sendAccordion(type, data1, data2, channel);
 // sendAccordion(type, arp_Order_acc[(data1 - 60)%12] + 36 + (12* (((data1 -60) / 12) + 1)) , data2, channel);
 }
 else sendAccordion(type, data1, data2, channel);
} */
/*else {
if ((type == midi::NoteOn) || (type == midi::NoteOff) ) {
  if (type == midi::NoteOn) {
   
    if ((tablet_Note[0] + tablet_Note[1] + tablet_Note[2] + tablet_Note[3] ) == 0) {
  std::sort(arp_Note, arp_Note + arp_n);
//Serial.println("eight notes:");
int j = 0;
 for (int i = 0; i<(int(sizeof(arp_Note)/sizeof(arp_Note[0]))/2); i++) {

     arp_Order[i] = (arp_Note[i]) + 60;
     
     if (i == 0) {
     // Serial.println(arp_Order[i]);
      arp_Unique[j] = arp_Order[i]%12 + 60;
     }
     else {
      if (arp_Order[i-1] != arp_Order[i]) {
        j = j+1;
      //  Serial.println(arp_Order[i]);
      bool rndm = random(0,2);
     if (j%2 == rndm) arp_Unique[j] = arp_Order[i]%12 + 48;
     else arp_Unique[j] = arp_Order[i]%12 + 60; //put every other note an octave higher   to spread the "voicings"   
     }
     }
 }
  // arp_Order[i] = arp_Note[i];
  
 //Serial.println(arp_Order[i]);
 
   
    }
    int tabletchannel = MIDI1.getChannel();
    tablet_Note[(tabletchannel-4)%4] = 1;
   // Serial.println("----------");
  }
  if (type == midi::NoteOff) {
 int tabletchannel = MIDI1.getChannel();
    tablet_Note[(tabletchannel-4)%4] = 0;
  }
   sendAccordion(MIDI1.getType(), arp_Unique[(MIDI1.getData1()-60)%4], MIDI1.getData2(), MIDI1.getChannel() - 2);
} else {
  sendAccordion(MIDI1.getType(), MIDI1.getData1(), MIDI1.getData2(), MIDI1.getChannel());
}  
} */
/* if ((type == midi::NoteOn) && (channel < 3)) {
  note_stack_acc[note_counter_acc] = MIDI1.getData1();
  note_counter_acc = note_counter_acc + 1;
 // Serial.println(note_counter_acc);
  if (note_counter_acc >= note_max_acc_cc) note_counter_acc = 0;
  if (!note_counter_acc && !bass_playing) {
   uint8_t lowestNote = 128;
   
for(int i=0;i<note_max_acc_cc;i++) {
  if (note_stack_acc[i] < lowestNote)
  lowestNote = note_stack_acc[i];
}
lastlowestNote = ((lowestNote -2)%12) + 38;


usbMIDI.sendNoteOn(lastlowestNote,100,basschannel_cc,2);

bass_length = 0;
bass_playing = 1;
  }
  
 } */
  }
/*  if ((bass_length > 500) && bass_playing) {
    usbMIDI.sendNoteOff(lastlowestNote,0,basschannel_cc,2);
    bass_playing = 0;
  } */
//---incoming USB-midi handling----//

if (usbMIDI.read()) {
      uint8_t type =       usbMIDI.getType();
      uint8_t data1 =       usbMIDI.getData1();
      uint8_t data2 =       usbMIDI.getData2();
      uint8_t channel =     usbMIDI.getChannel();
      uint8_t cable =       usbMIDI.getCable();

      if (type == usbMIDI.ControlChange) {
       switch (data1) {
     
    case 17:
    //set a universal velocity, midi volume control
    velocity = data2;
    break;
    //midi from the foot-joystick (for now sent to cc9)

    case 114:
    bow_Mode = !bow_Mode;
  if (bow_Mode)  u8x8.drawString(12,0,"BOW ");
  else u8x8.drawString(12,0,"PIZZ");
  break;
  case 115:
  saveSettings();
  u8x8.drawString(11,50,"SAVED");
  break;
  
    case 119: //switch channelmode
     if (arp_note_playing) noteOff(1 + c,last_note,0); 
     if (string_Active[0]) {
              if (!channel_Mode) old_c = 0;
        noteOff(1 + old_c, active_Note[0], 0);
       
        }

       if (string_Active[1]) {
              if (!channel_Mode) old_c = 1;
        noteOff(1 + old_c, active_Note[1], 0);  
         
        }

       if (string_Active[2]) {
              if (!channel_Mode) old_c = 2;
        noteOff(1 + old_c, active_Note[2], 0); 
            
        }

        if (string_Active[3]) {
              if (!channel_Mode) old_c = 3;
        noteOff(1 + old_c, active_Note[3], 0);  
           
        }
        
      c = 0;
      if (data2) {
       
    
 
  channel_Mode = 1;
  
  } else {
       
  channel_Mode = 0;
  
      }  

      if (!channel_Mode) u8x8.drawString(0,0,"MPE");
  else u8x8.drawString(0,0,"4SY");
      break; 
      
      case 123:
      //panic note off on all channels
      controllerAllChannels(123,0);
      break;
      case 124:
      if (data2) sustain_mode = 0;
      else sustain_mode = 1;
      break;
      case 125:
            
      
      if (data2) {
if (!dub_mode && channel_Mode) {
          if (fret_Touched[0]) noteOff(c  + 1,active_Note[0] , 0);
   if (fret_Touched[1]) noteOff(c  + 1,active_Note[1] , 0);
   if (fret_Touched[2]) noteOff(c  + 1,active_Note[2] , 0);
  if (fret_Touched[3]) noteOff(c + 1,active_Note[3] , 0);
  //stop arp-wheel notes as well
if (arp_note_playing) noteOff(1 + c,last_note,0);
  }
         dub_mode = 1;
         if (channel_Mode) {
         if (fret_Touched[0]) noteOn(c  + 1,active_Note[0] , velocity);
   if (fret_Touched[1]) noteOn(c  + 1,active_Note[1] , velocity);
   if (fret_Touched[2]) noteOn(c  + 1,active_Note[2] , velocity);
  if (fret_Touched[3]) noteOn(c + 1,active_Note[3] , velocity);
  //start arp-wheel notes as well
  if (arp_note_playing) noteOn(1 + c,last_note,velocity);
      }
       }
      else { 
         if (dub_mode && channel_Mode) { 
        if (fret_Touched[0]) noteOff(c  + 1,active_Note[0] , 0);
   if (fret_Touched[1]) noteOff(c  + 1,active_Note[1] , 0);
   if (fret_Touched[2]) noteOff(c  + 1,active_Note[2] , 0);
  if (fret_Touched[3]) noteOff(c + 1,active_Note[3] , 0);
  //stop arp-wheel notes as well
  if (arp_note_playing) noteOff(1 + c,last_note,0);     
      }
        dub_mode = 0;
        if (channel_Mode) {
        if (fret_Touched[0]) noteOn(c  + 1,active_Note[0] , velocity);
   if (fret_Touched[1]) noteOn(c  + 1,active_Note[1] , velocity);
   if (fret_Touched[2]) noteOn(c  + 1,active_Note[2] , velocity);
  if (fret_Touched[3]) noteOn(c + 1,active_Note[3] , velocity);
  //start arp-wheel notes as well
  if (arp_note_playing) noteOn(1 + c,last_note,velocity);
      }
      }
      if (!dub_mode) u8x8.drawString(7,50,"HW");
      else u8x8.drawString(7,50,"SW");
      //change dubmode settings
      /*
      if (data2 < 9) {
        if (string_Active[0]) {
              if (!channel_Mode) old_c = 0;
        noteOff(1 + old_c, active_Note[0], 0);
            
        }

       if (string_Active[1]) {
              if (!channel_Mode) old_c = 1;
        noteOff(1 + old_c, active_Note[1], 0);  
         
        }

       if (string_Active[2]) {
              if (!channel_Mode) old_c = 2;
        noteOff(1 + old_c, active_Note[2], 0);  
          
        }

        if (string_Active[3]) {
              if (!channel_Mode) old_c = 3;
        noteOff(1 + old_c, active_Note[3], 0);  
          
        }
      }      */
   //   c = 0;
   /*
      old_dubmode = dub_mode;  
      if (data2 < 9) dub_mode = data2;
      if (dub_mode) c = dub_mode - 1;
      old_c = c;
      
      if (string_Active[0]) {
              if (!channel_Mode) old_c = 0;
        noteOn(1 + c, active_Note[0], global_velocity);
            
        }

       if (string_Active[1]) {
              if (!channel_Mode) old_c = 1;
        noteOn(1 + c, active_Note[1], global_velocity);  
         
        }

       if (string_Active[2]) {
              if (!channel_Mode) old_c = 2;
        noteOn(1 + c, active_Note[2], global_velocity);  
          
        }

        if (string_Active[3]) {
              if (!channel_Mode) old_c = 3;
        noteOn(1 + c, active_Note[3], global_velocity);  
          
        }  */
    /*  if (value == 9) {
        accordion_sustain = !accordion_sustain;
        midilist[macmini]->sendControlChange(64,accordion_sustain*127, 12);
      } */
      break;
  case 100:
  if (data2) play_channel5 = 1; 
  else play_channel5 = 0;
  //Serial.println(data2);
    break;
  
  default:
    // statements
    break;
}

      }
}


//-------------------start of the bass-midi controller code-------------------------------//
//reset fsr_Vals to zero
memset(fsr_Vals,0,sizeof(fsr_Vals));

//------------------------- READ ALL SENSORS (Softpots and FSRs)---------------//
 //read values of all sensors 
 
 int fsr_Read[4];
// int fsr_Velo[4];

 int fsr_Read_Midi[4];
 
  byte fret_touch = fret_Touched[0] + fret_Touched[1] + fret_Touched[2] + fret_Touched[3];
  
int fsr_Add = analogRead(PIN_FSR_5)>>2;
int fsr_Add_Midi;
//unsigned int fsr_Arp = analogRead(PIN_ARP_FSR)>>1;
//unsigned int fsr_Arp_Midi;
//unsigned int softpot_Arp = analogRead(PIN_ARP_SOFTPOT);
/*if (debugsession > 1000) {
      debugsession = 0;
      Serial.println(softpot_Arp);
} */


if (!fsr_Foot_Touched) {
if (channel_Mode) {
   
   //  if (fret_touch) {
    if ((fsr_Add < (fsr_Add_Init - (FSR_ON + 20))) && (!fsr_Add_Touched) && debounce_attack[4] > DEBOUNCE_ATTACK) {
      debounce_attack[4] = 0;
      if (!fsr_Add_Slave_Mode) c = 3;
      attack_counter[c] = 0;
   //  fsr_Vals[c] = map(fsr_Add, fsr_Add_Init - 30, 60, MINVELOCITY, 127);
   fsr_Vals[c] = 80;
      fsr_Add_Touched = 1;
      //next line maybe no string pitchbend on fsr5?
      pitchBend(0 + add_bend_stick, c);
      fsr_Touched[c] = 1;
     //  wheel_sustain = 1;
     // wheel_disable = 1;
    }
    if (fsr_Add < (fsr_Add_Init - FSR_ON) && fsr_Add_Touched) {
     
int fsr_temp = fsr_Add - FSR_ON;
fsr_temp = constrain(fsr_temp,0,1024-FSR_OFF);
fsr_temp = map(fsr_temp,0,1024-FSR_OFF,0,1006);
   fsr_Add_Midi = map_fsr[fsr_temp];
     if ((fsr_Add_Midi - fsr_Add_Old) && attack_counter[c]) {
     
      if (at_counter_add >= AT_RATE) {
 if (fret_touch)  aftertouchChange(1 + c + CHANNEL_OFFSET, fsr_Add_Midi);
   
      at_counter_add = 0;
   
      }
     }

         if ((fsr_Add_Midi>>7) == 127) {
     
      if (at_counter_add >= AT_RATE) {
 if (fret_touch)  aftertouchChange(1 + c + CHANNEL_OFFSET, fsr_Add_Midi);
   
      at_counter_add = 0;
   
      }
     }
      
       if (attack_counter[c] < ATTACK) attack_counter[c] = attack_counter[c] + 1;
      
       fsr_Add_Old = fsr_Add_Midi; 
    debounce_release[4] = 0;
    }
    if ((fsr_Add > (fsr_Add_Init - FSR_OFF) && fsr_Add_Touched) && (debounce_release[4] > DEBOUNCE_RELEASE)) {
  if (fret_touch)   aftertouchChange(1 + c + CHANNEL_OFFSET, 0);
      fsr_Add_Touched = 0;   
      fsr_Touched[c] = 0;
    } 
   
//} else fsr_Add_Touched = 0;
} else {
    if (fsr_Add < (fsr_Add_Init - (FSR_ON + 20)) && !fsr_Add_Touched) {
      memset(attack_counter,0,sizeof(attack_counter));
   //   fsr_Vals[0] = map(fsr_Add, fsr_Add_Init - 30, 60, MINVELOCITY, 127);
   fsr_Vals[0] = 80;
      fsr_Vals[1] = fsr_Vals[0];
      fsr_Vals[2] = fsr_Vals[0];
      fsr_Vals[3] = fsr_Vals[0];
      fsr_Add_Touched = 1;
      //next lines maybe no string pitchbend on fsr5?
      pitchBend(0 + add_bend_stick, 0);
      pitchBend(0 + add_bend_stick, 1);
      pitchBend(0 + add_bend_stick, 2);
      pitchBend(0 + add_bend_stick, 3);
      memset(fsr_Touched,1,sizeof(fsr_Touched));
   //    wheel_sustain = 1;
    //  wheel_disable = 1;
    }
    if (fsr_Add < (fsr_Add_Init - FSR_ON) && fsr_Add_Touched) {
     
int fsr_temp = fsr_Add - FSR_ON;
fsr_temp = constrain(fsr_temp,0,1024-FSR_OFF);
fsr_temp = map(fsr_temp,0,1024-FSR_OFF,0,1006);
   fsr_Add_Midi = map_fsr[fsr_temp];
     if ((fsr_Add_Midi - fsr_Add_Old) && attack_counter[0]) {
      
      if (at_counter_add >= AT_RATE) {
  if (fret_Touched[0]) aftertouchChange(1 , fsr_Add_Midi);
   if (fret_Touched[1]) aftertouchChange(2 , fsr_Add_Midi);
   if (fret_Touched[2]) aftertouchChange(3 , fsr_Add_Midi);
  if (fret_Touched[3]) aftertouchChange(4 , fsr_Add_Midi);
    at_counter_add = 0;
      }
     }

         if ((fsr_Add_Midi>>7) == 127) {
      
      if (at_counter_add >= AT_RATE) {
  if (fret_Touched[0]) aftertouchChange(1 , fsr_Add_Midi);
   if (fret_Touched[1]) aftertouchChange(2 , fsr_Add_Midi);
   if (fret_Touched[2]) aftertouchChange(3 , fsr_Add_Midi);
  if (fret_Touched[3]) aftertouchChange(4 , fsr_Add_Midi);
    at_counter_add = 0;
      }
     }
      
       if (attack_counter[0] < ATTACK) {
        attack_counter[0] = attack_counter[0] + 1;
         attack_counter[1] = attack_counter[0];
          attack_counter[2] = attack_counter[0];
           attack_counter[3] = attack_counter[0];
        
       }
      
       fsr_Add_Old = fsr_Add_Midi; 
debounce_release[4] = 0;
    }
    if ((fsr_Add > (fsr_Add_Init - FSR_OFF) && fsr_Add_Touched) && (debounce_release[4] > DEBOUNCE_RELEASE)) {
  if (fret_Touched[0])  aftertouchChange(1 , 0);
 if (fret_Touched[1])   aftertouchChange(2 , 0);
  if (fret_Touched[2]) aftertouchChange(3 , 0);
  if (fret_Touched[3])  aftertouchChange(4 , 0);
      fsr_Add_Touched = 0;   
      memset(fsr_Touched,0,sizeof(fsr_Touched));
    }    
}
}
//bool fsr_Foot = digitalRead(PIN_FSR_FOOT);

bool fsr_Foot;
byte no_fsr_Touched = fsr_Touched[0] + fsr_Touched[1] + fsr_Touched[2] + fsr_Touched[3];

//monophonic poly expression handling, haha, for connected monosynths...
int poly_count = 0;

//int velo_acc = 0;

    //-STRING ONE-//
    //read fsr vals
 if(!fsr_Add_Touched && !fsr_Foot_Touched) {
if (!channel_Mode) fret_touch = fret_Touched[0];
    
    fsr_Read[0] = analogRead(fsr_Pins[0])>>2;
    // if (fret_touch) {
    if ((fsr_Read[0] < (fsr_Init[0] - (FSR_ON + 20)) && !fsr_Touched[0]) && (debounce_attack[0] > DEBOUNCE_ATTACK )) {
      
      attack_counter[0] = 0;
      debounce_attack[0] = 0;
    //  fsr_Vals[0] = map((fsr_Read[0]), fsr_Init[0] - 30, 60, MINVELOCITY, 127);
    if (channel_Mode && !no_fsr_Touched) {
      fsr_Vals[0] = 80;
      fsr_Touched[0] = 1;
     
      c= 0;
    } 
    if (!channel_Mode) {
    fsr_Vals[0] = 80;
      fsr_Touched[0] = 1;
     
      c= 0;
    }
    }
    if (fsr_Read[0] < (fsr_Init[0] - FSR_ON) && fsr_Touched[0]) {
     
int fsr_temp = fsr_Read[0] - FSR_ON;
fsr_temp = constrain(fsr_temp,0,1024-FSR_OFF);
fsr_temp = map(fsr_temp,0,1024-FSR_OFF,0,1006);
   fsr_Read_Midi[0] = map_fsr[fsr_temp];
   
     if (fsr_Read_Midi[0] - fsr_Read_Old[0]) {
      if (at_counter[0] >= AT_RATE) {
      if (fret_touch) {  
      if (channel_Mode)  aftertouchChange(1 + CHANNEL_OFFSET, fsr_Read_Midi[0]);
      else aftertouchChange(1 ,fsr_Read_Midi[0]);
      }
      at_counter[0] = 0;
        
      }
     }

       if ((fsr_Read_Midi[0]>>7) == 127) {
      if (at_counter[0] >= AT_RATE) {
      if (fret_touch) {  
      if (channel_Mode)  aftertouchChange(1 + CHANNEL_OFFSET, fsr_Read_Midi[0]);
      else aftertouchChange(1 ,fsr_Read_Midi[0]);
      }
      at_counter[0] = 0;
        
      }
     }
      
       if (attack_counter[0] < ATTACK) attack_counter[0] = attack_counter[0] + 1;
      
       fsr_Read_Old[0] = fsr_Read_Midi[0]; 
    debounce_release[0] = 0;
    }
    if ((fsr_Read[0] > (fsr_Init[0] - FSR_OFF) && fsr_Touched[0]) && (debounce_release[0] > DEBOUNCE_RELEASE)) {
      if (fret_touch) {
      if (channel_Mode)  aftertouchChange(1 + CHANNEL_OFFSET, 0);
      else aftertouchChange(1 ,0);
      }
      fsr_Touched[0] = 0;   
      
    } 
/*} else {
  fsr_Touched[0] = 0;
  if (fsr_Read[0] < (fsr_Init[0] - FSR_ON)) c = 0;
} */
 }
    //read the value of all the softPots, average 12 analog readings for fret position to avoid wrong/too fast midi notes in between note changes. (note 62 between 60 and 63 for example)
    int accum_readings[ACCUM_READINGS];
   
    int reading_sum = 0;
    for (int i=0;i<ACCUM_READINGS;i++) {
      accum_readings[i] = analogRead(soft_Pot_Pins[0])>>1;
    
      reading_sum = reading_sum + accum_readings[i];
      if (i==(ACCUM_READINGS-1)) {
        if (abs(accum_readings[0]-accum_readings[ACCUM_READINGS-1])<STABLEFRET) {
          soft_Pot_Vals[0] = reading_sum/ACCUM_READINGS;
        } else if (channel_Mode) {
        //  i= 0; //do nothing in channelmode, wait for the next loop to decide what to do.
        } else { //in MPE mode, simply use the readings as pitchbend or whatever...
         soft_Pot_Vals[0] = reading_sum/ACCUM_READINGS;
        }
      }
    }
 
    reading_sum = 0;
 //   soft_Pot_Vals[0] = analogRead(soft_Pot_Pins[0])>>1;
    
   
   // read the string_fsr and process it...send on string channel poly aftertouch
   string_Fsr_Vals[0] = analogRead(string_Fsr_Pins[0])>>2;
   
    
   
   if ((string_Fsr_Vals[0] < (string_Fsr_Init[0] - STRING_FSR_TH))) {
    string_fsr_active[0] = 1;
    string_Fsr_Vals[0] = map(string_Fsr_Vals[0],100,1024 - STRING_FSR_TH ,0,980);
    string_Fsr_Vals[0] = constrain(string_Fsr_Vals[0],0,980);
 //   unsigned int map_string_Fsr = map_fsr_string[string_Fsr_Vals[0]];
    string_Fsr_Midi[0] = map_fsr_string[string_Fsr_Vals[0]];
    unsigned int map_cc1 = map_fsr[string_Fsr_Vals[0]];
  //  velo_acc = map_cc1;
 //   if (map_cc1 - string_Fsr_Old[0]) {
      //save poly pressure value for sending a mono version (median of the four strings, if multiple are pressed)
  if (string_Active[0])  {
      if (fret_Touched[0])
      {  poly_count = poly_count + 1;
      poly_acc = map_cc1; } 
      }
      
      if (fsr_counter[0] >= AT_RATE) {
        if (string_Active[0]) {
    if (channel_Mode) {
   //   usbMIDI.sendPolyPressure(active_Note[0],map_string_Fsr, c + CHANNEL_OFFSET + 2);
/** byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[0],string_Fsr_Midi[0], c + CHANNEL_OFFSET + 2);

    }
    else { 
      usbMIDI.sendControlChange(FSR_STRING_CC,string_Fsr_Midi[0], 2);
      }
      
    }

           fsr_counter[0] = 0;
      }
      string_Fsr_Old[0] = map_cc1;
  //  }
   } else  {
    if (string_fsr_active[0]) {
      if (string_Active[0]) {
     if (channel_Mode) {
   //   usbMIDI.sendPolyPressure(active_Note[0],map_string_Fsr, c + CHANNEL_OFFSET + 2);
/* byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[0],0, c + CHANNEL_OFFSET + 2);

    }
    else {
  usbMIDI.sendControlChange(FSR_STRING_CC,0, 2);

    }
   }
    
    string_fsr_active[0] = 0;
   }
}

//--STRING TWO--//
 if(!fsr_Add_Touched && !fsr_Foot_Touched) {
  if (!channel_Mode) fret_touch = fret_Touched[1];
  
   fsr_Read[1] = analogRead(fsr_Pins[1])>>2;
   //  if (fret_touch) {
    if ((fsr_Read[1] < (fsr_Init[1] - (FSR_ON + 20)) && !fsr_Touched[1]) && (debounce_attack[1] > DEBOUNCE_ATTACK)) {
      attack_counter[1] = 0;
      debounce_attack[1] = 0;
    //  fsr_Vals[1] = map((fsr_Read[1]), fsr_Init[1] - 30, 60, MINVELOCITY, 127);
    if (channel_Mode && !no_fsr_Touched) {
   fsr_Vals[1] = 80;
   fsr_Touched[1] = 1;
   c= 1;
    } 
    if (!channel_Mode) { fsr_Vals[1] = 80;
      fsr_Touched[1] = 1;
     
      c= 1;
    }
    }
    if (fsr_Read[1] < (fsr_Init[1] - FSR_ON) && fsr_Touched[1]) {
    int fsr_temp = fsr_Read[1] - FSR_ON;
    fsr_temp = constrain(fsr_temp,0,1024-FSR_OFF);
fsr_temp = map(fsr_temp,0,1024-FSR_OFF,0,1006);
   fsr_Read_Midi[1] = map_fsr[fsr_temp];
       if (fsr_Read_Midi[1] - fsr_Read_Old[1]) {
        
      if (at_counter[1] >= AT_RATE) {
      if (fret_touch) {
      if (channel_Mode)  aftertouchChange(2 + CHANNEL_OFFSET, fsr_Read_Midi[1]);
      else aftertouchChange(2 ,fsr_Read_Midi[1]);
      }
      at_counter[1] = 0;
      
      }
       }

         if ((fsr_Read_Midi[1]>>7) == 127) {
        
      if (at_counter[1] >= AT_RATE) {
      if (fret_touch) {
      if (channel_Mode)  aftertouchChange(2 + CHANNEL_OFFSET, fsr_Read_Midi[1]);
      else aftertouchChange(2 ,fsr_Read_Midi[1]);
      }
      at_counter[1] = 0;
      
      }
       }


      
       if (attack_counter[1] < ATTACK) attack_counter[1] = attack_counter[1] + 1;
        
       fsr_Read_Old[1] = fsr_Read_Midi[1]; 
       debounce_release[1] = 0;
    }
    if ((fsr_Read[1] > (fsr_Init[1] - FSR_OFF) && fsr_Touched[1]) && (debounce_release[1] > DEBOUNCE_RELEASE) ) {
      if (fret_touch) {
        if (channel_Mode)  aftertouchChange(2 + CHANNEL_OFFSET, 0);
      else aftertouchChange(2 ,0);
      }
      fsr_Touched[1] = 0;
     
    }    
/*} else {
  fsr_Touched[1] = 0;
  if (fsr_Read[1] < (fsr_Init[1] - FSR_ON)) c = 1;
} */
 }

        for (int i=0;i<ACCUM_READINGS;i++) {
      accum_readings[i] = analogRead(soft_Pot_Pins[1])>>1;
    //  if (accum_readings[i] > max_reading) max_reading = accum_readings[i];
     // if (accum_readings[i] < min_reading) min_reading = accum_readings[i];
      reading_sum = reading_sum + accum_readings[i];
      if (i==(ACCUM_READINGS-1)) {
        if (abs(accum_readings[0]-accum_readings[ACCUM_READINGS-1])<STABLEFRET) {
          soft_Pot_Vals[1] = reading_sum/ACCUM_READINGS;
        } else if (channel_Mode) {
        //  i= 0;
        } else {
         soft_Pot_Vals[1] = reading_sum/ACCUM_READINGS;
        }
      }
    }
    reading_sum = 0;
    //read the value of all the softPots
   // soft_Pot_Vals[1] = analogRead(soft_Pot_Pins[1])>>1;
    
   

// read the string_fsr and process it...send on string channel poly aftertouch
   string_Fsr_Vals[1] = analogRead(string_Fsr_Pins[1])>>2;
  
   if ((string_Fsr_Vals[1] < (string_Fsr_Init[1] - STRING_FSR_TH))) {
    string_fsr_active[1] = 1;
    string_Fsr_Vals[1] = map(string_Fsr_Vals[1],100,1024 - STRING_FSR_TH,0,980);
    string_Fsr_Vals[1] = constrain(string_Fsr_Vals[1],0,980);
   // unsigned int map_string_Fsr = map_fsr_string[string_Fsr_Vals[1]];
    string_Fsr_Midi[1] = map_fsr_string[string_Fsr_Vals[1]];
    unsigned int map_cc1 = map_fsr[string_Fsr_Vals[1]];
  //  velo_acc = map_cc1;
  //  if (map_cc1 - string_Fsr_Old[1]) {
if (string_Active[1])  {
      if (fret_Touched[1])
      {    poly_count = poly_count + 1;
      poly_acc = map_cc1; } 
      }
      
      if (fsr_counter[1] >= AT_RATE) {
        if (string_Active[1]) {
    if (channel_Mode) {
      //  usbMIDI.sendPolyPressure(active_Note[1],map_string_Fsr, c + CHANNEL_OFFSET + 2);
 /*  byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[1],string_Fsr_Midi[1], c + CHANNEL_OFFSET + 2);

    }
    else {
     usbMIDI.sendControlChange(FSR_STRING_CC,string_Fsr_Midi[1], 3);
  
     }
    }
   
        fsr_counter[1] = 0;
      }
      string_Fsr_Old[1] = map_cc1;
  //  }
   } else {  
if (string_fsr_active[1]) {
  if (string_Active[1]) {
    if (channel_Mode) {
   //   usbMIDI.sendPolyPressure(active_Note[0],map_string_Fsr, c + CHANNEL_OFFSET + 2);
  /*    byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[1],0, c + CHANNEL_OFFSET + 2);

    }
    else {
   //   usbMIDI.sendPolyPressure(active_Note[0],map_string_Fsr, 2);
    usbMIDI.sendControlChange(FSR_STRING_CC,0, 3);

    }
   }
 string_fsr_active[1] = 0;
   }
   }
   
//-STRING THREE--//
 if(!fsr_Add_Touched && !fsr_Foot_Touched) {
 if (!channel_Mode) fret_touch = fret_Touched[2];
 
 fsr_Read[2] = analogRead(fsr_Pins[2])>>2;
    // if (fret_touch) {
    if ((fsr_Read[2] < (fsr_Init[2] - (FSR_ON + 20)) && !fsr_Touched[2]) && (debounce_attack[2] > DEBOUNCE_ATTACK) ) {
      attack_counter[2] = 0;
      debounce_attack[2] = 0;  
     // fsr_Vals[2] = map((fsr_Read[2]), fsr_Init[2] - 30, 60, MINVELOCITY, 127);
     if (channel_Mode && !no_fsr_Touched) {
    fsr_Vals[2] = 80;
    fsr_Touched[2] = 1;
    c = 2;
    } 
    if (!channel_Mode) { fsr_Vals[2] = 80;
    
      fsr_Touched[2] = 1;
     
      c= 2;
    }
    }
    if (fsr_Read[2] < (fsr_Init[2] - FSR_ON) && fsr_Touched[2]) {
     int fsr_temp = fsr_Read[2] - FSR_ON; 
     fsr_temp = constrain(fsr_temp,0,1024-FSR_OFF);
fsr_temp = map(fsr_temp,0,1024-FSR_OFF,0,1006);
   fsr_Read_Midi[2] = map_fsr[fsr_temp];
        if (fsr_Read_Midi[2] - fsr_Read_Old[2]) {
          
      if (at_counter[2] >= AT_RATE) {
     if (fret_touch) {
      if (channel_Mode)  aftertouchChange(3 + CHANNEL_OFFSET, fsr_Read_Midi[2]);
      else aftertouchChange(3 ,fsr_Read_Midi[2]);
     }
      at_counter[2] = 0;
      
      }
        }

               if ((fsr_Read_Midi[2]>>7) == 127) {
          
      if (at_counter[2] >= AT_RATE) {
     if (fret_touch) {
      if (channel_Mode)  aftertouchChange(3 + CHANNEL_OFFSET, fsr_Read_Midi[2]);
      else aftertouchChange(3 ,fsr_Read_Midi[2]);
     }
      at_counter[2] = 0;
      
      }
        }
      
       if (attack_counter[2] < ATTACK) attack_counter[2] = attack_counter[2] + 1;
        
       fsr_Read_Old[2] = fsr_Read_Midi[2];
       debounce_release[2] = 0; 
    }
    if ((fsr_Read[2] > (fsr_Init[2] - FSR_OFF) && fsr_Touched[2]) && (debounce_release[2] > DEBOUNCE_RELEASE) ) {
   if (fret_touch) {
        if (channel_Mode)  aftertouchChange(3 + CHANNEL_OFFSET, 0);
      else aftertouchChange(3 ,0);
   }
      fsr_Touched[2] = 0;
     
    }  
/*} else {
  fsr_Touched[2] = 0;
  if (fsr_Read[2] < (fsr_Init[2] - FSR_ON)) c = 2;
} */
 }

        for (int i=0;i<ACCUM_READINGS;i++) {
      accum_readings[i] = analogRead(soft_Pot_Pins[2])>>1;
    //  if (accum_readings[i] > max_reading) max_reading = accum_readings[i];
     // if (accum_readings[i] < min_reading) min_reading = accum_readings[i];
      reading_sum = reading_sum + accum_readings[i];
      if (i==(ACCUM_READINGS-1)) {
        if (abs(accum_readings[0]-accum_readings[ACCUM_READINGS-1])<STABLEFRET) {
          soft_Pot_Vals[2] = reading_sum/ACCUM_READINGS;
        } else if (channel_Mode) {
        //  i= 0;
        } else {
         soft_Pot_Vals[2] = reading_sum/ACCUM_READINGS;
        }
      }
    }
    reading_sum = 0;
    //read the value of all the softPots
  //  soft_Pot_Vals[2] = analogRead(soft_Pot_Pins[2])>>1;
    
     
// read the string_fsr and process it...send on string channel poly aftertouch
   string_Fsr_Vals[2] = analogRead(string_Fsr_Pins[2])>>2;
  
   if ((string_Fsr_Vals[2] < (string_Fsr_Init[2] - STRING_FSR_TH))) {
    string_fsr_active[2] = 1;
    string_Fsr_Vals[2] = map(string_Fsr_Vals[2],100,1024 - STRING_FSR_TH,0,980);
    string_Fsr_Vals[2] = constrain(string_Fsr_Vals[2],0,980);
   // unsigned int map_string_Fsr = map_fsr_string[string_Fsr_Vals[2]];
    string_Fsr_Midi[2] = map_fsr_string[string_Fsr_Vals[2]];
    unsigned int map_cc1 = map_fsr[string_Fsr_Vals[2]];
  //  velo_acc = map_cc1;
  //  if (map_cc1 - string_Fsr_Old[2]) {
 if (string_Active[2])   {  
      if (fret_Touched[2]){
        poly_count = poly_count + 1;
        poly_acc = map_cc1; }
      }
      
      if (fsr_counter[2] >= AT_RATE) {
        if (string_Active[2]) {
    if (channel_Mode) {
      //  usbMIDI.sendPolyPressure(active_Note[2],map_string_Fsr, c + CHANNEL_OFFSET + 2);
  /**  byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[2],string_Fsr_Midi[2], c + CHANNEL_OFFSET + 2);

    }
    else {
      //  usbMIDI.sendPolyPressure(active_Note[2],map_string_Fsr,4);
   usbMIDI.sendControlChange(FSR_STRING_CC,string_Fsr_Midi[2], 4);

   }
    }   
        fsr_counter[2] = 0;
      }
      string_Fsr_Old[2] = map_cc1;
  //  }
   } else {
   
 if (string_fsr_active[2]) {
 if (string_Active[2]) { 
    if (channel_Mode) {
  /* byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[2],0, c + CHANNEL_OFFSET + 2);

    }
    else {
   //   usbMIDI.sendPolyPressure(active_Note[0],map_string_Fsr, 2);
    usbMIDI.sendControlChange(FSR_STRING_CC,0, 4);
 

    }
   }
    string_fsr_active[2] = 0;
   }
   }

//-- STRING FOUR--//

if(!fsr_Add_Touched && !fsr_Foot_Touched) {
  if (!channel_Mode) fret_touch = fret_Touched[3];
  
 fsr_Read[3] = analogRead(fsr_Pins[3])>>2;
  //  if (fret_touch) {
    if ((fsr_Read[3] < (fsr_Init[3] - (FSR_ON + 20)) && !fsr_Touched[3]) && (debounce_attack[3] > DEBOUNCE_ATTACK)) {
      attack_counter[3] = 0;
      debounce_attack[3] = 0;
   //   fsr_Vals[3] = map((fsr_Read[3]), fsr_Init[3] - 30, 60, MINVELOCITY, 127);
    if (channel_Mode && !no_fsr_Touched) {
   fsr_Vals[3] = 80;
   fsr_Touched[3] = 1;
   c=3;
   } 
   if (!channel_Mode) { fsr_Vals[3] = 80;
      fsr_Touched[3] = 1;
     
      c=3;
   }
    }
    if (fsr_Read[3] < (fsr_Init[3] - FSR_ON) && fsr_Touched[3]) {
    int fsr_temp = fsr_Read[3] - FSR_ON;  
    fsr_temp = constrain(fsr_temp,0,1024-FSR_OFF);
fsr_temp = map(fsr_temp,0,1024-FSR_OFF,0,1006);
   fsr_Read_Midi[3] = map_fsr[fsr_temp];
       if (fsr_Read_Midi[3] - fsr_Read_Old[3]) {
         
      if (at_counter[3] >= AT_RATE) {
      if (fret_touch) { 
      if (channel_Mode)  aftertouchChange(4 + CHANNEL_OFFSET, fsr_Read_Midi[3]);
      else aftertouchChange(4 ,fsr_Read_Midi[3]);
      }
      at_counter[3] = 0;
        
      }
       }

            if ((fsr_Read_Midi[3]>>7) == 127) {
         
      if (at_counter[3] >= AT_RATE) {
      if (fret_touch) { 
      if (channel_Mode)  aftertouchChange(4 + CHANNEL_OFFSET, fsr_Read_Midi[3]);
      else aftertouchChange(4 ,fsr_Read_Midi[3]);
      }
      at_counter[3] = 0;
        
      }
       }
       
       if (attack_counter[3] < ATTACK) attack_counter[3] = attack_counter[3] + 1;
      
      fsr_Read_Old[3] = fsr_Read_Midi[3];
      debounce_release[3] = 0;
    }
    if ((fsr_Read[3] > (fsr_Init[3] - FSR_OFF) && fsr_Touched[3]) &&(debounce_release[3] > DEBOUNCE_RELEASE) ) {
   if (fret_touch) {
        if (channel_Mode)  aftertouchChange(4 + CHANNEL_OFFSET, 0);
      else aftertouchChange(4 ,0);
   }
      fsr_Touched[3] = 0;
     
    } 
   /* }  else {
  fsr_Touched[3] = 0;
  if (fsr_Read[3] < (fsr_Init[3] - FSR_ON)) c = 3;
} */
}

       for (int i=0;i<ACCUM_READINGS;i++) {
      accum_readings[i] = analogRead(soft_Pot_Pins[3])>>1;
    //  if (accum_readings[i] > max_reading) max_reading = accum_readings[i];
     // if (accum_readings[i] < min_reading) min_reading = accum_readings[i];
      reading_sum = reading_sum + accum_readings[i];
      if (i==(ACCUM_READINGS-1)) {
        if (abs(accum_readings[0]-accum_readings[ACCUM_READINGS-1])<STABLEFRET) {
          soft_Pot_Vals[3] = reading_sum/ACCUM_READINGS;
        } else if (channel_Mode) {
        //  i= 0;
        } else {
         soft_Pot_Vals[3] = reading_sum/ACCUM_READINGS;
        }
      }
    }
    reading_sum = 0;
    //read the value of all the softPots
 //   soft_Pot_Vals[3] = analogRead(soft_Pot_Pins[3])>>1;
    
     

// read the string_fsr and process it...send on string channel poly aftertouch
   string_Fsr_Vals[3] = analogRead(string_Fsr_Pins[3])>>2;
  
   if ((string_Fsr_Vals[3] < (string_Fsr_Init[3] - STRING_FSR_TH))) {
    string_fsr_active[3] = 1;
    string_Fsr_Vals[3] = map(string_Fsr_Vals[3],100,1024 - STRING_FSR_TH,0,980);
    string_Fsr_Vals[3] = constrain(string_Fsr_Vals[3],0,980);
  //  unsigned int map_string_Fsr = map_fsr_string[string_Fsr_Vals[3]];
  string_Fsr_Midi[3] = map_fsr_string[string_Fsr_Vals[3]];
    unsigned int map_cc1 = map_fsr[string_Fsr_Vals[3]];
  //  velo_acc = map_cc1;
  //  if (map_cc1 - string_Fsr_Old[3]) {
   if (string_Active[3]) {  
      if (fret_Touched[3]) {
        poly_count = poly_count + 1;
        poly_acc = map_cc1; }
      }
      
      if (fsr_counter[3] >= AT_RATE) {
        if (string_Active[3]) {
    if (channel_Mode) {
      //  usbMIDI.sendPolyPressure(active_Note[3],map_string_Fsr, c + CHANNEL_OFFSET + 2);
   /*   byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[3],string_Fsr_Midi[3], c + CHANNEL_OFFSET + 2);

    }
    else {
     usbMIDI.sendControlChange(FSR_STRING_CC,string_Fsr_Midi[3], 5);
      }
    }
   
        fsr_counter[3] = 0;
      }
      string_Fsr_Old[3] = map_cc1;
   // }
   } else {    
if (string_fsr_active[3]) {
  if (string_Active[3]) {
    if (channel_Mode) {
   //   usbMIDI.sendPolyPressure(active_Note[0],map_string_Fsr, c + CHANNEL_OFFSET + 2);
    /*  byte c_temp = c;  
if (dub_mode) {  
  c_temp = c_temp + 4;  
} */
//if (c_temp == 1) usbMIDI.sendPolyPressure(active_Note[3],0, c + CHANNEL_OFFSET + 2);

    }
    else {
   usbMIDI.sendControlChange(FSR_STRING_CC,0, 5);

    }
   }
   string_fsr_active[3] = 0;
   }
   }
   //maybe velocity??
   // global_velocity = velo_acc >> 7;
 // handle string pressure for mono synths use cc instead of poly-pressure, take the highest pressure of the four strings  

if (poly_count && channel_Mode) {
  
  
  
  if (fsr_counter[4] >= AT_RATE) {
    
    if (poly_acc - string_Fsr_Mono_Old) {
    
      if (!dub_mode) {
 
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,((poly_acc)>>7), c + CHANNEL_OFFSET + 2);
 // if (play_channel5) usbMIDI.sendControlChange(2,((poly_acc)>>7), 9);

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,((poly_acc)>>7), c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) usbMIDI.sendControlChange(FSR_MONO_CC,((poly_acc)>>7), 14);
}
  } else if ((poly_acc>>7) == 127) {
    if (!dub_mode) {
 
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,((poly_acc)>>7), c + CHANNEL_OFFSET + 2);
 // if (play_channel5) usbMIDI.sendControlChange(2,((poly_acc)>>7), 9);

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,((poly_acc)>>7), c + CHANNEL_OFFSET + 2 + 4);
  //  if (play_channel5) usbMIDI.sendControlChange(FSR_MONO_CC,((poly_acc)>>7), 14);
}
  }
  fsr_counter[4] = 0;
 string_Fsr_Mono_Old = poly_acc;
  
  }
 // poly_acc = 0;
  poly_count = 0;
}
//}
  
 //------------------DETERMINE FRETS----------------------//
 
    //---------Get Fret Numbers------//

    //--STRING ONE--//
if (string_fsr_active[0]) {
for (byte j=1; j<27; j++) {
    if (soft_Pot_Vals[0] > 1300) {
      fretless[0] = 0;
      fret_Touched[0] = 0;
      if (!note_released[0])  {
  note_off_timer[0] = 0;
  note_released[0] = 1;
  }
      break;
    } else if (soft_Pot_Vals[0] < 4) {
      fretless[0] = 24.99f;
      fret_Touched[0] = 25;
      note_released[0] = 0;
      break;
    }
  
  if (soft_Pot_Vals[0] > fret_Defs[0][j]) {
if (j>1)   fretless[0] = float(( float(fret_Defs[0][j-1] - soft_Pot_Vals[0])/ float(fret_Defs[0][j-1] - fret_Defs[0][j] )) + float(j-2));
 if (fretless[0] > 0.5f) {
  int rest = int(fretless[0] * 100) % 100;
 if (string_Active[0]) {
 if (rest < FRET_LOW_BOUND) fret_Touched[0] = int(fretless[0]);
 if (rest > FRET_HIGH_BOUND) fret_Touched[0] = int(fretless[0]) + 1;
 } else fret_Touched[0] = round(fretless[0]);
 
 }
   note_released[0] = 0;
   break;
  }
  }
} else {
  fretless[0] = 0;
      fret_Touched[0] = 0;
  if (!note_released[0])  {
  note_off_timer[0] = 0;
  note_released[0] = 1;
  }
}

//--------------STRING TWO---------------------
if (string_fsr_active[1]) {
for (byte j=1; j<27; j++) {
    if (soft_Pot_Vals[1] > 1300) {
      fretless[1] = 0;
      fret_Touched[1] = 0;
       if (!note_released[1])  {
  note_off_timer[1] = 0;
  note_released[1] = 1;
  }
      break;
    } else if (soft_Pot_Vals[1] < 4) {
      fretless[1] = 24.99f;
      fret_Touched[1] = 25;
      note_released[1] = 0;
      break;
    }
   
  if (soft_Pot_Vals[1] > fret_Defs[1][j]) {
if (j>1)   fretless[1] = float(( float(fret_Defs[1][j-1] - soft_Pot_Vals[1])/ float(fret_Defs[1][j-1] - fret_Defs[1][j] )) + float(j-2));
if (fretless[1] > 0.5f)  {
  int rest = int(fretless[1] * 100) % 100;
 if (string_Active[1]) {
 if (rest < FRET_LOW_BOUND) fret_Touched[1] = int(fretless[1]);
 if (rest > FRET_HIGH_BOUND) fret_Touched[1] = int(fretless[1]) + 1;
 } else fret_Touched[1] = round(fretless[1]);
}
note_released[1] = 0;
   break;
  }
  }
} else {
  fretless[1] = 0;
      fret_Touched[1] = 0;
        if (!note_released[1])  {
  note_off_timer[1] = 0;
  note_released[1] = 1;
  }
}

//-------------------STRING THREE-----------------
if (string_fsr_active[2]) {
for (byte j=1; j<27; j++) {
    if (soft_Pot_Vals[2] > 1300) {
      fretless[2] = 0;
      fret_Touched[2] = 0;
        if (!note_released[2])  {
  note_off_timer[2] = 0;
  note_released[2] = 1;
  }
      break;
    } else if (soft_Pot_Vals[2] < 4) {
      fretless[2] = 24.99f;
      fret_Touched[2] = 25;
      note_released[2] = 0;
      break;
    }
  if (soft_Pot_Vals[2] > fret_Defs[2][j]) {
if (j>1)   fretless[2] = float(( float(fret_Defs[2][j-1] - soft_Pot_Vals[2])/ float(fret_Defs[2][j-1] - fret_Defs[2][j] )) + float(j-2));
if (fretless[2] > 0.5f) {
  int rest = int(fretless[2] * 100) % 100;
 if (string_Active[2]) {
 if (rest < FRET_LOW_BOUND) fret_Touched[2] = int(fretless[2]);
 if (rest > FRET_HIGH_BOUND) fret_Touched[2] = int(fretless[2]) + 1;
 } else fret_Touched[2] = round(fretless[2]);
}
note_released[2] = 0;
   break;
  }
  }
} else {
  fretless[2] = 0;
      fret_Touched[2] = 0;
        if (!note_released[2])  {
  note_off_timer[2] = 0;
  note_released[2] = 1;
  }
}

 //-------------------STRING FOUR-------------------
if (string_fsr_active[3]) {
 for (byte j=1; j<27; j++) {
    if (soft_Pot_Vals[3] > 1300) {
      fretless[3] = 0;
      fret_Touched[3] = 0;
      if (!note_released[3])  {
  note_off_timer[3] = 0;
  note_released[3] = 1;
  }
      break;
    } else if (soft_Pot_Vals[3] < 4) {
      fretless[3] = 24.99f;
      fret_Touched[3] = 25;
      note_released[3] = 0;
      break;
    }
  if (soft_Pot_Vals[3] > fret_Defs[3][j]) {
 if (j>1) fretless[3] = float(( float(fret_Defs[3][j-1] - soft_Pot_Vals[3])/ float(fret_Defs[3][j-1] - fret_Defs[3][j] )) + float(j-2));
 if (fretless[3] > 0.5f){
  int rest = int(fretless[3] * 100) % 100;
 
if (string_Active[3]) {
 if (rest < FRET_LOW_BOUND) fret_Touched[3] = int(fretless[3]);
 if (rest > FRET_HIGH_BOUND) fret_Touched[3] = int(fretless[3]) + 1;
 } else fret_Touched[3] = round(fretless[3]);
 }
 note_released[3] = 0;
   break;
  }
  }
} else {
  fretless[3] = 0;
      fret_Touched[3] = 0;
      if (!note_released[3])  {
  note_off_timer[3] = 0;
  note_released[3] = 1;
  }
}
   
   

     
  //------------PICK NOTES--------------------//
  
   //use this info to determine which notes to pluck

  
  //---STRING ONE----//

    if (!channel_Mode) {
    c = 0;
    old_c = 0;
    }
    //if the fsr was hit, play the fretted note
    if ((fsr_Vals[c] && fret_Touched[0]) ){
          note_Fretted[0] = fret_Touched[0] + offsets[0];
          
if (note_Fretted[0] != active_Note[0]) { 
  
  arp_Note[arp_count] = note_Fretted[0];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}
      if (string_Active[0]){
// if (!fsr_Foot_Touched) 
noteOff(1 + old_c , active_Note[0], fsr_Read_Midi[c]>>7);
      
        }
      
      if (!string_Active[0]) {
        
        //mark string as active
        string_Active[0] = true;
        calculate_arp = 1;
      }
        //register with active notes
        
        active_Note[0] = note_Fretted[0];
       // active_Velo[0] = fsr_Vals[c];
     
 // if (!fsr_Foot_Touched) {
    if (!channel_Mode) {
               usbMIDI.sendPitchBend(0, 2);
      usbMIDI.sendControlChange(FSR_STRING_CC,1, 2);    
        }
        pitchBend(0 + add_bend_stick, c);
        //new function for velocity?
    /*  fsr_Velo[0] = analogRead(fsr_Pins[0])>>1;
      if (fsr_Velo[0] < fsr_Read[0]) {
      
      Serial.println(fsr_Read[0] - fsr_Velo[0]); */
    noteOn(1 + c, active_Note[0], velocity);
    
 // }
      
      }

      //---STRING TWO----//
    if (!channel_Mode) {
    c = 1;
    old_c = 1;
    }
    //if the fsr was hit, play the fretted note
    if ((fsr_Vals[c] && fret_Touched[1])  ){
          note_Fretted[1] = fret_Touched[1] + offsets[1];
   if (note_Fretted[1] != active_Note[1]) { 
  arp_Note[arp_count] = note_Fretted[1];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}
      
      if (string_Active[1]){
   //   if (!fsr_Foot_Touched)  
   noteOff(1 + old_c , active_Note[1], fsr_Read_Midi[c]>>7);
      
        }
      
      if (!string_Active[1]) {
        
        //mark string as active
        string_Active[1] = true;
        calculate_arp = 1;
      }
        //register with active notes
        
        active_Note[1] = note_Fretted[1];
     //   active_Velo[1] = fsr_Vals[c];
    
     
        
        //turn on fretted note
          
 //    if (!fsr_Foot_Touched) {
      if (!channel_Mode) {
                usbMIDI.sendPitchBend(0, 3);
             

      usbMIDI.sendControlChange(FSR_STRING_CC,1, 3); 
        }
        pitchBend(0 + add_bend_stick, c);
      noteOn(1 + c, active_Note[1], velocity);
 //    }
      
      }

      //---STRING THREE----//
    if (!channel_Mode) {
    c = 2;
    old_c = 2;
    }
    //if the fsr was hit, play the fretted note
    if ((fsr_Vals[c] && fret_Touched[2]) ){
          note_Fretted[2] = fret_Touched[2] + offsets[2];
   if (note_Fretted[2] != active_Note[2]) { 
   arp_Note[arp_count] = note_Fretted[2];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}
      
      if (string_Active[2]){
      // if (!fsr_Foot_Touched) 
      noteOff(1 + old_c , active_Note[2], fsr_Read_Midi[c]>>7);
       
        }
      
      if (!string_Active[2]) {
        
        //mark string as active
        string_Active[2] = true;
        calculate_arp = 1;
        
      }
        //register with active notes
        
        active_Note[2] = note_Fretted[2];
     //   active_Velo[2] = fsr_Vals[c];
    
      
        
        //turn on fretted note
        
 //      if (!fsr_Foot_Touched) {
          if (!channel_Mode) {
                usbMIDI.sendPitchBend(0, 4);
usbMIDI.sendControlChange(FSR_STRING_CC,1, 4);

        }
        pitchBend(0 + add_bend_stick, c);
        noteOn(1 + c, active_Note[2], velocity);
  //     }
      
      }

      //---STRING FOUR----//
    if (!channel_Mode) {
    c = 3;
    old_c = 3;
    }
    //if the fsr was hit, play the fretted note
    if ((fsr_Vals[c] && fret_Touched[3]) ){
          note_Fretted[3] = fret_Touched[3] + offsets[3];
   if (note_Fretted[3] != active_Note[3]) { 
  arp_Note[arp_count] = note_Fretted[3];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}
      
      if (string_Active[3]){
    //  if (!fsr_Foot_Touched)  
    noteOff(1 + old_c , active_Note[3], fsr_Read_Midi[c]>>7);
      
        }
      
      if (!string_Active[3]) {
        
        //mark string as active
        string_Active[3] = true;
        calculate_arp = 1;
        
      }
        //register with active notes
        
        active_Note[3] = note_Fretted[3];
    //    active_Velo[3] = fsr_Vals[c];
    
       
        
        //turn on fretted note
          
  //   if (!fsr_Foot_Touched) {
      if (!channel_Mode) {
               usbMIDI.sendPitchBend(0, 5);

usbMIDI.sendControlChange(FSR_STRING_CC,1, 5);

        }
        pitchBend(0 + add_bend_stick, c);
      noteOn(1 + c, active_Note[3], velocity);
  //   }
      
      }
    
//-----------------------handle "fretless" pitchbend in non mpe mode....   
byte multiple_Active = 0;
 for (int i=0; i<4; i++) {
  if (string_Active[i]) multiple_Active = multiple_Active + 1;
 }
 if ((multiple_Active > 1) && !no_Bend) {
  pitchBend(0 + add_bend_stick, c);
  no_Bend = 1;
 }
 if (multiple_Active < 2) {
  no_Bend = 0;
 }
//no bend on fsr5?
 if (fsr_Add_Touched) {
  no_Bend = 1;
 }
int bend;
float bendoffset;
 
   //--------------------test for legato action------------------------
  
 //----STRING ONE--//
 
      if (!channel_Mode) {
     //  if(attack_counter[0] < ATTACK_LEGATO && fsr_Add_Touched) enable_legato = 0;
   // else enable_legato = 1;
   
    c = 0;
    old_c = 0;
    }
 if (channel_Mode) { 
    if (string_Active[0] ) {
      //check again if we have still the same fret as above (error correction)


   //   if (enable_legato ) {
       if (fret_Touched[0]) note_Fretted[0] = fret_Touched[0] + offsets[0];
    
   if ((note_Fretted[0] != active_Note[0]) && string_fsr_active[0]) {

if (abs(note_Fretted[0] - active_Note[0]) > 1) {
  arp_Note[arp_count] = note_Fretted[0];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}
   
if (!no_Bend) {      

 bendoffset = float((fretless[0]+offsets[0]) - note_Fretted[0]);
 
if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
 if (bendoffset < FRET_WIDTH) bend = 0;     

noteOnBend(1 + c, note_Fretted[0], velocity,bend + add_bend_stick, c);
noteOff(1 + old_c, active_Note[0], fsr_Read_Midi[c]>>7);

active_Note[0] = note_Fretted[0];
} else {
  //turn on new note   
 if (attack_counter[c] > ATTACK) { 
  noteOn(1 + c, note_Fretted[0], velocity);
        noteOff(1 + old_c, active_Note[0], fsr_Read_Midi[c]>>7);
 } else {
  noteOff(1 + old_c, active_Note[0], fsr_Read_Midi[c]>>7);
     noteOn(1 + c, note_Fretted[0], velocity);
}    
    
      //register new note as the active one
      active_Note[0] = note_Fretted[0];
}     
    debounce_attack[c] = 0;
    debounce_attack[4] = 0; 
   } 

if (string_fsr_active[0] && (!no_Bend)) {


string_counter[0] = (string_counter[0] + 1) % 20;

fretless_array[0][string_counter[0]] = fretless[0];

string_stable[0] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[0] - fretless_array[0][i]) < FRET_WIDTH) string_stable[0] = string_stable[0] + 1;
}
 
    if (string_fsr_active[0]) {

if (string_stable[0] < 18) {
  bendoffset = float((fretless[0]+offsets[0]) - active_Note[0]);
}
else bendoffset = 0;
   fretless_old[0] = fretless[0];
    if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
    if (bendoffset == 0) bend = 0;
      
      }
      
      if (pb_counter[0] >= PB_RATE) {
        pb_counter[0] = 0;
 if (bend != old_bend[0]) {
  
old_bend[0] = bend;      
pitchBend(bend + add_bend_stick, c);

    }
      }
}

    
 //   }
    }    
else if (fret_Touched[0] && fsr_Touched[c] && !fsr_Vals[c] && string_fsr_active[0]) {
   
          note_Fretted[0] = fret_Touched[0] + offsets[0];
    
  arp_Note[arp_count] = note_Fretted[0];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 

    
      
    noteOnBend(1 +c, note_Fretted[0], velocity,0 + add_bend_stick , c);
    debounce_attack[c] = 0;
    debounce_attack[4] = 0;  
        //register new note as the active one
        active_Note[0] = note_Fretted[0];
      
        string_Active[0] = true;
        calculate_arp = 1;
    }

  
} else {
if (string_Active[0] ) {
int bend = 0;
float bendoffset;

string_counter[0] = (string_counter[0] + 1) % 20;

fretless_array[0][string_counter[0]] = fretless[0];

string_stable[0] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[0] - fretless_array[0][i]) < FRET_WIDTH) string_stable[0] = string_stable[0] + 1;
}
 
    if (string_fsr_active[0]) {

if (string_stable[0] < 18)   bendoffset = float((fretless[0]+offsets[0]) - active_Note[0]);
else bendoffset = float((fret_Touched[0]+offsets[0]) - active_Note[0]);  
  

   
   fretless_old[0] = fretless[0];
      if (bendoffset > 0.0f) bend = int(bendoffset*pitchup_mpe);
      else bend = int(bendoffset*pitchdown_mpe);
      }
 if (bend != old_bend[0]) {
old_bend[0] = bend;      
if (bend != 0) usbMIDI.sendPitchBend(bend, 2);
    }
} else if ((fret_Touched[0] && fsr_Touched[c] && !fsr_Vals[c]) && string_fsr_active[0]) {
     
          note_Fretted[0] = fret_Touched[0] + offsets[0];
         usbMIDI.sendPitchBend(0, 2);

       usbMIDI.sendControlChange(FSR_STRING_CC,1, 2);

    noteOn(1 +c, note_Fretted[0], velocity);

   
        //register new note as the active one
        active_Note[0] = note_Fretted[0];
      
        string_Active[0] = true;
        calculate_arp = 1;

    }

}
 
  //----STRING TWO--//
 
      if (!channel_Mode) {
        // if(attack_counter[1] < ATTACK_LEGATO && fsr_Add_Touched) enable_legato = 0;
   // else enable_legato = 1;
    c = 1;
    old_c = 1;
    }
 if (channel_Mode) { 
    if (string_Active[1] ) {

   //   if (enable_legato ) {
       if (fret_Touched[1]) note_Fretted[1] = fret_Touched[1] + offsets[1];
    
   if ((note_Fretted[1] != active_Note[1]) && string_fsr_active[1]) {
   

if (abs(note_Fretted[1] - active_Note[1]) > 1) {
  arp_Note[arp_count] = note_Fretted[1];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}

if (!no_Bend) {      
 
 bendoffset = float((fretless[1]+offsets[1]) - note_Fretted[1]);
 
if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
 if (bendoffset < FRET_WIDTH) bend = 0;     

noteOnBend(1 + c, note_Fretted[1], velocity,bend + add_bend_stick, c);
noteOff(1 + old_c, active_Note[1], fsr_Read_Midi[c]>>7);
active_Note[1] = note_Fretted[1];
} else { 
  //turn on new note   
   if (attack_counter[c] > ATTACK) { 
  noteOn(1 + c, note_Fretted[1], velocity);
       noteOff(1 + old_c, active_Note[1], fsr_Read_Midi[c]>>7);

   } else {
   noteOff(1 + old_c, active_Note[1], fsr_Read_Midi[c]>>7);
     noteOn(1 + c, note_Fretted[1], velocity);
   }
  //     
      
      //register new note as the active one
      active_Note[1] = note_Fretted[1];
}    
      debounce_attack[c] = 0;
    debounce_attack[4] = 0;  
   } 

if (string_fsr_active[1] && (!no_Bend)) {


string_counter[1] = (string_counter[1] + 1) % 20;

fretless_array[1][string_counter[1]] = fretless[1];

string_stable[1] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[1] - fretless_array[1][i]) < FRET_WIDTH) string_stable[1] = string_stable[1] + 1;
}
 
    if (string_fsr_active[1]) {

if (string_stable[1] < 18)   bendoffset = float((fretless[1]+offsets[1]) - active_Note[1]);
else bendoffset = 0;
   fretless_old[1] = fretless[1];
    if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
    if (bendoffset == 0) bend = 0;
      
      }
      
      if (pb_counter[1] >= PB_RATE) {
        pb_counter[1] = 0;
 if (bend != old_bend[1]) {
old_bend[1] = bend;      
pitchBend(bend + add_bend_stick, c);
    }
      }
}

    
  //  }
    }    
else if (fret_Touched[1] && fsr_Touched[c] && !fsr_Vals[c] && string_fsr_active[1]) {
   
          note_Fretted[1] = fret_Touched[1] + offsets[1];
  
   arp_Note[arp_count] = note_Fretted[1];
   arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 


      
    noteOnBend(1 +c, note_Fretted[1], velocity, 0 + add_bend_stick, c);
     debounce_attack[c] = 0;
    debounce_attack[4] = 0; 
        //register new note as the active one
        active_Note[1] = note_Fretted[1];
      
        string_Active[1] = true;
        calculate_arp = 1;

    }

  
} else {
if (string_Active[1] ) {
int bend = 0;
float bendoffset;
string_counter[1] = (string_counter[1] + 1) % 20;

fretless_array[1][string_counter[1]] = fretless[1];

string_stable[1] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[1] - fretless_array[1][i]) < FRET_WIDTH) string_stable[1] = string_stable[1] + 1;
}
    if (string_fsr_active[1]) {
if (string_stable[1] < 18)      bendoffset = float((fretless[1]+offsets[1]) - active_Note[1]);
else bendoffset = float((fret_Touched[1]+offsets[1]) - active_Note[1]); 
   
   fretless_old[1] = fretless[1];
      if (bendoffset > 0.0f) bend = int(bendoffset*pitchup_mpe);
      else bend = int(bendoffset*pitchdown_mpe);
      }
 if (bend != old_bend[1]) {
old_bend[1] = bend;      
if (bend != 0) usbMIDI.sendPitchBend(bend, 3);

    }
} else if ((fret_Touched[1] && fsr_Touched[c] && !fsr_Vals[c]) && string_fsr_active[1]) {
     
          note_Fretted[1] = fret_Touched[1] + offsets[1];
          usbMIDI.sendPitchBend(0, 3);

        usbMIDI.sendControlChange(FSR_STRING_CC,1, 3);

    noteOn(1 +c, note_Fretted[1], velocity);

   
        //register new note as the active one
        active_Note[1] = note_Fretted[1];
      
        string_Active[1] = true;
        calculate_arp = 1;

    }

}
    //----STRING THREE--//
 
      if (!channel_Mode) {
   //      if(attack_counter[2] < ATTACK_LEGATO && fsr_Add_Touched) enable_legato = 0;
   // else enable_legato = 1;
    c = 2;
    old_c = 2;
    }
 if (channel_Mode) { 
    if (string_Active[2] ) {

   //   if (enable_legato ) {
       if (fret_Touched[2]) note_Fretted[2] = fret_Touched[2] + offsets[2];
    
   if ((note_Fretted[2] != active_Note[2]) && string_fsr_active[2]) {
  
 
if (abs(note_Fretted[2] - active_Note[2]) > 1) {
  arp_Note[arp_count] = note_Fretted[2];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}

if (!no_Bend) {      
 
 bendoffset = float((fretless[2]+offsets[2]) - note_Fretted[2]);
 
if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
 if (bendoffset < FRET_WIDTH) bend = 0;     
noteOnBend(1 + c, note_Fretted[2], velocity,bend + add_bend_stick, c);
noteOff(1 + old_c, active_Note[2], fsr_Read_Midi[c]>>7);
active_Note[2] = note_Fretted[2];
} else {  
   if (attack_counter[c] > ATTACK) { 
  //turn on new note   
   noteOn(1 + c, note_Fretted[2], velocity);
      noteOff(1 + old_c, active_Note[2], fsr_Read_Midi[c]>>7);
   } else {
    noteOff(1 + old_c, active_Note[2], fsr_Read_Midi[c]>>7);
     noteOn(1 + c, note_Fretted[2], velocity);
   }
    //    
      
      //register new note as the active one
      active_Note[2] = note_Fretted[2];
}    
     debounce_attack[c] = 0;
    debounce_attack[4] = 0;   
   } 

if (string_fsr_active[2] && (!no_Bend)) {


string_counter[2] = (string_counter[2] + 1) % 20;

fretless_array[2][string_counter[2]] = fretless[2];

string_stable[2] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[2] - fretless_array[2][i]) < FRET_WIDTH) string_stable[2] = string_stable[2] + 1;
}
 
    if (string_fsr_active[2]) {

if (string_stable[2] < 18)   bendoffset = float((fretless[2]+offsets[2]) - active_Note[2]);
else bendoffset = 0;
   fretless_old[2] = fretless[2];
    if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
    if (bendoffset == 0) bend = 0;
      
      }
      
      if (pb_counter[2] >= PB_RATE) {
        pb_counter[2] = 0;
 if (bend != old_bend[2]) {
old_bend[2] = bend;      
pitchBend(bend + add_bend_stick, c);
    }
      }
}

    
  //  }
    }    
else if (fret_Touched[2] && fsr_Touched[c] && !fsr_Vals[c] && string_fsr_active[2]) {
   
          note_Fretted[2] = fret_Touched[2] + offsets[2];
 
   arp_Note[arp_count] = note_Fretted[2];
   arp_count = arp_count + 1;
   if (arp_count > 7) arp_count = 0; 


    
    noteOnBend(1 +c, note_Fretted[2], velocity,0 + add_bend_stick, c);
   
        //register new note as the active one
        active_Note[2] = note_Fretted[2];
        debounce_attack[c] = 0;
    debounce_attack[4] = 0; 
        string_Active[2] = true;
        calculate_arp = 1;

    }

  
} else {
  if (string_Active[2] ) {
int bend = 0;
float bendoffset;
string_counter[2] = (string_counter[2] + 1) % 20;

fretless_array[2][string_counter[2]] = fretless[2];

string_stable[2] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[2] - fretless_array[2][i]) < FRET_WIDTH) string_stable[2] = string_stable[2] + 1;
}
    if (string_fsr_active[2]) {
if (string_stable[2] < 18)     bendoffset = float((fretless[2]+offsets[2]) - active_Note[2]);
   else bendoffset = float((fret_Touched[2]+offsets[2]) - active_Note[2]); 
   fretless_old[2] = fretless[2];
      if (bendoffset > 0.0f) bend = int(bendoffset*pitchup_mpe);
      else bend = int(bendoffset*pitchdown_mpe);
      }
 if (bend != old_bend[2]) {
old_bend[2] = bend;      
if (bend != 0) usbMIDI.sendPitchBend(bend, 4);

    }
} else if ((fret_Touched[2] && fsr_Touched[c] && !fsr_Vals[c]) && string_fsr_active[2]) {
     
          note_Fretted[2] = fret_Touched[2] + offsets[2];
          usbMIDI.sendPitchBend(0, 4);

        usbMIDI.sendControlChange(FSR_STRING_CC,1, 4);

    noteOn(1 +c, note_Fretted[2], velocity);

   
        //register new note as the active one
        active_Note[2] = note_Fretted[2];
      
        string_Active[2] = true;
        calculate_arp = 1;

    }

}
    //----STRING FOUR--//
 if (!channel_Mode) {
   //      if(attack_counter[3] < ATTACK_LEGATO && fsr_Add_Touched) enable_legato = 0;
   // else enable_legato = 1;
    c = 3;
    old_c = 3;
    }
 if (channel_Mode) { 
    if (string_Active[3] ) {

  //    if (enable_legato ) {
       if (fret_Touched[3]) note_Fretted[3] = fret_Touched[3] + offsets[3];
    
   if ((note_Fretted[3] != active_Note[3]) && string_fsr_active[3]) {
   
 
if (abs(note_Fretted[3] - active_Note[3]) > 1) {
  arp_Note[arp_count] = note_Fretted[3];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 
}

if (!no_Bend) {      
 
 bendoffset = float((fretless[3]+offsets[3]) - note_Fretted[3]);
 
if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
 if (bendoffset < FRET_WIDTH) bend = 0;     
noteOnBend(1 + c, note_Fretted[3], velocity,bend + add_bend_stick, c);
noteOff(1 + old_c, active_Note[3], fsr_Read_Midi[c]>>7);
active_Note[3] = note_Fretted[3];
} else {  
  //turn on new note   
   if (attack_counter[c] > ATTACK) { 
 noteOn(1 + c, note_Fretted[3], velocity);
       noteOff(1 + old_c, active_Note[3], fsr_Read_Midi[c]>>7);
   } else {
    noteOff(1 + old_c, active_Note[3], fsr_Read_Midi[c]>>7);
     noteOn(1 + c, note_Fretted[3], velocity);
   }
    //    
      
      //register new note as the active one
      active_Note[3] = note_Fretted[3];
     
}   
  debounce_attack[c] = 0;
    debounce_attack[4] = 0; 
   } 

if (string_fsr_active[3] && (!no_Bend)) {


string_counter[3] = (string_counter[3] + 1) % 20;

fretless_array[3][string_counter[3]] = fretless[3];

string_stable[3] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[3] - fretless_array[3][i]) < FRET_WIDTH) string_stable[3] = string_stable[3] + 1;
}
 
    if (string_fsr_active[3]) {

if (string_stable[3] < 18)   bendoffset = float((fretless[3]+offsets[3]) - active_Note[3]);
else bendoffset = 0;
   fretless_old[3] = fretless[3];
    if (bendoffset > 0.0f)  bend = int((bendoffset-0.18f)*1.75f*pitchup_norm);
    else bend = int((bendoffset+0.18f)*1.75f*pitchdown_norm);
    if (bendoffset == 0) bend = 0;
      
      }
      
      if (pb_counter[3] >= PB_RATE) {
        pb_counter[3] = 0;
 if (bend != old_bend[3]) {
old_bend[3] = bend;      
pitchBend(bend + add_bend_stick, c);
    }
      }
}

    
  //  }
    }    
else if (fret_Touched[3] && fsr_Touched[c] && !fsr_Vals[c] && string_fsr_active[3]) {
   
          note_Fretted[3] = fret_Touched[3] + offsets[3];

  arp_Note[arp_count] = note_Fretted[3];
  arp_count = arp_count + 1;
  if (arp_count > 7) arp_count = 0; 


   
    noteOnBend(1 +c, note_Fretted[3], velocity,0 + add_bend_stick, c);
      debounce_attack[c] = 0;
    debounce_attack[4] = 0; 
        //register new note as the active one
        active_Note[3] = note_Fretted[3];
      
        string_Active[3] = true;
        calculate_arp = 1;

    }

  
} else {
  if (string_Active[3] ) {
int bend = 0;
float bendoffset;
string_counter[3] = (string_counter[3] + 1) % 20;

fretless_array[3][string_counter[3]] = fretless[3];

string_stable[3] = 0;
for (int i=0; i<20; i++) {
  if (abs(fret_Touched[3] - fretless_array[3][i]) < FRET_WIDTH) string_stable[3] = string_stable[3] + 1;
}
    if (string_fsr_active[3]) {
 
if (string_stable[3] < 18) bendoffset = float((fretless[3]+offsets[3]) - active_Note[3]);
 else bendoffset = float((fret_Touched[3]+offsets[3]) - active_Note[3]);
   
   fretless_old[3] = fretless[3];
      if (bendoffset > 0.0f) bend = int(bendoffset*pitchup_mpe);
      else bend = int(bendoffset*pitchdown_mpe);
      
    
  }
 if (bend != old_bend[3]) {
old_bend[3] = bend;      
if (bend != 0) usbMIDI.sendPitchBend(bend, 5);

    }
} else if ((fret_Touched[3] && fsr_Touched[c] && !fsr_Vals[c]) && string_fsr_active[3]) {
     
          note_Fretted[3] = fret_Touched[3] + offsets[3];
          usbMIDI.sendPitchBend(0, 5);

        usbMIDI.sendControlChange(FSR_STRING_CC,1, 5);

    noteOn(1 +c, note_Fretted[3], velocity);

   
        //register new note as the active one
        active_Note[3] = note_Fretted[3];
      
        string_Active[3] = true;
        calculate_arp = 1;

    }

}
    //------------------CLEAN UP------------------------//
    
  //send note off messages and reset necessary things

//---STRING ONE----//
       if (!channel_Mode) {
    c = 0;
    old_c = 0;
    }

    //no fret is touched and the string is marked active
    if (!fret_Touched[0] && string_Active[0]) { 
      
      if (old_c != c) {
        //note offs on new channels should be immediate...
        noteOff(1 + old_c, active_Note[0], fsr_Read_Midi[c]>>7);
       if (channel_Mode) {  pitchBend(0 + add_bend_stick, old_c);
                  if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
  usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
 
 // if (play_channel5) {
 //   usbMIDI.sendControlChange(2,0, 9);
 //   usbMIDI.sendAfterTouch(0,9);
 // }

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) { 
    //  usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
    //   usbMIDI.sendAfterTouch(0,14);
   // }
}
       }
      string_Active[0] = false;
      } else if ((note_off_timer[0] >= RELEASE_TIME) || (attack_counter[c] < ATTACK)) {
          //note offs on the same channel get delayed to allow for legato playing between strings
          noteOff(1 + old_c, active_Note[0], fsr_Read_Midi[c]>>7);
      if (channel_Mode)  {  pitchBend(0 + add_bend_stick, old_c);
       
           if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
  usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) {
 //   usbMIDI.sendControlChange(2,0, 9);
 //   usbMIDI.sendAfterTouch(0,9);
 // }

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
  //  if (play_channel5) { 
  //    usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
   //    usbMIDI.sendAfterTouch(0,14);
    //}
}
      }
      string_Active[0] = false;
      }
     
    } else {
    if (channel_Mode) {
    if (!fsr_Touched[c] && string_Active[0] && (attack_counter[c] < ATTACK || bow_Mode)) {

       noteOff(1 + old_c, active_Note[0], 0);
                 if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
   usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) usbMIDI.sendControlChange(2,0, 9);
  
  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
  //  if (play_channel5) usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
}
        pitchBend(0 + add_bend_stick, old_c);
      string_Active[0] = false;
    }
   } else {
     if (!fsr_Touched[c] && string_Active[0] && (attack_counter[c] < ATTACK || bow_Mode)) {
       noteOff(1 + old_c, active_Note[0], 0);
         
      string_Active[0] = false; 
    }     
    }
}

//---STRING TWO----//
       if (!channel_Mode) {
    c = 1;
    old_c = 1;
    }

    //no fret is touched and the string is marked active
    if (!fret_Touched[1] && string_Active[1]) { 
     
          if (old_c != c) {
        //note offs on new channels should be immediate...
        noteOff(1 + old_c, active_Note[1], fsr_Read_Midi[c]>>7);
         if (channel_Mode) {  pitchBend(0 + add_bend_stick, old_c);
                         if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
   usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
//  if (play_channel5) {
 //   usbMIDI.sendControlChange(2,0, 9);
 //   usbMIDI.sendAfterTouch(0,9);
 // }

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) {
    //   usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
    //   usbMIDI.sendAfterTouch(0,14);
   // }
}
         }
      string_Active[1] = false;
      } else if ((note_off_timer[1] >= RELEASE_TIME) || (attack_counter[c] < ATTACK)) {
          //note offs on the same channel get delayed to allow for legato playing between strings
          noteOff(1 + old_c, active_Note[1], fsr_Read_Midi[c]>>7);
      if (channel_Mode)  {   pitchBend(0 + add_bend_stick, old_c);
                 if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
   usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
  if (play_channel5) {
    usbMIDI.sendControlChange(2,0, 9);
    usbMIDI.sendAfterTouch(0,9);
  }

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) {
    //   usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
    //   usbMIDI.sendAfterTouch(0,14);
    //}
}
      }
      string_Active[1] = false;
      }
     
    } else {
    if (channel_Mode) {
if (!fsr_Touched[c] && string_Active[1] && (attack_counter[c] < ATTACK || bow_Mode)){
    noteOff(1 + old_c, active_Note[1], 0);
               if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) usbMIDI.sendControlChange(2,0, 9);

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
}
      string_Active[1] = false;
       pitchBend(0 + add_bend_stick, old_c);
}
} else {
     if (!fsr_Touched[c] && string_Active[1] && (attack_counter[c] < ATTACK || bow_Mode)) {
       noteOff(1 + old_c, active_Note[1], 0);
        
      string_Active[1] = false; 
      
    }     
    }
}
//---STRING THREE----//
       if (!channel_Mode) {
    c = 2;
    old_c = 2;
    }

    //no fret is touched and the string is marked active
    if (!fret_Touched[2] && string_Active[2]) { 
       
   if (old_c != c) {
        //note offs on new channels should be immediate...
        noteOff(1 + old_c, active_Note[2], fsr_Read_Midi[c]>>7);
if (channel_Mode)  {   pitchBend(0 + add_bend_stick, old_c);
         if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
   usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) {
  //   usbMIDI.sendControlChange(2,0, 9);
   //  usbMIDI.sendAfterTouch(0,9);
  //}

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) {
   //   usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
   //   usbMIDI.sendAfterTouch(0,14);
   // }
}
}
     
      string_Active[2] = false;
      } else if ((note_off_timer[2] >= RELEASE_TIME) || (attack_counter[c] < ATTACK)) {
          //note offs on the same channel get delayed to allow for legato playing between strings
          noteOff(1 + old_c, active_Note[2], fsr_Read_Midi[c]>>7);
      if (channel_Mode)  {   pitchBend(0 + add_bend_stick, old_c);
                 if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
   usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) {
 //    usbMIDI.sendControlChange(2,0, 9);
  //   usbMIDI.sendAfterTouch(0,9);
  //}

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) {
   //   usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
   //   usbMIDI.sendAfterTouch(0,14);
   // }
}
      }
      string_Active[2] = false;
      }
     
    } else {
    if (channel_Mode) {
if (!fsr_Touched[c] && string_Active[2] && (attack_counter[c] < ATTACK || bow_Mode)) {
     noteOff(1 + old_c, active_Note[2], 0);
                if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) usbMIDI.sendControlChange(2,0, 9);

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
  //  if (play_channel5) usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
}
      pitchBend(0 + add_bend_stick, old_c);
      string_Active[2] = false;
}   
} else {
     if (!fsr_Touched[c] && string_Active[2] && (attack_counter[c] < ATTACK || bow_Mode)) {
       noteOff(1 + old_c, active_Note[2], 0);
          
      string_Active[2] = false; 
    }     
    }
    }
//---STRING FOUR----//
       if (!channel_Mode) {
    c = 3;
    old_c = 3;
    }

    //no fret is touched and the string is marked active
    if (!fret_Touched[3] && string_Active[3]) { 
       
          if (old_c != c) {
        //note offs on new channels should be immediate...
        noteOff(1 + old_c, active_Note[3], fsr_Read_Midi[c]>>7);
        if (channel_Mode)  {   pitchBend(0 + add_bend_stick, old_c);
        if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
   usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) {
 //    usbMIDI.sendControlChange(2,0, 9);
  //    usbMIDI.sendAfterTouch(0,9);
 // }

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) {
   //   usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
   //   usbMIDI.sendAfterTouch(0,14);
   // }
}
        }
      
      string_Active[3] = false;
      } else if ((note_off_timer[3] >= RELEASE_TIME) || (attack_counter[c] < ATTACK)) {
          //note offs on the same channel get delayed to allow for legato playing between strings
          noteOff(1 + old_c, active_Note[3], fsr_Read_Midi[c]>>7);
      if (channel_Mode)  {   pitchBend(0 + add_bend_stick, old_c);
                 if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
   usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2);
 // if (play_channel5) {
 //    usbMIDI.sendControlChange(2,0, 9);
 //     usbMIDI.sendAfterTouch(0,9);
 // }

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
     usbMIDI.sendAfterTouch(0,old_c + CHANNEL_OFFSET + 2 + 4);
   // if (play_channel5) {
   //   usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
   //   usbMIDI.sendAfterTouch(0,14);
   // }
}
      }
      string_Active[3] = false;
      }
    
    } else 
    {
    if (channel_Mode) {
if (!fsr_Touched[c] && string_Active[3] && (attack_counter[c] < ATTACK || bow_Mode)) {
        noteOff(1 + old_c, active_Note[3], 0);
                   if (!dub_mode) {
  //send controlchange 2 (breathcontrol) for all hardware synths.
  usbMIDI.sendControlChange(2,0, old_c + CHANNEL_OFFSET + 2);
  //if (play_channel5) usbMIDI.sendControlChange(2,0, 9);

  } else {
    usbMIDI.sendControlChange(FSR_MONO_CC,0, old_c + CHANNEL_OFFSET + 2 + 4);
  //  if (play_channel5) usbMIDI.sendControlChange(FSR_MONO_CC,0, 14);
}
         pitchBend(0 + add_bend_stick, old_c);

      string_Active[3] = false;
}   
} else {
     if (!fsr_Touched[c] && string_Active[3] && (attack_counter[c] < ATTACK || bow_Mode)) {
       noteOff(1 + old_c, active_Note[3], 0);
       
      string_Active[3] = false; 
    }     
    }
    }
// }
 old_c = c;
 
 //------------------READ CONTROLS-----------------//
 byte is_Hit = fsr_Vals[0] + fsr_Vals[1] + fsr_Vals[2] + fsr_Vals[3]; 
 byte any_Active = string_Active[0] + string_Active[1] + string_Active[2] + string_Active[3];
 //check for control changes

  
//---- CHANGING THE OCTAVE -------//
  //UP and down buttons to change offset/octave.
  
  //---- DOWN BUTTON ----
  bool octave_down = digitalReadFast(PIN_OCTAVE_DOWN);
  if ((!octave_down && !button_States[DOWN]) && (button_debounce[DOWN]>BUTTON_PRESS)) {
     
      if (octave < 1) octave = 1;
        octave = octave - 1;
        byte string_base = 12*octave + LOWEST_NOTE;
        offsets[0] = string_base; 
        offsets[1] = string_base + 5; 
        offsets[2] = string_base + 10; 
        offsets[3] = string_base + 15; 
        enum {BufSize=4}; // If a is short use a smaller number, eg 5 or 6 
            char buf[BufSize];
            snprintf (buf, BufSize, "%d", octave);
        u8x8.drawString(4,50,buf);   
        button_States[DOWN] = 1;
    button_debounce[DOWN] = 0;        
  }
  //reset state once button is no longer being pressed
  if ((octave_down && button_States[DOWN]) && (button_debounce[DOWN]>BUTTON_PRESS)) {
    button_debounce[DOWN] = 0;  
     button_States[DOWN] = 0;
  }
  
  //----UP BUTTON----
  bool octave_up = digitalReadFast(PIN_OCTAVE_UP);
  if ((!octave_up && !button_States[UP]) && (button_debounce[UP]>BUTTON_PRESS)) {
   
      
      octave = octave + 1;
      if (octave > 7) octave = 7;
      byte string_base = 12*octave + LOWEST_NOTE;
        offsets[0] = string_base; 
        offsets[1] = string_base + 5; 
        offsets[2] = string_base + 10; 
        offsets[3] = string_base + 15;           
   enum {BufSize=4}; // If a is short use a smaller number, eg 5 or 6 
            char buf[BufSize];
            snprintf (buf, BufSize, "%d", octave);
        u8x8.drawString(4,50,buf);  
        button_States[UP] = 1;
    button_debounce[UP] = 0; 
  }
  //reset state once button is no longer being pressed
  if (octave_up && (button_States[UP])&& (button_debounce[UP]>BUTTON_PRESS)) {
     button_States[UP] = 0;
      button_debounce[UP] = 0; 
  }

//----CHANNEL MODE BUTTON----
bool channelbutton = digitalReadFast(PIN_BUTTON_CHANNEL);
  if ((!channelbutton && !button_States[CHANNELMODE])&& (button_debounce[CHANNELMODE]>BUTTON_PRESS)) {
  
  if (channel_Mode) { 
        if (fret_Touched[0]) noteOff(c  + 1,active_Note[0] , 0);
   if (fret_Touched[1]) noteOff(c  + 1,active_Note[1] , 0);
   if (fret_Touched[2]) noteOff(c  + 1,active_Note[2] , 0);
  if (fret_Touched[3]) noteOff(c + 1,active_Note[3] , 0);
     
      } else {
    if (fret_Touched[0]) noteOff(1,active_Note[0] , 0);
   if (fret_Touched[1]) noteOff(2,active_Note[1] , 0);
   if (fret_Touched[2]) noteOff(3,active_Note[2] , 0);
  if (fret_Touched[3]) noteOff(4,active_Note[3] , 0);
  }
  //stop arp-wheel notes as well
  if (arp_note_playing) noteOff(1 + c,last_note,0);
    channel_Mode = !channel_Mode;
  if (!channel_Mode) u8x8.drawString(0,0,"MPE");
  else  u8x8.drawString(0,0,"4SY"); 
    button_States[CHANNELMODE] = true;
    button_debounce[CHANNELMODE] = 0; 
  }
  //reset state once button is no longer being pressed
  if (channelbutton && (button_States[CHANNELMODE])&& (button_debounce[CHANNELMODE]>BUTTON_PRESS)) {
     button_States[CHANNELMODE] = 0;
     button_debounce[CHANNELMODE] = 0; 
  }

//----PANIC BUTTON----
bool panicbutton = digitalReadFast(PIN_BUTTON_PANIC);
  if ((!panicbutton && !button_States[PANIC])&& (button_debounce[PANIC]>BUTTON_PRESS)) {

      
 controllerAllChannels(123,0);
    
    button_States[PANIC] = 1;
    button_debounce[PANIC] = 0; 
  }
  //reset state once button is no longer being pressed
  if (panicbutton && (button_States[PANIC])&& (button_debounce[PANIC]>BUTTON_PRESS)) {
     button_States[PANIC] = 0;
     button_debounce[PANIC] = 0; 
  }

  //----FSR BUTTON----
  bool fsrbutton = digitalReadFast(PIN_BUTTON_FSR);
  if ((!fsrbutton && !button_States[FSRMODE]) && (button_debounce[FSRMODE]>BUTTON_PRESS)) {
       if (channel_Mode) {
        if (fret_Touched[0]) noteOff(c  + 1 ,active_Note[0] , 0);
   if (fret_Touched[1]) noteOff(c  + 1,active_Note[1] , 0);
   if (fret_Touched[2]) noteOff(c  + 1,active_Note[2] , 0);
  if (fret_Touched[3]) noteOff(c + 1,active_Note[3] , 0);
  //stop arp-wheel notes as well
  if (arp_note_playing) noteOff(1 + c,last_note,0);     
      }
    
 if (dub_mode) dub_mode = 0;
    else dub_mode = 1; 
  if (channel_Mode) {
          if (fret_Touched[0]) noteOn(c  + 1,active_Note[0] , velocity);
   if (fret_Touched[1]) noteOn(c  + 1,active_Note[1] , velocity);
   if (fret_Touched[2]) noteOn(c  + 1,active_Note[2] , velocity);
  if (fret_Touched[3]) noteOn(c + 1,active_Note[3] , velocity);
  //start arp-wheel notes as well
  if (arp_note_playing) noteOn(1 + c,last_note,velocity);
  }
    if (!dub_mode) u8x8.drawString(7,50,"HW");
else u8x8.drawString(7,50,"SW");
    button_States[FSRMODE] = 1;
    button_debounce[FSRMODE] = 0; 
  }
  //reset state once button is no longer being pressed
  if (fsrbutton && (button_States[FSRMODE])&& (button_debounce[FSRMODE]>BUTTON_PRESS)) {
     button_States[FSRMODE] = 0;
      button_debounce[FSRMODE] = 0; 
  }

bool leftbutton = digitalReadFast(PIN_BUTTON_LEFT);
  if ((!leftbutton && !button_States[LEFT]) && (button_debounce[LEFT]>BUTTON_PRESS)) {

      
 bow_Mode = !bow_Mode;
  if (bow_Mode)  u8x8.drawString(12,0,"BOW ");
  else u8x8.drawString(12,0,"PIZZ");
    
    button_States[LEFT] = 1;
    button_debounce[LEFT] = 0; 
  }
  //reset state once button is no longer being pressed
  if (leftbutton && (button_States[LEFT])&& (button_debounce[LEFT]>BUTTON_PRESS)) {
    button_States[LEFT] = 0;
     button_debounce[LEFT] = 0; 
  }

  bool rightbutton = digitalReadFast(PIN_BUTTON_RIGHT);
  if ((!rightbutton && !button_States[RIGHT]) && (button_debounce[RIGHT]>BUTTON_PRESS)) {

fsr_Add_Slave_Mode = !fsr_Add_Slave_Mode;  
 if (!fsr_Add_Slave_Mode) u8x8.drawString(7,0,"FIX");
    else u8x8.drawString(7,0,"DYN");
    
    button_States[RIGHT] = 1;
    button_debounce[RIGHT] = 0; 
  }
  //reset state once button is no longer being pressed
  if (rightbutton && (button_States[RIGHT])&& (button_debounce[RIGHT]>BUTTON_PRESS)) {
    button_States[RIGHT] = 0;
    button_debounce[RIGHT] = 0; 
  }


  if (!is_Hit /*&& any_Active*/) {
      int stick_x = analogRead(PIN_JOYSTICK_X)>>1;
      int stick_y = analogRead(PIN_JOYSTICK_Y)>>1;
      int accel_y = analogRead(PIN_ACCEL_Y)>>1;
      int vol_pot = analogRead(PIN_VOL)>>1;
   
      int wheel = analogRead(PIN_WHEEL)>>1;
      control_counter = control_counter + 1;

    /*  if (wheel < 100) {
        wheel_tempo = 0;
        read_wheel = 1;
      } */
  /*    if ((wheel > 1500) && read_wheel) {
        Serial.println(wheel_tempo);
        if (wheel_tempo < 480) {
       //   wheel_mode = &map_wheel_fast[0];
        } else wheel_mode = &map_wheel[0];
        read_wheel = 0;
      } */
   //   int read_Hothand_x = analogRead(PIN_HOTHAND_X);
   //   int read_Hothand_y = analogRead(PIN_HOTHAND_Y);
     
      accel_average_y = accel_average_y + accel_y;
      vol_average = vol_average + vol_pot;
      wheel_average = wheel_average + wheel;

      stick_average = stick_average + stick_x;
stick_average_y = stick_average_y + stick_y;
  
      
    if (ct_counter >= CONTROL_RATE) {

     stick_x = stick_average / control_counter; //actually wrong but i did all the math later already...
     stick_y = stick_average_y / (control_counter + 1);
     accel_y = accel_average_y / (control_counter);
     vol_pot = vol_average / (control_counter);
     wheel = wheel_average / (control_counter);
     
  
     stick_average = 0;
     stick_average_y = 0;
     accel_average_y = 0;
     vol_average = 0;
     
     wheel_average = 0;
  
     
    control_counter = 0;
    ct_counter = 0;
    //read positions from joystick center
    
    int bend = 0;
    if (abs(stick_x - stick_Zero_X) > 70) {
      is_Middle_stick_x = 0;
      bend = map(stick_x, 60, 2040, -8192, 8191);
      bend = constrain(bend, -8192,8191);
      

       if (abs(stick_x - stick_x_old)>1) {
        //  usbMIDI.sendPitchBend(bend, 1);
   //     if (!dub_mode) {
        
          if (!channel_Mode) {
usbMIDI.sendPitchBend(bend, 1);
          } else {
            
if (!dub_mode) usbMIDI.sendPitchBend(bend, 2 + c + CHANNEL_OFFSET);
else usbMIDI.sendPitchBend(bend, 2 + c + 4 + CHANNEL_OFFSET);

        //     if (play_channel5) {
//
// if (!dub_mode && (c != 3)) usbMIDI.sendPitchBend(bend, 9);
// else usbMIDI.sendPitchBend(bend, ADD_ON_CHANNEL);
// }
            add_bend_stick = bend;

}
        
    
       }
         
    stick_x_old = stick_x;
    } else {
      if (!is_Middle_stick_x) {
        //  usbMIDI.sendPitchBend(0, 1);
     //   if (!dub_mode) {
        
          if (!channel_Mode) {
usbMIDI.sendPitchBend(0, 1);

          } else {
if (!dub_mode)  usbMIDI.sendPitchBend(0, 2 + c + CHANNEL_OFFSET);
else usbMIDI.sendPitchBend(0, 2 + 4 + c + CHANNEL_OFFSET);
//if (play_channel5 ) {
//if (!dub_mode && (c != 3)) usbMIDI.sendPitchBend(0, 9);  
//else usbMIDI.sendPitchBend(0, ADD_ON_CHANNEL); 
//}
add_bend_stick = 0;
        }
  
        is_Middle_stick_x = 1;
      }
    }

      byte yPos;
    byte yPos2;
    if (stick_y > (stick_Zero_Y + 4)) {
      yPos2 = 0;
      yPos = map(stick_y, stick_Zero_Y+4, 2020, 0, 127);
    if (yPos >= 127) yPos = 127;
    }
    else if (stick_y < (stick_Zero_Y - 10)) { 
      yPos = 0;
      yPos2 = map(stick_y,stick_Zero_Y - 10,30, 0, 127);
    if (yPos2 >= 127) yPos2 = 127;
    } else {
      yPos = 0;
      yPos2 = 0; 
    }
if (any_Active) {
       if (yPos - y_Pos_old)  //  controllerChangeNoBlo(13, yPos);  
    y_Pos_old = yPos;
        if (yPos2 - y_Pos2_old) // controllerChangeNoBlo(14, yPos2);
    y_Pos2_old = yPos2;
} 
/*if (debugsession > 1000) {
  debugsession = 0;
  Serial.println(accel_y);
} */
    //accelerometer y
    accel_y = map(accel_y,1090,840,0,127);
   
    accel_y = constrain(accel_y,0,127); 
if (any_Active) {
  if (accel_reset) {
    controllerChangeNoBlo(3,accel_y);
    accel_reset = 0;
  }
    if (accel_y - accel_y_old) {

       controllerChangeNoBlo(3, accel_y);
       accel_reset = 0;
    }
        accel_y_old = accel_y;
} else if (!accel_reset) {
//  controllerChangeNoBlo(3,63);
  accel_reset = 1;
}


 // volume pot
       
    //accelerometer_z    
vol_pot = map(vol_pot,0,2040,1,127);
    vol_pot = constrain(vol_pot,1,127); 
    if (vol_pot - vol_pot_old) {
   // controllerChange(10, vol_pot);
    velocity = vol_pot;
    }
        vol_pot_old = vol_pot;
        


//int fsr_temp_touch = fsr_Touched[0] + fsr_Touched[1] + fsr_Touched[2] + fsr_Touched[3];
if (wheel_disable) {
  if (!wheel_off) {
//if (channel_Mode && !fsr_Touched[c])  aftertouchChange(c + 1 + CHANNEL_OFFSET, 0); //do not enable unless you want aftertouch at zero if it is at max and you change strings
   controllerChangeNoBlo(9, 0); 
   reset_wheel = 0;
   wheel_off = 1;    
  }
    
} else wheel_off = 0;
//lfo wheel  
//int wheel_full = wheel;

//debug
/* if (debug > 500) {
  wheel_max = wheel;
  debug = 0;
  Serial.println(wheel_max);      
} */
//if (wheel_on > 50) {

wheel = constrain(wheel,0,1950);
wheel = map(wheel,0,1950,0,2000);
//wheel = constrain(wheel,0,2000);
if (!wheel_disable && !reset_wheel) {
  wheel_offset = (2000 - wheel);
  reset_wheel = 1;
}

int wheel_corroffset = (wheel + wheel_offset) %2000;
int wheel_whole = map(wheel_corroffset,0,2000,0,127);
if ((wheel_whole - wheel_whole_old) && (wheel_stable < 36)) {
if (!wheel_disable && any_Active)  controllerChangeNoBlo(9, wheel_whole);
  wheel_whole_old = wheel_whole; 
}
int wheel_quarter = wheel_corroffset%500;
wheel_counter = (wheel_counter + 1) % 40;
//int wheel_midi = map_wheel[wheel%500];
int wheel_midi = *(wheel_mode + (wheel_quarter));
//int wheel_midi = map(wheel,0,2000,0,127);
wheel_array[wheel_counter] = wheel;

wheel_stable = 0;
for (int i=0; i<40; i++) {
  if (abs(wheel - wheel_array[i]) < 10) wheel_stable = wheel_stable + 1;
}
 
if ((wheel - wheel_old) && (wheel_stable < 36)) {

 if ((abs(wheel - wheel_old) > 30) && (fast_turn < 2)) {
  fast_turn = fast_turn + 1;
 } else {
if ((abs(wheel - wheel_old) < 10))  fast_turn = 0;
 //if (hothand_stable > 20) controllerChange(8, wheel_midi);
//if (!wheel_disable && any_Active) controllerChangeNoBlo(8, wheel_midi); //enable wheel sustain when lfo wheel is turned and leave on until fsr is touched again.
if (!wheel_disable && any_Active) {
if (channel_Mode)  aftertouchChange(c + 1 + CHANNEL_OFFSET, wheel_midi);
else {
if (fret_Touched[0]) aftertouchChange(1 , wheel_midi);
   if (fret_Touched[1]) aftertouchChange(2 , wheel_midi);
   if (fret_Touched[2]) aftertouchChange(3 , wheel_midi);
  if (fret_Touched[3]) aftertouchChange(4 , wheel_midi);
}
}
 }
 } 
 if ((abs(wheel - wheel_old) > 15) && (wheel_stable < 3)) {
  
  if ((abs(wheel - wheel_old) > 30) && (fast_turn < 2)) {
  fast_turn = fast_turn + 1;
 } else {
  //next line only maybe...
  if ((abs(wheel - wheel_old) < 10))  fast_turn = 0;
  if (!wheel_disable) wheel_sustain = 0;
 }
 }
 else wheel_disable = 0;

wheel_old = wheel;


//}

/* hothand...x axis sends cc8 y axis on cc 9
if (fsr_temp_touch && sustain_mode) hothand_on = 0;
if (hothand_on > 50) {
  
  

read_Hothand_x = map(read_Hothand_x,1250,800,-310,310); //was 1200 to 900
read_Hothand_x = constrain(read_Hothand_x,-310,310);
read_Hothand_x = abs(read_Hothand_x);
//read_Hothand_x = 310-read_Hothand_x;
int hothand_midi = map_hothand[read_Hothand_x];
//"debounce" analog readings, so there is less splutter on meandring values...
hothand_counter = (hothand_counter + 1) % 40;
hothand_array[hothand_counter] = hothand_midi;
  hothand_stable = 0;
for (int i=0; i<40; i++) {
  if (abs(hothand_midi - hothand_array[i]) < 4) hothand_stable = hothand_stable + 2;
  if (hothand_array[i] < 6) hothand_stable = hothand_stable + 1;
}
if (read_Hothand_x != hothand_x_old) {
  hothand_x_old = read_Hothand_x;
 if (hothand_stable < 20) controllerChange(8, hothand_midi);
}
}


read_Hothand_y = map(read_Hothand_y,1210,980,0,127);
read_Hothand_y = constrain(read_Hothand_y,0,127);

if (read_Hothand_y != hothand_y_old) {
  hothand_y_old = read_Hothand_y;
  controllerChange(9, read_Hothand_y);
}
*/
  } //else if (control_counter < CONTROL_RATE) control_counter = control_counter + 1;
  } 
if (wheel_sustain) fsr_Foot = sustain_mode;
else fsr_Foot = wheel_sustain;    
if (channel_Mode) {


 
 
   
   //  if (fret_touch) {
    if (fsr_Foot == LOW && !fsr_Foot_Touched) {
   // if (!fsr_Add_Slave_Mode) c = 3;
      attack_counter[c] = ATTACK;
    //  fsr_Vals[c] = map(fsr_Foot, fsr_Foot_Init - 450, 60, MINVELOCITY, 127);
  //  fsr_Vals[c] = 80;
      fsr_Foot_Touched = 1;
      fsr_Touched[c] = 1;
    }

    if (fsr_Foot_Touched) {
      byte c_temp = c;
       fsr_Read[0] = analogRead(fsr_Pins[0])>>2;
     
    if (fsr_Read[0] < (fsr_Init[0] - 30)) {
      fsr_Touched[old_c] = 0;
    //  fsr_Vals[old_c] = 0;
      fsr_Touched[0] = 1;
     // fsr_Vals[0] = 80;
      c = 0;
      wheel_sustain = 1;
      wheel_disable = 1;
  //    fsr_Foot_Touched = 0;

    }
      fsr_Read[1] = analogRead(fsr_Pins[1])>>2;
     
    if (fsr_Read[1] < (fsr_Init[1] - 30)) {
      fsr_Touched[old_c] = 0;
      fsr_Touched[1] = 1;
      c = 1;
     wheel_sustain = 1;
      wheel_disable = 1;
 //     fsr_Foot_Touched = 0;

    }
      fsr_Read[2] = analogRead(fsr_Pins[2])>>2;
     
    if (fsr_Read[2] < (fsr_Init[2] - 30)) {
      fsr_Touched[old_c] = 0;
      fsr_Touched[2] = 1;
      c = 2;
      wheel_sustain = 1;
      wheel_disable = 1;
 //     fsr_Foot_Touched = 0;

    }
      fsr_Read[3] = analogRead(fsr_Pins[3])>>2;
     
    if (fsr_Read[3] < (fsr_Init[3] - 30)) {
      fsr_Touched[old_c] = 0;
      fsr_Touched[3] = 1;
      c = 3;
      wheel_sustain = 1;
      wheel_disable = 1;
    //  fsr_Foot_Touched = 0;

    }
    if (c_temp != c) {
       if (fret_Touched[0]) {
        noteOff(1 + c_temp, active_Note[0], 0); 
      }
      if (fret_Touched[1]) {
        noteOff(1 + c_temp, active_Note[1], 0);
           }
      if (fret_Touched[2]) {
        noteOff(1 + c_temp, active_Note[2], 0);       
      }
      if (fret_Touched[3]) {
        noteOff(1 + c_temp, active_Note[3], 0);    
      }
    }
    }
 
    if (fsr_Foot == HIGH && fsr_Foot_Touched) {
// if (fret_touch) aftertouchChange(1 + c + CHANNEL_OFFSET, 0);
      fsr_Foot_Touched = 0;   
      fsr_Touched[c] = 0;
    } 
} else {
  
    if (fsr_Foot == LOW && !fsr_Foot_Touched) {
    
      memset(attack_counter,ATTACK,sizeof(attack_counter));
    //  fsr_Vals[0] = map(fsr_Foot, fsr_Foot_Init - 450, 60, MINVELOCITY, 127);
   /* fsr_Vals[0] = 80;
      fsr_Vals[1] = fsr_Vals[0];
      fsr_Vals[2] = fsr_Vals[0];
      fsr_Vals[3] = fsr_Vals[0]; */
      fsr_Foot_Touched = 1; 
      memset(fsr_Touched,1,sizeof(fsr_Touched));
    
    }
    if (fsr_Foot == HIGH && fsr_Foot_Touched) {
    
 
      fsr_Foot_Touched = 0;   
      memset(fsr_Touched,0,sizeof(fsr_Touched));
    }
 }
 //if (!fsr_Foot_Touched) {
fsr_Read[0] = analogRead(fsr_Pins[0])>>2;
     
    if (fsr_Read[0] < (fsr_Init[0] - 30)) {
      wheel_sustain = 1;
      wheel_disable = 1;
    }
   
    fsr_Read[1] = analogRead(fsr_Pins[1])>>2;
     
    if (fsr_Read[1] < (fsr_Init[1] - 30)) {
      wheel_sustain = 1;
      wheel_disable = 1;
    }

    fsr_Read[2] = analogRead(fsr_Pins[2])>>2;
     
    if (fsr_Read[2] < (fsr_Init[2] - 30)) {
      wheel_sustain = 1;
      wheel_disable = 1;
    }

    fsr_Read[3] = analogRead(fsr_Pins[3])>>2;
     
    if (fsr_Read[3] < (fsr_Init[3] - 30)) {
      wheel_sustain = 1;
      wheel_disable = 1;
    }

    if (fsr_Add < (fsr_Add_Init - 30)) {
      wheel_sustain = 1;
      wheel_disable = 1;
    }
//}

//on off for channel 5 playing with the others
if (channel_Mode && play_channel5 && !noteon_channel5) {
noteon_channel5 = 1;
if (string_Active[0]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOn(active_Note[0],velocity,9);
else if (dub_mode) usbMIDI.sendNoteOn(active_Note[0],velocity,ADD_ON_CHANNEL);

}
if (string_Active[1]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOn(active_Note[1],velocity,9);
else if (dub_mode) usbMIDI.sendNoteOn(active_Note[1],velocity,ADD_ON_CHANNEL);

}
if (string_Active[2]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOn(active_Note[2],velocity,9);
else if (dub_mode) usbMIDI.sendNoteOn(active_Note[2],velocity,ADD_ON_CHANNEL);

}
if (string_Active[3]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOn(active_Note[3],velocity,9);
else if (dub_mode) usbMIDI.sendNoteOn(active_Note[3],velocity,ADD_ON_CHANNEL);
}

}

if (channel_Mode && !play_channel5 && noteon_channel5) {
  noteon_channel5 = 0;
if (string_Active[0]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOff(active_Note[0],0,9);
else if (dub_mode) usbMIDI.sendNoteOff(active_Note[0],0,ADD_ON_CHANNEL);
}

if (string_Active[1]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOff(active_Note[1],0,9);
else if (dub_mode) usbMIDI.sendNoteOff(active_Note[1],0,ADD_ON_CHANNEL);
}

if (string_Active[2]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOff(active_Note[2],0,9);
else if (dub_mode) usbMIDI.sendNoteOff(active_Note[2],0,ADD_ON_CHANNEL);
}

if (string_Active[3]) {

if (!dub_mode && (c != 3)) usbMIDI.sendNoteOff(active_Note[3],0,9);
else if (dub_mode) usbMIDI.sendNoteOff(active_Note[3],0,ADD_ON_CHANNEL);
} 

}
/*if (debug > 300) {
  debug = 0;
  Serial.println(testtime);
} */
  
  }

//----CALIBRATION----//
/* Likely will only have to calibrate once. This is done by activating calibration mode and
* "plucking" each note on each string starting with the upper bound (after the 24st fret) and descending down
* to just after the 1st fret. Starts with the low E string, then the A string and then the D string.
* fret definitions are stored in EEPROM. Once it is calibrated for the voltage put out by the MIDI --> USB board
* you can just have the calibration button do something else because you probably won't need it again.
*/
//uncomment calibrate function again if you need to re-calibrate
void calibrate() {
  for (byte i=0; i<NUM_STRINGS; i++) {
    switch (i) {
      case 0:
       u8x8.drawString(0,50,"E:");
       break;
       case 1:
       u8x8.drawString(0,50,"A:");
       break;
       case 2:
       u8x8.drawString(0,50,"D:");
       break;
       case 3:
       u8x8.drawString(0,50,"G:");
       break;
    }
    
   
   // int sensorMin = 2048;
    int val;
    
      //loop through the array of fret definitions
      for (byte j=26; j>0; j--) {
      enum {BufSize=4}; // If a is short use a smaller number, eg 5 or 6 
            char buf[BufSize];
            snprintf (buf, BufSize, "%d", j-1);
        u8x8.drawString(8,50,buf);
        int response = false;
        int fsrHit = 0;
        //wait for response
        while (!response) {
        
          //read fsr val
          int fsrVal = analogRead(fsr_Pins[i])>>1;
          //get the sensor min value (highest fret) on the first round
          if (j==26) {
            enum {BufSize=4}; // If a is short use a smaller number, eg 5 or 6 
            char buf[BufSize];
            snprintf (buf, BufSize, "%d", j-1);
            u8x8.drawString(8,50,buf);
          //  int fretVal = analogRead(soft_Pot_Pins[i]);
      //      if (fretVal > sensorMax) (sensorMax = fretVal);
       
            //if the fsr is hit, register this as the definition for this fret
            if (fsrVal < (fsr_Init[i] - 180) && fsrHit == 0) {
              
              int fretVal = analogRead(soft_Pot_Pins[i])>>1;
//              sensorMin = fretVal;
              val = fretVal;
              response = true;
              fsrHit = 1;
            }
            if (fsrVal > (fsr_Init[i] - 100) && fsrHit == 1) fsrHit = 0;
          }
        
          else {
            //get the rest of the fret definitions
            //if the piezo is hit, register this as the definition for this fret
            if (fsrVal < (fsr_Init[i] - 180) && fsrHit == 0) {
              int fretVal = analogRead(soft_Pot_Pins[i])>>1;
              
              val = fretVal;
              response = true;
              fsrHit = 1;
            } 
            if (fsrVal >  (fsr_Init[i] -100) && fsrHit == 1) fsrHit = 0;
          }
        }
      
        //write to memory
    //    digitalWrite(PIN_LED, LOW);
     //   EEPROM.put(230 + j*2 + (48*i), val);
        byte byte1 = val >> 8;
  byte byte2 = val & 0xFF;
  EEPROM.write((230 + j*2 + (52*i)), byte1);
  EEPROM.write((230 + j*2 + (52*i) + 1), byte2);
  byte1 = EEPROM.read((230 + j*2 + (52*i)));
  byte2 = EEPROM.read((230 + j*2 + (52*i) + 1));
   
        fret_Defs[i][j] = (byte1 << 8) + byte2;
        Serial.println(fret_Defs[i][j]);
        delay(100);

      }
 
  }
  

}

//write default programs to eeprom, so unused slots don't output garbage values, restore defaults
//likely will only have to write defaults once
void writeDefaults() {
  for (byte i=100; i<228; i++) {
    EEPROM.write(i, 2);
  }

}


//-------------MIDI OUT FUNCTIONS-----------------//

//note-on message
inline void noteOn(byte cmd, byte pitch, byte velocity) {
  if (channel_Mode){ 
    cmd = cmd + CHANNEL_OFFSET;
    if (dub_mode) cmd = cmd + 4;
  }
  
    //kind of mpe, starting at channel 2, channel 1 is for general modulation only
  //  usbMIDI.sendNoteOn(pitch, velocity, cmd + 1);
 // if (cmd == 8) pitch = pitch + 12;
  
  usbMIDI.sendNoteOn(pitch, velocity, cmd + 1);

  if (channel_Mode && play_channel5 && (cmd != 8)) {
noteon_channel5 = 1;
//if (!dub_mode) usbMIDI.sendNoteOn(pitch+12,velocity,9);
//else usbMIDI.sendNoteOn(pitch,velocity,ADD_ON_CHANNEL);
}
}
//note off message
inline void noteOff(byte cmd, byte pitch, byte velocity) {
  if (channel_Mode){ 
    cmd = cmd + CHANNEL_OFFSET;
    if (dub_mode) cmd = cmd + 4;
  }
  // if (cmd == 8) pitch = pitch + 12;
    //kind of mpe, starting at channel 2, channel 1 is for general modulation only
    usbMIDI.sendNoteOff(pitch, velocity, cmd + 1);

  //  if (channel_Mode && noteon_channel5 && (cmd != 8)) {


//}
if (!play_channel5 && noteon_channel5) {
if (cmd != 8) {
  if (!dub_mode) usbMIDI.sendNoteOff(pitch,velocity,9);
else usbMIDI.sendNoteOff(pitch,velocity,ADD_ON_CHANNEL);
}
  noteon_channel5 = 0;
}
}
/*
inline void noteOff(byte cmd, byte pitch, byte velocity) {
  if (channel_Mode){ 
    cmd = cmd + CHANNEL_OFFSET;
    if (dub_mode) cmd = cmd + 4;
  }
   if (cmd == 8) pitch = pitch + 12;
    //kind of mpe, starting at channel 2, channel 1 is for general modulation only
    usbMIDI.sendNoteOn(pitch, 0, cmd + 1);

    if (channel_Mode && noteon_channel5 && (cmd != 8) && !dub_mode) {
usbMIDI.sendNoteOn(pitch+12,0,9);

}
if (!play_channel5 && noteon_channel5) noteon_channel5 = 0;
} */


//Sends controller change to the specified controller
inline void controllerChange(byte controller, byte value) {
   //kind of mpe, channel 1 is for general modulation only
   byte cmd;
 if (channel_Mode){ 
    cmd = c + CHANNEL_OFFSET;
    if (dub_mode) cmd = cmd + 4;
    usbMIDI.sendControlChange(controller,value,cmd + 2);
  } else {
    usbMIDI.sendControlChange(controller,value,2);
    usbMIDI.sendControlChange(controller,value,3);
    usbMIDI.sendControlChange(controller,value,4);
    usbMIDI.sendControlChange(controller,value,5);
  }
  
//if (play_channel5  && channel_Mode ) {
//if (!dub_mode && (c != 3))  usbMIDI.sendControlChange(controller,value, 9);
//else usbMIDI.sendControlChange(controller,value, ADD_ON_CHANNEL);
//}

}

inline void controllerChangeNoBlo(byte controller, byte value) {
   //kind of mpe, channel 1 is for general modulation only 

//  usbMIDI.sendControlChange(controller,value,1);
 byte cmd;
 byte old_cmd;
/* if (channel_Mode){ 
    cmd = c + CHANNEL_OFFSET;
    if (dub_mode) cmd = cmd + 4;
 if ((cmd !=6) && (controller < 4)) { 
  usbMIDI.sendControlChange(controller - 2,value,cmd + 2);
  if (cmd == 5) usbMIDI.sendControlChange(controller,value,cmd + 2);
 }
 else if (controller < 4) {
 //if (cmd !=6) usbMIDI.sendControlChange(controller - 2,value,cmd + 2);
 } */
  if (channel_Mode){ 
    cmd = c + CHANNEL_OFFSET;
    old_cmd = old_c + CHANNEL_OFFSET;
    if (dub_mode) {
      cmd = cmd + 4;
      old_cmd = old_cmd + 4;
    }
 if (cmd !=7) usbMIDI.sendControlChange(controller,value,cmd + 2);
 if (old_c != c) usbMIDI.sendControlChange(controller,value,old_cmd + 2);
 else if (controller < 5) {
 // usbMIDI.sendControlChange(controller - 2,value,cmd + 2);
 }
  } else {
    usbMIDI.sendControlChange(controller,value,2);
    usbMIDI.sendControlChange(controller,value,3);
    usbMIDI.sendControlChange(controller,value,4);
    usbMIDI.sendControlChange(controller,value,5);
  }
  
//if (play_channel5 && channel_Mode ) {
//  if (!dub_mode && (c != 3)) usbMIDI.sendControlChange(controller,value, 9);
//  else usbMIDI.sendControlChange(controller,value, ADD_ON_CHANNEL);
//}


}


inline void pitchBend(int value, byte channel) {
  if (channel_Mode) {
 if (dub_mode) {
channel = channel + 4;
 }
  
    usbMIDI.sendPitchBend(value, 2 + channel + CHANNEL_OFFSET);

//  if (play_channel5 && (channel != 3) ) {
//   if (!dub_mode)  usbMIDI.sendPitchBend(value, 9);
//   else usbMIDI.sendPitchBend(value, ADD_ON_CHANNEL);
  
//  }
 } 
}

inline void noteOnBend(byte cmd, byte pitch, byte velocity,int value, byte channel) {
   if (channel_Mode) {
  cmd = cmd + CHANNEL_OFFSET;
 if (dub_mode) {
cmd = cmd + 4;
channel = channel + 4;
 }
// if (cmd == 8) pitch = pitch + 12;
  
    usbMIDI.sendPitchBend(value, 2 + channel + CHANNEL_OFFSET);
    usbMIDI.sendNoteOn(pitch,velocity, cmd + 1);
 
  if (play_channel5 && (cmd != 8) ) {
noteon_channel5 = 1;
/*if (!dub_mode) {
  usbMIDI.sendPitchBend(value, 9);
usbMIDI.sendNoteOn(pitch+12,velocity,9);
} else {
    usbMIDI.sendPitchBend(value, ADD_ON_CHANNEL);
usbMIDI.sendNoteOn(pitch,velocity,ADD_ON_CHANNEL);
} */
}
//if (!play_channel5 && noteon_channel5) noteon_channel5 = 0;

  }
/*if (velocity) {
byte autotune = pitch % 12;
userial.write(byte(autotune));
} */
}


inline void controllerChangeChannel(byte controller, byte value, byte channel) {
    if (channel_Mode) {
      if (dub_mode) channel = channel + 4;     
     usbMIDI.sendControlChange(controller,value,channel + CHANNEL_OFFSET);

/*  if (play_channel5 && ((channel + CHANNEL_OFFSET) != 9)) {
  if (!dub_mode)  usbMIDI.sendControlChange(controller,value, 9);
  else usbMIDI.sendControlChange(controller,value, ADD_ON_CHANNEL);
  } */
  } else {
   usbMIDI.sendControlChange(controller,value,channel);
  }
}

inline void controllerAllChannels(byte controller, byte value) {

   for (int i = 2; i<14; i++) { //send panic off on all midi bass channels
  usbMIDI.sendControlChange(controller,value, i);
 }
 for (int i = 10; i<17; i++) { //send panic off on all used channels on cable 1 (for the accordion controller)
  usbMIDI.sendControlChange(controller,value, i,1);
 }
}

inline void aftertouchChange(byte cmd, int value) {
 
   //kind of mpe, starting at channel 2, channel 1 is for general modulation only
   if (dub_mode && channel_Mode) cmd = cmd + 4;
if (cmd != 7)  usbMIDI.sendAfterTouch((value >> 7)  & 0x7F, cmd + 1);
else {
    usbMIDI.sendControlChange(1,(value>>7) & 0x7F,cmd + 1);
    usbMIDI.sendControlChange(33,(value & 0x7F), cmd + 1);
 
  } 

/*if (play_channel5 && channel_Mode && (cmd != 8)) {
if (!dub_mode)  usbMIDI.sendAfterTouch((value >> 7) & 0x7F, 9);
else usbMIDI.sendAfterTouch((value >> 7) & 0x7F, ADD_ON_CHANNEL);
} */
}

//-------------------OTHER FUNCTIONS---------------//

//save settings to eeprom on cc SAVE_CC (slot is last received program change)
 void saveSettings() {
 // if (octave < 0) octave = 0;
  byte settings = (channel_Mode << 7) | (full_Legato_Mode << 6) | (fsr_Add_Slave_Mode << 5) | (bow_Mode << 4) | octave;
  EEPROM.write(save_Slot + 100, settings);
}

// load settings from eeprom on program change
void loadSettings(byte prgCh) {

  
/*  byte settings = EEPROM.read(prgCh + 100);
  if (((settings >> 7) & 1) != channel_Mode) {
     if (string_Active[0]) {
              if (!channel_Mode) old_c = 0;
        noteOff(1 + old_c, active_Note[0], 0);    
        }

       if (string_Active[1]) {
              if (!channel_Mode) old_c = 1;
        noteOff(1 + old_c, active_Note[1], 0);    
        }

       if (string_Active[2]) {
              if (!channel_Mode) old_c = 2;
        noteOff(1 + old_c, active_Note[2], 0);    
        }

        if (string_Active[3]) {
              if (!channel_Mode) old_c = 3;
        noteOff(1 + old_c, active_Note[3], 0);    
        }     
  c = 0;
  old_c = 0;
  }
  channel_Mode = !((settings >> 7) & 1);
  full_Legato_Mode = (settings >> 6) & 1;
  fsr_Add_Slave_Mode = !((settings >> 5) & 1);
  bow_Mode = (settings >> 4) & 1;
  octave = settings & 15;
  if (octave > 7) octave = 7;
  byte string_base = 12*octave + LOWEST_NOTE;
        offsets[0] = string_base; 
        offsets[1] = string_base + 5; 
        offsets[2] = string_base + 10; 
        offsets[3] = string_base + 15; */
        u8x8.drawString(11,50,"P:");
    enum {BufSize=4}; 
            char buf[BufSize];
            snprintf (buf, BufSize, "%03d", (prgCh+1));
            u8x8.drawString(13,50,buf);

        /*   if (!channel_Mode) u8x8.drawString(0,0,"MPE");
  else u8x8.drawString(0,0,"4SY");
  if (bow_Mode)  u8x8.drawString(12,0,"BOW ");
  else u8x8.drawString(12,0,"PIZZ");
  enum {BufSize2=4}; // If a is short use a smaller number, eg 5 or 6 
            char buf2[BufSize2];
            snprintf (buf2, BufSize2, "%d", octave);
        u8x8.drawString(4,50,buf2);  
        if (!fsr_Add_Slave_Mode) u8x8.drawString(7,0,"FIX");
    else u8x8.drawString(7,0,"DYN");
  */
}

void sendAccordion(byte type, byte data1, byte data2, byte channel )
{
  if (type != 0xC0) {
    usbMIDI.send(type, data1, data2, channel, 1);
   // Serial.println(type);
  }
  //handle program changes from the accordion.
 // if (type == 192) {
    if (type == 0xC0) {
    byte program = data1;
    byte channel = data2;
    save_Slot = program;
    loadSettings(program);
    


 usbMIDI.sendProgramChange(program,1);
  }
  }

// Midi functionality for trill
void sendTouch(size_t fingerNum, int touch) {
  if ((mode == 0) || (mode == 2) || (mode == 3)) {
  const auto value = linlin(touch, 0, maxFingerSize, 0, maxMidiVal);
  usbMIDI.sendControlChange(74, value, channel + fingerNum,2);

  }
  if (mode == 1) {
        const auto value = linlin(touch, 0, maxFingerSize, 0, 16383);
    send14BitMidi(fingerNum,value,cc_channel);
  }
};

void sendLocation(size_t fingerNum, int location, int masterbend) {
if (mode == 0) {
    const auto value = linlin(location, 0, maxLength, 0, maxMidiVal*2);
    int touch = abs(value-maxMidiVal);
    usbMIDI.sendAfterTouch(touch, channel + fingerNum,2);

}
if (mode == 3) {
  //pitchbend with half the range for 24 semitones on standard mpe...
  const auto value = linlin(masterbend, 0, maxLength, 0, 8192);
  int bend = value - 4096;

  usbMIDI.sendPitchBend(bend,channel + fingerNum,2);
  const auto value2 = linlin(location, 0, maxLength, 0, maxMidiVal*2);
int touch = abs(value2-maxMidiVal);
    usbMIDI.sendAfterTouch(touch, channel + fingerNum,2);
  

}
if (mode == 2) {
  //pitchbend with half the range for 24 semitones on standard mpe...
  const auto value = linlin(location, 0, maxLength, 0, 8192);
  int bend = value - 4096;

  usbMIDI.sendPitchBend(bend,channel + fingerNum,2);

}
if (mode == 1) {
    const auto value = linlin(location, 0, maxLength, 0, 16383);
    send14BitMidi(fingerNum + 8,value,cc_channel);
  }
};

void sendTrigger(size_t fingerNum, bool triggerOn) {
  const auto value = triggerOn ? maxMidiVal : 0;

if (mode == 0) { 
  if (value > 0) {

  usbMIDI.sendNoteOn(arp_Order_acc[fingerNum] + 48 + (12* (((fingerNum) / 12) + 1)), value, channel + fingerNum,2);

  } else {

  usbMIDI.sendNoteOff(arp_Order_acc[fingerNum] + 48 + (12* (((fingerNum) / 12) + 1)), value, channel + fingerNum,2);

  usbMIDI.sendPitchBend(0,channel + fingerNum,2);

  }
}
if ((mode == 3) || (mode == 2)) {
  if (value > 0) {

  usbMIDI.sendNoteOn(arp_Order_acc[fingerNum] + 48 + (12* (((fingerNum) / 12) + 1)), value, channel + fingerNum,2);
  } else {
 
  usbMIDI.sendNoteOff(arp_Order_acc[fingerNum] + 48 + (12* (((fingerNum) / 12) + 1)), value, channel + fingerNum,2);
  usbMIDI.sendPitchBend(0,channel + fingerNum,2);

  }
}
if (mode == 1) {

  usbMIDI.sendControlChange(fingerNum + 16, value, cc_channel,2);

  }
};

// Expects 14 bit values in range 0 - 16383
void send14BitMidi(int ccNum, int value, int channel) {
  // Throw away everything above 14 bits;
  // Clip values
  if (value > 16383) {
    value = 16383;
  } else if (value < 0) {
    value = 0;
  }

  // Lower 7 bits of signal
  auto lowBitVal = value & 0x7F;

  // Upper 7 bits of signal
  auto highBitVal = (value >> 7) & 0x7F;

  usbMIDI.sendControlChange(ccNum + 32, lowBitVal, channel,2);
  usbMIDI.sendControlChange(ccNum, highBitVal, channel,2);

}