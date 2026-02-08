//////////////// Bootloader @16MHz //////////////////
// Power Consumption : 20mA

#include <avr/pgmspace.h>
#include <EEPROM.h>

//#define PIN_SYNC_IN       0  // PB0 - PIN5
#define PIN_PWM_OUT       1  // PB1 - PIN6
#define PIN_LED_OUT      2  // PB2 - PIN7

#define PIN_POT             A0 // PB5 - PIN1 - RESET
#define PIN_LIGHT_SENSOR    A2 // PB4 - PIN3
#define PIN_SW_FUNCTIONS    A3 // PB3 - PIN2

#define KNOB_HYST       8 // no subir o saltea notas
#define TIMEOUT_SYNC_OUT  20 // 20ms pulse

// With R1= 47K and RV1=50KB
#define ANALOG_KNOB_MIN   665 //655    //642   // 3.1V
#define ANALOG_KNOB_MAX   1010  //1023  // 4.94V
//_________________________

// Light sensor parameters
#define LIGHT_HYST          8 // no subir o saltea notas
//_________________________


#define NOTES_TABLE_LEN 37
#define NOTES_LEN       25

#define WAVE_MODE_MONO  0
#define WAVE_MODE_5TH   1
#define WAVE_MODE_8TH   2
#define WAVE_MODE_BYTEBEAT    3
#define WAVE_MODE_LEN         4

#define QUANTIZER_SCALE_CROM  0
#define QUANTIZER_SCALE_MAJ   1
#define QUANTIZER_SCALE_MIN   2
#define QUANTIZER_SCALE_DIM   3
#define QUANTIZER_SCALE_AUG   4
#define QUANTIZER_SCALE_SUS   5
#define QUANTIZER_SCALE_HOL   6


typedef struct 
{
  unsigned int tableSize;
  unsigned int tableIndex;
  uint8_t param1;
  byte mute;
}Instrument;

// ___________________________________________________________________________________________


// ********************** Private variables **************************************************
static Instrument instruments[2];

static volatile byte divider=0;
static volatile byte flagTick=0;

static uint16_t NOTES_TABLE [NOTES_TABLE_LEN] = {307,289,272,257,243,229,216,204,193,181,172,162,153,144,136,129,121,115,108,102,96,91,86,81,77,72,68,64,61,57,54,51,48,45,43,40,38 }; //C2 - C5
//static uint16_t NOTES_TABLE [NOTES_TABLE_LEN] = {307,289,272,257,243,229,216,204,193,181,172,162,153,144,136,129,121,115,108,102,96,91,86,81,77 }; //C2 - C4

static const uint8_t TABLE_SCALE_CROM[12]={1,1,1,1,1,1,1,1,1,1,1,1};
static const uint8_t TABLE_SCALE_MAJ[12] ={1,0,1,0,1,1,0,1,0,1,0,1};
static const uint8_t TABLE_SCALE_MIN[12] ={1,0,1,1,0,1,0,1,1,0,1,0};
static const uint8_t TABLE_SCALE_AUG[12] ={1,0,0,1,1,0,0,1,1,0,0,1};
static const uint8_t TABLE_SCALE_DIM[12] ={1,0,1,1,0,1,1,0,1,1,0,1};
static const uint8_t TABLE_SCALE_SUS[12] ={1,0,1,0,0,1,0,1,0,0,1,0};
static const uint8_t TABLE_SCALE_HOLE[12]={1,0,1,0,1,0,1,0,1,0,1,0};


#define SIN_TABLE_LEN 286
static const uint8_t SIN_TABLE[SIN_TABLE_LEN] PROGMEM ={127,129,132,135,138,140,143,146,149,152,154,157,160,162,165,168,170,173,176,178,181,183,186,188,191,193,195,198,200,202,205,207,209,211,213,215,217,219,221,223,225,226,228,230,231,233,234,236,237,239,240,241,242,243,244,245,246,247,248,249,250,250,251,251,252,252,253,253,253,253,253,253,253,253,253,253,253,252,252,252,251,251,250,249,249,248,247,246,245,244,243,242,240,239,238,236,235,234,232,230,229,227,225,224,222,220,218,216,214,212,210,208,206,203,201,199,197,194,192,189,187,184,182,179,177,174,172,169,166,164,161,158,156,153,150,147,145,142,139,136,133,131,128,125,122,120,117,114,111,108,106,103,100,97,95,92,89,87,84,81,79,76,74,71,69,66,64,61,59,56,54,52,50,47,45,43,41,39,37,35,33,31,29,28,26,24,23,21,19,18,17,15,14,13,11,10,9,8,7,6,5,4,4,3,2,2,1,1,1,0,0,0,0,0,0,0,0,0,0,0,1,1,2,2,3,3,4,5,6,7,8,9,10,11,12,13,14,16,17,19,20,22,23,25,27,28,30,32,34,36,38,40,42,44,46,48,51,53,55,58,60,62,65,67,70,72,75,77,80,83,85,88,91,93,96,99,101,104,107,110,113,115,118,121,124,126};

static const uint16_t LOG_TABLE_1024[1024] PROGMEM = {0,0,103,163,205,238,265,288,307,325,340,354,367,379,390,400,410,419,427,435,443,450,457,463,470,476,481,487,492,498,503,507,512,517,521,525,529,534,537,541,545,549,552,556,559,562,566,569,572,575,578,581,584,587,589,592,595,597,600,602,605,607,610,612,614,617,619,621,623,625,628,630,632,634,636,638,640,642,644,645,647,649,651,653,655,656,658,660,661,663,665,666,668,670,671,673,674,676,677,679,680,682,683,685,686,687,689,690,692,693,694,696,697,698,700,701,702,703,705,706,707,708,710,711,712,713,714,716,717,718,719,720,721,722,723,725,726,727,728,729,730,731,732,733,734,735,736,737,738,739,740,741,742,743,744,745,746,747,748,749,750,751,751,752,753,754,755,756,757,758,759,759,760,761,762,763,764,765,765,766,767,768,769,769,770,771,772,773,773,774,775,776,777,777,778,779,780,780,781,782,783,783,784,785,785,786,787,788,788,789,790,790,791,792,793,793,794,795,795,796,797,797,798,799,799,800,801,801,802,803,803,804,804,805,806,806,807,808,808,809,809,810,811,811,812,813,813,814,814,815,816,816,817,817,818,818,819,820,820,821,821,822,822,823,824,824,825,825,826,826,827,827,828,829,829,830,830,831,831,832,832,833,833,834,834,835,835,836,836,837,837,838,838,839,839,840,840,841,841,842,842,843,843,844,844,845,845,846,846,847,847,848,848,849,849,850,850,851,851,851,852,852,853,853,854,854,855,855,856,856,856,857,857,858,858,859,859,860,860,860,861,861,862,862,863,863,863,864,864,865,865,866,866,866,867,867,868,868,869,869,869,870,870,871,871,871,872,872,873,873,873,874,874,875,875,875,876,876,877,877,877,878,878,878,879,879,880,880,880,881,881,882,882,882,883,883,883,884,884,885,885,885,886,886,886,887,887,887,888,888,889,889,889,890,890,890,891,891,891,892,892,892,893,893,893,894,894,895,895,895,896,896,896,897,897,897,898,898,898,899,899,899,900,900,900,901,901,901,902,902,902,903,903,903,904,904,904,905,905,905,906,906,906,906,907,907,907,908,908,908,909,909,909,910,910,910,911,911,911,911,912,912,912,913,913,913,914,914,914,915,915,915,915,916,916,916,917,917,917,918,918,918,918,919,919,919,920,920,920,920,921,921,921,922,922,922,922,923,923,923,924,924,924,924,925,925,925,926,926,926,926,927,927,927,928,928,928,928,929,929,929,929,930,930,930,931,931,931,931,932,932,932,932,933,933,933,933,934,934,934,935,935,935,935,936,936,936,936,937,937,937,937,938,938,938,938,939,939,939,939,940,940,940,940,941,941,941,942,942,942,942,943,943,943,943,944,944,944,944,944,945,945,945,945,946,946,946,946,947,947,947,947,948,948,948,948,949,949,949,949,950,950,950,950,951,951,951,951,951,952,952,952,952,953,953,953,953,954,954,954,954,954,955,955,955,955,956,956,956,956,957,957,957,957,957,958,958,958,958,959,959,959,959,959,960,960,960,960,961,961,961,961,961,962,962,962,962,963,963,963,963,963,964,964,964,964,965,965,965,965,965,966,966,966,966,966,967,967,967,967,967,968,968,968,968,969,969,969,969,969,970,970,970,970,970,971,971,971,971,971,972,972,972,972,972,973,973,973,973,973,974,974,974,974,974,975,975,975,975,975,976,976,976,976,976,977,977,977,977,977,978,978,978,978,978,979,979,979,979,979,980,980,980,980,980,981,981,981,981,981,982,982,982,982,982,983,983,983,983,983,983,984,984,984,984,984,985,985,985,985,985,986,986,986,986,986,986,987,987,987,987,987,988,988,988,988,988,988,989,989,989,989,989,990,990,990,990,990,990,991,991,991,991,991,992,992,992,992,992,992,993,993,993,993,993,994,994,994,994,994,994,995,995,995,995,995,995,996,996,996,996,996,997,997,997,997,997,997,998,998,998,998,998,998,999,999,999,999,999,999,1000,1000,1000,1000,1000,1000,1001,1001,1001,1001,1001,1001,1002,1002,1002,1002,1002,1002,1003,1003,1003,1003,1003,1003,1004,1004,1004,1004,1004,1004,1005,1005,1005,1005,1005,1005,1006,1006,1006,1006,1006,1006,1007,1007,1007,1007,1007,1007,1008,1008,1008,1008,1008,1008,1008,1009,1009,1009,1009,1009,1009,1010,1010,1010,1010,1010,1010,1011,1011,1011,1011,1011,1011,1011,1012,1012,1012,1012,1012,1012,1013,1013,1013,1013,1013,1013,1014,1014,1014,1014,1014,1014,1014,1015,1015,1015,1015,1015,1015,1015,1016,1016,1016,1016,1016,1016,1017,1017,1017,1017,1017,1017,1017,1018,1018,1018,1018,1018,1018,1019,1019,1019,1019,1019,1019,1019,1020,1020,1020,1020,1020,1020,1020,1021,1021,1021,1021,1021,1021,1021,1022,1022,1022,1022,1022,1022,1022,1023,1023,1023,1023,1023,1023,1023};

static byte timeoutSyncOut=0;
static byte flagBtn0;
static byte flagBtn1;
static byte flagBtn2;
static byte flagBtn3;

static int calValueMinNote=100;
static volatile uint8_t waveMode=WAVE_MODE_MONO;
static uint8_t scale=QUANTIZER_SCALE_CROM;
static uint8_t rootNote=0;
static uint8_t rootNote0=-1;

static volatile uint8_t lfoDivider=0;
static volatile uint16_t lfoIndex=0;
static volatile int lfoValue=0;
static volatile int lfoDepth=0;
static volatile uint8_t squareHiValue=0;
static volatile uint8_t squareLoValue=0;
static volatile uint8_t currentByteBeat=0;

static uint8_t skipBtn=0;

static volatile uint8_t flagReloadNotePending[2]={0,0};
static volatile unsigned int instrumentsPendingPeriod[2];

static uint8_t pwmValue;

//LFO for led
#define ACCUMULATOR_STEPS   64
uint16_t increment=5;
uint16_t position=0;
uint16_t accumulator=0;
//___________

static volatile uint8_t modeSensorOff=0;
static int calValueMinMod = 0;

// ********************** Private functions **************************************************
static void frontPanelManager(void);
void setNote(int lightValue);
uint8_t quantize(uint8_t noteIndex,uint8_t scale, uint8_t rootNote,uint8_t notesTableLen);
void nextWaveMode(void);
static void pwmForLed(void);
// ___________________________________________________________________________________________



void setup() 
{
  // *********** Hardware setup ***************************************************************
  //pinMode(PIN_SYNC_IN, OUTPUT); // SYNC IN
  pinMode(PIN_LED_OUT, OUTPUT); // SYNC OUT  
  // Enable 64 MHz PLL and use as source for Timer1
  PLLCSR = 1 << PCKE | 1 << PLLE;
  // Set up Timer/Counter1 for PWM output
  TIMSK = 0;                                          // Timer interrupts OFF
  TCCR1 = 1 << PWM1A | 2 << COM1A0 | 1 << CS10;       // PWM OCR1A, clear on match, 1:1 prescale
  pinMode(PIN_PWM_OUT, OUTPUT);  // PWM OUT                                // Enable PWM output pin
  // Set up Timer/Counter0 interrupt to output samples.
  TCCR0A = 3 << WGM00;                                // Fast PWM
  TCCR0B = 1 << WGM02 | 2 << CS00;                    // 1/8 prescale
  TIMSK = 1 << OCIE0A;                                // Enable compare match, disable overflow
  OCR0A = 100;  // 20Khz                              // Sample rate
  //____________________________________________________________________________________________


 // inicializacion de instrumentos (esta escrito asi para que entre)
  cli();
  unsigned int i;
  for(i=0; i<2;i++)
  {
    instruments[i].tableIndex=0;
    instruments[i].mute = 0;
    instruments[i].tableSize = NOTES_TABLE[0]; 
    instruments[i].tableSize = NOTES_TABLE[0+5]; 
  }
  sei();
  //__________________________________________________________________

  // chequeo de inicio con btn0 presionado, para entrar en modo sensofOff
  unsigned int v = analogRead(PIN_SW_FUNCTIONS);
  if(v<255)
  {  
      int counter=500;
      while(counter>0) 
      {
          if(flagTick)
          {
              flagTick=0;
              counter--;
          }
      }
      v = analogRead(PIN_SW_FUNCTIONS);
      if(v<255)
      {
          // si comence con el boton presionado, cambio a modo sensor off
          modeSensorOff=1;
      }
      while(analogRead(PIN_SW_FUNCTIONS)<895); // espero que se libere el boton
  }
  //_______________________________________________________________________
 
}

void loop() 
{        
      if(flagTick)
      {
          flagTick=0;
          // Tick!
          frontPanelManager();

          //LFO for LED
          pwmValue = pgm_read_byte_near(SIN_TABLE + position )/2;
          accumulator += increment;
          position += accumulator / ACCUMULATOR_STEPS;
          accumulator = accumulator % ACCUMULATOR_STEPS;
          position = position % SIN_TABLE_LEN;
          //___________
      
      }
      pwmForLed();
}

#define PWM_PERIOD    128
static void pwmForLed(void)
{
  static uint8_t pwmCounter=0;
  
    //PWM output
    pwmCounter++;
    if(pwmCounter>pwmValue)
    {
        digitalWrite(PIN_LED_OUT,0);
    }
    else
    {
        digitalWrite(PIN_LED_OUT,1);
    }
    
    if(pwmCounter>PWM_PERIOD)
    {
        pwmCounter=0;
    }
  
}

static void frontPanelManager(void)
{
   static byte flagBtnPressed=0;
   static int knobValuePrev=0;
   static int knobValue0=0;
   
   static int lightValuePrev=0;
   static int lightValue0=0;
    
   // ********** Knob ***********************************************************
   int knobValue = analogRead(PIN_POT);
  
   // LPF for knob
   knobValue = (knobValue0 + knobValue)>>1;
   knobValue0 = knobValue;
   //_____________
   
   if( (knobValue > (knobValuePrev+KNOB_HYST)) || (knobValue < (knobValuePrev-KNOB_HYST)) )
   {
      // knob changed
      knobValuePrev = knobValue;

     if(knobValue> ANALOG_KNOB_MAX)
        knobValue = ANALOG_KNOB_MAX;
     else if(knobValue<ANALOG_KNOB_MIN)
        knobValue = ANALOG_KNOB_MIN;

     if(flagBtn0) // LFO DEPTH
     {
            lfoDepth = map(knobValue, ANALOG_KNOB_MIN, ANALOG_KNOB_MAX, 0, 32);   
            skipBtn=1; // skip btn function without knob
     }
     else if(flagBtn1) // LED PWM FREQ
     {
            increment = map(knobValue, ANALOG_KNOB_MIN, ANALOG_KNOB_MAX, 10, 250);
            skipBtn=1; // skip btn function without knob   
     }
     else if(flagBtn2) // FREE
     {
            skipBtn=1; // skip btn function without knob
     }
     else if(flagBtn3) // CALIBRATION
     {
        if(modeSensorOff)      
        {
            calValueMinMod =  map(knobValue, ANALOG_KNOB_MIN, ANALOG_KNOB_MAX, 896, 128);   
        }
        else 
        {
           calValueMinNote =  map(knobValue, ANALOG_KNOB_MIN, ANALOG_KNOB_MAX, 896, 128);   
           setNote(lightValuePrev); 
        }
        skipBtn=1; // skip btn function without knob
     }
     else
     {
        // solo muevo pote, sin boton apretado
        if(modeSensorOff)      
        {
          calValueMinNote=0;
          lightValuePrev = knobValue;
          setNote(knobValue);
        }        
     }
   }
      


  // ********** Buttons ***********************************************************
  unsigned int v = analogRead(PIN_SW_FUNCTIONS);
  if(v<255)
  {     
      // LFO DEPTH 
      flagBtn0=1;
      flagBtn1=0;
      flagBtn2=0;
      flagBtn3=0; 
  }
  else if(v<596)
  {
      // SCALE
      flagBtn0=0;
      flagBtn1=1;
      flagBtn2=0;
      //flagBtn3=0; //no lo pongo en 0, para poder hacer 3+1         
  }
  else if(v<724)
  {
      // ROOT NOTE
      flagBtn0=0;
      flagBtn1=0;
      flagBtn2=1;
      //flagBtn3=0; //no lo pongo en 0, para poder hacer 3+2
  }
  else if(v<895)
  {
      // CALIBRATION
      flagBtn0=0;
      //flagBtn1=0;
      //flagBtn2=0;             
      flagBtn3=1;    
  }
  else
  {
      if(flagBtn0==1 && skipBtn==0)
      {
          // Change wave type
          nextWaveMode();
          setNote(lightValuePrev);
      }
      if(flagBtn1==1 && skipBtn==0 && flagBtn3==0)
      {
          if(waveMode==WAVE_MODE_BYTEBEAT){
            // Change bytebeat algo
            currentByteBeat++;
            if(currentByteBeat>2)
              currentByteBeat=0;
          }
          else {
            // Change scale
            scale++;
            if(scale>6)
                scale=0;
            setNote(lightValuePrev);
          }
      }
      if(flagBtn1==1 && skipBtn==0 && flagBtn3==1)
      {
        if(waveMode==WAVE_MODE_BYTEBEAT) 
        {
              // bytebeat mode reset
              currentByteBeat=0;
        }
        else 
        {
            // Scale reset
            scale=0;
            setNote(lightValuePrev);
        }
      }
      if(flagBtn2==1 && skipBtn==0 && flagBtn3==0)
      {
          // Change root note
          rootNote++;
          if(rootNote>11)
              rootNote=0;
          setNote(lightValuePrev);
      }      
      if(flagBtn2==1 && skipBtn==0 && flagBtn3==1)
      {
          // Root note reset
          rootNote=0;
          setNote(lightValuePrev);
      }      
      
      
      
      // IDLE
      flagBtn0=0;
      flagBtn1=0;
      flagBtn2=0;
      flagBtn3=0; 
      skipBtn=0;       
  }

  

  int lightValue; 
  if(modeSensorOff==0)      
  {
      lightValue = analogRead(PIN_LIGHT_SENSOR);
      lightValue = pgm_read_word(LOG_TABLE_1024 + lightValue);  
      // LPF for knob
      lightValue = (lightValue0 + lightValue)>>1;
      lightValue0 = lightValue;
      //_____________   
      if( (lightValue > (lightValuePrev+LIGHT_HYST)) || (lightValue < (lightValuePrev-LIGHT_HYST)) )
      {
        // light value changed
        lightValuePrev = lightValue;
        setNote(lightValue);
      }      
  }
  else
  {
      // el sensor modula la amplitud
      lightValue = analogRead(PIN_LIGHT_SENSOR);
      lightValue = pgm_read_word(LOG_TABLE_1024 + lightValue);
      lightValue = lightValue - calValueMinMod;
      if(lightValue<0)
        lightValue=0;
      if(lightValue>1023)
        lightValue=1023;
      
      squareHiValue = 64 + map(lightValue, 0, 1023 - calValueMinNote,0, 63);
      squareLoValue = 64 - map(lightValue, 0, 1023 - calValueMinNote,0, 63);      
  }
   
}


void setNote(int lightValue)
{
    lightValue = lightValue - calValueMinNote;
    if(lightValue<60)
    {
        // mute  ON
        instruments[0].mute=1;
        instruments[1].mute=1;      
    }
    else
    {   
        int maxVal;
        int minVal;
        if(modeSensorOff==0)      
        {
            maxVal = 1023 - calValueMinNote;
            minVal = 60;
        }
        else
        {
            // lightValue de ANALOG_KNOB_MIN a  ANALOG_KNOB_MAX
            minVal = ANALOG_KNOB_MIN;
            maxVal = ANALOG_KNOB_MAX;
        }

        switch(waveMode)
        {
            case WAVE_MODE_MONO:
            {
                uint8_t noteIndex = map(lightValue, minVal, maxVal,0, NOTES_LEN-1);
                noteIndex = quantize(noteIndex,scale,rootNote,NOTES_LEN);
                instrumentsPendingPeriod[0] = NOTES_TABLE[noteIndex];
                flagReloadNotePending[0]=1;
                instruments[1].mute=1; //only use instrument 0
                break;
            }
            case WAVE_MODE_5TH:
            {
                uint8_t noteIndex = map(lightValue, minVal, maxVal,0, NOTES_LEN-1);
                noteIndex = quantize(noteIndex,scale,rootNote,NOTES_LEN);
                
                instrumentsPendingPeriod[0] = NOTES_TABLE[noteIndex];
                instrumentsPendingPeriod[1] = NOTES_TABLE[noteIndex+7];
                cli();   
                flagReloadNotePending[0]=1;
                flagReloadNotePending[1]=1;
                sei();
                break;
            }
            case WAVE_MODE_8TH:
            {
                uint8_t noteIndex = map(lightValue, minVal, maxVal,0, NOTES_LEN-1);
                noteIndex = quantize(noteIndex,scale,rootNote,NOTES_LEN);
                instrumentsPendingPeriod[0] = NOTES_TABLE[noteIndex];
                instrumentsPendingPeriod[1] = NOTES_TABLE[noteIndex+12]; // NOTES_LEN +12 es menor a NOTES_TABLE_LEN
                cli();   
                flagReloadNotePending[0]=1;
                flagReloadNotePending[1]=1;
                sei();                
                break;
            }     
            case WAVE_MODE_BYTEBEAT:
            {
                instruments[0].param1=lightValue; 
                break;     
            }
        }

        
        
        // mute OFF   
        instruments[0].mute=0;
        if(waveMode!= WAVE_MODE_MONO)
          instruments[1].mute=0;  
    }
}


uint8_t quantize(uint8_t noteIndex,uint8_t scale, uint8_t rootNote,uint8_t notesTableLen)
{
    int i;
    int lastValidIndex=-1;
    uint8_t flagOut=0;
    uint8_t scaleTableIndex;
    for(i=noteIndex; i<notesTableLen;i++)
    {
        if(i>=rootNote)
            scaleTableIndex = (i - rootNote)%12;
        else
            scaleTableIndex = ( (i+12) - rootNote )%12;
      
        switch(scale)
        {
          case QUANTIZER_SCALE_CROM:
          {
            if(TABLE_SCALE_CROM[scaleTableIndex]==1)
            {
                lastValidIndex=i;
                flagOut=1;
            }
            break;
          }
          case QUANTIZER_SCALE_MAJ:
          {
            if(TABLE_SCALE_MAJ[scaleTableIndex]==1)
            {
                lastValidIndex=i;
                flagOut=1;
            }
            break;
          }
          case QUANTIZER_SCALE_MIN:
          {
            if(TABLE_SCALE_MIN[scaleTableIndex]==1)
            {
                lastValidIndex=i;
                flagOut=1;
            }
            break;
          }
          case QUANTIZER_SCALE_AUG:
          {
            if(TABLE_SCALE_AUG[scaleTableIndex]==1)
            {
                lastValidIndex=i;
                flagOut=1;
            }
            break;
          }
          case QUANTIZER_SCALE_DIM:
          {
            if(TABLE_SCALE_DIM[scaleTableIndex]==1)
            {
                lastValidIndex=i;
                flagOut=1;
            }
            break;
          }
          case QUANTIZER_SCALE_SUS:
          {
            if(TABLE_SCALE_SUS[scaleTableIndex]==1)
            {
                lastValidIndex=i;
                flagOut=1;
            }
            break;
          }
          case QUANTIZER_SCALE_HOL:
          {
            if(TABLE_SCALE_HOLE[scaleTableIndex]==1)
            {
                lastValidIndex=i;
                flagOut=1;
            }
            break;
          }
        }
        if(flagOut)
          break;
    }
    // en i me quedo el indice del array que tiene el pitch quantizado
    if(i>=0)
    {
      if(i==notesTableLen)
      {
        if(lastValidIndex!=-1)
          return lastValidIndex;
        else
          return notesTableLen-1;
      }
      else
        return i;
    }
    else
      return 0;    
}


void nextWaveMode(void)
{
    if( (waveMode+1) >=WAVE_MODE_LEN)
      waveMode=0;
    else
      waveMode++;                  
}

// **************************** Timer Interrupt ***************************************************
ISR(TIMER0_COMPA_vect) {

  unsigned int temp=0;
  byte i;

  if(waveMode==WAVE_MODE_BYTEBEAT)
  {
      if(instruments[0].mute==0)
      { 
        uint8_t t= instruments[0].tableIndex;
        uint8_t param1 = instruments[0].param1;
        uint8_t temp2;
        switch(currentByteBeat)
        {
            case 0:
            {
                    int t2=instruments[0].tableIndex;
                    int param2=param1;
                    temp2 = ((t2 >> 8) & param2) * t2;
                    break;
            }
            case 1:{
                    //temp2 =  ((2 * (t & 1) - 1) * t * param1) - (t >> (1 + param1 / 256));  // 20uS    // MEDIOS 
                    int t2=instruments[0].tableIndex;
                    int param2=param1>>1;
                    temp2 = ((t2 >> 4) & param2) * t2;                    
                    break;
            }

            case 2:{
                    temp2 = (t*param1*(t%128 >= 64) | (-t*(param1>>1)-1)*(t%128 < 64) ) + t/64; // 58uS(int)  20us(uint8)  // GRAVES  
                    break;
            }
        }                    

         byte env = squareHiValue;
         if(modeSensorOff)
         {
            env = env-48;
         }
        // 18uS              
        temp2 = (uint8_t)temp2;
        temp2 = ((temp2 >>2)*env)/64;  
              
        temp+=temp2;
        instruments[0].tableIndex++;
      }
  }
  else
  {

      for(i=0; i<2;i++)
      {
          if(instruments[i].mute==0)
          {        
              // Use squeare wave, tableIndex sets current freq.         
              // Generate square wave (32 pk to pk)
              if(instruments[i].tableIndex < (instruments[i].tableSize>>1) ) 
                  temp+=squareLoValue; //16;
              else
                  temp+=squareHiValue; //48;
      
              instruments[i].tableIndex++;
              if(instruments[i].tableIndex>=instruments[i].tableSize){
                  instruments[i].tableIndex=0;
                  if(flagReloadNotePending[i])
                  {
                      flagReloadNotePending[i]=0;
                      instruments[i].tableSize=instrumentsPendingPeriod[i];
                  }
              }
          }
          else
            temp+=64;    
      }
  }  
  OCR1A = temp;
  

  divider++;
  if(divider==20)
  {
      divider=0;
      flagTick=1;
  }

  if(modeSensorOff==0)
  {
      //LFO
      lfoDivider++;
      if(lfoDivider>=10)
      {
        // 0.5ms
        lfoDivider=0;
        
        lfoIndex++;
        if(lfoIndex>=SIN_TABLE_LEN)
          lfoIndex=0;
          
          lfoValue = ((int)pgm_read_byte(SIN_TABLE + lfoIndex)) -127;  // from -128 to +127
          int lfoComputedValue = (lfoValue*lfoDepth)/256;  // lfoDepth from 0 to 32
          lfoComputedValue+=32;
          squareHiValue = 64 + lfoComputedValue;
          squareLoValue = 64 - lfoComputedValue;
      }
      //____
  }

  
}
//____________________________________________________________________________________________________
