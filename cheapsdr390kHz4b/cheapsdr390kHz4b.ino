//prilagojen na esp32 dev module in aliexdisplay z IL.... driverjem z8500
//ver01 adapted to 390k sampling and 12 for downsampling-decimatioin
// ver01a koeff. prvega filtra generiran v gnu octave filtri znizani tabi na 128 in 256
// Ver02 ojačanje smetra in fft numb na 1024 in fft stolpci 5x manjši
// Ver02a samo obrnjen oscilator in zato tudi USB v - in LSB v +
// Ver03 dodam Si 5351
// Ver03a sprememba freq preko touch in skaliranje barve waterfall in calibrate si5351 v 25002325
// Prilagojen na Arduino SDK 2.0.17 in decimation z 64 taps
// Ver04 uvedem peak down pri izrisu spektra
// Ver04b change priorities


// mck pin has to be 0 I think?
#include <Arduino.h>
//#include "esp_task_wdt.h"
#include <TFT_eSPI.h>
#include <SPI.h>
#include <XPT2046_Touchscreen.h>
#include <esp_dsp.h>
#include <driver/i2s.h>
//#include "DacESP32.h"
#include <driver/adc.h>
#include <driver/dac.h>
#include <soc/syscon_reg.h>
#include "esp_adc_cal.h"
#include "arduinoFFT.h"
//#include <include/esp_intr_types.h>
#include "serialcommand.h"
#include "si5351.h"
#include "Wire.h"
#include "functions.hpp"
//#include "waterfall.h"
/*LGFX lcd;
LGFX_Sprite sp;
LGFX_Sprite sprites[2];*/
TFT_eSPI tft = TFT_eSPI();
//TFT_eSprite sprite = TFT_eSprite(&tft);
//TFT_eSprite sprite1 = TFT_eSprite(&tft);
TFT_eSprite needle = TFT_eSprite(&tft);  //kazalec
//TFT_eSprite sp = TFT_eSprite(&tft);
TFT_eSprite sprites0 = TFT_eSprite(&tft);  //skala S metra
TFT_eSprite sprites1 = TFT_eSprite(&tft);  //FFT specter graph
TFT_eSprite spritesw = TFT_eSprite(&tft);  //Waterflow graph

bool flip;
int sprite_height;

/*#define fsample 48000
#define DOWN_SAMPLE 6
#define BLOCK_SAMPLES (DOWN_SAMPLE*16)*/
#define ADC_CHANNEL    ADC1_CHANNEL_7  // GPIO35

// The CYD touch uses some non default
// SPI pins
#define XPT2046_IRQ 36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK 25
#define XPT2046_CS 33
// - - - - ---waterfall
#define WF_WIDTH  256   // Width of the TFT display
#define WF_HEIGHT 58    // Number of lines for the waterfall
#define LINE_HEIGHT 1    // Height of each line (1 pixel)
#define UPDATE_INTERVAL 50  // Update interval in milliseconds
// ----------------------------
// flags
int f_MODE = LSB; //0 je USB ne dela na kiwisdr ker je nad 6khz oz.več kot bw 12kHz
int frequency = 7123000; //receiving frequency
int fstep = 1000; //default for 1kHz step
bool TXEN = false;
volatile int MUTE_Timer = 0;  //bilo je 300
volatile float G_adj = 1.0;

// NCO parameters za LO
float LO_freq = 65550.0f; //65000.0f;   // center IF (Fs/8 equivalent)
float phase = 0.0f;

const float TWO_PIM = 6.283185307179586f;
float phaseInc = TWO_PIM * LO_freq / fsample;

//buffers
int rxbuf[INPUT_BLOCK*2], txbuf[INPUT_BLOCK*2];
float Lch_in[INPUT_BLOCK], Rch_in[INPUT_BLOCK];
float Rch_out[INPUT_BLOCK]; //Lch_out[INPUT_BLOCK], 
float RXsig[DSP_OUT_BLOCK], I_RXsig[INPUT_BLOCK], Q_RXsig[INPUT_BLOCK];
float I_dec[INPUT_BLOCK];
float Q_dec[INPUT_BLOCK];
//#define N  INPUT_BLOCK / DOWN_SAMPLE // je 32
//float I_DSP[DSP_BLOCK];
//float Q_DSP[DSP_BLOCK];
//volatile int dspPtr = 0; 
float I_RXsig0[DSP_OUT_BLOCK],  I_RXsig1[DSP_OUT_BLOCK];
float Q_RXsig0[DSP_OUT_BLOCK],  Q_RXsig1[DSP_OUT_BLOCK];

//#include "filter_coeffs/TX_DECIMATION_LPF.h"
#include "filter_coeffs/RX_DECIMATION_LPF.h"
// Ndec
#include "filter_coeffs/CPLX_BPF.h"
#include "filter_coeffs/AM_LPF.h"
// ------------------------------------------------------------------
// FIR Decimator
// ------------------------------------------------------------------

float decDelayI[Ndec];
float decDelayQ[Ndec];

int decPos = 0;


fir_f32_t  RXfir_decRe, RXfir_decIm; 

float z_RXdecRe[Ndec], z_RXdecIm[Ndec]; 
//fir_f32_t  RXfir_decRe, RXfir_decIm; 

//#include "filter_coeffs/CPLX_BPF.h"
//#include "filter_coeffs/AM_LPF.h"
// Ncmplx
float RX_CPLX_coeffs_Re[Ncmplx];
float RX_CPLX_coeffs_Im[Ncmplx];

float z_firRe[Ncmplx], z_firIm[Ncmplx];
float z_firRe0[Ncmplx], z_firIm0[Ncmplx];
float z_firRe1[Ncmplx], z_firIm1[Ncmplx];
//fir_f32_t TXfirRe, TXfirIm;
fir_f32_t RXfirRe, RXfirIm;
fir_f32_t AMfirRe0, AMfirIm0;
fir_f32_t AMfirRe1, AMfirIm1;

//#include "filter_coeffs/TX_IIR_LPF.h"
#include "filter_coeffs/RX_IIR_LPF.h"
float z_IIR0[2], z_IIR1[2], z_IIR2[2], z_IIR3[2];
float z_IIR4[2], z_IIR5[2], z_IIR6[2], z_IIR7[2];

// Anti-aliasing Filter
//float IIR_coeff0[5], IIR_coeff1[5], IIR_coeff2[5], IIR_coeff3[5]; // Filter coefficients
//float z_IIR0[2], z_IIR1[2], z_IIR2[2], z_IIR3[2];

// 8th IIR Elliptic LPF, currently basic LOWpass
// fs=120000[Hz] curr 24000
// fc=4000[Hz]  curr 3000 kjer se zalomi za 3 db
// Ripple=1[dB]  gain 1
// Att=75[dB]
// 
//      b0 + b1*Z^(-1) + b2*z^(-2)  
// H(z)=--------------------------- 
//       1 + a1*z^(-1) + a2*z^(-2)  
// 
// {b0, b1, b2, a1, a2}
/*float IIR_coeff0[] =     //ti so poenostavljeni moji
{0.2268, 0.3524, 0.2268, -0.9852, 0.9669};
//{1.210353e-01,-1.409491e-01,1.210353e-01,-1.906036e+00,9.109775e-01};
float IIR_coeff1[] =
{0.2268, 0.030746, 0.2268,-1.0666, 0.8813};
//{1.210353e-01,-2.243643e-01,1.210353e-01,-1.920104e+00,9.406306e-01};
float IIR_coeff2[] =
{0.2268, -0.1055, 0.2268, -1.2631, 0.7458};
//{1.210353e-01,-2.322834e-01,1.210353e-01,-1.935575e+00,9.713549e-01};
float IIR_coeff3[] =
{0.2268, -0.1480, 0.2268, -1.4837, 0.6044};
//{1.210353e-01,-2.340555e-01,1.210353e-01,-1.948522e+00,9.919457e-01};
float z_IIR0[2], z_IIR1[2], z_IIR2[2], z_IIR3[2];*/
float zRe=0.0f, zIm=0.0f, zDC=0.0f, zPH=0.0f;
float zMET=0.0f, zAGC=0.0f, zN=0.0f, zRX=0.0f;
float g_lim=0;

float offsetdc = 1.998e9f; //2.001e9f;
//#define offsetdc 1.468e9
//float offsetdc = 1.468e9f;
// 24kHz or 6kHz Local OSC.
//#define N_LO 6 //8 //4
#define SQRT2_2 0.70710678f
#define N_LO 6
const float LO_I[N_LO] =
{
     1.0f,
     0.5f,
    -0.5f,
    -1.0f,
    -0.5f,
     0.5f
};

const float LO_Q[N_LO] =
{
     0.0f,
    -0.8660254f,
    -0.8660254f,
     0.0f,
     0.8660254f,
     0.8660254f
};

//int pt_LO = 0;
//float LO_I[N_LO]={1.0f,SQRT2_2,0.0f,-SQRT2_2,-1.0f,-SQRT2_2,0.0f,SQRT2_2};
//float LO_Q[N_LO]={0.0f,-SQRT2_2,-1.0f,-SQRT2_2,0.0f,SQRT2_2,1.0f,SQRT2_2};
//float LO_I[N_LO]={1,0.707,0,-0.707,-1,-0.707,0,0.707}; //{1.0f, 0, -1.0f, 0};
//float LO_Q[N_LO]={0,-0.707,-1,-0.707,0,0.707,1,0.707}; //{0, -1.0f, 0, 1.0f};
int pt_LO = 0;
int indoff = 0;  //reverse orig or forward audio to hear difference live

// for Si5351
uint Lofrequ = 7123000;
//float dat[Nfft*2];
//float wf[Nfft];
//float pow_sp[Nfft];

//za DAC output
//unsigned int AFfreq = 1000;

//Ring Buffer
#define Ring_Buf_Size (Nfft+256)
//volatile float fftdat[Ring_Buf_Size];
//volatile int Aubuf[Ring_Buf_Size];  //used it for audio DAC output  used only 2*BLOCKSAMPLES
volatile int pt_Au = 0;
#define AUDIO_FIFO_SIZE 2048        // must be power of 2

volatile int16_t audioRead  = 0;
volatile int16_t audioWrite = 0;

int8_t audioFifo[AUDIO_FIFO_SIZE];

volatile uint32_t fifoUnderruns = 0;
volatile uint32_t fifoOverruns  = 0;
//volatile float d_Rch[Ring_Buf_Size];
volatile float Spectrum[Ring_Buf_Size];
volatile int pt_Sp = 0;
volatile float Level[Ring_Buf_Size];
volatile int pt_Lvl = 0;
unsigned long now = 0;
volatile unsigned long diff = 0;
//float wind[Nfft];
//float x1[Nfft];
//volatile float x2[Nfft];
/*volatile float d_Rchcopy[Ring_Buf_Size];
volatile float everaging;
volatile float everage;
volatile int neweverage = 0;*/
//volatile int newring = 0;
volatile int pt = 0;
//volatile int printing = 0;
volatile int index1 = 0;
volatile int uout = 128;
volatile int corenr;
volatile int filled = 0;

float glasnost = 0.1f;
//work
float *tmpRe;
float *tmpIm;
TaskHandle_t H_Task[2];

void setLO(float freq)
{
    LO_freq = freq;

    phaseInc = 2.0f * PI * LO_freq / fsample;
    //oscCos = cosf(phaseInc);
    //oscSin = sinf(phaseInc);
}

void FIRDecimate(float *inI,
                 float *inQ,
                 float *outI,
                 float *outQ,
                 int inSamples)
{
    int out = 0;

    for (int n = 0; n < inSamples; n++)
    {
        // Put newest sample into circular delay line

        decDelayI[decPos] = inI[n];
        decDelayQ[decPos] = inQ[n];

        // Every 12th input sample compute one output

        if ((n % DOWN_SAMPLE) == (DOWN_SAMPLE - 1))
        {
            float accI = 0.0f;
            float accQ = 0.0f;

            int p = decPos;

            for (int k = 0; k < Ndec; k++)
            {
                accI += RX_DEC_FIR_coeffs[k] * decDelayI[p];
                accQ += RX_DEC_FIR_coeffs[k] * decDelayQ[p];

                p--;
                if (p < 0)
                    p = Ndec - 1;
            }

            outI[out] = accI;
            outQ[out] = accQ;

            out++;
        }

        decPos++;
        if (decPos >= Ndec)
            decPos = 0;
    }
}

void processSDR(float *I, float *Q, int N)
{ // Entire AM/SSB/FM processing goes here
    float Re, Im;
      // RX SSB/CW --------------------------------
      if(f_MODE==USB || f_MODE==LSB)
      {
        dsps_fir_f32_ae32(&RXfirRe, I, I, N);
        dsps_fir_f32_ae32(&RXfirIm, Q, Q, N);

        if(f_MODE == USB || f_MODE == CWU)
          for(int i=0; i<N; i++) RXsig[i] = (I[i] + Q[i])*G_adj;
        else
          for(int i=0; i<N; i++) RXsig[i] = (I[i] - Q[i])*G_adj;
        //for S-Meter
        for(int i=0; i<N; i++)
        {
          float s = RXsig[i]; 
          Level[pt_Lvl] = s*s;
          pt_Lvl++; if(pt_Lvl == Ring_Buf_Size) pt_Lvl = 0;
        }
        //Limitter(AGC)
        float T_R_AGC;
        if(f_MODE == USB || f_MODE == LSB) T_R_AGC = T_slowAGC;
        else T_R_AGC = T_fastAGC;
        for(int i=0; i<N; i++)
        {
          RXsig[i] *= Gain_SSB_CW;
          float absl = fabs(RXsig[i])-lim_lvl;
          if( absl<0 ) absl = 0;

          if(MUTE_Timer == 0)
          { 
            if(absl>g_lim)
              g_lim = g_lim*T_At_AGC + absl*(1.0f-T_At_AGC);
            else
              g_lim*=T_R_AGC;
          }
          else
          {
            g_lim = 0;
          }
          RXsig[i] = RXsig[i] * (lim_lvl/(Comp_rate * g_lim + lim_lvl) );
        }
      }
      // RX AM ------------------------------------
      else if(f_MODE==AM)
      {
        dsps_fir_f32_ae32(&AMfirRe0, I, I_RXsig0, N);
        dsps_fir_f32_ae32(&AMfirRe1, Q, Q_RXsig0, N);

        for(int i=0; i<N; i++){
          Re=I_RXsig0[i]*G_adj;
          Im=Q_RXsig0[i]*G_adj;
          float Demod_AM = sqrtf(Re*Re+Im*Im); // dodal f za fast
          zDC = Demod_AM*0.01 + zDC*0.99; //LPF for getting DC component
          RXsig[i] = Demod_AM - zDC;
          //for S-Meter
          Level[pt_Lvl] = (zDC*zDC)*0.2f;
          pt_Lvl++; if(pt_Lvl == Ring_Buf_Size) pt_Lvl = 0;
          //Limitter(AGC)
          RXsig[i] *=Gain_AM;
          float absl = fabs(zDC*Gain_AM)-lim_lvl;
          if( absl<0 ) absl = 0;

          if(MUTE_Timer == 0)
          {
            if(absl>g_lim)
              g_lim = g_lim*T_At_AGC + absl*(1.0f-T_At_AGC);
            else
              g_lim*=T_normAGC;
          }
          else
          {
            g_lim = 0;
          }
          RXsig[i] = RXsig[i] * (lim_lvl/(Comp_rate * g_lim+lim_lvl) );
        }
      }

     // RX FM ---------------------------------
      else if(f_MODE==FM)
      {
        for(int i=0; i<N; i++)
        {
          Re = I[i]*zRe + Q[i]*zIm;
          Im = Q[i]*zRe - I[i]*zIm;
          zRe = I[i];
          zIm = Q[i];
          float Demod_FM = atan2(Im, Re) * (float)(fsample/DOWN_SAMPLE); 
          zDC = Demod_FM*0.003 + zDC*0.997; // LPF for getting DC component
          RXsig[i] = 5000.0f*(Demod_FM - zDC); // Reject DC
          //for S-Meter
          Re = I[i]*G_adj;
          Im = Q[i]*G_adj;
          Level[pt_Lvl] = (Re*Re + Im*Im)*0.2f;  //prilagodi z 0.2 glede na ssb
          //Level[pt_Lvl] = Re + Im;  //samo za debug smetra
          pt_Lvl++; if(pt_Lvl == Ring_Buf_Size) pt_Lvl = 0;
          // Limitter
          RXsig[i] *=Gain_FM;
          float absl = fabs(RXsig[i])-lim_lvl;
          if( absl<0 ) absl = 0; 

          if(MUTE_Timer == 0)
          {
            if(absl>g_lim)
              g_lim = g_lim*T_At_AGC + absl*(1.0f-T_At_AGC);
            else
              g_lim*=0.999;
          }
          else
          {
            g_lim = 0;
          }
          RXsig[i] = RXsig[i] * (lim_lvl/(Comp_rate * g_lim+lim_lvl) );
        }
        
      }
}


/*------------------------------------------------ -----------------------------------------------
  Setup
-------------------------------------------------- -----------------------------------------------*/
void setup(void) {
  Serial.begin(115200);
  delay(500);

  //digitalWrite(22, LOW);
  //pinMode(22, OUTPUT);  //rgb led zelena
  //digitalWrite(22, LOW);

  setLO(LO_freq);  //izračuna phase inc

  // set up FIR ------------------------------------------------------------------
  // Decimation  & FM LPF
  //dsps_fird_init_f32(&TXfir_dec, TX_DEC_FIR_coeffs, z_TXdec, Ndec, DOWN_SAMPLE, 0);
  //2017dsps_fird_init_f32(&RXfir_decRe, RX_DEC_FIR_coeffs, z_RXdecRe, Ndec, DOWN_SAMPLE); //, 0); od 205
  //2017dsps_fird_init_f32(&RXfir_decIm, RX_DEC_FIR_coeffs, z_RXdecIm, Ndec, DOWN_SAMPLE); //, 0);
  memset(decDelayI, 0, sizeof(decDelayI));
  memset(decDelayQ, 0, sizeof(decDelayQ));
  decPos = 0;  
  /*// Complex BPF for SSB/CW RX
  dsps_fir_init_f32(&RXfirRe, RX_CPLX_coeffs_Re, z_firRe, Ncmplx);
  dsps_fir_init_f32(&RXfirIm, RX_CPLX_coeffs_Im, z_firIm, Ncmplx);*/

  // Complex BPF for SSB/CW RX
  dsps_fir_init_f32(&RXfirRe, CPLX_coeffs_Re, z_firRe, Ncmplx);
  dsps_fir_init_f32(&RXfirIm, CPLX_coeffs_Im, z_firIm, Ncmplx);

  // Complex BPF for AM RX
  //dsps_fir_init_f32(&sfirAMRe, AM_FIR_coeffs, z_firRe, Nam);
  //dsps_fir_init_f32(&sfirAMIm, AM_FIR_coeffs, z_firIm, Nam);
  /*dsps_fir_init_f32(&AMfirRe0, RX_CPLX_coeffs_Re, z_firRe0, Ncmplx);
  dsps_fir_init_f32(&AMfirRe1, RX_CPLX_coeffs_Re, z_firRe1, Ncmplx);
  dsps_fir_init_f32(&AMfirIm0, RX_CPLX_coeffs_Im, z_firIm0, Ncmplx);
  dsps_fir_init_f32(&AMfirIm1, RX_CPLX_coeffs_Im, z_firIm1, Ncmplx);*/

  dsps_fir_init_f32(&AMfirRe0, AM_FIR_coeffs, z_firRe0, Nam); //Ncmplx);
  dsps_fir_init_f32(&AMfirRe1, AM_FIR_coeffs, z_firRe1, Nam); //Ncmplx);
  dsps_fir_init_f32(&AMfirIm0, AM_FIR_coeffs, z_firIm0, Nam); //Ncmplx);
  dsps_fir_init_f32(&AMfirIm1, AM_FIR_coeffs, z_firIm1, Nam); //Ncmplx);

  delay(100);
  //Serial.println("3");
  xTaskCreatePinnedToCore(alt_task, "alt_task", 8192, NULL, 1, &H_Task[0], 0); 
  xTaskCreatePinnedToCore(SerialCom, "SerialCom", 4096, NULL, 0, &H_Task[1], 0);

  // I2S setup (Lables are defined in i2s_types.h, esp_intr_alloc.h)-------------------------------- -------
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_ADC_BUILT_IN),  // I2S receive mode with ADC
    .sample_rate = 390200, //fsample, bolje na 250                                                          // sample rate
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,                                 // 16 bit I2S
    //.channel_format = I2S_CHANNEL_FMT_ALL_LEFT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    //.communication_format = (i2s_comm_format_t)(I2S_COMM_FORMAT_I2S | I2S_COMM_FORMAT_I2S_MSB),   // I2S format
    //.communication_format = I2S_COMM_FORMAT_I2S_LSB,
    //.communication_format = I2S_COMM_FORMAT_I2S_MSB,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,                                                        // none
    .dma_buf_count = 2,                       // number of DMA buffers
    .dma_buf_len = BLOCK_SAMPLES, //1000, //NUM_SAMPLES,  // number of samples
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  adc1_config_channel_atten(ADC_CHANNEL, ADC_ATTEN_11db);
  adc1_config_width(ADC_WIDTH_12Bit);
  i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);

  i2s_set_adc_mode(ADC_UNIT_1, ADC_CHANNEL);
  //SET_PERI_REG_MASK(SYSCON_SARADC_CTRL2_REG, SYSCON_SARADC_SAR1_INV);
  i2s_adc_enable(I2S_NUM_0);
  //Serial.println("4");
  
  delay(1000);
  Serial.println("5"); 
}

/*------------------------------------------------ -----------------------------------------------
  Signal Process Loop
-------------------------------------------------- -----------------------------------------------*/
void loop(void) {
  MUTE_Timer--;
  if(MUTE_Timer<0) MUTE_Timer = 0;
  //Serial.println("1");
  size_t readsize = 0;
  //Input from I2S codec
  esp_err_t rxfb = i2s_read(I2S_NUM_0, &rxbuf[0], BLOCK_SAMPLES*2*4, &readsize, portMAX_DELAY);
  if (rxfb == ESP_OK && readsize==BLOCK_SAMPLES*2*4)
   {
    
    //digitalWrite(22, HIGH);
    now = micros();
    int j;
    j=0;
    for (int i=0; i<BLOCK_SAMPLES; i++) {
      Lch_in[i] = ((float) rxbuf[j]) - offsetdc;
      Rch_in[i] = ((float) rxbuf[j+1]) - offsetdc;
      j+=2;

      }
      //For spectrum
      for (int i=0; i<BLOCK_SAMPLES; i++)
      {
        Spectrum[pt_Sp]= Lch_in[i];
        pt_Sp++; if( pt_Sp == Ring_Buf_Size ) pt_Sp=0;
      }
    
    //-------Signal process ----------------------------
    // Down conversion  fsample/4 or 8 to DC(base band)
      // Down conversion
/*for(int i=0; i<BLOCK_SAMPLES; i++)
{
    I_RXsig[i] = 10.0f * Lch_in[i] * LO_I[pt_LO];
    Q_RXsig[i] = 10.0f * Lch_in[i] * LO_Q[pt_LO];
    pt_LO++;
    if(pt_LO == N_LO) pt_LO = 0;
}*/

/*for(int i=0; i<BLOCK_SAMPLES; i++)
{
    float c = cosf(phase);
    float s = sinf(phase);

    // complex mixing
    I_RXsig[i] = 10.0f * Lch_in[i] * c;
    Q_RXsig[i] = 10.0f * Lch_in[i] * (-s);   // sign is important for correct sideband

    phase -= phaseInc;
   // wrap phase
    if(phase < 0)
    phase += TWO_PIM;
}*/

/*for(int i=0; i<BLOCK_SAMPLES; i++)
{
    float c = cosf(phase);
    float s = sinf(phase);
    // complex mixing
    I_RXsig[i] = Lch_in[i] * c;
    Q_RXsig[i] = Lch_in[i] * (-s);   // sign is important for correct sideband
    phase += phaseInc;
    // wrap phase
    if(phase > TWO_PI)
    phase -= TWO_PI;
}*/
  for(int i = 0; i < INPUT_BLOCK; i++)
{
    I_RXsig[i] = 10.0f * Lch_in[i] * LO_I[pt_LO];
    Q_RXsig[i] = 10.0f * Lch_in[i] * LO_Q[pt_LO];

    pt_LO++;
    if(pt_LO >= N_LO)pt_LO = 0;
}
    
// FIR decimation
/*dsps_fird_f32_ae32(&RXfir_decRe,I_RXsig,I_dec,BLOCK_SAMPLES);
dsps_fird_f32_ae32(&RXfir_decIm,Q_RXsig,Q_dec,BLOCK_SAMPLES);
//dsps_fird_f32(&RXfir_decRe,I_RXsig,I_dec,BLOCK_SAMPLES);
//dsps_fird_f32(&RXfir_decIm,Q_RXsig,Q_dec,BLOCK_SAMPLES);
  //Serial.println("2");

// Process decimated signal
   processSDR(I_dec,Q_dec,DSP_OUT_BLOCK);*/
   /*int out = 0;

for (int i = 0; i < BLOCK_SAMPLES; i += DOWN_SAMPLE)
{
    I_dec[out] = I_RXsig[i];
    Q_dec[out] = Q_RXsig[i];
    out++;
}
processSDR(I_dec, Q_dec, out);*/
   FIRDecimate(I_RXsig,
            Q_RXsig,
            I_dec,
            Q_dec,
            BLOCK_SAMPLES);

   processSDR(I_dec,
           Q_dec,
           DSP_OUT_BLOCK);

      for(int i=0; i<DSP_OUT_BLOCK; i++)
   {
    zRX = RXsig[i]*0.035f + zRX*0.965f;

    int8_t s = constrain((int)(zRX * glasnost * 3.0e-7f),-127,127);

    int next = (audioWrite + 1) & (AUDIO_FIFO_SIZE-1);

    if(next != audioRead)
    {
        audioFifo[audioWrite] = s;
        audioWrite = next;
    }
    else
    {
        fifoOverruns++;
    }
  }   
  
    //digitalWrite(22, LOW);
    diff = micros() - now;
  }
}  // end of main loop

//#define interruptPin 22  // zraven anvhoda 35
//int uout;
//......................................colors
#define backColor 0x0001
#define gaugeColor 0x055D
#define dataColor 0x0311
#define purple 0xEA16
#define needleColor 0xF811

bool pressed = 0;
uint16_t t_x = 9999, t_y = 9999; // To store the touch coordinates
int selected = 0;

SPIClass mySpi = SPIClass(HSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

// for FFT
//arduinoFFT FFT = arduinoFFT(); // Create FFT object old way
#define FFT_SIZE Nfft //512
#define SAMPLE_BUFFER_SIZE FFT_SIZE //512  // number of samples
// Computational domain of FFT:
float vReal[SAMPLE_BUFFER_SIZE];
float vImag[SAMPLE_BUFFER_SIZE];
int32_t fft_inter[512];   //interim buffer for peak down
int32_t wave[SAMPLE_BUFFER_SIZE]; //v to prepisi Specter
double maxWave = 0.0;  // to compute scaling factor for wave display poenaci z Sig_mag
//uint64_t number_of_microseconds = 32; //delay v mikrosekundah
uint16_t waterfall[WF_HEIGHT][WF_WIDTH];
// Create FFT
const uint16_t samples = FFT_SIZE; //512; //fft size This value MUST ALWAYS be a power of 2
const float samplingFrequency = (float)fsample;
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, samples, samplingFrequency, true);

// Initialize the waterfall buffer
void initWaterfall() {
  for (int y = 0; y < WF_HEIGHT; y++) {
    for (int x = 0; x < WF_WIDTH; x++) {
      waterfall[y][x] = tft.color565(0, 0, 0);  // Black
    }
  }
}
// Color map function (converts amplitude to color)
uint16_t amplitudeToColor(uint8_t amplitude) {
  // Convert amplitude (0-255) to RGB565 color
  uint8_t r = amplitude > 127 ? map(amplitude, 128, 255, 0, 255) : 0;
  uint8_t g = amplitude > 63 ? map(amplitude, 64, 127, 0, 255) : 0;
  uint8_t b = map(amplitude, 0, 63, 0, 255);
  return tft.color565(r, g, b);
}
// Function to shift the waterfall data
void scrollWaterfall() {
  for (int y = WF_HEIGHT - 1; y > 0; y--) {
    for (int x = 0; x < WF_WIDTH; x++) {
      waterfall[y][x] = waterfall[y - 1][x];
    }
  }
}
// Function to draw the waterfall on the screen
void drawWaterfall() {
  for (int y = 0; y < WF_HEIGHT; y++) {
    for (int x = 0; x < WF_WIDTH; x++) {
      spritesw.drawPixel(x, y, waterfall[y][x]);
    }
  }
}
//Rutine za touch
float mapValue(float ip, float ipmin, float ipmax, float tomin, float tomax)
{
  return tomin + (((tomax - tomin) * (ip - ipmin))/ (ipmax - ipmin));
}

void prepis(TS_Point p) { 
  //y = map(x, 1, 50, 50, 1); 
  t_x = map(p.x,250,3800,0,320);
  t_y = map(p.y,400,3800,0,240);
}

//Grafika za S meter
void createNeedle(void)
{
  needle.setColorDepth(8);
  needle.createSprite(11, 75); // create the needle Sprite 11 pixels wide by 49 high

  needle.fillSprite(TFT_BLACK);          // Fill with black

  // Define needle pivot point
  uint16_t piv_x = needle.width() / 2;   // x pivot of Sprite (middle)
  uint16_t piv_y = needle.height() - 5; // y pivot of Sprite (10 pixels from bottom)
  needle.setPivot(piv_x, piv_y);         // Set pivot point in this Sprite

  // Draw the red needle with a yellow tip
  // Keep needle tip 1 pixel inside dial circle to avoid leaving stray pixels
  needle.fillRect(piv_x - 1, 2, 3, piv_y + 8, TFT_RED);
  needle.fillRect(piv_x - 1, 2, 3, 5, TFT_YELLOW);

  // Draw needle centre boss
  needle.fillCircle(piv_x, piv_y, 5, TFT_RED); //TFT_MAROON);
  needle.drawPixel( piv_x, piv_y, TFT_WHITE);     // Mark needle pivot point with a white pixel
}
// Timer Handle for the high-frequency task
//hw_timer_t *Timer0_Cfg = NULL;
hw_timer_t *Timer1_Cfg = NULL;
// Queue Handle for ISR-to-task communication
//QueueHandle_t isrQueue;

// Interrupt Service Routine (Runs on Core 0)?
//void IRAM_ATTR Timer0_ISR() {
void IRAM_ATTR Timer1_ISR()
{
    if(audioRead != audioWrite)
    {
        int8_t s = audioFifo[audioRead];
        audioRead = (audioRead + 1) & (AUDIO_FIFO_SIZE-1);
        dac_output_voltage(DAC_CHANNEL_2, s + 128);
    }
    else
    {
        fifoUnderruns++;
        dac_output_voltage(DAC_CHANNEL_2,128);
    }
}
void alt_task(void *args)
{ 
  //digitalWrite(interruptPin, LOW);
  //pinMode(interruptPin, OUTPUT);  //rgb led zelena
  //digitalWrite(Interruptpin, LOW);
  
  // Configure Timer0 Interrupt
  //Timer0_Cfg = timerBegin(0, 80, true);  // 80 je 1Mhz 
  //Timer0_Cfg = timerBegin(0, 20, true);  // 80 je 1Mhz  20 je 4Mhz je točno za 16kHz audio
  //Timer0_Cfg = timerBegin(0, 33, true);  // 80 je 1Mhz  40 je 2Mhz je dobro za 24kHz audio
  Timer1_Cfg = timerBegin(0, 33, true);  // 80 je 1Mhz  40 je 2Mhz je dobro za 24kHz audio
  //Timer0_Cfg = timerBegin(0, 40, true);
  //timerAttachInterrupt(Timer0_Cfg, &Timer0_ISR, true);
  timerAttachInterrupt(Timer1_Cfg, &Timer1_ISR, true);
  //timerAlarmWrite(Timer0_Cfg, 41, true);  //dobro za za 24khz audio
  //timerAlarmWrite(Timer0_Cfg, 125, true);  //25 za 120kHz sdr  125 za 48khz 62,5 x 2 za 48k
  //timerAlarmWrite(Timer0_Cfg, 250, true);  //je točno za 16kHz
  //timerAlarmWrite(Timer0_Cfg, 101, true);  //dobro za  24khz audio bilo je 101 = 41,6666us  97 = 40us tocno
  timerAlarmWrite(Timer1_Cfg, 75, true);  //dobro za  24khz audio bilo je 101 = 41,6666us  97 = 40us tocno
  //timerAlarmWrite(Timer0_Cfg, 250, true);
  //timerAlarmEnable(Timer0_Cfg); // Enable the alarm
  timerAlarmEnable(Timer1_Cfg); // Enable the alarm

    // Force ISR to run on Core 0 (optional; ESP32 does this by default)
   /* intr_handle_t timerInterruptHandle;
    esp_intr_alloc(ESP_INTR_FLAG_IRAM, NULL, onTimer1, NULL, &timerInterruptHandle);
    esp_intr_set_affinity(timerInterruptHandle, 0); // Set interrupt affinity to Core 0*/

  //esp_task_wdt_add(nullptr);
  delay(1000);
  // Start the SPI for the touch screen and init the TS library
  mySpi.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(mySpi);
  ts.setRotation(1);

  tft.init();
  //tft.setColorDepth(16); //ni v knjiznici
    //tft.invertDisplay(1); // invertiraj za tistega z dvema usb vhodoma
    tft.setRotation(1);
    tft.fillScreen(backColor);

    initWaterfall(); //pobriše buffer od waterfall

    sprites0.createSprite(107,100);  //Smeter background
    //sprites0.setSwapBytes(true);
    sprites0.setColorDepth(16);
    sprites0.setTextDatum(0);    //4 je MC_DATUM text position je MiddleCenter
    sprites0.setTextColor(TFT_ORANGE,TFT_BLACK);
    sprites0.setPivot(55, 80); //Needle pivot will go on this coordinate
    
    sprites1.createSprite(Xw_graph-2,Yh_graph-2);  //za shape graph
    //sprites1.setSwapBytes(true);
    sprites1.setColorDepth(8);
    //sprites1.setTextDatum(0);    //4 je MC_DATUM text position je MiddleCenter
    //sprites1.setTextColor(TFT_WHITE,backColor);
    
    spritesw.createSprite(WF_WIDTH,WF_HEIGHT);  //za shape graph
    //sprites1.setSwapBytes(true);
    //spritesw.setColorDepth(8);
    //sprites1.setTextDatum(0);    //4 je MC_DATUM text position je MiddleCenter
    //sprites1.setTextColor(TFT_WHITE,backColor);
    
  /*delay(1000);
    if (i == 0)      
      dac1.setCwScale(DAC_CW_SCALE_1);
    else if (i == 1) 
      dac1.setCwScale(DAC_CW_SCALE_2);
    else if (i == 2)
      dac1.setCwScale(DAC_CW_SCALE_4);
    else if (i == 3)
      dac1.setCwScale(DAC_CW_SCALE_8);*/
  //delay(500);
    //dac1.setCwScale(DAC_CW_SCALE_4);
    //initialize DACs
  //dac_output_enable(DAC_CHANNEL_1);  //pin 25
  dac_output_enable(DAC_CHANNEL_2);  //pin 26
  //dac_output_voltage(DAC_CHANNEL_1, 128);
  dac_output_voltage(DAC_CHANNEL_2, 128);
  //sprites0.drawString("Voltage",10,10);
  //sprites0.pushSprite(0,10);
  // Background Image
  //sprites0.pushImage(xposition, yposition -yoff, imgWidth, imgHeight, img);
  
  //sprites0.pushImage(0, 0, imgWidth, imgHeight, img);
  //tft.pushImage(5, 5, imgWidth, imgHeight, img);
  //sprites0.fillRect(xposition, imgHeight, imgWidth, imgHeight, TFT_BLACK);
  sprites0.setTextSize(1);
  sprites0.pushSprite(2,2);  //porine pripravljen sprite na ekran
// Create the needle Sprite
  createNeedle();                // draw the needle graphic only ones
  //needle.pushSprite(150, 20);    // push a copy of the needle to the screen so we can see it
  tft.drawRect(Xo_graph, Yo_graph, Xw_graph, Yh_graph, TFT_LIGHTGREY);
  tft.drawRect(Xo_graph, (Yo_graph + Yh_graph), Xw_graph, Yh_graph, TFT_LIGHTGREY);
  //Draw buttons
    int butxpos, butypos, butcolour;
    butxpos = 110;
    butypos = 5;
    butcolour = TFT_BROWN;
    
    // Buttons background
    tft.setTextColor(TFT_WHITE, butcolour);    // Set colour to button normal
    tft.fillRoundRect(butxpos, 1, BUTWIDTH, 4, 2, TFT_RED);
    tft.fillRoundRect(butxpos, butypos, BUTWIDTH, BUTHIGH, BUTRADIUS, butcolour);
    tft.drawString("VOL",butxpos + 10,butypos + 4,2);
    tft.drawFloat(glasnost,1,butxpos + 10,butypos + 18,2);

    tft.fillRoundRect(butxpos+2 + BUTWIDTH, butypos, BUTWIDTH, BUTHIGH, BUTRADIUS, butcolour);
    tft.drawString("MODE",butxpos+2 + BUTWIDTH + 4,butypos + 4,2);
    tft.drawString("LSB",butxpos+2 + BUTWIDTH + 9,butypos + 18,2);

    tft.fillRoundRect(butxpos+4 + 2*BUTWIDTH, butypos, BUTWIDTH, BUTHIGH, BUTRADIUS, butcolour);
    tft.drawString("STEP",butxpos+4 + 2*BUTWIDTH + 5,butypos + 4,2);
    tft.drawString("1k",butxpos+8 + 2*BUTWIDTH + 9,butypos + 18,2);
    tft.setTextColor(TFT_RED, butcolour);
    tft.fillRoundRect(272, 105, BUTWIDTH, BUTHIGH, BUTRADIUS, butcolour);
    tft.drawString("SEL",281,117,2);
    tft.fillRoundRect(272, 107 + BUTHIGH, BUTWIDTH, BUTHIGH, BUTRADIUS, butcolour);
    tft.setTextSize(2);
    tft.drawString("+",286,159,1);
    tft.fillRoundRect(272, 109 + 2*BUTHIGH, BUTWIDTH, BUTHIGH, BUTRADIUS, butcolour);
    tft.drawString("-",286,201,1);

    
    //tft.drawString("LSB",butxpos + BUTWIDTH + 9,butypos + 18,2);
    //tft.drawFloat(glasnost,1,butxpos + 10,butypos + 15,2);
    tft.setTextSize(1);
    float frequkhz = (float)frequency/1000;
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);    // Set colour to yellow
    //tft.setTextSize(2); // For double sized fonts
    tft.drawFloat(frequkhz,1,109,50,7); //Napiše frekvenco khz del
    tft.setTextColor(TFT_WHITE, TFT_BLACK);    // Set colour back to white

    si5351_init();
    set_freq(Lofrequ);

    delay(5);
   /* for(int i=0; i<Nfft/2; i++){
      X_dat[i]= (float)fsample * ( (float)i/(float)(Nfft) - 0.25f );
  }*/
  //zanka od alt_task
  while(1)
  {  
    int jj;
    float fh = 0;
    float fl = 0;

    float dfo = 0.0f; //(float)(V_Shift-2048);// shift from center can be fixed to 0
    float dfw = 1000.0f; //(float)(V_Width-4096);// deflection from width 2048 for example
    float fn  = (float)(2500); //V_Notch); //bilo je 4095 če je pot do konca


    if(f_MODE == USB || f_MODE == LSB)
    {
      dfo = 0.6f*dfo + fo_SSB; //center ssb sirine
      dfw = 0.6f*dfw + fw_SSB;
      if(dfw<300.0f) dfw=300.0f;

      fl = dfo - 0.5f*dfw;
      fh = dfo + 0.5f*dfw;
      //if(fl<0.0f) fl=0.0f;
      //if(fh>3000.0f) fh=3000.0f;
    }
   
    else
    {
      dfo = 0.0f*dfo + fo_AM; //za AM ni shifta
      dfw = 2.0f*dfw + fw_AM;
      if(dfw<1000.0f) dfw=1000.0f; 

      fl = dfo - 0.5f*dfw;
      fh = dfo + 0.5f*dfw;
      //if(fl<-4000.0f) fl=-4000.0f;
      //if(fh>4000.0f) fh=4000.0f;
    }

    // Adjust Gain
    if(f_MODE == FM){
      G_adj = 0.8f;
    }
    else if(f_MODE == AM){
      G_adj = 1.5f;
    }
    else{
      float gg= (BW-dfw)*(1.0f/BW);
      G_adj = 1.0f*pow(gg, 20) + 1.0f;
    }

    int ptc;

   // S/Po Meter -------------------------------------------------
    float S_MET;
    if(1)
    {
      float Sig_power= 0;
      ptc = pt_Lvl;
      ptc -= Nfft; if(ptc < 0) ptc += Ring_Buf_Size;
      for(int i = 0; i<Nfft; i++)
      {
        if( Sig_power < Level[ptc] ) Sig_power = Level[ptc] ;
        ptc++; if(ptc == Ring_Buf_Size) ptc=0;
      }
      S_MET = 10.0f * log10(Sig_power);
      S_MET -= S1_Level; if(S_MET<=0) S_MET = 0;
      S_MET /= S_Range;
    }
    /*else
    {
      S_MET = (1.0f/4096.0f)*(float)analogRead(Po_Meter);
    }*/

    if(S_MET>=1.0f) S_MET = 1.0f;
    if(zMET>S_MET)
      zMET = S_MET * (1.0f - T_Meter) + zMET * T_Meter; 
    else
      zMET = S_MET * (1.0f - T_At_Meter) + zMET * T_At_Meter; 
    //DAC_S.outputVoltage(zMET*REF_VOLTAGE); 

    // Get signal from ring buffer -----tole blokira zakaj?-ker je dat bufer definiran v psram---------------------------
    ptc = pt_Sp;
    ptc -= Nfft; if(ptc < 0) ptc += Ring_Buf_Size;
    jj=0;
    float Sig_Mag = 0;
    for(int i = 0; i<SAMPLE_BUFFER_SIZE; i++){ 
      wave[i] = Spectrum[ptc];
      float absdat = abs(wave[jj]);
      if( absdat > Sig_Mag ) Sig_Mag = absdat; // Največji signal v fft input buferju

      ptc++; if(ptc == Ring_Buf_Size) ptc=0;
      jj+=1;
    }
// Prepare FFT calculation data (1.7ms)
  for (int i = 0; i < SAMPLE_BUFFER_SIZE; i++) {
    vReal[i] = wave[i]; // * 3.3 / 4096.0; // convert to voltage
    vImag[i] = 0;
  }
 
  // Calculate FFT (33ms)
  FFT.windowing(vReal, SAMPLE_BUFFER_SIZE, FFT_WIN_TYP_HAMMING, FFT_FORWARD); // Apply window function (Hamming) 
  FFT.compute(vReal, vImag, SAMPLE_BUFFER_SIZE, FFT_FORWARD); // FFT
  FFT.complexToMagnitude(vReal, vImag, SAMPLE_BUFFER_SIZE); // Calculate absolute value
/*// Convert two input vectors to one complex vector
    for (int i = 0 ; i < Nfft ; i++) {
        x1[i] = fftdat[i] * wind[i];
        //x2[i] = fftdat[i];
    }

      dsps_fft2r_fc32(x1, Nfft/2);
    // Bit reverse
    dsps_bit_rev2r_fc32(x1, Nfft/2);
    // Convert one complex vector with length N/2 to one real spectrum vector with length N/2
    dsps_cplx2real_fc32(x1, Nfft/2);
    for (int i = 0 ; i < Nfft/2 ; i++) {
        x1[i] = 10 * log10f((x1[i * 2 + 0] * x1[i * 2 + 0] + x1[i * 2 + 1] * x1[i * 2 + 1] + 0.0000001) / Nfft);
        
    }*/

    //Draw Smeter scale
    int16_t angle;
    angle = (int16_t) (80.0f*(zMET - 0.5f)); // mora bit int16_t

    sprites0.pushImage(0, 0, imgWidth, imgHeight, img);  //slika skale Smetra
    sprites0.drawString("S52UV         ",2,68);  //Also deletes shadow from past needle
    if(f_MODE == 0) sprites0.drawString ("USB",75,68,2);
    if(f_MODE == 1) sprites0.drawString ("LSB",75,68,2);
    if(f_MODE == 2) sprites0.drawString ("AM ",75,68,2);
    if(f_MODE == 3) sprites0.drawString ("FM ",75,68,2);  
    //needle.pushToSprite(&sprites0, 50, 50);
    // Push a rotated needle Sprite to the dial Sprite, with black as transparent colour
    needle.pushRotated(&sprites0, angle, TFT_BLACK); // to destination Sprite
    sprites0.pushSprite(2,2);  //porine pripravljen sprite na ekran

    //Draw graphs
    //Shape graph first
    sprites1.fillSprite(TFT_BLACK);
    sprites1.drawLine(128, 56, 128, 1, TFT_RED); // srediska crta spektra
    sprites1.drawLine(64, 56, 64, 1, TFT_BLUE); // srediska crta spektra
    sprites1.drawLine(192, 56, 192, 1, TFT_BLUE); // srediska crta spektra
    for(int i=0; i<Xw_graph-1; i++)
    {
    int zacasna1, zacasna3;

    //zacasna1= (int) ((wave[i*2]) * 5.0e-8);
    //zacasna1 = (int) ((vReal[i+5]) * 5.0e-8); //prvih pet je brum
    //zacasna1 = (int) ((vReal[i+1]) * 1.0e-8); //5.0e-8); //prva me ne zanima
    // here a peak down for smoother specter
    zacasna1 = (int) ((vReal[i+43]) * 1.0e-8); //5.0e-8); //premaknem spekter za 43
    if (fft_inter[i]>zacasna1){fft_inter[i]-=1;}else{fft_inter[i]=zacasna1;}
    //fft_inter[i] = fft_inter[i]>0?fft_inter[i]-24:0;  //it was -1 too slow for me
    zacasna3 = constrain(fft_inter[i], -50,50);
    /*zacasna2 = (int) ((vReal[i+1]) * 5.0e-8);
    zacasna2 = constrain(zacasna1, -50,50);*/
    //sprites1.drawPixel(1+i, (50 - zacasna1), TFT_SKYBLUE);
    sprites1.drawLine(i+1,56,i+1,(55 - zacasna3), TFT_YELLOW); // y1 je en pixel nizje da narise x linijo
    }
    sprites1.pushSprite(Xo_graph + 1,Yo_graph + 1);  //porine pripravljen sprite na ekran
    //Draw buttons
    //int butxpos, butypos, butcolour;
    /*butxpos = 110;
    butypos = 5;
    butcolour = TFT_DARKGREEN;
    //tft.fillRoundRect(butxpos, butypos, BUTWIDTH, BUTHIGH, BUTRADIUS, butcolour);
    // Some variable print on screen
    tft.setTextColor(TFT_WHITE, butcolour);    // Set colour to button normal
    //tft.drawString("VOL",butxpos + 10,butypos + 5,2);
    tft.drawFloat(glasnost,1,butxpos + 10,butypos + 15,2);
    //tft.drawFloat(zDC,1,110,17);  //samo zacasno izpisujem
    //tft.drawFloat(offsetdc,1,110,32);
    float frequkhz = (float)frequency/1000;
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);    // Set colour to yellow
    //tft.setTextSize(2); // For double sized fonts
    tft.drawFloat(frequkhz,1,112,50,7); //Napiše frekvenco khz del
    tft.setTextColor(TFT_WHITE, TFT_BLACK);    // Set colour back to white
    //tft.setTextSize(1); // For normal sized fonts*/
    //------ Watterfall ------------------------------------------------------
    static unsigned long lastUpdateTime = 0;

  if (millis() - lastUpdateTime >= UPDATE_INTERVAL) {
    lastUpdateTime = millis();
    // Plot watterflaw graph
    //spritesw.fillSprite(TFT_BLACK);
    // Generate a new line of waterfall data
    uint16_t newLine[WF_WIDTH];
    for (int i = 0; i < WF_WIDTH; i++) {
      // Map your FFT amplitude values (0-255) to colors
      int zacasna2 = (int) ((vReal[i+43]) * 1.0e-7); //prva me ne zanima in premaknem watterfall za 43
      zacasna2 = constrain(zacasna2, 0,255);
      uint8_t amplitude = zacasna2; //random(0, 256);  // Replace with your FFT data
      newLine[i] = amplitudeToColor(amplitude);
    }

    // Scroll the waterfall and add the new line
    scrollWaterfall();
    for (int x = 0; x < WF_WIDTH; x++) {
      waterfall[0][x] = newLine[x];
    }

    // Draw the updated waterfall
    drawWaterfall();
    spritesw.pushSprite(Xo_graph + 1, (Yo_graph + Yh_graph  + 1));  //porine pripravljen sprite na ekran
  }
//static uint32_t scanTime = millis();
  //uint16_t t_x = 9999, t_y = 9999; // To store the touch coordinates
  // Scan keys every 50ms at most
  //------ Watterfall ------------------------------------------------------
    static unsigned long lastUpdateTime2 = 0;
  if (millis() - lastUpdateTime2 >= 200) {
    lastUpdateTime2 = millis();
    //meritev trajanja
    tft.drawNumber(diff,250,5,2);
  // See if there's any touch data for us
   if (ts.tirqTouched() && ts.touched()) {
    TS_Point p = ts.getPoint();
    prepis(p);
    pressed = 1;
    //Serial.println(t_x);
    //tft.drawNumber(t_x,250,5,2);
    tft.drawNumber(t_y,250,25,2);
    //Serial.println(t_y);
    // Draw a block spot to show where touch was calculated to be
   /* #ifdef BLACK_SPOT
      tft.fillCircle(t_x, t_y, 2, TFT_BLACK);
    #endif*/
      if ((t_x > 273) && (t_x < 312)) {
        if ((t_y > 107) && (t_y <= 147)) {
          //Serial.println("Red bt hit");
          selected = selected + 1;
          if (selected > 3) selected = 0;
          switch (selected)
          {
           case 0:
            tft.fillRoundRect(butxpos, 1, 124, 4, 2, backColor);  //linija pobrise vse tri
            tft.fillRoundRect(300, 50, 18, 50, 4, backColor); //TFT_RED); pobrise od frekvence
            tft.fillRoundRect(butxpos, 1, BUTWIDTH, 4, 2, TFT_RED); //oznaci prvo
            
           break;
           case 1:
            tft.fillRoundRect(butxpos, 1, 124, 4, 2, backColor);  //linija pobrise vse tri
            tft.fillRoundRect(300, 50, 18, 50, 4, backColor); //TFT_RED);
            tft.fillRoundRect(butxpos +2 + BUTWIDTH, 1, BUTWIDTH, 4, 2, TFT_RED); //oznaci prvo
           break;
           case 2:
            tft.fillRoundRect(butxpos, 1, 124, 4, 2, backColor);  //linija pobrise vse tri
            tft.fillRoundRect(300, 50, 18, 50, 4, backColor); //TFT_RED);
            tft.fillRoundRect(butxpos +4 + 2*BUTWIDTH, 1, BUTWIDTH, 4, 2, TFT_RED); //oznaci prvo
           break;
           case 3:
            tft.fillRoundRect(butxpos, 1, 124, 4, 2, backColor);  //linija pobrise vse tri
            tft.fillRoundRect(300, 50, 18, 48, 4, TFT_RED); //narise od frekvence
           break;
           default: break;
          }
          
          
        }
      }
    //}
    //else //Record is off (SwitchOn == false)
    //tipka +
     if ((t_x > 273) && (t_x < 312)) {
        if ((t_y > 154) && (t_y <= 192)) {
          //Serial.println("Green bt hit");
          switch (selected)
          {
           case 0:
            glasnost = glasnost + 0.1f;
            glasnost = constrain(glasnost,0.1,2.0);
            tft.drawFloat(glasnost,1,butxpos + 10,butypos + 18,2);
           break;
           case 1:
            f_MODE = f_MODE + 1;
            f_MODE = constrain(f_MODE,0,3);
            if (f_MODE == 0) tft.drawString("USB",butxpos+2 + BUTWIDTH + 9,butypos + 18,2);
            if (f_MODE == 1) tft.drawString("LSB",butxpos+2 + BUTWIDTH + 9,butypos + 18,2);
            if (f_MODE == 2) tft.drawString(" AM",butxpos+2 + BUTWIDTH + 7,butypos + 18,2);
            if (f_MODE == 3) tft.drawString(" FM",butxpos+2 + BUTWIDTH + 7,butypos + 18,2);
           break;
           case 2:
           if (fstep == 100) {
           fstep = 1000;
           tft.drawString(" 1k ",butxpos+8 + 2*BUTWIDTH + 4,butypos + 18,2);
           }
           else if (fstep == 1000) {
           fstep = 10000;
           tft.drawString(" 10k",butxpos+8 + 2*BUTWIDTH + 4,butypos + 18,2);
            }
           else if (fstep == 10000) {
           fstep = 100000;
           tft.drawString("100k",butxpos+8 + 2*BUTWIDTH + 1,butypos + 18,2);
           }
           else if (fstep == 100000) {
           fstep = 1000000;
           tft.drawString(" 1M ",butxpos+8 + 2*BUTWIDTH + 1,butypos + 18,2);
           }
           else if (fstep == 1000000) {
           fstep = 100;
           tft.drawString(" 100",butxpos+8 + 2*BUTWIDTH + 1,butypos + 18,2);
           }
           break;
           case 3:
           frequency = frequency + fstep;
           frequency = constrain(frequency,400000,150000000);
           
           set_freq(frequency);
           //tft.setTextSize(1);
           frequkhz = (float)frequency/1000;
           tft.setTextColor(TFT_YELLOW, TFT_BLACK);    // Set colour to yellow
           tft.drawFloat(frequkhz,1,109,50,7); //Napiše frekvenco khz del
           tft.setTextColor(TFT_WHITE, TFT_BLACK);    // Set colour back to white
           break;
           default: break;
          }
          
        }
      }
   // tipka -
      if ((t_x > 273) && (t_x < 312)) {
        if ((t_y > 200) && (t_y <= 236)) {
          //Serial.println("Green bt hit");
          switch (selected)
          {
           case 0:
            glasnost = glasnost - 0.1f;
            glasnost = constrain(glasnost,0.1,2.0);
            tft.drawFloat(glasnost,1,butxpos + 10,butypos + 18,2);
           break;
           case 1:
            f_MODE = f_MODE - 1;
            f_MODE = constrain(f_MODE,0,3);
            if (f_MODE == 0) tft.drawString("USB",butxpos+2 + BUTWIDTH + 9,butypos + 18,2);
            if (f_MODE == 1) tft.drawString("LSB",butxpos+2 + BUTWIDTH + 9,butypos + 18,2);
            if (f_MODE == 2) tft.drawString(" AM",butxpos+2 + BUTWIDTH + 7,butypos + 18,2);
            if (f_MODE == 3) tft.drawString(" FM",butxpos+2 + BUTWIDTH + 7,butypos + 18,2);
           break;
           case 2:
           if (fstep == 100) {
           fstep = 1000000;
           tft.drawString(" 1M ",butxpos+8 + 2*BUTWIDTH + 1,butypos + 18,2);          
           }
           else if (fstep == 1000) {
           fstep = 100;
           tft.drawString("100",butxpos+8 + 2*BUTWIDTH + 1,butypos + 18,2);
            }
           else if (fstep == 10000) {
           fstep = 1000;
           tft.drawString(" 1k ",butxpos+8 + 2*BUTWIDTH + 4,butypos + 18,2);
           }
           else if (fstep == 100000) {
           fstep = 10000;
           tft.drawString(" 10k",butxpos+8 + 2*BUTWIDTH + 4,butypos + 18,2);
           }
           else if (fstep == 1000000) {
           fstep = 100000;
           tft.drawString("100k",butxpos+8 + 2*BUTWIDTH + 1,butypos + 18,2);
           }
           break;
           case 3:
           frequency = frequency - fstep;
           frequency = constrain(frequency,400000,150000000);
           set_freq(frequency);
           //tft.setTextSize(1);
           frequkhz = (float)frequency/1000;
           tft.setTextColor(TFT_YELLOW, TFT_BLACK);    // Set colour to yellow
           tft.drawFloat(frequkhz,1,109,50,7); //Napiše frekvenco khz del
           tft.setTextColor(TFT_WHITE, TFT_BLACK);    // Set colour back to white
           break;
           default: break;
          }
          
        }
      }
    //}

    //Serial.println(SwitchOn);
    }
   }
   /* uint64_t microseconds = esp_timer_get_time();
    esp_task_wdt_reset();
    while (((uint64_t) esp_timer_get_time() - microseconds) <= 32)
        {
            // Wait
            
        }*/

    
    //vTaskSuspend(&H_Task[0]);
    //vTaskSuspend( xHandle );
    delay(2);  //bilo je 5
    //esp_task_wdt_reset();
    /*if (0 != number_of_microseconds)
    {
        while (((uint64_t) esp_timer_get_time() - microseconds) <=
               number_of_microseconds)
        {
            // Wait
        }
    }*/
    //yield();
  }
}




/*----------------------------------------------------------------------
   Serial Com
------------------------------------------------------------------------*/
#define com_len 128
unsigned char com_buf[com_len];
int cp = 0;
int everg = 0;
void SerialCom(void *args)
{ 
  //esp_task_wdt_add(nullptr);
  Serial.begin(115200);
  delay(50);

  while (1)
  {  
    //esp_task_wdt_reset();
    //vTaskResume(&H_Task[0]);
    while (Serial.available()) {
      char tmp[4];
      char c = Serial.read();  // get a character
      // echo back
      if (c == 0x08)  //BS
      {
        tmp[0] = c;
        tmp[1] = 0x20;
        tmp[2] = 0x08;
        tmp[3] = '\0';
        Serial.print(tmp);
      } else {
        tmp[0] = c;
        tmp[1] = '\0';
        Serial.print(tmp);
      }

      //
      if (c == 0x08)  //BS
      {
        if (cp > 0) cp--;
        com_buf[cp] = '\0';
      }
      else if ((c == 0x0d) || (c == 0x0a))
      {
        com_buf[cp] = '\0';
        exe_com(com_buf);
        cp = 0;
      } else {
        com_buf[cp] = c;
        cp++;
        if (cp >= com_len) cp = 0;
      }
    }

//everaging = 0;
     //for (int i=0; i<BLOCK_SAMPLES; i++) {
     //everaging = everaging*0.998f + Lch_in[i]*0.002f;
     //zRX=Rch_out[i]*m*0.025f + zRX*0.975f; //LPF for AF output
     //Rch_out[i] = Rch_in[i];    
     //}
     //everage = everaging / Ring_Buf_Size;
     //neweverage = 1;




    //everg = (int) everage;
    /*if(printing == 1){
      //Serial.println (everaging);
     //Serial.print (d_Lch[0]);
     //Serial.print(" ");
     //Serial.print(txbuf[0]);
     //Serial.print(" ");
     Serial.println (txbuf[1]);

      cp++;
      if( cp == Ring_Buf_Size ) {
        cp=0;
        printing = 0;
        AFfreq = AFfreq + 1000;
        if (AFfreq >= 31000) AFfreq = 1000;
        //dac1.outputCW(AFfreq);
      }
    }*/
    //Serial.println (uout);
    //Serial.println (corenr);
    delay(5); //bilo je 8  
  }
}
