#include <Arduino.h>
#include <nrf.h>
#include <stdint.h>

#define BAUDRATE           921600
#define SAMPLE_RATE        8000
#define SAMPLES_PER_BLOCK  80
#define NUM_BUFFERS        2

#define HEADER1 0xAA
#define HEADER2 0x55

// SAADC samples are 16-bit signed values in RAM
alignas(4) static int16_t saadc_buf[NUM_BUFFERS][SAMPLES_PER_BLOCK];

volatile bool buf_ready[NUM_BUFFERS] = {false, false};
volatile uint8_t active_buf = 0;
volatile uint8_t next_buf = 1;

uint16_t packet_id = 0;

// ================= SAADC =================
void saadc_init()
{
  // Disable first, then enable
  NRF_SAADC->ENABLE = 0;
  NRF_SAADC->ENABLE = 1;

  // 12-bit resolution
  NRF_SAADC->RESOLUTION = SAADC_RESOLUTION_VAL_12bit;

  // No oversampling
  NRF_SAADC->OVERSAMPLE = SAADC_OVERSAMPLE_OVERSAMPLE_Bypass;

  // Channel 0: single-ended, AIN0 = P0 on micro:bit edge connector
  NRF_SAADC->CH[0].CONFIG =
      (SAADC_CH_CONFIG_RESP_Bypass   << SAADC_CH_CONFIG_RESP_Pos)   |
      (SAADC_CH_CONFIG_RESN_Bypass   << SAADC_CH_CONFIG_RESN_Pos)   |
      (SAADC_CH_CONFIG_GAIN_Gain1_4  << SAADC_CH_CONFIG_GAIN_Pos)   |
      (SAADC_CH_CONFIG_REFSEL_VDD1_4 << SAADC_CH_CONFIG_REFSEL_Pos) |
      (SAADC_CH_CONFIG_TACQ_10us     << SAADC_CH_CONFIG_TACQ_Pos)   |
      (SAADC_CH_CONFIG_MODE_SE       << SAADC_CH_CONFIG_MODE_Pos)   |
      (SAADC_CH_CONFIG_BURST_Disabled<< SAADC_CH_CONFIG_BURST_Pos);

  NRF_SAADC->CH[0].PSELP = SAADC_CH_PSELP_PSELP_AnalogInput0;
  NRF_SAADC->CH[0].PSELN = SAADC_CH_PSELN_PSELN_NC;

  // Enable END and STARTED interrupts
  NRF_SAADC->INTENSET = SAADC_INTENSET_END_Msk | SAADC_INTENSET_STARTED_Msk;

  NVIC_ClearPendingIRQ(SAADC_IRQn);
  NVIC_SetPriority(SAADC_IRQn, 1);
  NVIC_EnableIRQ(SAADC_IRQn);

  // Calibrate offset once
  NRF_SAADC->EVENTS_CALIBRATEDONE = 0;
  NRF_SAADC->TASKS_CALIBRATEOFFSET = 1;
  while (NRF_SAADC->EVENTS_CALIBRATEDONE == 0) {}
  NRF_SAADC->EVENTS_CALIBRATEDONE = 0;

  // Prime first buffer
  NRF_SAADC->RESULT.PTR = (uint32_t)saadc_buf[0];
  NRF_SAADC->RESULT.MAXCNT = SAMPLES_PER_BLOCK;

  NRF_SAADC->EVENTS_STARTED = 0;
  NRF_SAADC->TASKS_START = 1;
  while (NRF_SAADC->EVENTS_STARTED == 0) {}
  NRF_SAADC->EVENTS_STARTED = 0;
}

// ================= TIMER =================
void timer_init()
{
  NRF_TIMER4->TASKS_STOP = 1;
  NRF_TIMER4->MODE = TIMER_MODE_MODE_Timer;
  NRF_TIMER4->BITMODE = TIMER_BITMODE_BITMODE_16Bit;
  NRF_TIMER4->PRESCALER = 4;   // 16 MHz / 2^4 = 1 MHz
  NRF_TIMER4->CC[0] = 125;     // 1 MHz / 125 = 8 kHz
  NRF_TIMER4->SHORTS = TIMER_SHORTS_COMPARE0_CLEAR_Msk;
  NRF_TIMER4->TASKS_CLEAR = 1;
  NRF_TIMER4->TASKS_START = 1;
}

// ================= PPI =================
void ppi_init()
{
  NRF_PPI->CH[0].EEP = (uint32_t)&NRF_TIMER4->EVENTS_COMPARE[0];
  NRF_PPI->CH[0].TEP = (uint32_t)&NRF_SAADC->TASKS_SAMPLE;
  NRF_PPI->CHENSET = PPI_CHENSET_CH0_Msk;
}

// ================= ISR =================
extern "C" void SAADC_IRQHandler(void)
{
  if (NRF_SAADC->EVENTS_STARTED)
  {
    NRF_SAADC->EVENTS_STARTED = 0;

    // Arm next buffer
    NRF_SAADC->RESULT.PTR = (uint32_t)saadc_buf[next_buf];
    NRF_SAADC->RESULT.MAXCNT = SAMPLES_PER_BLOCK;
  }

  if (NRF_SAADC->EVENTS_END)
  {
    NRF_SAADC->EVENTS_END = 0;

    buf_ready[active_buf] = true;

    uint8_t old = active_buf;
    active_buf = next_buf;
    next_buf = old;

    NRF_SAADC->TASKS_START = 1;
  }
}

// ================= send packet =================
void send_packet(const int16_t *data)
{
  uint8_t header[2] = {HEADER1, HEADER2};

  Serial.write(header, 2);
  Serial.write((uint8_t*)&packet_id, 2);
  Serial.write((const uint8_t*)data, SAMPLES_PER_BLOCK * sizeof(int16_t));

  packet_id++;
}

// ================= setup =================
void setup()
{
  Serial.begin(BAUDRATE);
  delay(1000);

  saadc_init();
  timer_init();
  ppi_init();
}

// ================= loop =================
void loop()
{
  for (int i = 0; i < NUM_BUFFERS; i++)
  {
    if (buf_ready[i])
    {
      noInterrupts();
      buf_ready[i] = false;
      interrupts();

      send_packet(saadc_buf[i]);
    }
  }
}