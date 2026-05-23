/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include "ADS131M04.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_rx;
DMA_HandleTypeDef hdma_spi2_tx;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

//AC volatge turns ratio should be able to be adjusted by user
//#define TURN_RATIO  		33.941//26.788 // old ratio for hair dryer
float TURN_RATIO = 33.941f;

//full scale range flag
float FSR_flag = 0; // 0 at low range and 1 for high

// ── Hardware constants ────────────────────────────────────────────────────
#define SHUNT_OHMS          0.1f
#define CURRENT_CONVERSION  (-0.5f * 10.0f)   // voltage divider * op-amp gain
#define CT_A_PER_V          10.0f
//#define VOLATGE_GAIN        (0.5f * 0.2f)
#define VOLATGE_GAIN 		((4.0f/13.0f)*(1.0f/4.0f))

#define AC_VOLATGE_GAIN     ((5.0f / (5.0f + 9.242f)) * (1.0f / 5.0f))
//#define AC_CURRENT_GAIN		1.0f // for testing
#define AC_CURRENT_GAIN     (3.0f/5.0f) // voltage  divider
#define FSR_GAIN            10.0f

// Tuning factors — adjust these against multimeter readings
#define TUNING_FACTOR_CH0   1.0f   // AC current channel
#define TUNING_FACTOR_CH1   1.0f   // AC voltage channel

#define TUNING_FACTOR_CH2   1.0f   // DC current channel
#define TUNING_FACTOR_CH3   1.0f    // DC voltage channel
#define DC_AVG_SAMPLES 		256  // num DC samples to average

#define DC_VOLATGE_OFFSET       0.40095f
#define DC_CURRENT_OFFSET 		0.002961
//#define DC_VOLATGE_GAIN 		0.096476f   // measured real hardware gain
//#define DC_CURRENT_GAIN  (1.0f / 0.980f)

// ── DSP constants ─────────────────────────────────────────────────────────
//#define SAMPLE_RATE_HZ 		2295.96f
//#define SAMPLE_RATE_HZ   2000.0f

float SAMPLE_RATE_HZ = 2000.0f;
//#define SAMPLE_RATE_HZ      2048.0f
#define DC_BUFFER           100
#define FFT_SIZE            2048
#define FUND_MIN_HZ         20
#define FUND_MAX_HZ         1000
#define HALF_FFT_SIZE   	(FFT_SIZE / 2)
#define SPECTRUM_SIZE  		512

//Power measurements
#define AC_UL_RMS_LIMIT  0.01f
#define RAD_TO_DEG       57.2957795f

//FSR constants
//if high range selected for the next 2 0.5s cycles must also be high for 1s data
#define FSR_LOW_RANGE_MAX_A     1.0f   // switch to high gain below this
#define FSR_HIGH_RANGE_MIN_A    0.9f   // hysteresis: switch back above this
#define FSR_SETTLE_WINDOWS      2      // discard this many windows after switch

//DMA
//#define ADS_FRAME_BYTES 18

static uint8_t ads_tx_dma[ADS_FRAME_BYTES] = {0};  // NULL command frame
static uint8_t ads_rx_dma[ADS_FRAME_BYTES];

volatile uint8_t ads_dma_busy = 0;
volatile uint8_t ads_dma_done = 0;
volatile uint8_t ac_window_ready = 0;

static uint32_t sample_write_index = 0;
static uint32_t samples_since_process = 0;
static uint32_t total_samples_collected = 0;

volatile uint8_t ads_dma_enabled = 0;

volatile uint32_t dma_frame_count = 0;
volatile int32_t last_raw0 = 0;
volatile int32_t last_raw1 = 0;

// DSP buffers
static float32_t ac_voltage_buf[FFT_SIZE];
static float32_t ac_current_buf[FFT_SIZE];

static float32_t work_voltage_buf[FFT_SIZE];
static float32_t work_current_buf[FFT_SIZE];

// DMA writes into these ring buffers only
static float32_t ac_current_ring[FFT_SIZE];
static float32_t ac_voltage_ring[FFT_SIZE];

// ── DC sample buffers (active) ────────────────────────────────────────────
static float dc_voltage_ring[FFT_SIZE];
static float dc_current_ring[FFT_SIZE];

// ── AC buffers (commented out until AC hardware is tested) ────────────────
static float32_t ac_current_buf[FFT_SIZE];   // CH0 converted A
static float32_t ac_voltage_buf[FFT_SIZE];   // CH1 converted V
static float32_t raw_ch0_buf[FFT_SIZE];      // CH0 raw ADC V
static float32_t raw_ch1_buf[FFT_SIZE];      // CH1 raw ADC V
static float32_t fft_in[FFT_SIZE];
static float32_t fft_out[FFT_SIZE];

// fft out storage
static float32_t voltage_fft_out[FFT_SIZE];
static float32_t current_fft_out[FFT_SIZE];

// ── ADC / state ───────────────────────────────────────────────────────────
volatile uint8_t  adc_drdy_flag = 0;
volatile uint8_t  buffer_full   = 0;

ADS131M04_Handle adc;

volatile uint16_t ads_debug_rsp      = 0;
volatile int      ads_debug_stage    = 0;
volatile uint16_t ads_debug_ack      = 0;
volatile uint16_t ads_debug_expected = 0;
volatile uint8_t  ads_debug_reg      = 0;

char uartBuf[128];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

//Store all the measurements
typedef struct {
    float dc_voltage_V;
    float dc_current_A;
    float dc_power_W;

    float ac_voltage_Vrms;
    float ac_current_Arms;
    float ac_frequency_Hz;
    float ac_phase_deg;

    float ac_real_power_W;
    float ac_reactive_power_VAR;
    float ac_apparent_power_VA;
    float ac_power_factor;

    float ac_vpp_V;
    float ac_ipp_A;

    float thd_voltage_percent;
    float thd_current_percent;
} PowerMeasurements;

//AC spectrum
typedef struct {
	 float voltage[SPECTRUM_SIZE];
	 float current[SPECTRUM_SIZE];
} spectrums;


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Initialize buffer for global values
static PowerMeasurements meas;

static spectrums spec;

//for debugging with UART 2
void myprintf(const char *fmt, ...) {
  static char buffer[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  int len = strlen(buffer);
  HAL_UART_Transmit(&huart2, (uint8_t*)buffer, len, -1);

}

//blink measurement LED
static inline void toggle_measurement_led(void) {
    HAL_GPIO_TogglePin(MEAS_DONE_GPIO_Port, MEAS_DONE_Pin);
}

/* DSP pipeline:*/

// DC process:

//compute the DC voltage, current and power and apply hardware tuning
static void compute_dc_measurements(void) {

    float mean_v = 0.0f;
    float mean_i = 0.0f;

    //compute the measurement average
    arm_mean_f32(dc_voltage_ring, FFT_SIZE, &mean_v);
    arm_mean_f32(dc_current_ring, FFT_SIZE, &mean_i);

    //tune the real DC values before storing
    mean_v = mean_v - DC_VOLATGE_OFFSET;
    mean_i = mean_i - DC_CURRENT_OFFSET;

    //store the measurements and do some hardware tuning
    meas.dc_voltage_V = mean_v;
    meas.dc_current_A = mean_i;

    //compute the power
    meas.dc_power_W   = meas.dc_voltage_V * meas.dc_current_A;

}

// Compute DC measurements on the last half of the window
static void compute_dc_measurements_latest_half(void) {
    static float32_t dc_v_half[HALF_FFT_SIZE];
    static float32_t dc_i_half[HALF_FFT_SIZE];

    uint32_t idx = sample_write_index;

    // Go back HALF_FFT_SIZE samples from the current write position
    if (idx >= HALF_FFT_SIZE)
        idx -= HALF_FFT_SIZE;
    else
        idx = FFT_SIZE + idx - HALF_FFT_SIZE;

    // Copy latest half-window from ring buffer into linear buffers
    for (uint32_t n = 0; n < HALF_FFT_SIZE; n++) {

        dc_v_half[n] = dc_voltage_ring[idx];
        dc_i_half[n] = dc_current_ring[idx];

        idx++;
        if (idx >= FFT_SIZE)
            idx = 0;
    }

    float32_t mean_v = 0.0f;
    float32_t mean_i = 0.0f;

    arm_mean_f32(dc_v_half, HALF_FFT_SIZE, &mean_v);
    arm_mean_f32(dc_i_half, HALF_FFT_SIZE, &mean_i);

    meas.dc_voltage_V = mean_v - DC_VOLATGE_OFFSET;
    meas.dc_current_A = mean_i - DC_CURRENT_OFFSET;
    meas.dc_power_W   = meas.dc_voltage_V * meas.dc_current_A;
}

//compute the DC measurements on th last half of the window
static void compute_dc_measurements_latest_half(void) {
    float sum_v = 0.0f;
    float sum_i = 0.0f;

    uint32_t idx = sample_write_index;

    // go back HALF_FFT_SIZE samples
    if (idx >= HALF_FFT_SIZE)
        idx -= HALF_FFT_SIZE;
    else
        idx = FFT_SIZE + idx - HALF_FFT_SIZE;

    for (uint32_t n = 0; n < HALF_FFT_SIZE; n++)
    {
        sum_v += dc_voltage_ring[idx];
        sum_i += dc_current_ring[idx];

        idx++;
        if (idx >= FFT_SIZE)
            idx = 0;
    }

    meas.dc_voltage_V = (sum_v / HALF_FFT_SIZE) - DC_VOLATGE_OFFSET;
    meas.dc_current_A = (sum_i / HALF_FFT_SIZE) - DC_CURRENT_OFFSET;
    meas.dc_power_W   = meas.dc_voltage_V * meas.dc_current_A;
}

// AC process:

//Run an FFT with now window and get the complex output and spectrum from a given input
static HAL_StatusTypeDef run_fft(float32_t *input_buf, float32_t *complex_out, float32_t *spectrum_out) {

    static float32_t fft_work[FFT_SIZE];//working buffer

    arm_rfft_fast_instance_f32 rfft;//handle and hold the FFT

    // DC remove
    float32_t mean = 0.0f;

    arm_mean_f32(input_buf, FFT_SIZE, &mean);

    for (uint32_t i = 0; i < FFT_SIZE; i++)

    	fft_work[i] = input_buf[i] - mean;

    //run FFT on input
    if (arm_rfft_fast_init_f32(&rfft, FFT_SIZE) != ARM_MATH_SUCCESS)

    	return HAL_ERROR;

    arm_rfft_fast_f32(&rfft, fft_work, complex_out, 0);// save FFT for power calculations

    // compute and update the spectrum for the given input
    if (spectrum_out != NULL) {

    	for (uint32_t k = 1; k <= 500; k++) {// only observe 500 bins

            float32_t re = complex_out[2 * k];
            float32_t im = complex_out[2 * k + 1];
            spectrum_out[k] = sqrtf(re * re + im * im);
        }
    }

    return HAL_OK;
}


// can delete this was used before:
/*
// This function runs and fft a input buffer and stores it in a given spectrum frequency buffer
static HAL_StatusTypeDef run_fft_spectrum(float32_t *input_buf,
		float32_t *spectrum,
		float32_t *complex_out,
		float32_t *fundamental_freq_hz,
		uint8_t find_fundamental) {

    // copy to local buffer

    // DC removal is already done before this function is called
    memcpy(fft_in, input_buf, sizeof(float32_t) * FFT_SIZE);

    // input  buffer is DC free but subtract anyways for safety
    float32_t mean = 0.0f;

    arm_mean_f32(fft_in, FFT_SIZE, &mean);// compute the mean

    for (uint32_t i = 0; i < FFT_SIZE; i++) {

        fft_in[i] -= mean;//subtract the mean

        // Apply apply window
        float32_t w = 0.5f * (1.0f - arm_cos_f32((2.0f * PI * (float32_t)i) / (float32_t)(FFT_SIZE - 1)));

        fft_in[i] *= w;
    }

    //calculate FFT
    arm_rfft_fast_instance_f32 rfft;// FFT handler

    if (arm_rfft_fast_init_f32(&rfft, FFT_SIZE) != ARM_MATH_SUCCESS)

    	return HAL_ERROR;

    arm_rfft_fast_f32(&rfft, fft_in, fft_out, 0);//run FFT

    for (uint32_t k = 1; k <= 500; k++) {
        float32_t re  = fft_out[2 * k];
        float32_t im  = fft_out[2 * k + 1];
        float32_t mag = sqrtf(re * re + im * im);
        spectrum[k]   = mag;
    }

    //copy complex fft out
    if (complex_out != NULL)
    {
        memcpy(complex_out, fft_out, sizeof(float32_t) * FFT_SIZE);
    }

    // find_fundamental is now always 0 - zero crossing handles frequency
    // but keep the code safe in case called with 1
    if (find_fundamental && fundamental_freq_hz != NULL) {

        float32_t peak_mag = 0.0f;
        uint32_t  peak_bin = 0;

        for (uint32_t k = 1; k <= 500; k++) {

        	float32_t freq = (float32_t)k * (SAMPLE_RATE_HZ / (float32_t)FFT_SIZE);

        	if (freq >= FUND_MIN_HZ && freq <= FUND_MAX_HZ && spectrum[k] > peak_mag) {
                peak_mag = spectrum[k];
                peak_bin = k;
            }
        }
        *fundamental_freq_hz = (float32_t)peak_bin *(SAMPLE_RATE_HZ / (float32_t)FFT_SIZE);
    }

    return HAL_OK;
}
*/

//THD function that works directly on spectrum magnitudes
static float32_t calculate_thd_from_spectrum(float32_t *spectrum, float32_t fundamental_hz) {

    float32_t bin_width = SAMPLE_RATE_HZ / (float32_t)FFT_SIZE;
    uint32_t f1_bin = (uint32_t)((fundamental_hz / bin_width) + 0.5f);

    if (f1_bin < 1 || f1_bin > 500) return 0.0f;

    // Search +-2 bins for true fundamental peak
    float32_t fund_mag = 0.0f;
    uint32_t best_f1 = f1_bin;

    for (int32_t d = -2; d <= 2; d++) {

        uint32_t b = (uint32_t)((int32_t)f1_bin + d);
        if (b < 1 || b > 500) continue;
        if (spectrum[b] > fund_mag) { fund_mag = spectrum[b]; best_f1 = b; }
    }

    if (fund_mag < 1e-6f) return 0.0f;

    float32_t harmonic_sum_sq = 0.0f;

    for (uint32_t h = 2; ; h++) {

        uint32_t nominal = best_f1 * h;
        float32_t harmonic_freq = (float32_t)nominal * bin_width;
        if (harmonic_freq > 500.0f) break;
        if (nominal > (uint32_t)(FFT_SIZE / 2) - 1) break;

        float32_t h_mag = 0.0f;

        for (int32_t d = -2; d <= 2; d++) {

            uint32_t b = (uint32_t)((int32_t)nominal + d);
            if (b < 1 || b > 500) continue;
            if (spectrum[b] > h_mag) h_mag = spectrum[b];
        }

        harmonic_sum_sq += h_mag * h_mag;
    }

    return (sqrtf(harmonic_sum_sq) / fund_mag) * 100.0f;
}


//find the frequency of an AC wave with zero crossing
static float32_t calculate_frequency_zero_crossing(float32_t *signal_buf) {

	float32_t mean = 0.0f;

	arm_mean_f32(signal_buf, FFT_SIZE, &mean);

    // Find peak for minimum amplitude guard
    float32_t peak = 0.0f;
    for (uint32_t i = 0; i < FFT_SIZE; i++) {

        float32_t v = signal_buf[i] - mean;
        if (v < 0.0f) v = -v;
        if (v > peak) peak = v;
    }

    // Minimum amplitude to be considered a valid signal
    // Set to 10% of peak to reject noise but not real crossings
    float32_t min_amplitude = 0.10f * peak;

    uint32_t crossing_count = 0;
    uint32_t first_crossing = 0;
    uint32_t last_crossing  = 0;
    uint8_t  found_first    = 0;

    for (uint32_t i = 1; i < FFT_SIZE; i++) {

        float32_t prev = signal_buf[i - 1] - mean;
        float32_t curr = signal_buf[i]     - mean;

        // Simple rising zero crossing: negative to positive
        // Guard: peak must be meaningful (not noise)
        if (peak > min_amplitude && prev < 0.0f && curr >= 0.0f) {

        	if (!found_first) {

                first_crossing = i;
                found_first    = 1;
            }

            last_crossing = i;
            crossing_count++;
        }
    }

    if (crossing_count < 2)
        return 0.0f;

    return ((float32_t)crossing_count - 1.0f) *SAMPLE_RATE_HZ / (float32_t)(last_crossing - first_crossing);

}


//print out all the value stored in the same display as the text file
static void print_power_measurements(void)
{
    myprintf("\r\n=== POWER MEASUREMENTS STRUCT ===\r\n");

    myprintf("DC measurements: \r\n");

    myprintf("DC voltage           : %.4f V\r\n",   meas.dc_voltage_V);

    myprintf("DC current           : %.6f A\r\n",   meas.dc_current_A);

    myprintf("DC power             : %.4f W\r\n",   meas.dc_power_W);

    myprintf("AC measurements: \r\n");

    //voltage and current
    myprintf("AC Vpp               : %.4f V\r\n",   meas.ac_vpp_V);
    myprintf("AC voltage RMS       : %.4f V\r\n",   meas.ac_voltage_Vrms);
    myprintf("AC Ipp               : %.6f A\r\n",   meas.ac_ipp_A);
    myprintf("AC current RMS       : %.6f A\r\n",   meas.ac_current_Arms);

    //Frequency
    myprintf("AC frequency         : %.3f Hz\r\n",  meas.ac_frequency_Hz);
    myprintf("AC phase V-I         : %.3f deg\r\n", meas.ac_phase_deg);

    //Power
    myprintf("AC power factor      : %.4f\r\n",     meas.ac_power_factor);
    myprintf("AC real power        : %.4f W\r\n",   meas.ac_real_power_W);
    myprintf("AC reactive power    : %.4f VAR\r\n", meas.ac_reactive_power_VAR);
    myprintf("AC apparent power    : %.4f VA\r\n",  meas.ac_apparent_power_VA);

    //THD:
    myprintf("THD voltage          : %.3f %%\r\n", meas.thd_voltage_percent);
    myprintf("THD current          : %.3f %%\r\n", meas.thd_current_percent);

    myprintf("=== END STRUCT ===\r\n");
}


/*DSP loop per second calculations:*/

//does the DSP calculations per second
static HAL_StatusTypeDef process_window(void) {

    uint32_t t_start = HAL_GetTick();//start time

    // Update DC values from the DMA-filled DC ring buffers
    compute_dc_measurements();

    uint32_t t_end_dc = HAL_GetTick();// DC time end

    // ── Step 1: Copy raw buffers to work buffers ──────────────────────
    // ac_voltage_buf and ac_current_buf remain RAW throughout
    // so shift_ac_buffers_left_half always operates on raw data
    memcpy(work_voltage_buf, ac_voltage_buf, sizeof(float32_t) * FFT_SIZE);
    memcpy(work_current_buf, ac_current_buf, sizeof(float32_t) * FFT_SIZE);

    // ── Step 2: DC remove work buffers only ───────────────────────────
    float32_t v_mean = 0.0f, i_mean = 0.0f;
    arm_mean_f32(work_voltage_buf, FFT_SIZE, &v_mean);
    arm_mean_f32(work_current_buf, FFT_SIZE, &i_mean);

    for (uint32_t i = 0; i < FFT_SIZE; i++) {

        work_voltage_buf[i] -= v_mean;
        work_current_buf[i] -= i_mean;
    }

    // ── Step 3: Zero crossing on DC-free work buffer ──────────────────
    meas.ac_frequency_Hz = calculate_frequency_zero_crossing(work_voltage_buf);

    // ── Step 4: FFT for spectrum on work buffers ──────────────────────
    /*
    if (run_fft_spectrum(work_voltage_buf, spec.voltage, voltage_fft_out, NULL, 0) != HAL_OK) {

    	myprintf("Voltage FFT FAILED\r\n");
        return HAL_ERROR;
    }

    if (run_fft_spectrum(work_current_buf, spec.current, current_fft_out, NULL, 0) != HAL_OK) {

    	myprintf("Current FFT FAILED\r\n");
        return HAL_ERROR;
    }
	*/

    //run the FFT for voltage and current
    if (run_fft(work_voltage_buf, voltage_fft_out, spec.voltage) != HAL_OK) {
        myprintf("Voltage FFT FAILED\r\n");
        return HAL_ERROR;
    }

    if (run_fft(work_current_buf, current_fft_out, spec.current) != HAL_OK) {
        myprintf("Current FFT FAILED\r\n");
        return HAL_ERROR;
    }

    // ── Step 5: Power measurements ────────────────────────────────────
    // compute_ac_power_measurements uses ac_voltage_buf/ac_current_buf
    // globally so temporarily point them at work bufs by copying
    // BUT do not copy back afterwards - use a local call instead
    // Simplest fix: call with work buffers via a wrapper
    // Since we cannot easily change the function signature right now,
    // swap globals temporarily, compute, then restore raw data
    // Actually cleanest: just compute inline here using work bufs

    // Inline power computation using work buffers directly
    {
        float32_t mean_v = 0.0f, mean_i = 0.0f;
        // work bufs are already DC-free so mean will be ~0
        // but subtract anyway for safety
        arm_mean_f32(work_voltage_buf, FFT_SIZE, &mean_v);
        arm_mean_f32(work_current_buf, FFT_SIZE, &mean_i);

        float32_t sum_v2 = 0.0f, sum_i2 = 0.0f, sum_p = 0.0f;
        float32_t v_min = work_voltage_buf[0] - mean_v;
        float32_t v_max = work_voltage_buf[0] - mean_v;
        float32_t i_min = work_current_buf[0] - mean_i;
        float32_t i_max = work_current_buf[0] - mean_i;

        for (uint32_t n = 0; n < FFT_SIZE; n++) {

            float32_t v = work_voltage_buf[n] - mean_v;
            float32_t i = work_current_buf[n] - mean_i;

            sum_v2 += v * v;
            sum_i2 += i * i;
            sum_p  += v * i;

            if (v < v_min) v_min = v;
            if (v > v_max) v_max = v;
            if (i < i_min) i_min = i;
            if (i > i_max) i_max = i;
        }

        meas.ac_voltage_Vrms      = sqrtf(sum_v2 / FFT_SIZE);
        meas.ac_current_Arms      = sqrtf(sum_i2 / FFT_SIZE);
        meas.ac_vpp_V             = v_max - v_min;
        meas.ac_ipp_A             = i_max - i_min;
        meas.ac_real_power_W      = sum_p / FFT_SIZE;
        meas.ac_apparent_power_VA = meas.ac_voltage_Vrms * meas.ac_current_Arms;

        // check for UL
        if (meas.ac_voltage_Vrms < AC_UL_RMS_LIMIT ||
            meas.ac_current_Arms < AC_UL_RMS_LIMIT ||
            meas.ac_apparent_power_VA < 0.0001f)
        {
            meas.ac_phase_deg          = 0.0f;
            meas.ac_power_factor       = 0.0f;
            meas.ac_reactive_power_VAR = 0.0f;
        }
        else
        {
            meas.ac_power_factor = meas.ac_real_power_W / meas.ac_apparent_power_VA;

            if (meas.ac_power_factor >  1.0f) meas.ac_power_factor =  1.0f;
            if (meas.ac_power_factor < -1.0f) meas.ac_power_factor = -1.0f;

            float32_t bin_width = SAMPLE_RATE_HZ / (float32_t)FFT_SIZE;
            uint32_t k = (uint32_t)((meas.ac_frequency_Hz / bin_width) + 0.5f);

            if (k < 1)   k = 1;
            if (k > 500) k = 500;

            //float32_t v_re = 0.0f, v_im = 0.0f;
            //float32_t i_re = 0.0f, i_im = 0.0f;

            //float32_t bin_width = SAMPLE_RATE_HZ / (float32_t)FFT_SIZE;

            //uint32_t k = (uint32_t)((meas.ac_frequency_Hz / bin_width) + 0.5f);

            if (k < 1) k = 1;
            if (k >= FFT_SIZE / 2) k = (FFT_SIZE / 2) - 1;

            // CMSIS real FFT packed output
            float32_t v_re = voltage_fft_out[2 * k];
            float32_t v_im = voltage_fft_out[2 * k + 1];

            float32_t i_re = current_fft_out[2 * k];
            float32_t i_im = current_fft_out[2 * k + 1];

            float32_t phase_v = atan2f(v_im, v_re);
            float32_t phase_i = atan2f(i_im, i_re);

            float32_t phase_rad = phase_v - phase_i;

            while (phase_rad >  PI) phase_rad -= 2.0f * PI;
            while (phase_rad < -PI) phase_rad += 2.0f * PI;

            meas.ac_phase_deg = phase_rad * RAD_TO_DEG;

            meas.ac_reactive_power_VAR = meas.ac_apparent_power_VA * sinf(phase_rad);
            /*
            for (uint32_t n = 0; n < FFT_SIZE; n++){
                float32_t angle = 2.0f * PI * (float32_t)k *(float32_t)n / (float32_t)FFT_SIZE;
                float32_t c = arm_cos_f32(angle);
                float32_t s = arm_sin_f32(angle);

                float32_t v = work_voltage_buf[n] - mean_v;
                float32_t i = work_current_buf[n] - mean_i;

                v_re += v * c;  v_im -= v * s;
                i_re += i * c;  i_im -= i * s;
            }

            float32_t phase_v   = atan2f(v_im, v_re);
            float32_t phase_i   = atan2f(i_im, i_re);
            float32_t phase_rad = phase_v - phase_i;

            while (phase_rad >  PI) phase_rad -= 2.0f * PI;
            while (phase_rad < -PI) phase_rad += 2.0f * PI;

            meas.ac_phase_deg          = phase_rad * RAD_TO_DEG;
            meas.ac_reactive_power_VAR =
                meas.ac_apparent_power_VA * sinf(phase_rad);
        */
        }
    }

    // ── Step 6: THD on work buffers ───────────────────────────────────
    //meas.thd_voltage_percent =calculate_thd_from_raw(work_voltage_buf, meas.ac_frequency_Hz);
    //meas.thd_current_percent =calculate_thd_from_raw(work_current_buf, meas.ac_frequency_Hz);

    meas.thd_voltage_percent = calculate_thd_from_spectrum(spec.voltage, meas.ac_frequency_Hz);
    meas.thd_current_percent = calculate_thd_from_spectrum(spec.current, meas.ac_frequency_Hz);

    // ── ac_voltage_buf and ac_current_buf are still RAW here ──────────
    // shift_ac_buffers_left_half will operate on untouched raw data ✓

    uint32_t t_done = HAL_GetTick();// end time

    //for debugging
    print_power_measurements();//print all measurments in the struct

    myprintf("DSP_ms=%lu\r\n", (unsigned long)(t_done - t_start));
    myprintf("DC_ms=%lu\r\n", (unsigned long)(t_end_dc - t_start));//DC computation time

    //check if we  need to switch to full scale range

    return HAL_OK;
}


static int32_t ads_extract_sample(uint8_t *rx, uint8_t word_index) {
    uint8_t base = word_index * 3;

    uint32_t raw =
        ((uint32_t)rx[base]     << 16) |
        ((uint32_t)rx[base + 1] << 8)  |
        ((uint32_t)rx[base + 2]);

    if (raw & 0x800000)
        raw |= 0xFF000000;

    return (int32_t)raw;
}

//convert raw to move
static float ads_raw_to_mv(int32_t raw) {
    return ((float)raw / 8388607.0f) * 1200.0f; // gain = 1
}


// copy the latest dma window to the buffer to be processed
static void copy_latest_dma_window_to_processing_buffers(void) {
    uint32_t idx = sample_write_index;

    for (uint32_t i = 0; i < FFT_SIZE; i++)
    {
        ac_voltage_buf[i] = ac_voltage_ring[idx];
        ac_current_buf[i] = ac_current_ring[idx];

        idx++;

        if (idx >= FFT_SIZE)
            idx = 0;
    }

}

/*
//check and count the full scale range
static void update_current_range_switch(void) {

	if (fsr_settle_count > 0) {
        fsr_settle_count--;
        return;
    }

    if (!high_range_flag && meas.ac_current_Arms < FSR_LOW_THRESHOLD_A) {
        // Low current detected: switch analogue mux to higher gain range
        HAL_GPIO_WritePin(FSR_SWITCH_GPIO_Port, FSR_SWITCH_Pin, GPIO_PIN_SET);

        high_range_flag = 1;
        fsr_settle_count = FSR_SETTLE_WINDOWS;
    }
    else if (high_range_flag && meas.ac_current_Arms > FSR_HIGH_THRESHOLD_A) {
        // Current too high: switch back to lower gain range
        HAL_GPIO_WritePin(FSR_SWITCH_GPIO_Port, FSR_SWITCH_Pin, GPIO_PIN_RESET);

        high_range_flag = 0;
        fsr_settle_count = FSR_SETTLE_WINDOWS;
    }

}
*/

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */


  HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n===== BOOT =====\r\n", 20, 1000);

  // ── 1. CMSIS-DSP sanity ─────────────────────────────────────────────────
  float32_t testInput[4] = {1.0f, 2.0f, 3.0f, 4.0f};
  float32_t testResult = 0.0f;
  arm_mean_f32(testInput, 4, &testResult);
  myprintf("[1] arm_mean_f32=%.4f (expect 2.5)\r\n", testResult);

  // ── 2. START CLKIN — MUST happen before ADS131M04_Init ──────────────────
  // PA11 = TIM1_CH4 PWM at 8MHz (PSC=0, ARR=1, CCR=1)
  // The ADC digital core and reset sequencer need this clock.
  // Without CLKIN, DRDY will never toggle and init will always time out.
  HAL_Delay(5);
  myprintf("[2] CLKIN on PA8 MCO1 HSI/2 = 8MHz\r\n");

  // ── 3. GPIO pin states ───────────────────────────────────────────────────
  GPIO_PinState rst  = HAL_GPIO_ReadPin(ADC_RST_GPIO_Port, ADC_RST_Pin);
  GPIO_PinState cs   = HAL_GPIO_ReadPin(ADC_CS_GPIO_Port,  ADC_CS_Pin);
  GPIO_PinState drdy = HAL_GPIO_ReadPin(ADC_DRDY_GPIO_Port, ADC_DRDY_Pin);
  myprintf("[3] RST=%d(exp 1)  CS=%d(exp 1)  DRDY=%d\r\n", rst, cs, drdy);

  myprintf("[4] ADS131M04_Init...\r\n");

  ADS131M04_Config adcCfg = {
      .hspi      = &hspi2,
      .cs_port   = ADC_CS_GPIO_Port,
      .cs_pin    = ADC_CS_Pin,
      .drdy_port = ADC_DRDY_GPIO_Port,
      .drdy_pin  = ADC_DRDY_Pin,
      .rst_port  = ADC_RST_GPIO_Port,
      .rst_pin   = ADC_RST_Pin,
      .pga       = { ADS_PGA_1, ADS_PGA_1, ADS_PGA_1, ADS_PGA_1 },
      .osr       =  ADS_OSR_2048,
      .pwr       = ADS_CLOCK_PWR_HR
  };

  HAL_StatusTypeDef initRet = ADS131M04_Init(&adc, &adcCfg);
  myprintf("    Init returned: %d\r\n", (int)initRet);

  if (initRet != HAL_OK) {
      myprintf("    !! ADS init failed\r\n");
      myprintf("    debug stage = %d\r\n", ads_debug_stage);
      myprintf("    debug rsp   = 0x%04X\r\n", ads_debug_rsp);

      myprintf("    debug reg      = 0x%02X\r\n", ads_debug_reg);
      myprintf("    expected ack   = 0x%04X\r\n", ads_debug_expected);
      myprintf("    actual ack     = 0x%04X\r\n", ads_debug_ack);

      Error_Handler();
  }

  myprintf("    Init OK!\r\n");

  // debug here
  /*
  uint16_t clock_readback = 0;
  uint16_t mode_readback  = 0;
  uint16_t gain1_readback = 0;

  HAL_StatusTypeDef rb1 = ADS131M04_ReadReg(&adc, ADS_REG_CLOCK, &clock_readback);
  HAL_StatusTypeDef rb2 = ADS131M04_ReadReg(&adc, ADS_REG_MODE,  &mode_readback);
  HAL_StatusTypeDef rb3 = ADS131M04_ReadReg(&adc, ADS_REG_GAIN1, &gain1_readback);

  myprintf("\r\n=== REGISTER READBACK ===\r\n");
  myprintf("CLOCK reg : 0x%04X (ret=%d)\r\n", clock_readback, (int)rb1);
  myprintf("  expected: 0x%04X\r\n",
           (unsigned)(ADS_CLOCK_CH_ALL | ADS_OSR_2048 | ADS_CLOCK_PWR_HR));
  myprintf("  OSR bits [4:2] = %u (want 4 for OSR_2048)\r\n",
           (clock_readback >> 2) & 0x7);
  myprintf("  PWR bits [1:0] = %u (want 2 for HR)\r\n",
           clock_readback & 0x3);
  myprintf("  CH_EN bits[11:8] = 0x%X (want 0xF)\r\n",
           (clock_readback >> 8) & 0xF);
  myprintf("MODE reg  : 0x%04X (ret=%d)\r\n", mode_readback,  (int)rb2);
  myprintf("  expected: 0x%04X\r\n", (unsigned)ADS_MODE_DEFAULT);
  myprintf("GAIN1 reg : 0x%04X (ret=%d)\r\n", gain1_readback, (int)rb3);
  myprintf("=========================\r\n\r\n");
 */

   //myprintf("\r\n===== LOOP =====\r\n");
	 HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_SET);

	  ads_dma_busy = 0;
	  sample_write_index = 0;
	  samples_since_process = 0;
	  total_samples_collected = 0;

	ads_dma_enabled = 1;

  	myprintf("\r\nWaiting for initial 1 second DMA capture...\r\n");

  	uint32_t last_print = HAL_GetTick();

  	while (total_samples_collected < FFT_SIZE) {

  		if ((HAL_GetTick() - last_print) >= 500) {
  	        last_print = HAL_GetTick();

  	        myprintf(
  	            "samples=%lu busy=%u drdy=%u cs=%u\r\n",
  	            (unsigned long)total_samples_collected,
  	            ads_dma_busy,
  	            HAL_GPIO_ReadPin(ADC_DRDY_GPIO_Port, ADC_DRDY_Pin),
  	            HAL_GPIO_ReadPin(ADC_CS_GPIO_Port, ADC_CS_Pin)
  	        );
  	    }
  	}

  	myprintf("Initial capture done\r\n");

  	copy_latest_dma_window_to_processing_buffers();

  	process_window();

  	toggle_measurement_led(); // toggle measurement done LED

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	    if (ac_window_ready) {

	        ac_window_ready = 0;

	        // Reorder circular buffer into normal 0..FFT_SIZE-1 order
	        copy_latest_dma_window_to_processing_buffers();

	        process_window();

	        toggle_measurement_led(); // toggle measurement done LED
	    }

  	  }

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_HSI, RCC_MCODIV_2);
}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_ON_GPIO_Port, LED_ON_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, FSR_SWITCH_Pin|MEAS_DONE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, ADC_RST_Pin|ADC_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_ON_Pin */
  GPIO_InitStruct.Pin = LED_ON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_ON_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : FSR_SWITCH_Pin MEAS_DONE_Pin */
  GPIO_InitStruct.Pin = FSR_SWITCH_Pin|MEAS_DONE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : ADC_RST_Pin ADC_CS_Pin */
  GPIO_InitStruct.Pin = ADC_RST_Pin|ADC_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : ADC_DRDY_Pin */
  GPIO_InitStruct.Pin = ADC_DRDY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ADC_DRDY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF0_MCO;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {

    if (GPIO_Pin == ADC_DRDY_Pin && ads_dma_enabled) {

    	if (!ads_dma_busy) {
            ads_dma_busy = 1;

            HAL_GPIO_WritePin(
                ADC_CS_GPIO_Port,
                ADC_CS_Pin,
                GPIO_PIN_RESET
            );

            HAL_StatusTypeDef ret =
                HAL_SPI_TransmitReceive_DMA(
                    &hspi2,
                    ads_tx_dma,
                    ads_rx_dma,
                    ADS_FRAME_BYTES
                );
        }
    }
}


//DMA complete call back and store 1 sample
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {

	//debug
	static uint32_t dbg = 0;

	dbg++;

    if (hspi->Instance == SPI2) {
        HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_SET);
        ads_dma_busy = 0;

        //Get DC measurements
        int32_t raw2 = ads_extract_sample(ads_rx_dma, 3); // CH2
        int32_t raw3 = ads_extract_sample(ads_rx_dma, 4); // CH3

        float raw_v2 = ads_raw_to_mv(raw2) / 1000.0f;// DC current
        float raw_v3 = ads_raw_to_mv(raw3) / 1000.0f;// DC voltage

        //tune volatge
        //float dc_voltage = ((raw_v3 + DC_VOLATGE_OFFSET) / VOLATGE_GAIN) *TUNING_FACTOR_CH3;
        float dc_voltage = raw_v3 / VOLATGE_GAIN;

        //tune current
        float dc_current = raw_v2 / CURRENT_CONVERSION;

        dc_voltage_ring[sample_write_index] = dc_voltage;
        dc_current_ring[sample_write_index] = dc_current;

        //Get AC measurements

        int32_t raw0 = ads_extract_sample(ads_rx_dma, 1); // CH0
        int32_t raw1 = ads_extract_sample(ads_rx_dma, 2); // CH1

    	dma_frame_count++;
    	last_raw0 = raw0;
    	last_raw1 = raw1;

        float raw_v0 = ads_raw_to_mv(raw0) / 1000.0f;
        float raw_v1 = ads_raw_to_mv(raw1) / 1000.0f;

        float conv_current = (raw_v0 / AC_CURRENT_GAIN) *CT_A_PER_V *TUNING_FACTOR_CH0;

        float conv_voltage = ((raw_v1 / AC_VOLATGE_GAIN) *TUNING_FACTOR_CH1) *TURN_RATIO;

        raw_ch0_buf[sample_write_index] = raw_v0;
        raw_ch1_buf[sample_write_index] = raw_v1;

        ac_current_ring[sample_write_index] = conv_current;
        ac_voltage_ring[sample_write_index] = conv_voltage;

        sample_write_index++;
        if (sample_write_index >= FFT_SIZE)
            sample_write_index = 0;

        if (total_samples_collected < FFT_SIZE)
            total_samples_collected++;

        samples_since_process++;

        if (total_samples_collected >= FFT_SIZE &&
            samples_since_process >= HALF_FFT_SIZE)
        {
            samples_since_process = 0;
            ac_window_ready = 1;
        }
    }
}


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
