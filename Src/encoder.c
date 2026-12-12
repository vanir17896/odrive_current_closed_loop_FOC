#include "encoder.h"
#include "main.h"
#include "spi.h"
#include "math.h"

/* AS5047P 16-bit read commands (bit15 = even parity, bit14 = 1 for read) */
#define AS5047_CMD_READ_ANGLECOM    0xFFFFU
#define AS5047_CMD_READ_ERRFL       0x4001U
#define AS5047_ERR_FLAG_BIT         0x4000U
#define AS5047_ANGLE_MASK           0x3FFFU
#define AS5047_SPI_GUARD            2000U


static volatile uint16_t s_raw_angle = 0U;
static volatile float s_mech_angle = 0.0f;
static volatile bool s_valid = false;
static volatile uint32_t s_error_count = 0U;

static int8_t s_dir = 1;
static float s_elec_offset = 0.0f;


/* encoder PLL variables */
static uint16_t s_prev_raw = 0U;
static int32_t s_shadow_count = 0;
static int32_t s_pos_est_int = 0;
static float s_pos_est_frac = 0.0f;
static float s_vel_cps = 0.0f;
static bool s_pll_inited = false;


static void as5047_cs_delay(void)
{
    for(volatile uint32_t i = 0U; i < 20U; i++)
    {
        __NOP();
    }
}

static bool as5047_check_even_parity(uint16_t word)
{
    uint16_t x = word;
    x ^= (x >> 8);
    x ^= (x >> 4);
    x ^= (x >> 2);
    x ^= (x >> 1);
    return ((x & 1U) == 0U);
}

static float wrap_two_pi(float angle)
{
    while(angle >= ENCODER_TWO_PI)
    {
        angle -= ENCODER_TWO_PI;
    }
    while(angle < 0.0f)
    {
        angle += ENCODER_TWO_PI;
    }

    return angle;
}

static bool as5047_spi_transfer(uint16_t tx_word, uint16_t * rx_word)
{
    SPI_TypeDef *spi = hspi3.Instance;
    uint32_t guard;

    /* Make sure DRV8301 CS is high before talking to AS5047P */
    HAL_GPIO_WritePin(M0_nCS_GPIO_Port, M0_nCS_Pin, GPIO_PIN_SET);

    HAL_GPIO_WritePin(GPIO_4_GPIO_Port, GPIO_4_Pin, GPIO_PIN_RESET);
    as5047_cs_delay();

    //clear old RX data
    if(READ_BIT(spi->SR, SPI_SR_RXNE) != 0U)
    {
        (void)spi->DR;
    }

    guard = AS5047_SPI_GUARD;
    while(READ_BIT(spi->SR, SPI_SR_TXE) == 0U)
    {
        if(--guard == 0U)
        {
            HAL_GPIO_WritePin(GPIO_4_GPIO_Port, GPIO_4_Pin, GPIO_PIN_SET);
            return false;
        }
    }

    spi->DR = tx_word;
    guard = AS5047_SPI_GUARD;
    while(READ_BIT(spi->SR, SPI_SR_RXNE) == 0U)
    {
        if(--guard == 0U)
        {
            HAL_GPIO_WritePin(GPIO_4_GPIO_Port, GPIO_4_Pin, GPIO_PIN_SET);
            return false;
        }
    }
    uint16_t rx = (uint16_t)spi->DR;

    guard = AS5047_SPI_GUARD;
    while(READ_BIT(spi->SR, SPI_SR_BSY) != 0U)
    {
        if(--guard == 0U)
        {
            HAL_GPIO_WritePin(GPIO_4_GPIO_Port, GPIO_4_Pin, GPIO_PIN_SET);
            return false;
        }
    }


    as5047_cs_delay();
    HAL_GPIO_WritePin(GPIO_4_GPIO_Port, GPIO_4_Pin, GPIO_PIN_SET);
    as5047_cs_delay();

    if(rx_word != NULL)
    {
        *rx_word = rx;
    }

    return true;
}


bool encoder_init(void);

/* read new angle from AS5047P ; return true if frame is valid */
bool encoder_update(void);

// [0..2pi) rad
float get_electrical_angle(void);

/* save dir -1/+1 and electrical zero offset after align */
void encoder_set_calibration(int8_t dir, float elec_offset);


bool encoder_is_valid(void);

encoder_state_t encoder_get_state(void);


bool encoder_init(void)
{
    s_valid = false;
    s_error_count = 0U;
    s_dir = 1;
    s_elec_offset = 0.0f;

    /* set GPIO 4 as output high */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_4_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIO_4_GPIO_Port, &gpio);
    HAL_GPIO_WritePin(GPIO_4_GPIO_Port, GPIO_4_Pin, GPIO_PIN_SET);

    __HAL_SPI_ENABLE(&hspi3);

    uint16_t dummy = 0U;
    (void)as5047_spi_transfer(AS5047_CMD_READ_ERRFL, &dummy);
    (void)as5047_spi_transfer(AS5047_CMD_READ_ANGLECOM, &dummy);

    return encoder_update();
}




bool encoder_update(void)
{
    uint16_t rx = 0U;

    if(!as5047_spi_transfer(AS5047_CMD_READ_ANGLECOM, &rx))
    {
        s_valid = false;
        s_error_count++;
        return false;
    }

    if(!as5047_check_even_parity(rx) || ((rx & AS5047_ERR_FLAG_BIT)!= 0U))
    {
        s_valid = false;
        s_error_count++;
        return false;
    }

    uint16_t raw = rx & AS5047_ANGLE_MASK;
    s_raw_angle = raw;
    s_mech_angle = ((float)raw * ENCODER_TWO_PI) / (float)ENCODER_CPR;
    s_valid = true;
    return true;


}

float get_electrical_angle(void)
{
    float raw_elec = (float)s_dir * (float)MOTOR_POLE_PAIRS * s_mech_angle - s_elec_offset;
    return wrap_two_pi(raw_elec);
}


void encoder_set_calibration(int8_t dir, float elec_offset)
{
    s_dir = (dir >= 0) ? 1: -1;
    s_elec_offset = wrap_two_pi(elec_offset);
}

bool encoder_is_valid(void)
{
    return s_valid;
}

encoder_state_t encoder_get_state(void)
{
    encoder_state_t st;
    st.raw_angle = s_raw_angle;
    st.mech_angle = s_mech_angle;
    st.elec_angle = get_electrical_angle();
    st.dir = s_dir;
    st.elec_offset = s_elec_offset;
    st.error_count = s_error_count;
    st.valid = s_valid;
    return st;
}


void encoder_pll_reset(void)
{
    s_prev_raw     = s_raw_angle;
    s_shadow_count = 0;
    s_pos_est_int  = 0;
    s_pos_est_frac = 0.0f;
    s_vel_cps      = 0.0f;
    s_pll_inited   = true;
}

void encoder_pll_update(float ts)
{
    if (!s_valid) { return; }
    if (!s_pll_inited)
    {
        encoder_pll_reset();
        return;
    }

    /* 1. Unwrap góc 14-bit (0..16383) -> tổng xung đa vòng có dấu theo s_dir */
    int32_t delta = (int32_t)s_raw_angle - (int32_t)s_prev_raw;
    if (delta >  (int32_t)(ENCODER_CPR / 2U)) { delta -= (int32_t)ENCODER_CPR; }
    if (delta < -(int32_t)(ENCODER_CPR / 2U)) { delta += (int32_t)ENCODER_CPR; }
    s_prev_raw = s_raw_angle;
    s_shadow_count += (int32_t)s_dir * delta;

    /* 2. Dự đoán vị trí mới */
    s_pos_est_frac += ts * s_vel_cps;
    int32_t carry = (int32_t)floorf(s_pos_est_frac);
    s_pos_est_int  += carry;
    s_pos_est_frac -= (float)carry;

    /* 3. Sai số và hiệu chỉnh PLL (giảm chấn tới hạn theo chuẩn ODrive) */
    const float kp = 2.0f * ENCODER_PLL_BW_RAD_S;
    const float ki = 0.25f * kp * kp;
    float err = (float)(s_shadow_count - s_pos_est_int) - s_pos_est_frac;

    s_pos_est_frac += ts * kp * err;
    s_vel_cps      += ts * ki * err;

    /* Chuẩn hóa lại phần lẻ về [0, 1) */
    carry = (int32_t)floorf(s_pos_est_frac);
    s_pos_est_int  += carry;
    s_pos_est_frac -= (float)carry;
}

float encoder_get_pos_rad(void)
{
    float counts = (float)s_pos_est_int + s_pos_est_frac;
    return counts * (ENCODER_TWO_PI / (float)ENCODER_CPR);
}

float encoder_get_vel_rad_s(void)
{
    return s_vel_cps * (ENCODER_TWO_PI / (float)ENCODER_CPR);
}















