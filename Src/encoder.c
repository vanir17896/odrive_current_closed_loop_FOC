#include "encoder.h"
#include "main.h"
#include "spi.h"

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
            halwritepin(GPIO_4_GPIO_Port, GPIO_4_Pin, GPIO_PIN_SET);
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
