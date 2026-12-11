#include "drv8301.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "spi.h"

#define DRV8301_CMD_WRITE(reg,val)  ((uint16_t)((((reg) & 0x0FU) << 11) | ((val) & 0x07FFU))) // write bit 15 = 0
#define DRV8301_CMD_READ(reg)       ((uint16_t)(0x8000U | (((reg) & 0x0FU) << 11))) //read bit 15 = 1
#define DRV8301_DATA_MASK           0x07FFU // remove 5bit MSB (15..11) and only use data: 10..0 
#define DRV8301_FRAME_FAULT_BIT     0X8000U // 1000 0000 0000 0000: check bit 15 in RX


/* Control Register 1 (0x02) */
#define DRV8301_GATE_CURR_1_7A       (0U << 0)
#define DRV8301_GATE_CURR_0_7A       (1U << 0)
#define DRV8301_GATE_CURR_0_25A      (2U << 0)
#define DRV8301_GATE_RESET           (1U << 2)
#define DRV8301_PWM_MODE_6PWM        (0U << 3)
#define DRV8301_OC_MODE_LIMIT        (0U << 4)
#define DRV8301_OC_MODE_LATCH_SD     (1U << 4)
#define DRV8301_OC_ADJ_SET(x)        (((uint16_t)(x) & 0x1FU) << 6)


/* Control Register 2 (0x03) */
#define DRV8301_OCTW_BOTH            (0U << 0)
#define DRV8301_GAIN_10              (0U << 2)
#define DRV8301_GAIN_20              (1U << 2)
#define DRV8301_GAIN_40              (2U << 2)
#define DRV8301_GAIN_80              (3U << 2)
#define DRV8301_DC_CAL_CH1           (1U << 4)
#define DRV8301_DC_CAL_CH2           (1U << 5)
#define DRV8301_OC_TOFF_CBC          (0U << 6)


static bool s_drv_ready = false;



static void drv8301_cs_delay(void)
{
    for(volatile uint32_t i = 0U; i < 45U; i++)
    {
        __NOP();
    }
}

bool drv8301_transfer(uint16_t tx_word, uint16_t *rx_word)
{
    uint16_t rx = 0U;
    
    // Set PC13 = LOW to start SPI
    HAL_GPIO_WritePin(M0_nCS_GPIO_Port, M0_nCS_Pin, GPIO_PIN_RESET);
    drv8301_cs_delay(); // wait 1us

    /*1frame = 16-bit*/
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi3, (uint8_t *) &tx_word, (uint8_t *)&rx, 1U, 10U);
    drv8301_cs_delay();

    // Set PC13 = HIGH to stop SPI
    HAL_GPIO_WritePin(M0_nCS_GPIO_Port, M0_nCS_Pin, GPIO_PIN_SET);
    drv8301_cs_delay();


    if(rx_word != NULL)
    {
        *rx_word = rx;
    }
    return (st == HAL_OK);
}

static bool drv8301_write_reg(uint8_t reg, uint16_t val)
{
    return drv8301_transfer(DRV8301_CMD_WRITE(reg, val), NULL);
}

static bool drv8301_read_reg(uint8_t reg, uint16_t *val)
{
    uint16_t dummy = 0U;
    uint16_t rx = 0U;

    /* Frame 1: check register address */
    if(!drv8301_transfer(DRV8301_CMD_READ(reg), &dummy))
    {
        return false;
    }

    /* Frame 2: receive data */
    if(!drv8301_transfer(DRV8301_CMD_READ(DRV8301_REG_STATUS1), &rx))
    {
        return false;
    }

    if((rx & DRV8301_FRAME_FAULT_BIT) != 0U)
    {
        return false;
    }

    *val = rx & DRV8301_DATA_MASK;
    return true;
}

bool drv8301_init(void)
{
    s_drv_ready = false;
    HAL_GPIO_WritePin(M0_nCS_GPIO_Port, M0_nCS_Pin, GPIO_PIN_SET);

    /* Reset and enable DRV8301 - EN_GATE */
    HAL_GPIO_WritePin(EN_GATE_GPIO_Port, EN_GATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(2U); // Datasheet Pg.10:  <10us: quick reset; >20us : full rs 
    HAL_GPIO_WritePin(EN_GATE_GPIO_Port, EN_GATE_Pin, GPIO_PIN_SET);
    HAL_Delay(15U); // Datasheet Pg.10:  min 5ms, max 10ms to init EN_GATE

    /* ensure SPI communication through DEVICE_ID*/
    uint16_t status2 = 0U;
    if(!drv8301_read_reg(DRV8301_REG_STATUS2, &status2))
    {
        return false;
    }
    if((status2 & DRV8301_STAT2_DEV_ID_MASK) != DRV8301_EXPECTED_DEV_ID)
    {
        return false;
    }

    /* Pg.20: CTRL1: 6-PWM, gate current 1.7A, OC latch shutdown, OC_ADJ = 6 (~0.123V Vds) */
    const uint16_t ctrl1_cfg = DRV8301_GATE_CURR_1_7A | DRV8301_PWM_MODE_6PWM | DRV8301_OC_MODE_LATCH_SD | DRV8301_OC_ADJ_SET(6U);

    /* Pg.20: CTRL2: GAIN = 80 V/V, report both OC&OT, DC_CAL1,2: off */
    const uint16_t ctrl2_cfg = DRV8301_OCTW_BOTH | DRV8301_GAIN_80 | DRV8301_OC_TOFF_CBC;

    if(!drv8301_write_reg(DRV8301_REG_CTRL1, ctrl1_cfg) || !drv8301_write_reg(DRV8301_REG_CTRL2, ctrl2_cfg))
    {
        return false;
    }

    /* Readback control reg to verify */
    uint16_t ctrl1_rb = 0U;
    uint16_t ctrl2_rb = 0U;
    if(!drv8301_read_reg(DRV8301_REG_CTRL1, &ctrl1_rb) || !drv8301_read_reg(DRV8301_REG_CTRL2, &ctrl2_rb))
    {
        return false;
    }

    if((ctrl1_rb != ctrl1_cfg) || (ctrl2_rb != ctrl2_cfg))
    {
        return false;
    }

    /* ensure no more faults */
    drv8301_faults_t faults = drv8301_read_faults();
    if(faults.any_fault == true)
    {
        return false;
    }

    s_drv_ready = true;
    return true;
}

drv8301_faults_t drv8301_read_faults(void)
{
    drv8301_faults_t fault = {0};

    fault.nfault_low = (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_RESET);
    
    if(!drv8301_read_reg(DRV8301_REG_STATUS1, &fault.status1) || !drv8301_read_reg(DRV8301_REG_STATUS2, &fault.status2))
    {
        fault.spi_error = true;
        fault.any_fault = true;
        return fault;
    }

    bool reg_fault = (fault.status1 != 0U) || ((fault.status2 & DRV8301_STAT2_GVDD_OV) != 0U);
    fault.any_fault = fault.nfault_low || reg_fault;
    return fault;
}


bool drv8301_is_ready(void)
{
    return s_drv_ready;
}

bool drv8301_gate_supply_is_ready(void)
{
    return s_drv_ready &&
           HAL_GPIO_ReadPin(EN_GATE_GPIO_Port, EN_GATE_Pin) == GPIO_PIN_SET &&
           HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_SET;
}


