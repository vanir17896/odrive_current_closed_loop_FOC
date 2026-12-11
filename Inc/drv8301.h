#ifndef __DRV8301_H__
#define __DRV8301_H__

#include <stdbool.h>
#include <stdint.h>

/* From docs/DRV8301.pdf
    Pg 19 - 20 
    Table 5 - 8

    DRV8301 Registers 4-bit
*/
#define DRV8301_REG_STATUS1 0x00U
#define DRV8301_REG_STATUS2 0x01U
#define DRV8301_REG_CTRL1 0x02U
#define DRV8301_REG_CTRL2 0x03U

/* Function in Status Register 1 - 0x00*/
#define DRV8301_STAT1_FETLC_OC       (1U << 0)
#define DRV8301_STAT1_FETHC_OC       (1U << 1)
#define DRV8301_STAT1_FETLB_OC       (1U << 2)
#define DRV8301_STAT1_FETHB_OC       (1U << 3)
#define DRV8301_STAT1_FETLA_OC       (1U << 4)
#define DRV8301_STAT1_FETHA_OC       (1U << 5)
#define DRV8301_STAT1_OTW            (1U << 6)
#define DRV8301_STAT1_OTSD           (1U << 7)
#define DRV8301_STAT1_PVDD_UV        (1U << 8)
#define DRV8301_STAT1_GVDD_UV        (1U << 9)
#define DRV8301_STAT1_FAULT          (1U << 10)


/* Function in Status Register 2 - 0x01*/

#define DRV8301_STAT2_DEV_ID_MASK       0X000FU
#define DRV8301_STAT2_GVDD_OV           (1U << 7) // REGISTER CHECKS OVERVOLTAGE
#define DRV8301_EXPECTED_DEV_ID         (0X01U)


/* Odrive 's shunt resistor has a value of 0.5m Ohms*/

#define DRV8301_SHUNT_GAIN 80.0f


typedef struct 
{
    uint16_t status1;
    uint16_t status2;
    bool nfault_low; // high if OverVoltage,....
    bool spi_error;
    bool any_fault;
} drv8301_faults_t;

/* Init 8301 M0*/
bool drv8301_init(void);

/*transmit/receive 01 frame 16bit SPI3 with DRV8301 M0*/
bool drv8301_transfer(uint16_t tx_word, uint16_t *rx_word);

bool drv8301_is_ready(void);

/* No SPI: successful initialization (including GVDD fault checks), live
 * EN_GATE and nFAULT. This is a readiness indication, not a GVDD measurement.
 */
bool drv8301_gate_supply_is_ready(void);

drv8301_faults_t drv8301_read_faults(void);







#endif
