# I2C Peripheral Driver

This module provides an abstraction layer for configuring and managing **I2C peripherals** on STM32C0 MCUs in **master or slave mode**.  
It supports initialization, SCL frequency configuration with automatic TIMINGR calculation, noise filters, and data transfers in DMA, interrupt or polling mode.

---

## Features

- Kernel clock source selection (I2C1: PCLK / SYSCLK / HSIKER, I2C2: PCLK)
- SCL frequency in Hz - TIMINGR is calculated from I2C specification timings (Standard-mode, Fast-mode, Fast-mode Plus incl. FMP drive)
- Analog and digital noise filter
- 7-bit and 10-bit addressing
- Transfers: write, read, write + repeated START + read (register access), address only (device presence check)
- Transfers longer than 255 bytes (NBYTES reload)
- Data transfer modes: DMA (any DMA1 channel, DMAMUX request), ISR, POLL (`I2c_Task()`) - same request, same callbacks
- SCL / SDA pins configured as open-drain alternate function
- Slave mode (`Role = I2C_ROLE_SLAVE`): own address 1 (7-bit or 10-bit), own address 2 with mask,
  general call, clock stretching enabled / disabled, fill byte for a master read beyond the buffer;
  listen with buffers of the application, address match callback (direction, matched address - the
  buffers can be replaced there, eg. register device: register address written, repeated START,
  register data read), transfer complete callback with the result (received / transmitted byte
  count, bytes beyond the buffers); DMA / ISR / POLL as for the master

Not supported: SMBus, wake-up from Stop mode by address match, bus recovery (slave holding SDA low),
transfer timeout.

---

## STM32C0 specifics

The public interface is the same as on STM32G4 / STM32H5. Differences of the STM32C0 implementation:

| Feature                   | STM32C0 behavior                                                                                             |
|---------------------------|--------------------------------------------------------------------------------------------------------------|
| I2C peripherals           | I2C1 (all lines), I2C2 (C051 / C071 / C091 / C092)                                                           |
| Kernel clock source       | I2C1: `I2C_CLK_SRC_PCLK` (APB), `I2C_CLK_SRC_SYSCLK`, `I2C_CLK_SRC_HSI` (HSIKER = HSI48 / HSIKERDIV, 16 MHz after reset); I2C2: `I2C_CLK_SRC_PCLK` only (no kernel clock multiplexer, `I2c_Init()` refuses the other sources); re-initialization with another source releases the active one in RCC first (STM32H5 bug AB#1098) |
| Fast-mode Plus drive      | `SYSCFG_CFGR1.I2C1_FMP` / `I2C2_FMP` (SYSCFG clock is enabled only when the bit has to change); the bit is cleared by `I2c_Deinit()` - SYSCFG is not reset with the I2C |
| Kernel clock limits       | I2CCLK >= 4 / 10 / 20 MHz for Standard-mode / Fast-mode / Fast-mode Plus, APB / I2CCLK ratio between 1.5 and 3 is refused (device errata, see below) |
| DMA                       | DMA1 only (`I2C_DMA_PERIPH_1`), channel 1 - 3 on STM32C011 / C031, 1 - 5 on STM32C051 / C071, 1 - 7 on STM32C091 / C092 selected by `TxDmaChannelId` / `RxDmaChannelId`, request routed by DMAMUX1 (`DMA_REQ_I2Cx_TX` / `DMA_REQ_I2Cx_RX`); transfer error and transfer complete interrupt of the channels (the transfer complete acts only for a slave); no FIFO - the transmitted count of a slave phase is the block size minus the remaining data count |
| Interrupt lines           | One combined event and error line per peripheral (`I2C1_IRQn`, `I2C2_IRQn`), priority 0 - 3 (Cortex-M0+); the handlers end without DSB - the Cortex-M0+ has no erratum 838869 |
| Errors                    | NACK, arbitration lost, DMA transfer error (also STOP before DMA moved all bytes); master: bus error (BERR) is not reported - see errata; slave: bus error, arbitration lost, overrun end the transfer, the slave keeps listening |

### Device errata (ES0568 / ES0569 / ES0618 / ES0624 / ES0625)

ES0568: STM32C031, ES0569: STM32C011, ES0618: STM32C071, ES0624: STM32C051, ES0625: STM32C091 / C092 - the same I2C section 2.8 in all sheets (ES0624 / ES0625 use controller / target instead of master / slave).

| Erratum | Handling |
|---------|----------|
| 2.8.1 - wrong data sampling when data setup time (tSU;DAT) is shorter than one I2C kernel clock period | `I2c_Set_BusFreq()` / `I2c_Init()` refuse a kernel clock below 4 / 10 / 20 MHz for Standard-mode / Fast-mode / Fast-mode Plus |
| 2.8.2 - spurious bus error detection in master mode | BERR flag is only cleared, the transfer continues (`I2C_XFER_ERROR_BUS` is reported only when the transfer sequencing fails) |
| 2.8.3 - OVR flag not set in underrun condition (slave transmitter with clock stretching disabled) | A transmit underrun is not reported with `I2C_CLOCK_STRETCH_DISABLED` (`I2C_XFER_ERROR_OVERRUN` reports a receive overrun), clock stretching is enabled by default |
| 2.8.4 - transmission stalled after first byte transfer | `I2c_Set_BusFreq()` / `I2c_Init()` refuse an APB / I2CCLK ratio between 1.5 and 3 |
| 2.8.5 - SDA held low upon SMBus timeout expiry in slave mode | Not applicable: SMBus is not supported |

The spurious bus error detection is a master mode erratum: a BERR of a slave ends the slave transfer with `I2C_XFER_ERROR_BUS`.

---

## Public API

### Module Management
- `i2c_ModuleVersion_t I2c_Get_ModuleVersion(void);`
- `i2c_RequestState_t  I2c_Init(const i2c_Config_t * const i2cConfig);`
- `i2c_RequestState_t  I2c_Deinit(i2c_PeriphId_t periphId);`
- `void                I2c_Task(void);`
- `i2c_RequestState_t  I2c_Get_DefaultConfig(i2c_Config_t * const i2cConfig);`

### Peripheral Configuration
- `I2c_Set_PeriphActive` / `I2c_Set_PeriphInactive` / `I2c_Get_PeriphState`
- `I2c_Set_BusFreq` / `I2c_Get_BusFreq` (PE = 0 required for set)
- `I2c_Set_AnalogFilter` / `I2c_Get_AnalogFilter` (PE = 0 required for set)
- `I2c_Set_DigitalFilter` / `I2c_Get_DigitalFilter` (PE = 0 required for set)
- `I2c_Set_AddrMode` / `I2c_Get_AddrMode`
- `I2c_Get_BusState`

### Data Transfers
- `I2c_Set_DataConfig` / `I2c_Get_DataConfig`
- `I2c_Set_XferStart` / `I2c_Set_XferStop`
- `I2c_Get_XferState` / `I2c_Get_XferError`

### Slave
- `I2c_Set_ListenStart` / `I2c_Set_ListenStop` / `I2c_Get_ListenState`
- `I2c_Set_SlaveBuffer` (from the address callback: buffers of the starting phase)
- `I2c_Get_SlaveResult` (last transfer ended by STOP)

### Interrupts
- `I2c_Set_IrqPriority` / `I2c_Get_IrqPriority`

---

## Usage

```c
static const i2c_DataConfig_t i2cData =
{
    .XferMode             = I2C_XFER_MODE_ISR,
    .IrqPriority          = 2u,
    .XferCompleteCallback = App_I2cDone,
    .ErrorCallback        = App_I2cError,
};

i2c_Config_t i2cConfig;

(void)I2c_Get_DefaultConfig( &i2cConfig );

i2cConfig.PeriphId   = I2C_PERIPH_1;
i2cConfig.BusFreq    = 400000u;
i2cConfig.DataConfig = &i2cData;
i2cConfig.SclPin     = I2C_SCL_PIN_I2C1_PB6;
i2cConfig.SdaPin     = I2C_SDA_PIN_I2C1_PB7;

(void)I2c_Init( &i2cConfig );

/* Read 2 bytes from register 0x10 of slave 0x48 */
static const i2c_Data_t regAddr = 0x10u;
static i2c_Data_t       regData[ 2u ];

const i2c_XferRequest_t request =
{
    .SlaveAddr = 0x48u,
    .TxData    = &regAddr, .TxSize = 1u,
    .RxData    = regData,  .RxSize = 2u,
};

(void)I2c_Set_XferStart( I2C_PERIPH_1, &request );
```

### Slave

```c
static i2c_Data_t regs[ 16u ];
static i2c_Data_t rxBuf[ 4u ];

static void App_SlaveAddr( i2c_SlaveDir_t slaveDir, i2c_SlaveAddr_t matchedAddr )
{
    (void)matchedAddr;

    if( ( I2C_SLAVE_DIR_READ == slaveDir ) &&
        ( 16u             > rxBuf[ 0u ] )    )
    {
        /* Register read: the register address was written before the repeated START */
        const i2c_SlaveBuffer_t buffer = { rxBuf, 4u, &regs[ rxBuf[ 0u ] ], 16u - rxBuf[ 0u ] };

        (void)I2c_Set_SlaveBuffer( I2C_PERIPH_1, &buffer );
    }
    else
    {
        /* Master writes - the register address and data are received into rxBuf */
    }
}

static const i2c_DataConfig_t slaveData =
{
    .XferMode                  = I2C_XFER_MODE_ISR,
    .IrqPriority               = 2u,
    .ErrorCallback             = App_I2cError,
    .SlaveAddrCallback         = App_SlaveAddr,
    .SlaveXferCompleteCallback = App_SlaveDone,
};

(void)I2c_Get_DefaultConfig( &i2cConfig );

i2cConfig.PeriphId            = I2C_PERIPH_1;
i2cConfig.Role                = I2C_ROLE_SLAVE;
i2cConfig.SlaveConfig.OwnAddr = 0x2Cu;
i2cConfig.DataConfig          = &slaveData;
i2cConfig.SclPin              = I2C_SCL_PIN_I2C1_PA9;
i2cConfig.SdaPin              = I2C_SDA_PIN_I2C1_PA10;

(void)I2c_Init( &i2cConfig );

const i2c_SlaveBuffer_t buffer = { rxBuf, 4u, regs, 16u };

(void)I2c_Set_ListenStart( I2C_PERIPH_1, &buffer );
```

The address match stretches SCL until the address callback returned and the phase is prepared. A byte
read by the master beyond `TxSize` is `FillByte`, a byte written beyond `RxSize` is acknowledged and
discarded (both reported in the result). In DMA mode the DMA transfer complete of a full buffer
switches the phase to the I2C interrupt for the bytes beyond the buffer; the DMA channels of a slave
differ from the channels of a master peripheral used at the same time.

SCL / SDA pins are selected from `i2c_SclPin_t` / `i2c_SdaPin_t` - only pins available on the selected device line (STM32C011 / C031 / C051 / C071 / C091 / C092) are defined. The pin must belong to `PeriphId`, otherwise `I2c_Init()` returns error. Pin tables were generated from the STM32CubeMX database, the alternate function of the item is part of its value.

---

## Integration Tests

`Tests/IntegrationTests` (EmBi_Platform `CMake/IntegrationTesting`, 17 test cases) need no external wiring: the I2C1 master (SCL PB6, SDA PB7 - present on every STM32C0 line) has the internal pull-ups of the GPIO on its lines and no slave answers (NACK of the address). They cover the configuration read back (bus frequency in Standard-mode / Fast-mode / Fast-mode Plus, filters, addressing, kernel clock source), the HSIKER kernel clock with Fast-mode Plus refused (errata 2.8.1), the re-initialization with another kernel clock source, invalid configurations, deinit, the NACK of an absent slave in POLL / ISR / DMA mode (address only, write, write + read, read, 10-bit address, repeated transfer), the SCL timing of 50 address-only transfers at 10 kHz measured by the SysTick reference time, a slave listening without a master and I2C2 (PB10 / PB11, DMA1 channels 3 / 4, PCLK only, ignored on STM32C011 / C031). The tests are compiled and linked for STM32C011x6 / C071xB / C092xC only - no STM32C0 board is available, they were never run on hardware. STM32C011x4 (16 KB flash) is too small for the test firmware (about 24 KB).

---

## CMake Integration

1. Link `I2c_Lib` to your CMake library.
2. Include `I2c_Port.h` in your project.

---

## License

This project is licensed under the **Creative Commons Attribution–NonCommercial 4.0 International (CC BY-NC 4.0)**.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** — [embedbits.com](https://embedbits.com)
