/**
 * \author Mr.Nobody
 * \file ItTest_I2c.c
 * \ingroup I2c
 * \brief Integration tests of I2C module on target (STM32C0).
 *
 * I2c module runs on the MCU together with real RCC, NVIC, GPIO and DMA
 * modules and hardware. Tests verify behavior which cannot be verified by unit
 * tests (emulated registers): peripheral and pin initialization, kernel clock
 * selection, timing (SCL frequency) calculation from the real kernel clock and the
 * real SCL timing, idle bus state, master sequencing of the hardware (address,
 * NACK, STOP, 10-bit addressing) in polling, interrupt and DMA mode, slave listen
 * state and deinitialization.
 *
 * No external wiring: the bus lines have the internal pull-ups of the GPIO, no slave
 * answers - address 0x50 (7-bit) and 0x2A5 (10-bit) are not acknowledged (NACK).
 *
 * Used resources:
 * - I2C1: SCL PB6, SDA PB7 (alternate function 6) - present on every STM32C0 line
 * - I2C2: SCL PB10, SDA PB11 (STM32C051 / C071 / C091 / C092 only)
 * - DMA1 channels 1 / 2 (I2C1) and 3 / 4 (I2C2), requests routed by DMAMUX
 * - SysTick (1 ms interrupt of the RCC module, Cortex-M0+ has no DWT cycle counter) -
 *   reference time base of the SCL timing check
 *
 * \note The tests are only compiled and linked for STM32C0 (no STM32C0 board in the
 *       inventory), they were never run on hardware.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "I2c_Port.h"                       /* Module under test              */
#include "Rcc_Port.h"                       /* Kernel clock source, SysTick   */
#include "Nvic_Port.h"                      /* SysTick handler                */
/* ============================= TYPEDEFS =================================== */

/** \brief Callback record of the peripheral */
typedef struct
{
    volatile uint32_t           CompleteCnt;  /**< Transfer complete callbacks           */
    volatile uint32_t           ErrorCnt;     /**< Error callbacks                       */
    volatile i2c_XferErrorId_t  ErrorId;      /**< Error of the last error callback      */
    volatile uint32_t           SlaveAddrCnt; /**< Address callbacks of the slave        */
    volatile uint32_t           SlaveDoneCnt; /**< Transfer complete callbacks of slave  */
}   it_I2cCallbacks_t;

/** \brief Reference time [ms] */
typedef uint32_t it_I2cTime_ms_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static i2c_Config_t ItI2c_Get_Config            ( i2c_XferMode_t xferMode, i2c_FreqHz_t busFreq );
static void         ItI2c_Init                  ( i2c_XferMode_t xferMode, i2c_FreqHz_t busFreq );
static void         ItI2c_Wait_XferEnd          ( void );
static void         ItI2c_Check_NackTransfer    ( i2c_PeriphId_t periphId,
                                                  const i2c_XferRequest_t * const xferRequest );
static void         ItI2c_Check_BusFreq         ( i2c_PeriphId_t periphId, i2c_FreqHz_t busFreq );
static void         ItI2c_Reset_Records         ( void );
static void         ItI2c_Init_RefTime          ( void );
static void         ItI2c_SysTickHandler        ( void );
static void         ItI2c_Delay                 ( uint32_t loopCnt );

static void         ItI2c_XferCompleteCallback  ( void );
static void         ItI2c_ErrorCallback         ( i2c_XferErrorId_t errorId );
static void         ItI2c_SlaveAddrCallback     ( i2c_SlaveDir_t slaveDir, i2c_SlaveAddr_t matchedAddr );
static void         ItI2c_SlaveCompleteCallback ( const i2c_SlaveResult_t * const slaveResult );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** I2C1 on PB6 (SCL) / PB7 (SDA), alternate function 6 - every STM32C0 line */
#define IT_I2C_PERIPH                       ( I2C_PERIPH_1 )
#define IT_I2C_SCL_PIN                      ( I2C_SCL_PIN_I2C1_PB6 )
#define IT_I2C_SDA_PIN                      ( I2C_SDA_PIN_I2C1_PB7 )
#define IT_I2C_RCC_PCLK                     ( RCC_PERIPH_I2C1_PCLK )
#define IT_I2C_RCC_HSI                      ( RCC_PERIPH_I2C1_HSIKER )

/** I2C2 on PB10 (SCL) / PB11 (SDA) - STM32C051 / C071 / C091 / C092, no kernel clock multiplexer */
#define IT_I2C2_PERIPH                      ( I2C_PERIPH_2 )
#define IT_I2C2_SCL_PIN                     ( I2C_SCL_PIN_I2C2_PB10 )
#define IT_I2C2_SDA_PIN                     ( I2C_SDA_PIN_I2C2_PB11 )
#define IT_I2C2_RCC                         ( RCC_PERIPH_I2C2 )

/** DMA channels of I2C1 and of I2C2 (DMA1) */
#define IT_I2C_DMA_TX_CHANNEL               ( I2C_DMA_CHANNEL_1 )
#define IT_I2C_DMA_RX_CHANNEL               ( I2C_DMA_CHANNEL_2 )
#define IT_I2C2_DMA_TX_CHANNEL              ( I2C_DMA_CHANNEL_3 )
#define IT_I2C2_DMA_RX_CHANNEL              ( I2C_DMA_CHANNEL_4 )

/** Addresses not present on the bus (7-bit / 10-bit) */
#define IT_I2C_ABSENT_ADDR                  ( 0x50u )
#define IT_I2C_ABSENT_ADDR10                ( 0x2A5u )

/** Own address of the slave test */
#define IT_I2C_OWN_ADDR                     ( 0x2Cu )

/** Bus frequencies of Standard-mode, Fast-mode and Fast-mode Plus [Hz] */
#define IT_I2C_FREQ_STANDARD_HZ             ( 100000u )
#define IT_I2C_FREQ_FAST_HZ                 ( 400000u )
#define IT_I2C_FREQ_FAST_PLUS_HZ            ( 1000000u )

/** Tolerance of the read back bus frequency [%] */
#define IT_I2C_FREQ_TOL_PCT                 ( 10u )

/** Divider of percent values */
#define IT_I2C_PERCENT                      ( 100u )

/** Iterations of the transfer end wait (several milliseconds at 48 MHz) */
#define IT_I2C_WAIT_LOOPS                   ( 2000000u )

/** Busy loops of the idle check of the slave (longer than a 100 kHz byte) */
#define IT_I2C_IDLE_LOOPS                   ( 50000u )

/** Interrupt priority of the tests (Cortex-M0+: 0 - 3) */
#define IT_I2C_IRQ_PRIO                     ( 2u )

/** Count of data bytes of the transfers to an absent slave */
#define IT_I2C_WRITE_CNT                    ( 2u )
#define IT_I2C_READ_CNT                     ( 4u )
#define IT_I2C_WRITE_READ_RX_CNT            ( 2u )

/** Size of the buffers of the slave test */
#define IT_I2C_SLAVE_BUF_SIZE               ( 8u )

/** Bus frequency of the SCL timing check [Hz] (one transfer takes about 1 ms) */
#define IT_I2C_FREQ_TIMING_HZ               ( 10000u )

/** Count of transfers of the SCL timing check */
#define IT_I2C_TIMING_XFER_CNT              ( 50u )

/** SCL periods of one address-only transfer to an absent slave: at least the address byte and the
 *  acknowledge bit (9), at most with START hold, STOP setup, bus free time, rise times of the
 *  internal pull-ups and the restart by software (13) */
#define IT_I2C_TIMING_PERIODS_MIN           ( 9u )
#define IT_I2C_TIMING_PERIODS_MAX           ( 13u )

/** SysTick interval of the reference time base [ms] (resolution of the measured time) */
#define IT_I2C_SYSTICK_INTERVAL_MS          ( 1u )

/** Count of milliseconds in one second */
#define IT_I2C_MS_IN_SECOND                 ( 1000u )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

/** Data handling configuration (copied by the module) */
static i2c_DataConfig_t             itI2c_DataConfig;

/** Transmit and receive data of the transfers to an absent slave */
static const i2c_Data_t             itI2c_TxData[ IT_I2C_WRITE_CNT ] = { 0x00u, 0x10u };
static i2c_Data_t                   itI2c_RxData[ IT_I2C_READ_CNT ];

/** Buffers of the slave test */
static i2c_Data_t                   itI2c_SlaveRx[ IT_I2C_SLAVE_BUF_SIZE ];
static i2c_Data_t                   itI2c_SlaveTx[ IT_I2C_SLAVE_BUF_SIZE ];

/** Callback record */
static it_I2cCallbacks_t            itI2c_Callbacks;

/** Reference time, counted by the SysTick interrupt [ms] */
static volatile it_I2cTime_ms_t     itI2c_RefTime_ms;

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    ItI2c_Reset_Records();
}


void tearDown( void )
{
    /* Every test case runs after system reset */
}

/* =============================== TESTS ==================================== */

/*----------------------------- Configuration --------------------------------*/

/**
 * \brief   I2c_Init() on target in standard mode - configuration read back.
 *
 * \details Initializes I2C1 (polling mode, 100 kHz, PCLK kernel clock, internal
 *          pull-ups on the pins) and reads the configuration back.
 *
 * \par Expected results
 * - Bus frequency 100 kHz +- 10 % (calculated from real kernel clock).
 * - Analog filter enabled, digital filter off, 7-bit addressing.
 * - Peripheral is enabled, kernel clock source is PCLK.
 */
void It_I2c_Init_StandardMode_ConfigurationReadBack( void )
{
    i2c_AnalogFilter_t  analogFilter  = I2C_ANALOG_FILTER_CNT;
    i2c_DigitalFilter_t digitalFilter = I2C_DIGITAL_FILTER_CNT;
    i2c_AddrMode_t      addrMode      = I2C_ADDR_MODE_CNT;
    i2c_FlagState_t     periphState   = I2C_FLAG_INACTIVE;
    rcc_PeriphId_t      clkSrc        = RCC_PERIPH_ID_CNT;

    ItI2c_Init( I2C_XFER_MODE_POLL, IT_I2C_FREQ_STANDARD_HZ );

    ItI2c_Check_BusFreq( IT_I2C_PERIPH, IT_I2C_FREQ_STANDARD_HZ );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_AnalogFilter( IT_I2C_PERIPH, &analogFilter ) );
    TEST_ASSERT_EQUAL( I2C_ANALOG_FILTER_ENABLED, analogFilter );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DigitalFilter( IT_I2C_PERIPH, &digitalFilter ) );
    TEST_ASSERT_EQUAL( I2C_DIGITAL_FILTER_OFF, digitalFilter );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_AddrMode( IT_I2C_PERIPH, &addrMode ) );
    TEST_ASSERT_EQUAL( I2C_ADDR_MODE_7BIT, addrMode );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_PeriphState( IT_I2C_PERIPH, &periphState ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_ACTIVE, periphState );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphClkSrc( IT_I2C_RCC_PCLK, &clkSrc ) );
    TEST_ASSERT_EQUAL( IT_I2C_RCC_PCLK, clkSrc );
}


/**
 * \brief   I2c_Init() on target in fast mode - bus frequency read back.
 *
 * \details Initializes I2C1 with 400 kHz and reads the bus frequency.
 *
 * \par Expected results
 * - Bus frequency 400 kHz +- 10 %.
 */
void It_I2c_Init_FastMode_BusFreqReadBack( void )
{
    ItI2c_Init( I2C_XFER_MODE_POLL, IT_I2C_FREQ_FAST_HZ );

    ItI2c_Check_BusFreq( IT_I2C_PERIPH, IT_I2C_FREQ_FAST_HZ );
}


/**
 * \brief   I2c_Init() on target in Fast-mode Plus - bus frequency read back, I2c_Deinit()
 *          releases the peripheral.
 *
 * \details Initializes I2C1 with 1 MHz (PCLK kernel clock, 48 MHz), reads the bus frequency
 *          (calculated with the Fast-mode Plus rise / fall times while SYSCFG_CFGR1.I2C1_FMP is
 *          set), then deinitializes the peripheral. The FMP drive bit itself is checked by the
 *          unit tests.
 *
 * \par Expected results
 * - Bus frequency 1 MHz +- 10 %.
 * - I2c_Deinit() I2C_REQUEST_OK, peripheral state INACTIVE.
 */
void It_I2c_Init_FastModePlus_BusFreqReadBack( void )
{
    i2c_FlagState_t periphState = I2C_FLAG_ACTIVE;

    ItI2c_Init( I2C_XFER_MODE_POLL, IT_I2C_FREQ_FAST_PLUS_HZ );

    ItI2c_Check_BusFreq( IT_I2C_PERIPH, IT_I2C_FREQ_FAST_PLUS_HZ );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Deinit( IT_I2C_PERIPH ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_PeriphState( IT_I2C_PERIPH, &periphState ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, periphState );
}


/**
 * \brief   HSIKER kernel clock - Fast-mode is accepted, Fast-mode Plus is refused.
 *
 * \details Initializes I2C1 with HSIKER kernel clock (HSI48 / 3 = 16 MHz after reset, APB
 *          48 MHz - ratio 3 is allowed) and 400 kHz, reads the bus frequency, then initializes
 *          it with 1 MHz.
 *
 * \note    Device errata bug AB#2587 (ES0568 / ES0569 / ES0618 / ES0624 / ES0625 2.8.1 "wrong
 *          data sampling when data setup time (tSU;DAT) is shorter than one I2C kernel clock
 *          period"): Fast-mode Plus requires I2CCLK >= 20 MHz, Fast-mode I2CCLK >= 10 MHz.
 *
 * \par Expected results
 * - 400 kHz: I2C_REQUEST_OK, bus frequency 400 kHz +- 10 %.
 * - 1 MHz: I2C_REQUEST_ERROR.
 */
void It_I2c_Init_HsiKernelClock_FastModePlusRefused( void )
{
    i2c_Config_t config = ItI2c_Get_Config( I2C_XFER_MODE_POLL, IT_I2C_FREQ_FAST_HZ );

    config.ClkSrc = I2C_CLK_SRC_HSI;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
    ItI2c_Check_BusFreq( IT_I2C_PERIPH, IT_I2C_FREQ_FAST_HZ );

    config.BusFreq = IT_I2C_FREQ_FAST_PLUS_HZ;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
}


/**
 * \brief   Re-initialization with another kernel clock source changes the clock.
 *
 * \details Initializes I2C1 with PCLK kernel clock, then with HSIKER kernel clock without
 *          I2c_Deinit() and reads the kernel clock source from RCC.
 *
 * \note    Regression test of STM32H5 module bug AB#1098 - RCC changes the kernel
 *          clock multiplexer only of a released clock.
 *
 * \par Expected results
 * - Both initializations I2C_REQUEST_OK.
 * - Kernel clock source is HSIKER, bus frequency 100 kHz +- 10 %.
 */
void It_I2c_Init_ReInitOtherClockSource_KernelClockChanged( void )
{
    i2c_Config_t   config = ItI2c_Get_Config( I2C_XFER_MODE_POLL, IT_I2C_FREQ_STANDARD_HZ );
    rcc_PeriphId_t clkSrc = RCC_PERIPH_ID_CNT;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    config.ClkSrc = I2C_CLK_SRC_HSI;
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphClkSrc( IT_I2C_RCC_PCLK, &clkSrc ) );
    TEST_ASSERT_EQUAL( IT_I2C_RCC_HSI, clkSrc );

    ItI2c_Check_BusFreq( IT_I2C_PERIPH, IT_I2C_FREQ_STANDARD_HZ );
}


/**
 * \brief   Idle bus with pull-ups is reported free.
 *
 * \details Initializes I2C1 with internal pull-ups and reads bus state.
 *
 * \par Expected results
 * - Bus busy flag is INACTIVE.
 */
void It_I2c_Get_BusState_IdleBusWithPullUps_BusFree( void )
{
    i2c_FlagState_t busBusy = I2C_FLAG_ACTIVE;

    ItI2c_Init( I2C_XFER_MODE_POLL, IT_I2C_FREQ_STANDARD_HZ );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusState( IT_I2C_PERIPH, &busBusy ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, busBusy );
}


/**
 * \brief   I2c_Init() on target rejects invalid configurations.
 *
 * \details Calls I2c_Init() with I2C_NULL_PTR, bus frequency 0, invalid peripheral and a
 *          slave with a reserved own address.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases.
 */
void It_I2c_Init_InvalidConfig_ReturnsError( void )
{
    i2c_Config_t config;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( I2C_NULL_PTR ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DefaultConfig( &config ) );
    config.PeriphId = IT_I2C_PERIPH;
    config.BusFreq  = 0u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DefaultConfig( &config ) );
    config.PeriphId = I2C_PERIPH_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    /* Default own address 0x00 is the reserved general call address */
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DefaultConfig( &config ) );
    config.PeriphId = IT_I2C_PERIPH;
    config.Role     = I2C_ROLE_SLAVE;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
}


/**
 * \brief   I2c_Deinit() on target disables the peripheral.
 *
 * \details Initializes I2C1 in DMA mode, deinitializes it and tries to start an
 *          address-only transfer.
 *
 * \par Expected results
 * - I2C_REQUEST_OK, peripheral state INACTIVE.
 * - Transfer start is rejected (I2C_REQUEST_ERROR).
 */
void It_I2c_Deinit_InitializedPeripheral_PeripheralInactive( void )
{
    i2c_FlagState_t         periphState = I2C_FLAG_ACTIVE;
    const i2c_XferRequest_t request     = { IT_I2C_ABSENT_ADDR, I2C_NULL_PTR, 0u, I2C_NULL_PTR, 0u };

    ItI2c_Init( I2C_XFER_MODE_DMA, IT_I2C_FREQ_STANDARD_HZ );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Deinit( IT_I2C_PERIPH ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_PeriphState( IT_I2C_PERIPH, &periphState ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, periphState );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( IT_I2C_PERIPH, &request ) );
}

/*--------------------------- Transfers (NACK) -------------------------------*/

/**
 * \brief   Polling address-only transfer to absent slave reports NACK.
 *
 * \details Polling mode, address-only transfer to 0x50 (no device), task polled
 *          until the transfer ends.
 *
 * \par Expected results
 * - Error callback once with I2C_XFER_ERROR_NACK, no complete callback, bus free.
 */
void It_I2c_Set_XferStart_PollAddressOnlyAbsent_NackReported( void )
{
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR, I2C_NULL_PTR, 0u, I2C_NULL_PTR, 0u };

    ItI2c_Init( I2C_XFER_MODE_POLL, IT_I2C_FREQ_STANDARD_HZ );

    ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );
}


/**
 * \brief   ISR mode write to absent slave reports NACK.
 *
 * \details ISR mode, 2 byte write to 0x50 at 400 kHz.
 *
 * \par Expected results
 * - Error callback once with I2C_XFER_ERROR_NACK, no complete callback, bus free.
 */
void It_I2c_Set_XferStart_IsrWriteAbsent_NackReported( void )
{
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR, itI2c_TxData, IT_I2C_WRITE_CNT, I2C_NULL_PTR, 0u };

    ItI2c_Init( I2C_XFER_MODE_ISR, IT_I2C_FREQ_FAST_HZ );

    ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );
}


/**
 * \brief   ISR mode write + read to absent slave reports NACK of the write phase.
 *
 * \details ISR mode, 1 byte write + 2 byte read from 0x50.
 *
 * \par Expected results
 * - Error callback once with I2C_XFER_ERROR_NACK, no complete callback, bus free.
 */
void It_I2c_Set_XferStart_IsrWriteReadAbsent_NackReported( void )
{
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR,
                                        itI2c_TxData,
                                        1u,
                                        itI2c_RxData,
                                        IT_I2C_WRITE_READ_RX_CNT };

    ItI2c_Init( I2C_XFER_MODE_ISR, IT_I2C_FREQ_STANDARD_HZ );

    ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );
}


/**
 * \brief   DMA mode read from absent slave reports NACK.
 *
 * \details DMA mode, 4 byte read from 0x50.
 *
 * \par Expected results
 * - Error callback once with I2C_XFER_ERROR_NACK, no complete callback, bus free.
 */
void It_I2c_Set_XferStart_DmaReadAbsent_NackReported( void )
{
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR, I2C_NULL_PTR, 0u, itI2c_RxData, IT_I2C_READ_CNT };

    ItI2c_Init( I2C_XFER_MODE_DMA, IT_I2C_FREQ_STANDARD_HZ );

    ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );
}


/**
 * \brief   10-bit addressed write to absent slave reports NACK of the header.
 *
 * \details ISR mode, 10-bit addressing, 1 byte write to 0x2A5.
 *
 * \par Expected results
 * - Error callback once with I2C_XFER_ERROR_NACK, no complete callback, bus free.
 */
void It_I2c_Set_XferStart_Isr10BitAbsent_NackReported( void )
{
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR10, itI2c_TxData, 1u, I2C_NULL_PTR, 0u };

    ItI2c_Init( I2C_XFER_MODE_ISR, IT_I2C_FREQ_STANDARD_HZ );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_AddrMode( IT_I2C_PERIPH, I2C_ADDR_MODE_10BIT ) );

    ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );
}


/**
 * \brief   Transfer after NACK can be started and reports NACK again.
 *
 * \details ISR mode, 2 byte write to 0x50 twice.
 *
 * \par Expected results
 * - Both transfers: NACK error reported once, no complete callback, bus free
 *   (STOP of the first transfer is finished before the second START).
 */
void It_I2c_Set_XferStart_RepeatedAfterNack_NackReportedAgain( void )
{
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR, itI2c_TxData, IT_I2C_WRITE_CNT, I2C_NULL_PTR, 0u };

    ItI2c_Init( I2C_XFER_MODE_ISR, IT_I2C_FREQ_STANDARD_HZ );

    ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );

    ItI2c_Reset_Records();
    ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );
}


/**
 * \brief   Real SCL timing of the master matches the read back bus frequency.
 *
 * \details ISR mode, 10 kHz, 50 address-only transfers to 0x50 one after another (each waits
 *          for the free bus), duration measured by the SysTick reference time (1 ms).
 *
 * \par Expected results
 * - Every transfer ends with NACK, bus free.
 * - Duration between 9 and 13 SCL periods of the read back bus frequency per transfer (address
 *   byte and acknowledge bit; with START hold, STOP setup, bus free time, rise times and the
 *   restart by software) +- one SysTick interval.
 */
void It_I2c_Isr_RepeatedNackTransfers_SclTimingMatchesBusFreq( void )
{
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR, I2C_NULL_PTR, 0u, I2C_NULL_PTR, 0u };
    i2c_FreqHz_t            busFreq = 0u;

    ItI2c_Init( I2C_XFER_MODE_ISR, IT_I2C_FREQ_TIMING_HZ );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusFreq( IT_I2C_PERIPH, &busFreq ) );
    TEST_ASSERT_NOT_EQUAL_UINT32( 0u, busFreq );

    /* Expected duration of the transfers [ms] */
    const uint32_t        xferCntMs = IT_I2C_TIMING_XFER_CNT * IT_I2C_MS_IN_SECOND;
    const it_I2cTime_ms_t minTime   = ( xferCntMs * IT_I2C_TIMING_PERIODS_MIN ) / busFreq;
    const it_I2cTime_ms_t maxTime   = ( xferCntMs * IT_I2C_TIMING_PERIODS_MAX ) / busFreq;

    ItI2c_Init_RefTime();

    const it_I2cTime_ms_t startTime = itI2c_RefTime_ms;

    for( uint32_t xferIdx = 0u; IT_I2C_TIMING_XFER_CNT > xferIdx; xferIdx++ )
    {
        ItI2c_Reset_Records();
        ItI2c_Check_NackTransfer( IT_I2C_PERIPH, &request );
    }

    const it_I2cTime_ms_t xferTime = itI2c_RefTime_ms - startTime;

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( minTime, xferTime + IT_I2C_SYSTICK_INTERVAL_MS );
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( maxTime + IT_I2C_SYSTICK_INTERVAL_MS, xferTime );
}

/*-------------------------------- Slave -------------------------------------*/

/**
 * \brief   Slave listens without a master on the bus.
 *
 * \details I2C1 slave (ISR mode, own address 0x2C, internal pull-ups) starts listening, waits
 *          longer than one 100 kHz byte and stops listening.
 *
 * \par Expected results
 * - Listen state ACTIVE after I2c_Set_ListenStart(), INACTIVE after I2c_Set_ListenStop().
 * - Bus free, no slave callback, no error.
 */
void It_I2c_Slave_ListenWithoutMaster_ListenStateReported( void )
{
    i2c_Config_t            config      = ItI2c_Get_Config( I2C_XFER_MODE_ISR, IT_I2C_FREQ_STANDARD_HZ );
    i2c_FunctionState_t     listenState = I2C_FUNCTION_INACTIVE;
    i2c_FlagState_t         busBusy     = I2C_FLAG_ACTIVE;
    const i2c_SlaveBuffer_t slaveBuffer = { itI2c_SlaveRx,
                                            IT_I2C_SLAVE_BUF_SIZE,
                                            itI2c_SlaveTx,
                                            IT_I2C_SLAVE_BUF_SIZE };

    config.Role                = I2C_ROLE_SLAVE;
    config.SlaveConfig.OwnAddr = IT_I2C_OWN_ADDR;
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_ListenStart( IT_I2C_PERIPH, &slaveBuffer ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_ListenState( IT_I2C_PERIPH, &listenState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_ACTIVE, listenState );

    ItI2c_Delay( IT_I2C_IDLE_LOOPS );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusState( IT_I2C_PERIPH, &busBusy ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, busBusy );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_ListenStop( IT_I2C_PERIPH ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_ListenState( IT_I2C_PERIPH, &listenState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE, listenState );

    TEST_ASSERT_EQUAL_UINT32( 0u, itI2c_Callbacks.SlaveAddrCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itI2c_Callbacks.SlaveDoneCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itI2c_Callbacks.ErrorCnt );
}

/*------------------------------- I2C2 ---------------------------------------*/

/**
 * \brief   I2C2 is clocked by PCLK only and transfers on its own pins and DMA channels.
 *
 * \details STM32C051 / C071 / C091 / C092 only (ignored on the other lines). I2C2 with SYSCLK
 *          and HSIKER kernel clock source, then with PCLK in DMA mode (DMA1 channels 3 / 4),
 *          PB10 / PB11 with internal pull-ups, 4 byte read from 0x50.
 *
 * \par Expected results
 * - SYSCLK and HSIKER: I2C_REQUEST_ERROR (no kernel clock multiplexer).
 * - PCLK: I2C_REQUEST_OK, clock of RCC_PERIPH_I2C2, bus frequency 100 kHz +- 10 %.
 * - Error callback once with I2C_XFER_ERROR_NACK, no complete callback, bus free.
 */
void It_I2c_I2c2_PclkOnlyDmaReadAbsent_NackReported( void )
{
#if defined(I2C2)
    i2c_Config_t            config  = ItI2c_Get_Config( I2C_XFER_MODE_DMA, IT_I2C_FREQ_STANDARD_HZ );
    rcc_PeriphId_t          clkSrc  = RCC_PERIPH_ID_CNT;
    const i2c_XferRequest_t request = { IT_I2C_ABSENT_ADDR, I2C_NULL_PTR, 0u, itI2c_RxData, IT_I2C_READ_CNT };

    itI2c_DataConfig.TxDmaChannelId = IT_I2C2_DMA_TX_CHANNEL;
    itI2c_DataConfig.RxDmaChannelId = IT_I2C2_DMA_RX_CHANNEL;

    config.PeriphId = IT_I2C2_PERIPH;
    config.SclPin   = IT_I2C2_SCL_PIN;
    config.SdaPin   = IT_I2C2_SDA_PIN;

    config.ClkSrc = I2C_CLK_SRC_SYSCLK;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config.ClkSrc = I2C_CLK_SRC_HSI;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config.ClkSrc = I2C_CLK_SRC_PCLK;
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphClkSrc( IT_I2C2_RCC, &clkSrc ) );
    TEST_ASSERT_EQUAL( IT_I2C2_RCC, clkSrc );
    ItI2c_Check_BusFreq( IT_I2C2_PERIPH, IT_I2C_FREQ_STANDARD_HZ );

    ItI2c_Check_NackTransfer( IT_I2C2_PERIPH, &request );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C051 / C071 / C091 / C092 have I2C2" );
#endif
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Returns the I2C1 master configuration (PB6 / PB7 with internal pull-ups, PCLK kernel
 *        clock) with the data handling of the tests (DMA1 channels 1 / 2).
 *
 * \param xferMode [in]: Data transfer mode
 * \param busFreq  [in]: SCL frequency [Hz]
 */
static i2c_Config_t ItI2c_Get_Config( i2c_XferMode_t xferMode, i2c_FreqHz_t busFreq )
{
    i2c_Config_t config;

    itI2c_DataConfig.XferMode                  = xferMode;
    itI2c_DataConfig.TxDmaPeriphId             = I2C_DMA_PERIPH_1;
    itI2c_DataConfig.TxDmaChannelId            = IT_I2C_DMA_TX_CHANNEL;
    itI2c_DataConfig.TxDmaPriority             = I2C_DMA_PRIORITY_LOW;
    itI2c_DataConfig.RxDmaPeriphId             = I2C_DMA_PERIPH_1;
    itI2c_DataConfig.RxDmaChannelId            = IT_I2C_DMA_RX_CHANNEL;
    itI2c_DataConfig.RxDmaPriority             = I2C_DMA_PRIORITY_LOW;
    itI2c_DataConfig.IrqPriority               = IT_I2C_IRQ_PRIO;
    itI2c_DataConfig.XferCompleteCallback      = ItI2c_XferCompleteCallback;
    itI2c_DataConfig.ErrorCallback             = ItI2c_ErrorCallback;
    itI2c_DataConfig.SlaveAddrCallback         = ItI2c_SlaveAddrCallback;
    itI2c_DataConfig.SlaveXferCompleteCallback = ItI2c_SlaveCompleteCallback;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DefaultConfig( &config ) );
    config.PeriphId   = IT_I2C_PERIPH;
    config.BusFreq    = busFreq;
    config.DataConfig = &itI2c_DataConfig;
    config.SclPin     = IT_I2C_SCL_PIN;
    config.SdaPin     = IT_I2C_SDA_PIN;
    config.PinPull    = I2C_PIN_PULL_UP;

    return ( config );
}


/**
 * \brief Initializes the I2C1 master (\ref ItI2c_Get_Config).
 *
 * \param xferMode [in]: Data transfer mode
 * \param busFreq  [in]: SCL frequency [Hz]
 */
static void ItI2c_Init( i2c_XferMode_t xferMode, i2c_FreqHz_t busFreq )
{
    const i2c_Config_t config = ItI2c_Get_Config( xferMode, busFreq );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
}


/**
 * \brief Waits until a master callback is called or timeout (I2c_Task called - polling mode).
 */
static void ItI2c_Wait_XferEnd( void )
{
    uint32_t masterDone = 0u;

    for( uint32_t loopIdx = 0u;
         ( IT_I2C_WAIT_LOOPS >  loopIdx    ) &&
         ( 0u                == masterDone );
         loopIdx++ )
    {
        I2c_Task();
        masterDone = itI2c_Callbacks.CompleteCnt + itI2c_Callbacks.ErrorCnt;
    }
}


/**
 * \brief Starts transfer to not present slave and checks NACK error and free bus.
 *
 * \param periphId    [in]: I2C peripheral
 * \param xferRequest [in]: Transfer request
 */
static void ItI2c_Check_NackTransfer( i2c_PeriphId_t periphId, const i2c_XferRequest_t * const xferRequest )
{
    i2c_FunctionState_t xferState = I2C_FUNCTION_ACTIVE;
    i2c_XferErrorId_t   xferError = I2C_XFER_ERROR_NONE;
    i2c_FlagState_t     busBusy   = I2C_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( periphId, xferRequest ) );
    ItI2c_Wait_XferEnd();

    TEST_ASSERT_EQUAL_UINT32_MESSAGE( 1u, itI2c_Callbacks.ErrorCnt, "NACK error not reported" );
    TEST_ASSERT_EQUAL_UINT32( 0u, itI2c_Callbacks.CompleteCnt );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_NACK, itI2c_Callbacks.ErrorId );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferError( periphId, &xferError ) );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_NACK, xferError );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferState( periphId, &xferState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE, xferState );

    /* STOP condition is sent by the hardware after NACK - bus is released once it is sent */
    for( uint32_t loopIdx = 0u;
         ( IT_I2C_WAIT_LOOPS >  loopIdx ) &&
         ( I2C_FLAG_INACTIVE != busBusy );
         loopIdx++ )
    {
        TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusState( periphId, &busBusy ) );
    }

    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, busBusy );
}


/**
 * \brief Reads the bus frequency and checks it against the required one (+- 10 %).
 *
 * \param periphId [in]: I2C peripheral
 * \param busFreq  [in]: Required SCL frequency [Hz]
 */
static void ItI2c_Check_BusFreq( i2c_PeriphId_t periphId, i2c_FreqHz_t busFreq )
{
    i2c_FreqHz_t readFreq = 0u;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusFreq( periphId, &readFreq ) );
    TEST_ASSERT_UINT32_WITHIN( ( busFreq * IT_I2C_FREQ_TOL_PCT ) / IT_I2C_PERCENT, busFreq, readFreq );
}


/**
 * \brief Clears the callback record.
 */
static void ItI2c_Reset_Records( void )
{
    itI2c_Callbacks.CompleteCnt  = 0u;
    itI2c_Callbacks.ErrorCnt     = 0u;
    itI2c_Callbacks.ErrorId      = I2C_XFER_ERROR_CNT;
    itI2c_Callbacks.SlaveAddrCnt = 0u;
    itI2c_Callbacks.SlaveDoneCnt = 0u;
}


/**
 * \brief Starts the reference time base: SysTick interrupt every 1 ms counts \ref itI2c_RefTime_ms.
 */
static void ItI2c_Init_RefTime( void )
{
    itI2c_RefTime_ms = 0u;

    TEST_ASSERT_EQUAL( NVIC_REQUEST_OK, Nvic_Set_CoreIrq_Handler( NVIC_CORE_IRQ_SYSTICK, ItI2c_SysTickHandler ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_SysTickInterval( IT_I2C_SYSTICK_INTERVAL_MS ) );
}


/** \brief SysTick interrupt - counts the reference time */
static void ItI2c_SysTickHandler( void )
{
    itI2c_RefTime_ms++;
}


/**
 * \brief Busy-wait.
 *
 * \param loopCnt [in]: Count of loops
 */
static void ItI2c_Delay( uint32_t loopCnt )
{
    for( volatile uint32_t loopIdx = 0u; loopCnt > loopIdx; loopIdx++ )
    {
        /* Waiting */
    }
}


/** \brief Master transfer complete callback */
static void ItI2c_XferCompleteCallback( void )
{
    itI2c_Callbacks.CompleteCnt++;
}


/**
 * \brief Transfer error callback.
 *
 * \param errorId [in]: Error identification
 */
static void ItI2c_ErrorCallback( i2c_XferErrorId_t errorId )
{
    itI2c_Callbacks.ErrorId = errorId;
    itI2c_Callbacks.ErrorCnt++;
}


/**
 * \brief Slave address callback - counts the address matches.
 *
 * \param slaveDir    [in]: Direction of the phase
 * \param matchedAddr [in]: Matched own address
 */
static void ItI2c_SlaveAddrCallback( i2c_SlaveDir_t slaveDir, i2c_SlaveAddr_t matchedAddr )
{
    (void)slaveDir;
    (void)matchedAddr;

    itI2c_Callbacks.SlaveAddrCnt++;
}


/**
 * \brief Slave transfer complete callback - counts the transfers.
 *
 * \param slaveResult [in]: Result of the slave transfer
 */
static void ItI2c_SlaveCompleteCallback( const i2c_SlaveResult_t * const slaveResult )
{
    (void)slaveResult;

    itI2c_Callbacks.SlaveDoneCnt++;
}
