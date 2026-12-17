/**
 * \author Mr.Nobody
 * \file Test_I2c.c
 * \ingroup I2c
 * \brief Unit tests of Inter-Integrated Circuit (I2C) module.
 *
 * I2c.c, I2c_Isr.c, I2c_Poll.c and I2c_Dma.c are compiled unchanged with real
 * LL drivers. I2C registers are emulated by RegMem, RCC, NVIC, GPIO and GPDMA
 * modules are mocked by CMock. I2C ISR registered in NVIC is captured by stub
 * and called directly to test interrupt data handling.
 *
 * \note Emulated registers are plain memory:
 *       - ISR flags are not cleared by ICR writes and data register accesses,
 *         tests preset the flags handled by the module before each step,
 *       - CR2.START is not cleared by hardware after the address phase, tests
 *         clear it before the next request (\ref UtI2c_Set_StartSent),
 *       - ISR.TXE is set by the TX flush of the module (write of TXE to ISR).
 *
 * \note Data handling context of the module is static - setUp() releases the
 *       data handling of the previous test (I2c_Deinit with ignored mocks)
 *       and re-initializes the mocks.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "UtCommon.h"                       /* Common test helpers            */
#include "RegMem.h"                         /* Register memory emulation      */
#include "I2c_Port.h"                       /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockGpdma_Port.h"                 /* GPDMA module mock              */
#include "Stm32_i2c.h"                      /* I2C registers definition       */
#include <string.h>                         /* memset                         */
/* ============================= TYPEDEFS =================================== */

/** \brief Record of the calls of one GPDMA channel (Gpdma_* stubs) */
typedef struct
{
    uint32_t            ActiveCnt;      /**< Gpdma_Set_ChannelActive() calls          */
    uint32_t            InactiveCnt;    /**< Gpdma_Set_ChannelInactive() calls        */
    uint32_t            IrqOnCnt;       /**< Gpdma_Set_InterruptActive() calls        */
    uint32_t            IrqOffCnt;      /**< Gpdma_Set_InterruptInactive() calls      */
    uint32_t            PrioCnt;        /**< Gpdma_Set_Priority() calls               */
    gpdma_Priority_t    Prio;           /**< Last priority                            */
    gpdma_BlockSize_t   BlockSize;      /**< Last block size                          */
    gpdma_SrcAddr_t     SrcAddr;        /**< Last source address                      */
    gpdma_DstAddr_t     DstAddr;        /**< Last destination address                 */
}   utI2c_DmaChannel_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static nvic_RequestState_t  UtI2c_NvicSetHandlerStub   ( nvic_PeriphIrqList_t irqId, const nvic_IsrCallback_t irqHandler, int callCnt );
static rcc_RequestState_t   UtI2c_RccGetClkSrcStub     ( rcc_PeriphId_t periphId, rcc_PeriphId_t * const periphClkSrc, int callCnt );
static rcc_RequestState_t   UtI2c_RccGetClkStub        ( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt );
static gpio_RequestState_t  UtI2c_GpioInitStub         ( gpio_Config_t *gpioConfig, int callCnt );
static void                 UtI2c_Ignore_PeriphMocks   ( void );
static void                 UtI2c_Release              ( void );
static void                 UtI2c_Reset_Mocks          ( void );
static i2c_Config_t         UtI2c_Get_Config           ( void );
static i2c_DataConfig_t     UtI2c_Get_DataConfig       ( i2c_XferMode_t xferMode );
static void                 UtI2c_Init                 ( const i2c_DataConfig_t * const dataConfig );
static void                 UtI2c_Call_Isr             ( uint32_t isrFlags );
static void                 UtI2c_Set_StartSent        ( void );
static void                 UtI2c_Setup_DmaMocks       ( void );
static i2c_DataConfig_t     UtI2c_Get_DmaDataConfig    ( void );
static uint32_t             UtI2c_Find_DmaInit         ( i2c_DmaChannelId_t channelId );
static utI2c_DmaChannel_t * UtI2c_Get_DmaChannel       ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel );
static gpdma_RequestState_t UtI2c_DmaInitStub          ( gpdma_ConfigStruct_t * const configStruct, int callCnt );
static gpdma_RequestState_t UtI2c_DmaActiveStub        ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t UtI2c_DmaInactiveStub      ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t UtI2c_DmaIrqOnStub         ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t UtI2c_DmaIrqOffStub        ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t UtI2c_DmaPrioStub          ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_Priority_t channelPrio, int callCnt );
static gpdma_RequestState_t UtI2c_DmaBlockSizeStub     ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_BlockSize_t blockSize, int callCnt );
static gpdma_RequestState_t UtI2c_DmaSrcAddrStub       ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_SrcAddr_t sourceAddr, int callCnt );
static gpdma_RequestState_t UtI2c_DmaDstAddrStub       ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_DstAddr_t destAddr, int callCnt );
static gpdma_RequestState_t UtI2c_DmaRemainingStub     ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_BlockSize_t * const blockSize, int callCnt );
static uint32_t             UtI2c_Get_Cr2Xfer          ( void );

static void                 UtI2c_XferCompleteCallback ( void );
static void                 UtI2c_ErrorCallback        ( i2c_XferErrorId_t errorId );

static i2c_SlaveConfig_t    UtI2c_Get_SlaveConfig      ( void );
static void                 UtI2c_Init_Slave           ( const i2c_DataConfig_t * const dataConfig,
                                                         const i2c_SlaveConfig_t * const slaveConfig );
static void                 UtI2c_Start_Listen         ( i2c_DataCnt_t rxSize, i2c_DataCnt_t txSize );
static void                 UtI2c_Slave_Event          ( uint32_t isrFlags );
static void                 UtI2c_Emulate_PeriphReset  ( void );
static gpdma_RequestState_t UtI2c_DmaFifoStub          ( gpdma_PeriphId_t dmaBus,
                                                         gpdma_ChannelId_t dmaChannel,
                                                         gpdma_FifoLevel_t * const fifoLevel,
                                                         int callCnt );
static void                 UtI2c_SlaveAddrCallback    ( i2c_SlaveDir_t slaveDir, i2c_SlaveAddr_t matchedAddr );
static void                 UtI2c_SlaveDoneCallback    ( const i2c_SlaveResult_t * const slaveResult );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** I2C peripheral used by tests (available on all supported MCUs) */
#define UT_I2C_PERIPH                       ( I2C_PERIPH_1 )
#define UT_I2C_REG                          ( I2C1 )
#define UT_I2C_RCC_PCLK                     ( RCC_PERIPH_I2C1_PCLK1 )
#define UT_I2C_RCC_HSI                      ( RCC_PERIPH_I2C1_HSI )
#define UT_I2C_RCC_MSIK                     ( RCC_PERIPH_I2C1_MSIK )
#define UT_I2C_NVIC_EV                      ( NVIC_PERIPH_IRQ_I2C1_EV )
#define UT_I2C_NVIC_ER                      ( NVIC_PERIPH_IRQ_I2C1_ER )

/** Kernel clock returned by RCC mock [Hz] */
#define UT_I2C_CLK_HZ                       ( 64000000u )

/** Interrupt priority of test configurations */
#define UT_I2C_PRIO                         ( 5u )

/** Slave address of test transfers (7-bit) */
#define UT_I2C_SLAVE_ADDR                   ( 0x50u )

/** Bus frequency tolerance of read back value [%] */
#define UT_I2C_FREQ_TOL_PCT                 ( 10u )

/** Size of long transfer (more than one NBYTES chunk) */
#define UT_I2C_LONG_SIZE                    ( 300u )

/** Count of GPDMA configurations stored by the Gpdma_Init() stub */
#define UT_I2C_DMA_CFG_CNT                  ( 4u )

/** Count of GPDMA channels recorded per GPDMA peripheral */
#define UT_I2C_DMA_CHANNELS                 ( 16u )

/** GPDMA errors reported to the application by the module */
#define UT_I2C_DMA_ERROR_MASK               ( GPDMA_ERROR_TRANSFER | GPDMA_ERROR_CONFIG_UPDATE | GPDMA_ERROR_CONFIG_ERROR | GPDMA_ERROR_TRIG_OVERRUN )

/** Interrupt enable bits of the transfer events (DMA moves the data - no TXIE / RXIE) */
#define UT_I2C_DMA_EVENT_IRQS               ( I2C_CR1_NACKIE | I2C_CR1_STOPIE | I2C_CR1_TCIE | I2C_CR1_ERRIE )

/** Own address 1 of slave tests (7-bit / 10-bit) and own address 2 */
#define UT_I2C_OWN_ADDR                     ( 0x2Cu )
#define UT_I2C_OWN_ADDR10                   ( 0x2B7u )
#define UT_I2C_OWN_ADDR2                    ( 0x3Au )

/** Fill byte of slave tests */
#define UT_I2C_FILL_BYTE                    ( 0xA5u )

/** Size of the slave buffers */
#define UT_I2C_SLAVE_BUF_SIZE               ( 8u )

/** Interrupt enable bits of a listening slave in ISR mode */
#define UT_I2C_SLAVE_ISR_IRQS               ( I2C_CR1_ADDRIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE | \
                                              I2C_CR1_ERRIE  | I2C_CR1_TXIE   | I2C_CR1_RXIE     )

/** Interrupt enable bits of a listening slave in DMA mode */
#define UT_I2C_SLAVE_DMA_IRQS               ( I2C_CR1_ADDRIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE | I2C_CR1_ERRIE )

/* ============================== MACROS ==================================== */

/** ISR flags of an address match (direction: 0 write, 1 read; 7-bit address code) */
#define UT_I2C_ADDR_ISR( READ, CODE )           ( I2C_ISR_ADDR                                                  | \
                                                  ( (READ) * I2C_ISR_DIR )                                      | \
                                                  ( ( (uint32_t)(CODE) << I2C_ISR_ADDCODE_Pos ) & I2C_ISR_ADDCODE ) )

/** Expected CR2 transfer fields (SADD, NBYTES, AUTOEND / RELOAD, RD_WRN) */
#define UT_I2C_CR2( ADDR, NBYTES, END, RD )     ( ( ( (uint32_t)(ADDR) << 1u ) & I2C_CR2_SADD )                           | \
                                                  ( ( (uint32_t)(NBYTES) << I2C_CR2_NBYTES_Pos ) & I2C_CR2_NBYTES )      | \
                                                  (END) | (RD) )

/* ========================== LOCAL VARIABLES =============================== */

/** ISR registered in NVIC for the I2C (event and error interrupt) */
static nvic_IsrCallback_t       utI2c_Isr;

/** GPIO configuration of the last Gpio_Init call */
static gpio_Config_t            utI2c_GpioConfig;

/** Transmit data */
static i2c_Data_t               utI2c_TxBuf[ UT_I2C_LONG_SIZE ];

/** Receive buffer */
static i2c_Data_t               utI2c_RxBuf[ 4u ];

/** Counts of callback calls */
static uint32_t                 utI2c_CompleteCnt;
static uint32_t                 utI2c_ErrorCnt;

/** Parameter of the last error callback */
static i2c_XferErrorId_t        utI2c_LastError;

/** GPDMA configurations of Gpdma_Init() calls (structure and transfer configuration) */
static gpdma_ConfigStruct_t     utI2c_DmaConfig[ UT_I2C_DMA_CFG_CNT ];
static gpdma_TransferConfig_t   utI2c_DmaXferConfig[ UT_I2C_DMA_CFG_CNT ];
static uint32_t                 utI2c_DmaInitCnt;

/** Return values of the Gpdma_Init() and Gpdma_Set_ChannelActive() stubs */
static gpdma_RequestState_t     utI2c_DmaInitState;
static gpdma_RequestState_t     utI2c_DmaActiveState;

/** Remaining block size returned by the Gpdma_Get_BlockSize() stub */
static gpdma_BlockSize_t        utI2c_DmaRemaining;

/** Records of GPDMA channel calls */
static utI2c_DmaChannel_t       utI2c_DmaChannel[ GPDMA_PERIPH_CNT ][ UT_I2C_DMA_CHANNELS ];

/**
 * Selector of the GPDMA channels of the next DMA data configuration. The GPDMA channel
 * ownership of the module is static (a configured channel is reused, Gpdma_Init() is not
 * called again), so every DMA test configures channels different from the previous test.
 */
static uint32_t                 utI2c_DmaChannelSel;

/** FIFO level returned by the Gpdma_Get_FifoLevel() stub */
static gpdma_FifoLevel_t        utI2c_DmaFifoLevel;

/** Buffers of the slave */
static i2c_Data_t               utI2c_SlaveRx[ UT_I2C_SLAVE_BUF_SIZE ];
static i2c_Data_t               utI2c_SlaveTx[ UT_I2C_SLAVE_BUF_SIZE ];

/** Records of the slave callbacks */
static uint32_t                 utI2c_SlaveAddrCnt;
static i2c_SlaveDir_t           utI2c_SlaveDir;
static i2c_SlaveAddr_t          utI2c_SlaveAddr;
static uint32_t                 utI2c_SlaveDoneCnt;
static i2c_SlaveResult_t        utI2c_SlaveResult;

/** Transmit buffer set by the address callback of a read phase (I2C_NULL_PTR - buffers kept) */
static const i2c_Data_t *       utI2c_SlaveRegTx;

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    UtI2c_Release();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utI2c_Isr          = I2C_NULL_PTR;
    utI2c_SlaveAddrCnt = 0u;
    utI2c_SlaveDir     = I2C_SLAVE_DIR_CNT;
    utI2c_SlaveAddr    = 0u;
    utI2c_SlaveDoneCnt = 0u;
    utI2c_SlaveRegTx   = I2C_NULL_PTR;
    utI2c_DmaFifoLevel = 0u;
    utI2c_CompleteCnt  = 0u;
    utI2c_ErrorCnt     = 0u;
    utI2c_LastError    = I2C_XFER_ERROR_CNT;

    for( uint32_t byteIdx = 0u; UT_I2C_LONG_SIZE > byteIdx; byteIdx++ )
    {
        utI2c_TxBuf[ byteIdx ] = (i2c_Data_t)( 0x10u + byteIdx );
    }

    for( uint32_t byteIdx = 0u; sizeof( utI2c_RxBuf ) > byteIdx; byteIdx++ )
    {
        utI2c_RxBuf[ byteIdx ] = 0u;
    }
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   I2c_Get_ModuleVersion() returns version of the module.
 *
 * \details Reads the module version structure.
 *
 * \par Expected results
 * - Version is 1.1.0 (Major 1, Minor 1, Patch 0).
 */
void Ut_I2c_Get_ModuleVersion_ReturnsVersion( void )
{
    const i2c_ModuleVersion_t version = I2c_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 1u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* =========================== DEFAULT CONFIG =============================== */

/**
 * \brief   I2c_Get_DefaultConfig() fills default configuration.
 *
 * \details Reads default configuration, then calls the function with I2C_NULL_PTR.
 *
 * \par Expected results
 * - I2C_REQUEST_OK, I2C1, PCLK clock source, 100 kHz, analog filter enabled,
 *   digital filter off, 7-bit addressing, no data configuration, SCL / SDA pins
 *   unused, no pull.
 * - I2C_NULL_PTR pointer: I2C_REQUEST_ERROR.
 */
void Ut_I2c_Get_DefaultConfig_ReturnsDefaults( void )
{
    i2c_Config_t config;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( I2C_PERIPH_1,              config.PeriphId );
    TEST_ASSERT_EQUAL( I2C_CLK_SRC_PCLK,          config.ClkSrc );
    TEST_ASSERT_EQUAL_UINT32( 100000u,            config.BusFreq );
    TEST_ASSERT_EQUAL( I2C_ANALOG_FILTER_ENABLED, config.AnalogFilter );
    TEST_ASSERT_EQUAL( I2C_DIGITAL_FILTER_OFF,    config.DigitalFilter );
    TEST_ASSERT_EQUAL( I2C_ADDR_MODE_7BIT,        config.AddrMode );
    TEST_ASSERT_NULL( config.DataConfig );
    TEST_ASSERT_EQUAL( I2C_SCL_PIN_UNUSED,        config.SclPin );
    TEST_ASSERT_EQUAL( I2C_SDA_PIN_UNUSED,        config.SdaPin );
    TEST_ASSERT_EQUAL( I2C_PIN_PULL_NONE,         config.PinPull );
    TEST_ASSERT_EQUAL( I2C_ROLE_MASTER,           config.Role );
    TEST_ASSERT_EQUAL_HEX16( 0u,                  config.SlaveConfig.OwnAddr );
    TEST_ASSERT_EQUAL( I2C_ADDR_MODE_7BIT,        config.SlaveConfig.OwnAddrMode );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE,     config.SlaveConfig.OwnAddr2State );
    TEST_ASSERT_EQUAL( I2C_OWN_ADDR2_MASK_NONE,   config.SlaveConfig.OwnAddr2Mask );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE,     config.SlaveConfig.GeneralCall );
    TEST_ASSERT_EQUAL( I2C_CLOCK_STRETCH_ENABLED, config.SlaveConfig.ClockStretch );
    TEST_ASSERT_EQUAL_HEX8( 0xFFu,                config.SlaveConfig.FillByte );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_DefaultConfig( I2C_NULL_PTR ) );
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief   I2c_Init() rejects invalid configuration.
 *
 * \details Calls I2c_Init() with I2C_NULL_PTR and with valid configuration where one item
 *          is invalid: peripheral, clock source, bus frequency 0 and above maximum,
 *          digital filter, address mode, pin pull.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR is returned in all cases.
 * - RCC, GPIO and NVIC are not called (strict mocks without expectations).
 */
void Ut_I2c_Init_InvalidConfig_ReturnsErrorWithoutAccess( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( I2C_NULL_PTR ) );

    config.PeriphId = I2C_PERIPH_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config = UtI2c_Get_Config();
    config.ClkSrc = I2C_CLK_SRC_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config = UtI2c_Get_Config();
    config.BusFreq = 0u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config = UtI2c_Get_Config();
    config.BusFreq = I2C_BUS_FREQ_MAX_HZ + 1u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config = UtI2c_Get_Config();
    config.DigitalFilter = I2C_DIGITAL_FILTER_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config = UtI2c_Get_Config();
    config.AddrMode = I2C_ADDR_MODE_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config = UtI2c_Get_Config();
    config.PinPull = I2C_PIN_PULL_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
}


/**
 * \brief   I2c_Init() rejects pin of other I2C peripheral.
 *
 * \details Initializes I2C1 with SCL pin of I2C2 (PB10).
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR, no other module is called.
 */
void Ut_I2c_Init_PinOfOtherPeripheral_ReturnsErrorWithoutAccess( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    config.SclPin = I2C_SCL_PIN_I2C2_PB10;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
}


/**
 * \brief   I2c_Init() activates clock, resets and enables the peripheral.
 *
 * \details Initializes I2C1 with default-like configuration (PCLK, 100 kHz, no pins,
 *          no data handling). RCC clock source and frequency (64 MHz) are stubbed.
 *
 * \par Expected results
 * - RCC: clock activated, reset pulse (active, inactive) for RCC_PERIPH_I2C1_PCLK1.
 * - I2C_REQUEST_OK, CR1.PE = 1, ANFOFF = 0, DNF = 0, 7-bit addressing.
 * - TIMINGR is calculated (not zero).
 */
void Ut_I2c_Init_DefaultConfig_ClockTimingAndEnable( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    Rcc_Set_PeriphActive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_PE, UT_I2C_REG->CR1 & ( I2C_CR1_PE | I2C_CR1_ANFOFF | I2C_CR1_DNF ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR2 & I2C_CR2_ADD10 );
    TEST_ASSERT_NOT_EQUAL( 0u, UT_I2C_REG->TIMINGR );
}


/**
 * \brief   I2c_Init() activates the selected HSI kernel clock.
 *
 * \details Initializes I2C1 with HSI clock source.
 *
 * \par Expected results
 * - Clock activation and reset are requested for RCC_PERIPH_I2C1_HSI.
 * - I2C_REQUEST_OK is returned.
 */
void Ut_I2c_Init_HsiClockSource_SelectedClockActivated( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    config.ClkSrc = I2C_CLK_SRC_HSI;

    Rcc_Set_PeriphActive_ExpectAndReturn( UT_I2C_RCC_HSI, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_I2C_RCC_HSI, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_I2C_RCC_HSI, RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
}


/**
 * \brief   I2c_Init() activates the selected MSIK kernel clock (STM32U5 specific source).
 *
 * \details Initializes I2C1 with MSIK clock source.
 *
 * \par Expected results
 * - Clock activation and reset are requested for RCC_PERIPH_I2C1_MSIK.
 * - I2C_REQUEST_OK is returned.
 */
void Ut_I2c_Init_MsikClockSource_SelectedClockActivated( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    config.ClkSrc = I2C_CLK_SRC_MSIK;

    Rcc_Set_PeriphActive_ExpectAndReturn( UT_I2C_RCC_MSIK, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_I2C_RCC_MSIK, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_I2C_RCC_MSIK, RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
}


/**
 * \brief   I2c_Init() stops on clock activation error.
 *
 * \details Rcc_Set_PeriphActive() returns error.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR, peripheral is not enabled (PE = 0).
 */
void Ut_I2c_Init_ClockError_ReturnsErrorPeripheralNotEnabled( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    Rcc_Set_PeriphActive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & I2C_CR1_PE );
}


/**
 * \brief   I2c_Init() rejects zero kernel clock frequency.
 *
 * \details RCC returns kernel clock 0 Hz (timing can not be calculated).
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR, peripheral is not enabled (PE = 0).
 */
void Ut_I2c_Init_KernelClockZero_ReturnsErrorPeripheralNotEnabled( void )
{
    static rcc_FreqHz_t zeroClk = 0u;
    i2c_Config_t        config  = UtI2c_Get_Config();

    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &zeroClk );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & I2C_CR1_PE );
}


/**
 * \brief   I2c_Init() configures SCL / SDA pins.
 *
 * \details Initializes I2C1 with SCL PB6, SDA PB7 (available on every STM32U5) and
 *          pull-up. GPIO initialization is captured by stub.
 *
 * \par Expected results
 * - I2C_REQUEST_OK.
 * - Last configured pin is PB7: alternate mode, open-drain, pull-up, AF4.
 */
void Ut_I2c_Init_Pins_GpioOpenDrainAlternateWithPull( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    config.SclPin  = I2C_SCL_PIN_I2C1_PB6;
    config.SdaPin  = I2C_SDA_PIN_I2C1_PB7;
    config.PinPull = I2C_PIN_PULL_UP;

    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );
    Gpio_Init_StubWithCallback( UtI2c_GpioInitStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    /* Last configured pin: SDA PB7 */
    TEST_ASSERT_EQUAL( GPIO_PORT_B,               utI2c_GpioConfig.PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_7,             utI2c_GpioConfig.PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE,   utI2c_GpioConfig.PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_OUTPUT_OPENDRAIN, utI2c_GpioConfig.PinOutType );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_UP,          utI2c_GpioConfig.PinPull );
    TEST_ASSERT_EQUAL( GPIO_ALT_FUNC_4,           utI2c_GpioConfig.PinAltFunction );
}


/**
 * \brief   I2c_Init() configures noise filters and address mode.
 *
 * \details Initializes I2C1 with analog filter disabled, digital filter 5 and
 *          10-bit addressing.
 *
 * \par Expected results
 * - CR1.ANFOFF = 1, CR1.DNF = 5, CR2.ADD10 = 1.
 */
void Ut_I2c_Init_FiltersAndAddrMode_RegistersConfigured( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    config.AnalogFilter  = I2C_ANALOG_FILTER_DISABLED;
    config.DigitalFilter = I2C_DIGITAL_FILTER_5;
    config.AddrMode      = I2C_ADDR_MODE_10BIT;

    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_ANFOFF, UT_I2C_REG->CR1 & I2C_CR1_ANFOFF );
    TEST_ASSERT_EQUAL_HEX32( 5u << I2C_CR1_DNF_Pos, UT_I2C_REG->CR1 & I2C_CR1_DNF );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR2_ADD10, UT_I2C_REG->CR2 & I2C_CR2_ADD10 );
}


/**
 * \brief   I2c_Init() with ISR data configuration configures NVIC.
 *
 * \details Initializes I2C1 with ISR transfer mode, priority 5. Priority and
 *          activation of event and error IRQ are expected, ISR captured by stub.
 *
 * \par Expected results
 * - I2C_REQUEST_OK, ISR registered.
 * - Event and error IRQ priority 5 set and activated.
 * - I2c_Get_DataConfig() reads back ISR mode and transfer complete callback.
 */
void Ut_I2c_Init_IsrDataConfig_InterruptsConfigured( void )
{
    const i2c_DataConfig_t dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_Config_t           config     = UtI2c_Get_Config();
    i2c_DataConfig_t       readConfig;

    config.DataConfig = &dataConfig;

    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtI2c_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_I2C_NVIC_EV, UT_I2C_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_I2C_NVIC_ER, UT_I2C_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_I2C_NVIC_EV, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_I2C_NVIC_ER, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
    TEST_ASSERT_NOT_NULL( utI2c_Isr );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DataConfig( UT_I2C_PERIPH, &readConfig ) );
    TEST_ASSERT_EQUAL( I2C_XFER_MODE_ISR, readConfig.XferMode );
    TEST_ASSERT_EQUAL_PTR( UtI2c_XferCompleteCallback, readConfig.XferCompleteCallback );
}

/* =========================== DEINITIALIZATION ============================= */

/**
 * \brief   I2c_Deinit() disables the peripheral, resets it and stops its clock.
 *
 * \details Initializes I2C1 without data handling, then deinitializes it and an
 *          invalid peripheral.
 *
 * \par Expected results
 * - RCC reset pulse and clock deactivation of RCC_PERIPH_I2C1_PCLK1.
 * - I2C_REQUEST_OK, PE = 0.
 * - Invalid peripheral: I2C_REQUEST_ERROR.
 */
void Ut_I2c_Deinit_InitializedPeripheral_DisabledResetAndClockOff( void )
{
    UtI2c_Init( I2C_NULL_PTR );
    UtI2c_Reset_Mocks();

    Rcc_Set_ResetActive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Deinit( UT_I2C_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & I2C_CR1_PE );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Deinit( I2C_PERIPH_CNT ) );
}


/**
 * \brief   I2c_Deinit() deactivates interrupts and releases data handling.
 *
 * \details Initializes I2C1 in ISR mode and deinitializes it.
 *
 * \par Expected results
 * - Event and error IRQ deactivated, RCC reset pulse and clock deactivation.
 * - I2C_REQUEST_OK, I2c_Get_DataConfig() returns I2C_REQUEST_ERROR.
 */
void Ut_I2c_Deinit_IsrDataConfig_InterruptsDisabled( void )
{
    const i2c_DataConfig_t dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_DataConfig_t       readConfig;

    UtI2c_Init( &dataConfig );
    UtI2c_Reset_Mocks();

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_I2C_NVIC_EV, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_I2C_NVIC_ER, NVIC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( UT_I2C_RCC_PCLK, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Deinit( UT_I2C_PERIPH ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_DataConfig( UT_I2C_PERIPH, &readConfig ) );
}

/* =========================== PERIPHERAL STATE ============================= */

/**
 * \brief   I2c_Set_PeriphActive() / I2c_Set_PeriphInactive() control PE.
 *
 * \details Enables I2C1, reads its state, disables it and reads the state again.
 *
 * \par Expected results
 * - Enable: PE = 1, state ACTIVE.
 * - Disable: PE = 0, state INACTIVE.
 */
void Ut_I2c_Set_PeriphActive_EnabledAndReported( void )
{
    i2c_FlagState_t state = I2C_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_PeriphActive( UT_I2C_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_PE, UT_I2C_REG->CR1 & I2C_CR1_PE );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_PeriphState( UT_I2C_PERIPH, &state ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_ACTIVE, state );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_PeriphInactive( UT_I2C_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & I2C_CR1_PE );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_PeriphState( UT_I2C_PERIPH, &state ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, state );
}


/**
 * \brief   Peripheral state functions reject invalid arguments.
 *
 * \details Calls enable / disable / state read with invalid peripheral and state
 *          read with I2C_NULL_PTR pointer.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR is returned in all cases.
 */
void Ut_I2c_Set_PeriphState_InvalidArgs_ReturnsError( void )
{
    i2c_FlagState_t state = I2C_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_PeriphActive( I2C_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_PeriphInactive( I2C_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_PeriphState( I2C_PERIPH_CNT, &state ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_PeriphState( UT_I2C_PERIPH, I2C_NULL_PTR ) );
}


/**
 * \brief   I2c_Set_PeriphInactive() is rejected while START is pending.
 *
 * \details Presets PE and CR2.START.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR, peripheral stays enabled.
 */
void Ut_I2c_Set_PeriphInactive_StartPending_ReturnsErrorStaysEnabled( void )
{
    UT_I2C_REG->CR1 = I2C_CR1_PE;
    UT_I2C_REG->CR2 = I2C_CR2_START;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_PeriphInactive( UT_I2C_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_PE, UT_I2C_REG->CR1 & I2C_CR1_PE );
}


/**
 * \brief   I2c_Get_BusState() reports ISR.BUSY.
 *
 * \details Reads bus state with BUSY set, with BUSY cleared and with I2C_NULL_PTR pointer.
 *
 * \par Expected results
 * - BUSY set: ACTIVE; BUSY cleared: INACTIVE; I2C_NULL_PTR pointer: I2C_REQUEST_ERROR.
 */
void Ut_I2c_Get_BusState_BusyFlag_Reported( void )
{
    i2c_FlagState_t busBusy = I2C_FLAG_INACTIVE;

    UT_I2C_REG->ISR = I2C_ISR_BUSY;
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusState( UT_I2C_PERIPH, &busBusy ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_ACTIVE, busBusy );

    UT_I2C_REG->ISR = 0u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusState( UT_I2C_PERIPH, &busBusy ) );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, busBusy );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_BusState( UT_I2C_PERIPH, I2C_NULL_PTR ) );
}

/* ============================ BUS FREQUENCY =============================== */

/**
 * \brief   I2c_Set_BusFreq() timing gives requested bus frequency.
 *
 * \details Sets 10 kHz, 100 kHz, 400 kHz and 1 MHz (kernel clock 64 MHz) and reads
 *          the frequency calculated from TIMINGR back.
 *
 * \par Expected results
 * - Every read frequency is within +-10 % of the requested one (never more than
 *   10 % above).
 */
void Ut_I2c_Set_BusFreq_StandardFastFastPlus_ReadBackWithinTolerance( void )
{
    const i2c_FreqHz_t freqs[] = { 10000u, 100000u, 400000u, 1000000u };
    i2c_FreqHz_t       busFreq = 0u;

    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    for( uint32_t idx = 0u; ( sizeof( freqs ) / sizeof( freqs[ 0u ] ) ) > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_BusFreq( UT_I2C_PERIPH, freqs[ idx ] ) );
        TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_BusFreq( UT_I2C_PERIPH, &busFreq ) );

        TEST_ASSERT_UINT32_WITHIN( ( freqs[ idx ] * UT_I2C_FREQ_TOL_PCT ) / 100u, freqs[ idx ], busFreq );
        TEST_ASSERT_LESS_OR_EQUAL_UINT32( freqs[ idx ] + ( ( freqs[ idx ] * UT_I2C_FREQ_TOL_PCT ) / 100u ), busFreq );
    }
}


/**
 * \brief   I2c_Set_BusFreq() controls Fast-mode Plus driver.
 *
 * \details Sets 1 MHz, then 400 kHz.
 *
 * \par Expected results
 * - 1 MHz: CR1.FMP = 1. 400 kHz: CR1.FMP = 0.
 */
void Ut_I2c_Set_BusFreq_FastModePlus_FmpBitControlled( void )
{
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_BusFreq( UT_I2C_PERIPH, 1000000u ) );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_FMP, UT_I2C_REG->CR1 & I2C_CR1_FMP );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_BusFreq( UT_I2C_PERIPH, 400000u ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & I2C_CR1_FMP );
}


/**
 * \brief   Standard-mode timing respects I2C specification limits.
 *
 * \details Sets 100 kHz and evaluates TIMINGR PRESC, SCLL and SCLH with 64 MHz clock.
 *
 * \par Expected results
 * - tLOW >= 4.7 us and tHIGH >= 4.0 us (50 ns tolerance).
 */
void Ut_I2c_Set_BusFreq_TimingFieldsMeetStandardModeLimits( void )
{
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_BusFreq( UT_I2C_PERIPH, 100000u ) );

    const uint32_t timing  = UT_I2C_REG->TIMINGR;
    const uint32_t presc   = ( ( timing & I2C_TIMINGR_PRESC ) >> I2C_TIMINGR_PRESC_Pos ) + 1u;
    const uint32_t tPresNs = ( presc * 1000000000u ) / UT_I2C_CLK_HZ;
    const uint32_t sclL    = ( ( timing & I2C_TIMINGR_SCLL ) >> I2C_TIMINGR_SCLL_Pos ) + 1u;
    const uint32_t sclH    = ( ( timing & I2C_TIMINGR_SCLH ) >> I2C_TIMINGR_SCLH_Pos ) + 1u;

    /* Standard-mode: tLOW >= 4.7 us, tHIGH >= 4.0 us */
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( 4700u, sclL * tPresNs + 50u );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( 4000u, sclH * tPresNs + 50u );
}


/**
 * \brief   I2c_Set_BusFreq() rejects invalid frequency and enabled peripheral.
 *
 * \details Sets 0 Hz, maximum + 1, invalid peripheral, and 100 kHz with PE = 1.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases, TIMINGR is not written.
 */
void Ut_I2c_Set_BusFreq_InvalidOrEnabled_ReturnsErrorWithoutWrite( void )
{
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_BusFreq( UT_I2C_PERIPH, 0u ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_BusFreq( UT_I2C_PERIPH, I2C_BUS_FREQ_MAX_HZ + 1u ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_BusFreq( I2C_PERIPH_CNT, 100000u ) );

    UT_I2C_REG->CR1 = I2C_CR1_PE;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_BusFreq( UT_I2C_PERIPH, 100000u ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->TIMINGR );
}


/**
 * \brief   I2c_Set_BusFreq() rejects frequency not reachable from kernel clock.
 *
 * \details Kernel clock 4 MHz, bus frequency 1 MHz.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR is returned.
 */
void Ut_I2c_Set_BusFreq_ClockTooSlowForFastPlus_ReturnsError( void )
{
    static rcc_FreqHz_t csiClk = 4000000u;

    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_ReturnThruPtr_periphClk( &csiClk );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_BusFreq( UT_I2C_PERIPH, 1000000u ) );
}


/**
 * \brief   I2c_Get_BusFreq() rejects invalid arguments.
 *
 * \details Calls I2c_Get_BusFreq() with invalid peripheral and I2C_NULL_PTR pointer.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in both cases.
 */
void Ut_I2c_Get_BusFreq_InvalidArgs_ReturnsError( void )
{
    i2c_FreqHz_t busFreq = 0u;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_BusFreq( I2C_PERIPH_CNT, &busFreq ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_BusFreq( UT_I2C_PERIPH, I2C_NULL_PTR ) );
}

/* =============================== FILTERS ================================== */

/**
 * \brief   I2c_Set_AnalogFilter() controls CR1.ANFOFF.
 *
 * \details Disables, then enables analog filter and reads it back each time.
 *
 * \par Expected results
 * - Disabled: ANFOFF = 1, read DISABLED. Enabled: ANFOFF = 0, read ENABLED.
 */
void Ut_I2c_Set_AnalogFilter_DisabledEnabled_RegisterAndReadBack( void )
{
    i2c_AnalogFilter_t analogFilter = I2C_ANALOG_FILTER_ENABLED;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_AnalogFilter( UT_I2C_PERIPH, I2C_ANALOG_FILTER_DISABLED ) );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_ANFOFF, UT_I2C_REG->CR1 & I2C_CR1_ANFOFF );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_AnalogFilter( UT_I2C_PERIPH, &analogFilter ) );
    TEST_ASSERT_EQUAL( I2C_ANALOG_FILTER_DISABLED, analogFilter );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_AnalogFilter( UT_I2C_PERIPH, I2C_ANALOG_FILTER_ENABLED ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & I2C_CR1_ANFOFF );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_AnalogFilter( UT_I2C_PERIPH, &analogFilter ) );
    TEST_ASSERT_EQUAL( I2C_ANALOG_FILTER_ENABLED, analogFilter );
}


/**
 * \brief   I2c_Set_DigitalFilter() writes every filter length.
 *
 * \details Sets every digital filter value (off, 1 - 15).
 *
 * \par Expected results
 * - CR1.DNF equals the value, read back value equals the set one.
 */
void Ut_I2c_Set_DigitalFilter_AllLengths_RegisterAndReadBack( void )
{
    i2c_DigitalFilter_t digitalFilter = I2C_DIGITAL_FILTER_OFF;

    for( i2c_DigitalFilter_t dnf = I2C_DIGITAL_FILTER_OFF; I2C_DIGITAL_FILTER_CNT > dnf; dnf++ )
    {
        TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_DigitalFilter( UT_I2C_PERIPH, dnf ) );
        TEST_ASSERT_EQUAL_HEX32( (uint32_t)dnf << I2C_CR1_DNF_Pos, UT_I2C_REG->CR1 & I2C_CR1_DNF );
        TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DigitalFilter( UT_I2C_PERIPH, &digitalFilter ) );
        TEST_ASSERT_EQUAL( dnf, digitalFilter );
    }
}


/**
 * \brief   Filter functions reject invalid arguments and enabled peripheral.
 *
 * \details Calls filter setters / getters with invalid values, invalid peripheral
 *          and I2C_NULL_PTR pointer, then setters with PE = 1.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases, CR1 keeps only PE.
 */
void Ut_I2c_Set_Filters_InvalidOrEnabled_ReturnsErrorWithoutWrite( void )
{
    i2c_AnalogFilter_t  analogFilter  = I2C_ANALOG_FILTER_ENABLED;
    i2c_DigitalFilter_t digitalFilter = I2C_DIGITAL_FILTER_OFF;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_AnalogFilter( UT_I2C_PERIPH, I2C_ANALOG_FILTER_CNT ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DigitalFilter( UT_I2C_PERIPH, I2C_DIGITAL_FILTER_CNT ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_AnalogFilter( I2C_PERIPH_CNT, I2C_ANALOG_FILTER_DISABLED ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DigitalFilter( I2C_PERIPH_CNT, I2C_DIGITAL_FILTER_1 ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_AnalogFilter( UT_I2C_PERIPH, I2C_NULL_PTR ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_DigitalFilter( I2C_PERIPH_CNT, &digitalFilter ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_AnalogFilter( I2C_PERIPH_CNT, &analogFilter ) );

    /* Filters can be changed only when the peripheral is disabled */
    UT_I2C_REG->CR1 = I2C_CR1_PE;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_AnalogFilter( UT_I2C_PERIPH, I2C_ANALOG_FILTER_DISABLED ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DigitalFilter( UT_I2C_PERIPH, I2C_DIGITAL_FILTER_1 ) );

    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_PE, UT_I2C_REG->CR1 );
}

/* ============================ ADDRESS MODE ================================ */

/**
 * \brief   I2c_Set_AddrMode() controls CR2.ADD10.
 *
 * \details Sets 10-bit, then 7-bit mode, then invalid mode and I2C_NULL_PTR read pointer.
 *
 * \par Expected results
 * - 10-bit: ADD10 = 1, read back 10-bit. 7-bit: ADD10 = 0, read back 7-bit.
 * - Invalid mode and I2C_NULL_PTR pointer: I2C_REQUEST_ERROR.
 */
void Ut_I2c_Set_AddrMode_7And10Bit_RegisterAndReadBack( void )
{
    i2c_AddrMode_t addrMode = I2C_ADDR_MODE_7BIT;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_AddrMode( UT_I2C_PERIPH, I2C_ADDR_MODE_10BIT ) );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR2_ADD10, UT_I2C_REG->CR2 & I2C_CR2_ADD10 );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_AddrMode( UT_I2C_PERIPH, &addrMode ) );
    TEST_ASSERT_EQUAL( I2C_ADDR_MODE_10BIT, addrMode );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_AddrMode( UT_I2C_PERIPH, I2C_ADDR_MODE_7BIT ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR2 & I2C_CR2_ADD10 );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_AddrMode( UT_I2C_PERIPH, &addrMode ) );
    TEST_ASSERT_EQUAL( I2C_ADDR_MODE_7BIT, addrMode );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_AddrMode( UT_I2C_PERIPH, I2C_ADDR_MODE_CNT ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_AddrMode( UT_I2C_PERIPH, I2C_NULL_PTR ) );
}

/* ============================== INTERRUPTS ================================ */

/**
 * \brief   I2c_Set_IrqPriority() sets priority of event and error IRQ.
 *
 * \details
 * 1. Both NVIC calls succeed.
 * 2. Error IRQ priority fails.
 * 3. Invalid peripheral.
 *
 * \par Expected results
 * 1. I2C_REQUEST_OK, priority 5 set for event and error IRQ.
 * 2. I2C_REQUEST_ERROR.
 * 3. I2C_REQUEST_ERROR, NVIC not called.
 */
void Ut_I2c_Set_IrqPriority_EventAndErrorLines( void )
{
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_I2C_NVIC_EV, UT_I2C_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_I2C_NVIC_ER, UT_I2C_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_IrqPriority( UT_I2C_PERIPH, UT_I2C_PRIO ) );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_I2C_NVIC_EV, UT_I2C_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_I2C_NVIC_ER, UT_I2C_PRIO, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_IrqPriority( UT_I2C_PERIPH, UT_I2C_PRIO ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_IrqPriority( I2C_PERIPH_CNT, UT_I2C_PRIO ) );
}


/**
 * \brief   I2c_Get_IrqPriority() returns priority of event IRQ.
 *
 * \details NVIC mock returns priority 5 of event IRQ, then I2C_NULL_PTR pointer is used.
 *
 * \par Expected results
 * - I2C_REQUEST_OK and priority 5; I2C_NULL_PTR pointer: I2C_REQUEST_ERROR.
 */
void Ut_I2c_Get_IrqPriority_ReadFromEventLine( void )
{
    static nvic_IrqPrio_t prio = UT_I2C_PRIO;
    i2c_IrqPrio_t         read = 0u;

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( UT_I2C_NVIC_EV, I2C_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Get_PeriphIrq_Prio_IgnoreArg_irqPrio();
    Nvic_Get_PeriphIrq_Prio_ReturnThruPtr_irqPrio( &prio );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_IrqPriority( UT_I2C_PERIPH, &read ) );
    TEST_ASSERT_EQUAL_UINT32( UT_I2C_PRIO, read );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_IrqPriority( UT_I2C_PERIPH, I2C_NULL_PTR ) );
}

/* ======================= DATA HANDLING CONFIGURATION ====================== */

/**
 * \brief   I2c_Set_DataConfig() rejects invalid configuration.
 *
 * \details Calls I2c_Set_DataConfig() with I2C_NULL_PTR, invalid peripheral and invalid
 *          transfer mode.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases, NVIC / GPDMA not called.
 */
void Ut_I2c_Set_DataConfig_InvalidConfig_ReturnsErrorWithoutAccess( void )
{
    i2c_DataConfig_t dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( UT_I2C_PERIPH, I2C_NULL_PTR ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( I2C_PERIPH_CNT, &dataConfig ) );

    dataConfig.XferMode = I2C_XFER_MODE_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );
}


/**
 * \brief   I2c_Set_DataConfig() rejects invalid DMA configuration.
 *
 * \details DMA mode with the same RX and TX channel, invalid TX channel and
 *          invalid RX DMA peripheral.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases, GPDMA not called.
 */
void Ut_I2c_Set_DataConfig_DmaInvalidChannels_ReturnsErrorWithoutAccess( void )
{
    i2c_DataConfig_t dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_DMA );

    dataConfig.RxDmaChannelId = dataConfig.TxDmaChannelId;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );

    dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_DMA );
    dataConfig.TxDmaChannelId = I2C_DMA_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );

    dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_DMA );
    dataConfig.RxDmaPeriphId = I2C_DMA_PERIPH_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );
}


/**
 * \brief   I2c_Get_DataConfig() without data handling returns error.
 *
 * \details Reads data configuration of not initialized I2C1 and with I2C_NULL_PTR pointer.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in both cases.
 */
void Ut_I2c_Get_DataConfig_NotInitialized_ReturnsError( void )
{
    i2c_DataConfig_t readConfig;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_DataConfig( UT_I2C_PERIPH, &readConfig ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_DataConfig( UT_I2C_PERIPH, I2C_NULL_PTR ) );
}

/* ============================ TRANSFER START ============================== */

/**
 * \brief   I2c_Set_XferStart() rejects invalid transfer request.
 *
 * \details Polling mode is initialized, request is I2C_NULL_PTR, peripheral is invalid,
 *          7-bit address is too high, TX data is I2C_NULL_PTR with TX size 1, RX size 1
 *          with I2C_NULL_PTR RX buffer.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases, START is not requested.
 */
void Ut_I2c_Set_XferStart_InvalidRequest_ReturnsErrorWithoutStart( void )
{
    const i2c_DataConfig_t dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    i2c_XferRequest_t      request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 1u, .RxData = I2C_NULL_PTR, .RxSize = 0u };

    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, I2C_NULL_PTR ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( I2C_PERIPH_CNT, &request ) );

    request.SlaveAddr = I2C_SLAVE_ADDR_7BIT_MAX + 1u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    request.SlaveAddr = UT_I2C_SLAVE_ADDR;
    request.TxData    = I2C_NULL_PTR;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    request.TxData = utI2c_TxBuf;
    request.RxSize = 1u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR2 & I2C_CR2_START );
}


/**
 * \brief   I2c_Set_XferStart() is rejected when the module is not ready.
 *
 * \details Starts 1 byte write:
 * 1. without data handling,
 * 2. with transfer mode NONE,
 * 3. polling mode with bus busy,
 * 4. polling mode with disabled peripheral.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases, START is not requested.
 */
void Ut_I2c_Set_XferStart_NotReady_ReturnsErrorWithoutStart( void )
{
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 1u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_NONE );

    /* Data handling not initialized */
    UtI2c_Init( I2C_NULL_PTR );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    /* Transfer mode NONE */
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    /* Bus busy */
    dataConfig.XferMode = I2C_XFER_MODE_POLL;
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );
    UT_I2C_REG->ISR = I2C_ISR_BUSY;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    /* Peripheral disabled */
    UT_I2C_REG->ISR = 0u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_PeriphInactive( UT_I2C_PERIPH ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR2 & I2C_CR2_START );
}


/**
 * \brief   Running transfer blocks new transfer and configuration changes.
 *
 * \details Starts 2 byte write in polling mode, reads transfer state, then starts
 *          another transfer and changes address mode, data configuration and
 *          peripheral state.
 *
 * \par Expected results
 * - First start I2C_REQUEST_OK, transfer state ACTIVE.
 * - Second start, address mode, data configuration and disable: I2C_REQUEST_ERROR.
 */
void Ut_I2c_Set_XferStart_RunningTransfer_SecondRequestRejected( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    i2c_FunctionState_t     xferState  = I2C_FUNCTION_INACTIVE;

    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferState( UT_I2C_PERIPH, &xferState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_ACTIVE, xferState );

    UtI2c_Set_StartSent();
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    /* Configuration changes are rejected during the transfer */
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_AddrMode( UT_I2C_PERIPH, I2C_ADDR_MODE_10BIT ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_PeriphInactive( UT_I2C_PERIPH ) );
}


/**
 * \brief   I2c_Set_XferStart() of write programs CR2 and clears flags.
 *
 * \details Starts 3 byte write to slave 0x50 in polling mode.
 *
 * \par Expected results
 * - CR2: SADD = 0x50 << 1, NBYTES = 3, AUTOEND, write direction, START.
 * - ICR: NACK, STOP, BERR, ARLO and OVR flags cleared.
 */
void Ut_I2c_Set_XferStart_Write_Cr2ProgrammedWithStart( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 3u, .RxData = I2C_NULL_PTR, .RxSize = 0u };

    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    TEST_ASSERT_EQUAL_HEX32( UT_I2C_CR2( UT_I2C_SLAVE_ADDR, 3u, I2C_CR2_AUTOEND, 0u ), UtI2c_Get_Cr2Xfer() );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR2_START, UT_I2C_REG->CR2 & I2C_CR2_START );
    TEST_ASSERT_EQUAL_HEX32( I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF,
                             UT_I2C_REG->ICR & ( I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF ) );
}


/**
 * \brief   I2c_Set_XferStart() of read programs read direction.
 *
 * \details Starts 2 byte read from slave 0x50.
 *
 * \par Expected results
 * - CR2: SADD = 0x50 << 1, NBYTES = 2, AUTOEND, RD_WRN = 1.
 */
void Ut_I2c_Set_XferStart_Read_Cr2ReadDirection( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = I2C_NULL_PTR, .TxSize = 0u, .RxData = utI2c_RxBuf, .RxSize = 2u };

    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    TEST_ASSERT_EQUAL_HEX32( UT_I2C_CR2( UT_I2C_SLAVE_ADDR, 2u, I2C_CR2_AUTOEND, I2C_CR2_RD_WRN ), UtI2c_Get_Cr2Xfer() );
}


/**
 * \brief   Transfer without data sends only address (slave probe).
 *
 * \details Starts request without TX and RX data.
 *
 * \par Expected results
 * - CR2: SADD = 0x50 << 1, NBYTES = 0, AUTOEND, write direction.
 */
void Ut_I2c_Set_XferStart_AddressOnly_ZeroBytesAutoEnd( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = I2C_NULL_PTR, .TxSize = 0u, .RxData = I2C_NULL_PTR, .RxSize = 0u };

    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    TEST_ASSERT_EQUAL_HEX32( UT_I2C_CR2( UT_I2C_SLAVE_ADDR, 0u, I2C_CR2_AUTOEND, 0u ), UtI2c_Get_Cr2Xfer() );
}


/**
 * \brief   10-bit slave address is written to CR2 unshifted.
 *
 * \details Sets 10-bit address mode and starts 1 byte write to slave 0x2A5.
 *
 * \par Expected results
 * - CR2.SADD = 0x2A5, CR2.ADD10 = 1.
 */
void Ut_I2c_Set_XferStart_10BitAddress_NotShifted( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = 0x2A5u, .TxData = utI2c_TxBuf, .TxSize = 1u, .RxData = I2C_NULL_PTR, .RxSize = 0u };

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_AddrMode( UT_I2C_PERIPH, I2C_ADDR_MODE_10BIT ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    TEST_ASSERT_EQUAL_HEX32( 0x2A5u, UT_I2C_REG->CR2 & I2C_CR2_SADD );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR2_ADD10, UT_I2C_REG->CR2 & I2C_CR2_ADD10 );
}

/* ----------------------------- Polling mode ------------------------------- */

/**
 * \brief   Polling write - I2c_Task() writes bytes and reports completion.
 *
 * \details Starts 2 byte write in polling mode, then for each step presets ISR flag
 *          and calls I2c_Task(): TXIS, TXIS, STOPF. Finally STOPF is processed
 *          again without running transfer.
 *
 * \par Expected results
 * - TXDR = 0x10, then 0x11 (TX buffer data).
 * - Complete callback only after STOPF, no error callback.
 * - CR2 transfer fields cleared, transfer state INACTIVE, error NONE.
 * - Task without running transfer does not call the callback again.
 */
void Ut_I2c_Task_PollWrite_BytesWrittenAndCompleteCallback( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    i2c_FunctionState_t     xferState  = I2C_FUNCTION_ACTIVE;
    i2c_XferErrorId_t       xferError  = I2C_XFER_ERROR_CNT;

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    UT_I2C_REG->ISR = I2C_ISR_TXIS;
    I2c_Task();
    TEST_ASSERT_EQUAL_HEX32( 0x10u, UT_I2C_REG->TXDR );

    UT_I2C_REG->ISR = I2C_ISR_TXIS;
    I2c_Task();
    TEST_ASSERT_EQUAL_HEX32( 0x11u, UT_I2C_REG->TXDR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );

    UT_I2C_REG->ISR = I2C_ISR_STOPF;
    I2c_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR2 & ( I2C_CR2_SADD | I2C_CR2_NBYTES | I2C_CR2_AUTOEND ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferState( UT_I2C_PERIPH, &xferState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE, xferState );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferError( UT_I2C_PERIPH, &xferError ) );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_NONE, xferError );

    /* Task without running transfer does nothing */
    UT_I2C_REG->ISR = I2C_ISR_STOPF;
    I2c_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
}


/**
 * \brief   Polling write + read uses repeated START.
 *
 * \details Starts 1 byte write + 2 byte read:
 * 1. write phase is programmed without AUTOEND,
 * 2. TXIS - byte written,
 * 3. TC - read phase is started,
 * 4. RXNE (0xA1), RXNE + STOPF (0xA2).
 *
 * \par Expected results
 * 1. CR2: NBYTES = 1, software end, write direction.
 * 2. TXDR = 0x10.
 * 3. CR2: NBYTES = 2, AUTOEND, read direction, START (repeated start).
 * 4. RX buffer = { 0xA1, 0xA2 }, 3rd byte untouched, complete callback once.
 */
void Ut_I2c_Task_PollWriteRead_RepeatedStartAndDataRead( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 1u, .RxData = utI2c_RxBuf, .RxSize = 2u };

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    /* Write phase ends without STOP (software end) */
    TEST_ASSERT_EQUAL_HEX32( UT_I2C_CR2( UT_I2C_SLAVE_ADDR, 1u, 0u, 0u ), UtI2c_Get_Cr2Xfer() );
    UtI2c_Set_StartSent();

    UT_I2C_REG->ISR = I2C_ISR_TXIS;
    I2c_Task();
    TEST_ASSERT_EQUAL_HEX32( 0x10u, UT_I2C_REG->TXDR );

    /* TC: repeated START with read direction */
    UT_I2C_REG->ISR = I2C_ISR_TC;
    I2c_Task();
    TEST_ASSERT_EQUAL_HEX32( UT_I2C_CR2( UT_I2C_SLAVE_ADDR, 2u, I2C_CR2_AUTOEND, I2C_CR2_RD_WRN ), UtI2c_Get_Cr2Xfer() );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR2_START, UT_I2C_REG->CR2 & I2C_CR2_START );
    UtI2c_Set_StartSent();

    UT_I2C_REG->RXDR = 0xA1u;
    UT_I2C_REG->ISR  = I2C_ISR_RXNE;
    I2c_Task();
    UT_I2C_REG->RXDR = 0xA2u;
    UT_I2C_REG->ISR  = I2C_ISR_RXNE | I2C_ISR_STOPF;
    I2c_Task();

    TEST_ASSERT_EQUAL_HEX8( 0xA1u, utI2c_RxBuf[ 0u ] );
    TEST_ASSERT_EQUAL_HEX8( 0xA2u, utI2c_RxBuf[ 1u ] );
    TEST_ASSERT_EQUAL_HEX8( 0x00u, utI2c_RxBuf[ 2u ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
}


/**
 * \brief   Write longer than 255 bytes is split by RELOAD.
 *
 * \details Starts 300 byte write, then processes TCR flag.
 *
 * \par Expected results
 * - First chunk: NBYTES = 255 with RELOAD.
 * - After TCR: NBYTES = 45 with AUTOEND, no new START.
 */
void Ut_I2c_Task_PollLongWrite_ReloadChunks( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = UT_I2C_LONG_SIZE, .RxData = I2C_NULL_PTR, .RxSize = 0u };

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    /* First chunk: 255 bytes with reload */
    TEST_ASSERT_EQUAL_HEX32( UT_I2C_CR2( UT_I2C_SLAVE_ADDR, 255u, I2C_CR2_RELOAD, 0u ), UtI2c_Get_Cr2Xfer() );
    UtI2c_Set_StartSent();

    /* TCR: remaining 45 bytes without START, automatic end */
    UT_I2C_REG->ISR = I2C_ISR_TCR;
    I2c_Task();

    TEST_ASSERT_EQUAL_HEX32( UT_I2C_CR2( UT_I2C_SLAVE_ADDR, UT_I2C_LONG_SIZE - 255u, I2C_CR2_AUTOEND, 0u ), UtI2c_Get_Cr2Xfer() );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR2 & I2C_CR2_START );
}


/**
 * \brief   NACK is reported after STOP condition.
 *
 * \details Starts address-only transfer, processes NACKF, then STOPF. Then a new
 *          request is started.
 *
 * \par Expected results
 * - No callback after NACKF.
 * - After STOPF: error callback with I2C_XFER_ERROR_NACK, no complete callback,
 *   I2c_Get_XferError() returns NACK.
 * - New request clears the error (NONE).
 */
void Ut_I2c_Task_PollNack_ErrorCallbackAfterStop( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = I2C_NULL_PTR, .TxSize = 0u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    i2c_XferErrorId_t       xferError  = I2C_XFER_ERROR_NONE;

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    /* NACK: error reported after STOP condition */
    UT_I2C_REG->ISR = I2C_ISR_NACKF;
    I2c_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_ErrorCnt );

    UT_I2C_REG->ISR = I2C_ISR_STOPF;
    I2c_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_NACK, utI2c_LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferError( UT_I2C_PERIPH, &xferError ) );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_NACK, xferError );

    /* Next request clears the error */
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferError( UT_I2C_PERIPH, &xferError ) );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_NONE, xferError );
}


/**
 * \brief   Bus error and arbitration lost are reported.
 *
 * \details Starts write and processes BERR; starts it again and processes ARLO.
 *
 * \par Expected results
 * - 1st error callback with I2C_XFER_ERROR_BUS.
 * - 2nd error callback with I2C_XFER_ERROR_ARBITRATION_LOST.
 */
void Ut_I2c_Task_PollBusErrorAndArbitrationLost_ErrorCallback( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };

    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();
    UT_I2C_REG->ISR = I2C_ISR_BERR;
    I2c_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_BUS, utI2c_LastError );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();
    UT_I2C_REG->ISR = I2C_ISR_ARLO;
    I2c_Task();
    TEST_ASSERT_EQUAL_UINT32( 2u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_ARBITRATION_LOST, utI2c_LastError );
}


/**
 * \brief   I2c_Set_XferStop() aborts running transfer.
 *
 * \details Starts 2 byte write, stops it, then stops without running transfer and
 *          for invalid peripheral.
 *
 * \par Expected results
 * - Transfer state INACTIVE, peripheral enabled again (PE = 1), CR2 transfer
 *   fields cleared, no callback.
 * - Stop without transfer: I2C_REQUEST_OK. Invalid peripheral: I2C_REQUEST_ERROR.
 */
void Ut_I2c_Set_XferStop_RunningTransfer_AbortedPeripheralReEnabled( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    i2c_FunctionState_t     xferState  = I2C_FUNCTION_ACTIVE;

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStop( UT_I2C_PERIPH ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferState( UT_I2C_PERIPH, &xferState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE, xferState );
    TEST_ASSERT_EQUAL_HEX32( I2C_CR1_PE, UT_I2C_REG->CR1 & I2C_CR1_PE );
    TEST_ASSERT_EQUAL_HEX32( 0u, UtI2c_Get_Cr2Xfer() & ~I2C_CR2_ADD10 );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_ErrorCnt );

    /* Stop without running transfer */
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStop( UT_I2C_PERIPH ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStop( I2C_PERIPH_CNT ) );
}

/* ---------------------------- Interrupt mode ------------------------------ */

/**
 * \brief   ISR mode write - interrupts enabled by start, data written by ISR.
 *
 * \details Initializes ISR mode, starts 2 byte write and calls captured ISR with
 *          TXIS three times, then STOPF.
 *
 * \par Expected results
 * - Interrupt enables (TX, RX, NACK, STOP, TC, ERR) are 0 after initialization
 *   and set by the start.
 * - TXDR = 0x10, 0x11; third TXIS does not write beyond the request.
 * - Complete callback once, interrupts disabled at the end.
 */
void Ut_I2c_Isr_Write_InterruptsEnabledBytesWrittenAndComplete( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    const uint32_t          itMask     = I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE | I2C_CR1_TCIE | I2C_CR1_ERRIE;

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & itMask );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    TEST_ASSERT_EQUAL_HEX32( itMask, UT_I2C_REG->CR1 & itMask );
    UtI2c_Set_StartSent();

    UtI2c_Call_Isr( I2C_ISR_TXIS );
    TEST_ASSERT_EQUAL_HEX32( 0x10u, UT_I2C_REG->TXDR );
    UtI2c_Call_Isr( I2C_ISR_TXIS );
    TEST_ASSERT_EQUAL_HEX32( 0x11u, UT_I2C_REG->TXDR );

    /* No data are written beyond the request */
    UtI2c_Call_Isr( I2C_ISR_TXIS );
    TEST_ASSERT_EQUAL_HEX32( 0x11u, UT_I2C_REG->TXDR );

    UtI2c_Call_Isr( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & itMask );
}


/**
 * \brief   ISR mode read - received bytes stored by ISR.
 *
 * \details Starts 3 byte read, calls ISR with RXNE for RXDR 0xC0 - 0xC2, then STOPF.
 *
 * \par Expected results
 * - RX buffer = { 0xC0, 0xC1, 0xC2 }, complete callback once.
 */
void Ut_I2c_Isr_Read_DataStoredAndComplete( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = I2C_NULL_PTR, .TxSize = 0u, .RxData = utI2c_RxBuf, .RxSize = 3u };

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    for( uint32_t byteIdx = 0u; 3u > byteIdx; byteIdx++ )
    {
        UT_I2C_REG->RXDR = 0xC0u + byteIdx;
        UtI2c_Call_Isr( I2C_ISR_RXNE );
    }

    UtI2c_Call_Isr( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_HEX8( 0xC0u, utI2c_RxBuf[ 0u ] );
    TEST_ASSERT_EQUAL_HEX8( 0xC1u, utI2c_RxBuf[ 1u ] );
    TEST_ASSERT_EQUAL_HEX8( 0xC2u, utI2c_RxBuf[ 2u ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
}


/**
 * \brief   NACK and STOP in one interrupt report NACK error.
 *
 * \details Starts 1 byte write and calls ISR with NACKF and STOPF together.
 *
 * \par Expected results
 * - Error callback once with I2C_XFER_ERROR_NACK, no complete callback.
 */
void Ut_I2c_Isr_NackAndStopTogether_NackErrorReported( void )
{
    const i2c_DataConfig_t  dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 1u, .RxData = I2C_NULL_PTR, .RxSize = 0u };

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    UtI2c_Call_Isr( I2C_ISR_NACKF | I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_NACK, utI2c_LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );
}


/**
 * \brief   ISR without running transfer ignores flags.
 *
 * \details Initializes ISR mode and calls ISR with TXIS, STOPF and BERR.
 *
 * \par Expected results
 * - TXDR not written, no complete and no error callback.
 */
void Ut_I2c_Isr_NoTransfer_FlagsIgnored( void )
{
    const i2c_DataConfig_t dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );

    UtI2c_Init( &dataConfig );

    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_STOPF | I2C_ISR_BERR );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->TXDR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_ErrorCnt );
}

/* ----------------------------- DMA mode ----------------------------------- */

/**
 * \brief   DMA data configuration initializes the GPDMA channels of both directions.
 *
 * \details Initializes I2C1 with DMA data handling and evaluates the GPDMA configurations
 *          passed to Gpdma_Init().
 *
 * \par Expected results
 * - Gpdma_Init() 2x.
 * - Transmission: memory to peripheral, request I2C1_TX, destination TXDR (static), source
 *   address increment, 8-bit, priority and channel of the configuration.
 * - Reception: peripheral to memory, request I2C1_RX, source RXDR (static), destination address
 *   increment.
 * - Error and transfer complete handler of both channels (slave beyond the buffer), no half
 *   transfer handler, all GPDMA errors
 *   reported, GPDMA interrupt of both channels enabled, DMA requests of the I2C disabled.
 */
void Ut_I2c_Init_DmaDataConfig_ChannelsInitialized( void )
{
    i2c_DataConfig_t dataConfig = UtI2c_Get_DmaDataConfig();
    uint32_t         txIdx      = 0u;
    uint32_t         rxIdx      = 0u;

    UtI2c_Setup_DmaMocks();
    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL_UINT32( 2u, utI2c_DmaInitCnt );

    txIdx = UtI2c_Find_DmaInit( dataConfig.TxDmaChannelId );
    rxIdx = UtI2c_Find_DmaInit( dataConfig.RxDmaChannelId );

    TEST_ASSERT_EQUAL( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, utI2c_DmaConfig[ txIdx ].PeriphId );
    TEST_ASSERT_EQUAL( (gpdma_Priority_t)dataConfig.TxDmaPriority, utI2c_DmaConfig[ txIdx ].ChannelPrio );
    TEST_ASSERT_EQUAL( GPDMA_DIR_MEMORY_TO_PERIPH,  utI2c_DmaXferConfig[ txIdx ].Direction );
    TEST_ASSERT_EQUAL( GPDMA_REQ_I2C1_TX,           utI2c_DmaXferConfig[ txIdx ].RequestSource );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_I2C_REG->TXDR, utI2c_DmaXferConfig[ txIdx ].DestinationAddr );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_STATIC,           utI2c_DmaXferConfig[ txIdx ].DestinationAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_INCREMENT,        utI2c_DmaXferConfig[ txIdx ].SourceAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_8BITS,       utI2c_DmaXferConfig[ txIdx ].SourceDataSize );

    TEST_ASSERT_EQUAL( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId, utI2c_DmaConfig[ rxIdx ].PeriphId );
    TEST_ASSERT_EQUAL( (gpdma_Priority_t)dataConfig.RxDmaPriority, utI2c_DmaConfig[ rxIdx ].ChannelPrio );
    TEST_ASSERT_EQUAL( GPDMA_DIR_PERIPH_TO_MEMORY,  utI2c_DmaXferConfig[ rxIdx ].Direction );
    TEST_ASSERT_EQUAL( GPDMA_REQ_I2C1_RX,           utI2c_DmaXferConfig[ rxIdx ].RequestSource );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_I2C_REG->RXDR, utI2c_DmaXferConfig[ rxIdx ].SourceAddr );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_STATIC,           utI2c_DmaXferConfig[ rxIdx ].SourceAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_INCREMENT,        utI2c_DmaXferConfig[ rxIdx ].DestinationAddrMode );

    for( uint32_t cfgIdx = 0u; 2u > cfgIdx; cfgIdx++ )
    {
        TEST_ASSERT_NOT_NULL( utI2c_DmaConfig[ cfgIdx ].ErrorIsr );
        TEST_ASSERT_NOT_NULL( utI2c_DmaConfig[ cfgIdx ].TransferCompleteIsr );
        TEST_ASSERT_NULL( utI2c_DmaConfig[ cfgIdx ].HalfTransferIsr );
        TEST_ASSERT_EQUAL( UT_I2C_DMA_ERROR_MASK, utI2c_DmaConfig[ cfgIdx ].ErrorMask );
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.TxDmaChannelId )->IrqOnCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.RxDmaChannelId )->IrqOnCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->CR1 & ( I2C_CR1_TXDMAEN | I2C_CR1_RXDMAEN ) );
}


/**
 * \brief   GPDMA initialization failure is reported.
 *
 * \details Gpdma_Init() returns error.
 *
 * \par Expected results
 * - I2c_Init() returns I2C_REQUEST_ERROR.
 */
void Ut_I2c_Init_DmaInitFailure_ReturnsError( void )
{
    i2c_DataConfig_t dataConfig = UtI2c_Get_DmaDataConfig();
    i2c_Config_t     config     = UtI2c_Get_Config();

    config.DataConfig = &dataConfig;

    UtI2c_Setup_DmaMocks();
    UtI2c_Ignore_PeriphMocks();
    utI2c_DmaInitState = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
}


/**
 * \brief   Configured GPDMA channels are reused, only the priority is updated.
 *
 * \details Initializes DMA data handling, then configures it again with the same channels and
 *          other priorities.
 *
 * \par Expected results
 * - Gpdma_Init() called only 2x (first configuration).
 * - Second configuration: Gpdma_Set_Priority() with the new priorities, GPDMA interrupts enabled again.
 */
void Ut_I2c_Set_DataConfig_DmaSameChannels_PriorityUpdatedWithoutInit( void )
{
    i2c_DataConfig_t     dataConfig = UtI2c_Get_DmaDataConfig();
    utI2c_DmaChannel_t * txChannel  = I2C_NULL_PTR;
    utI2c_DmaChannel_t * rxChannel  = I2C_NULL_PTR;

    UtI2c_Setup_DmaMocks();
    txChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.TxDmaChannelId );
    rxChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.RxDmaChannelId );

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL_UINT32( 2u, utI2c_DmaInitCnt );

    dataConfig.TxDmaPriority = I2C_DMA_PRIORITY_VERYHIGH;
    dataConfig.RxDmaPriority = I2C_DMA_PRIORITY_MEDIUM;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );

    TEST_ASSERT_EQUAL_UINT32( 2u, utI2c_DmaInitCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, txChannel->PrioCnt );
    TEST_ASSERT_EQUAL( (gpdma_Priority_t)I2C_DMA_PRIORITY_VERYHIGH, txChannel->Prio );
    TEST_ASSERT_EQUAL_UINT32( 1u, rxChannel->PrioCnt );
    TEST_ASSERT_EQUAL( (gpdma_Priority_t)I2C_DMA_PRIORITY_MEDIUM, rxChannel->Prio );
    TEST_ASSERT_EQUAL_UINT32( 2u, txChannel->IrqOnCnt );
    TEST_ASSERT_EQUAL_UINT32( 2u, rxChannel->IrqOnCnt );
}


/**
 * \brief   DMA write programs the transmit channel and ends by the STOP flag.
 *
 * \details Starts a 2 byte write and calls the captured ISR with STOPF (DMA moved all bytes).
 *
 * \par Expected results
 * - Block size 2, source address the transmit buffer, channel enabled, TXDMAEN set, receive
 *   channel not enabled, event interrupts enabled (no TXIE / RXIE).
 * - Complete callback 1x, DMA requests disabled, both channels stopped.
 */
void Ut_I2c_Dma_Write_ChannelProgrammedAndStopCompletes( void )
{
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DmaDataConfig();
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    utI2c_DmaChannel_t *    txChannel  = I2C_NULL_PTR;
    utI2c_DmaChannel_t *    rxChannel  = I2C_NULL_PTR;

    UtI2c_Setup_DmaMocks();
    txChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.TxDmaChannelId );
    rxChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.RxDmaChannelId );
    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    TEST_ASSERT_EQUAL_UINT32( 2u, txChannel->BlockSize );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utI2c_TxBuf, txChannel->SrcAddr );
    TEST_ASSERT_EQUAL_UINT32( 1u, txChannel->ActiveCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, rxChannel->ActiveCnt );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_TXDMAEN, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_LOW( I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );
    TEST_ASSERT_EQUAL_HEX32( UT_I2C_DMA_EVENT_IRQS, UT_I2C_REG->CR1 & ( UT_I2C_DMA_EVENT_IRQS | I2C_CR1_TXIE | I2C_CR1_RXIE ) );

    const uint32_t txInactive = txChannel->InactiveCnt;
    const uint32_t rxInactive = rxChannel->InactiveCnt;

    utI2c_DmaRemaining = 0u;
    UtI2c_Call_Isr( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_ErrorCnt );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXDMAEN | I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );
    TEST_ASSERT_GREATER_THAN_UINT32( txInactive, txChannel->InactiveCnt );
    TEST_ASSERT_GREATER_THAN_UINT32( rxInactive, rxChannel->InactiveCnt );
}


/**
 * \brief   DMA read programs the receive channel and ends by the STOP flag.
 *
 * \details Starts a 3 byte read and calls the captured ISR with STOPF (DMA moved all bytes).
 *
 * \par Expected results
 * - Block size 3, destination address the receive buffer, channel enabled, RXDMAEN set, transmit
 *   channel not enabled.
 * - Complete callback 1x, DMA requests disabled.
 */
void Ut_I2c_Dma_Read_ChannelProgrammedAndStopCompletes( void )
{
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DmaDataConfig();
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = I2C_NULL_PTR, .TxSize = 0u, .RxData = utI2c_RxBuf, .RxSize = 3u };
    utI2c_DmaChannel_t *    txChannel  = I2C_NULL_PTR;
    utI2c_DmaChannel_t *    rxChannel  = I2C_NULL_PTR;

    UtI2c_Setup_DmaMocks();
    txChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.TxDmaChannelId );
    rxChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.RxDmaChannelId );
    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    TEST_ASSERT_EQUAL_UINT32( 3u, rxChannel->BlockSize );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utI2c_RxBuf, rxChannel->DstAddr );
    TEST_ASSERT_EQUAL_UINT32( 1u, rxChannel->ActiveCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, txChannel->ActiveCnt );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXDMAEN, UT_I2C_REG->CR1 );

    utI2c_DmaRemaining = 0u;
    UtI2c_Call_Isr( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXDMAEN | I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );
}


/**
 * \brief   DMA write followed by read programs both channels.
 *
 * \details Starts a 2 byte write with a 3 byte read (repeated start) and ends it by STOPF.
 *
 * \par Expected results
 * - Both channels programmed (block sizes 2 and 3), TXDMAEN and RXDMAEN set, complete callback 1x.
 */
void Ut_I2c_Dma_WriteRead_BothChannelsProgrammed( void )
{
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DmaDataConfig();
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = utI2c_RxBuf, .RxSize = 3u };
    utI2c_DmaChannel_t *    txChannel  = I2C_NULL_PTR;
    utI2c_DmaChannel_t *    rxChannel  = I2C_NULL_PTR;

    UtI2c_Setup_DmaMocks();
    txChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.TxDmaChannelId );
    rxChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.RxDmaChannelId );
    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    TEST_ASSERT_EQUAL_UINT32( 2u, txChannel->BlockSize );
    TEST_ASSERT_EQUAL_UINT32( 3u, rxChannel->BlockSize );
    TEST_ASSERT_EQUAL_UINT32( 1u, txChannel->ActiveCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, rxChannel->ActiveCnt );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_TXDMAEN | I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );

    utI2c_DmaRemaining = 0u;
    UtI2c_Call_Isr( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_CompleteCnt );
}


/**
 * \brief   STOP flag with unfinished DMA transfer is reported as DMA transfer error.
 *
 * \details Starts a 3 byte read, the receive channel reports 1 remaining byte at STOPF.
 *
 * \par Expected results
 * - Error callback 1x with I2C_XFER_ERROR_DMA_TRANSFER, no complete callback.
 */
void Ut_I2c_Dma_StopWithUnfinishedDma_DmaTransferErrorReported( void )
{
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DmaDataConfig();
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = I2C_NULL_PTR, .TxSize = 0u, .RxData = utI2c_RxBuf, .RxSize = 3u };

    UtI2c_Setup_DmaMocks();
    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();

    utI2c_DmaRemaining = 1u;
    UtI2c_Call_Isr( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_DMA_TRANSFER, utI2c_LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );
}


/**
 * \brief   DMA transfer start reports GPDMA channel enable error.
 *
 * \details Gpdma_Set_ChannelActive() returns error.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR for write and for read, transfer not started (second start possible).
 */
void Ut_I2c_Dma_Start_ChannelActivationError_ReturnsError( void )
{
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DmaDataConfig();
    const i2c_XferRequest_t writeReq   = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    const i2c_XferRequest_t readReq    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = I2C_NULL_PTR, .TxSize = 0u, .RxData = utI2c_RxBuf, .RxSize = 3u };

    UtI2c_Setup_DmaMocks();
    UtI2c_Init( &dataConfig );

    utI2c_DmaActiveState = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &writeReq ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &readReq ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );
}


/**
 * \brief   GPDMA errors are reported to the application and abort the transfer.
 *
 * \details Starts a write and calls the transmit error handler captured from Gpdma_Init() with
 *          the transfer, configuration, configuration update and trigger overrun error bits
 *          (every call after a new transfer start), then the receive error handler.
 *
 * \par Expected results
 * - Error callback with I2C_XFER_ERROR_DMA_TRANSFER / _DMA_CONFIG / _DMA_CONFIG_UPDATE /
 *   _DMA_TRIGGER_OVERRUN for the respective bit, no complete callback.
 */
void Ut_I2c_Dma_GpdmaErrors_ReportedToUser( void )
{
    const struct
    {
        gpdma_ErrorMaskId_t DmaError;
        i2c_XferErrorId_t   ErrorId;
    }   errorLut[] =
    {
        { GPDMA_ERROR_TRANSFER,      I2C_XFER_ERROR_DMA_TRANSFER        },
        { GPDMA_ERROR_CONFIG_ERROR,  I2C_XFER_ERROR_DMA_CONFIG          },
        { GPDMA_ERROR_CONFIG_UPDATE, I2C_XFER_ERROR_DMA_CONFIG_UPDATE   },
        { GPDMA_ERROR_TRIG_OVERRUN,  I2C_XFER_ERROR_DMA_TRIGGER_OVERRUN },
    };
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DmaDataConfig();
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = utI2c_RxBuf, .RxSize = 3u };
    uint32_t                txIdx      = 0u;
    uint32_t                rxIdx      = 0u;

    UtI2c_Setup_DmaMocks();
    UtI2c_Init( &dataConfig );
    txIdx = UtI2c_Find_DmaInit( dataConfig.TxDmaChannelId );
    rxIdx = UtI2c_Find_DmaInit( dataConfig.RxDmaChannelId );

    for( uint32_t errIdx = 0u; ( sizeof( errorLut ) / sizeof( errorLut[ 0u ] ) ) > errIdx; errIdx++ )
    {
        utI2c_ErrorCnt  = 0u;
        utI2c_LastError = I2C_XFER_ERROR_CNT;

        TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
        UtI2c_Set_StartSent();

        utI2c_DmaConfig[ txIdx ].ErrorIsr( errorLut[ errIdx ].DmaError );

        TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_ErrorCnt );
        TEST_ASSERT_EQUAL( errorLut[ errIdx ].ErrorId, utI2c_LastError );
    }

    utI2c_ErrorCnt  = 0u;
    utI2c_LastError = I2C_XFER_ERROR_CNT;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();
    utI2c_DmaConfig[ rxIdx ].ErrorIsr( GPDMA_ERROR_TRANSFER );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_DMA_TRANSFER, utI2c_LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_CompleteCnt );
}


/**
 * \brief   Deinitialization releases the GPDMA channels.
 *
 * \details Initializes DMA data handling and deinitializes the peripheral.
 *
 * \par Expected results
 * - Both GPDMA channels stopped and their interrupts disabled, DMA requests of the I2C disabled.
 */
void Ut_I2c_Deinit_DmaDataConfig_ChannelsReleased( void )
{
    i2c_DataConfig_t     dataConfig = UtI2c_Get_DmaDataConfig();
    utI2c_DmaChannel_t * txChannel  = I2C_NULL_PTR;
    utI2c_DmaChannel_t * rxChannel  = I2C_NULL_PTR;

    UtI2c_Setup_DmaMocks();
    txChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.TxDmaChannelId );
    rxChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.RxDmaChannelId );
    UtI2c_Init( &dataConfig );

    const uint32_t txInactive = txChannel->InactiveCnt;
    const uint32_t rxInactive = rxChannel->InactiveCnt;
    const uint32_t txIrqOff   = txChannel->IrqOffCnt;
    const uint32_t rxIrqOff   = rxChannel->IrqOffCnt;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Deinit( UT_I2C_PERIPH ) );

    TEST_ASSERT_GREATER_THAN_UINT32( txInactive, txChannel->InactiveCnt );
    TEST_ASSERT_GREATER_THAN_UINT32( rxInactive, rxChannel->InactiveCnt );
    TEST_ASSERT_EQUAL_UINT32( txIrqOff + 1u, txChannel->IrqOffCnt );
    TEST_ASSERT_EQUAL_UINT32( rxIrqOff + 1u, rxChannel->IrqOffCnt );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXDMAEN | I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );
}


/**
 * \brief   Stopping a running DMA transfer disables the DMA requests and the channels.
 *
 * \details Starts a write and stops it by I2c_Set_XferStop().
 *
 * \par Expected results
 * - Transmit channel stopped, TXDMAEN cleared.
 */
void Ut_I2c_Dma_XferStop_RunningTransfer_ChannelsAndRequestsStopped( void )
{
    i2c_DataConfig_t        dataConfig = UtI2c_Get_DmaDataConfig();
    const i2c_XferRequest_t request    = { .SlaveAddr = UT_I2C_SLAVE_ADDR, .TxData = utI2c_TxBuf, .TxSize = 2u, .RxData = I2C_NULL_PTR, .RxSize = 0u };
    utI2c_DmaChannel_t *    txChannel  = I2C_NULL_PTR;

    UtI2c_Setup_DmaMocks();
    txChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId, (gpdma_ChannelId_t)dataConfig.TxDmaChannelId );
    UtI2c_Init( &dataConfig );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );
    UtI2c_Set_StartSent();
    TEST_ASSERT_BITS_HIGH( I2C_CR1_TXDMAEN, UT_I2C_REG->CR1 );

    const uint32_t inactiveCnt = txChannel->InactiveCnt;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_XferStop( UT_I2C_PERIPH ) );

    TEST_ASSERT_GREATER_THAN_UINT32( inactiveCnt, txChannel->InactiveCnt );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXDMAEN, UT_I2C_REG->CR1 );
}

/* ================================ SLAVE =================================== */

/**
 * \brief   I2c_Init() of a slave writes own addresses and clock stretching (addresses disabled).
 *
 * \details Initializes I2C1 as slave: own address 1 0x2C (7-bit), own address 2 0x3A with
 *          mask of 2 bits, general call, clock stretching disabled; then own address 1
 *          0x2B7 (10-bit).
 *
 * \par Expected results
 * - 7-bit: OAR1 = 0x2C << 1 (OA1EN = 0), OAR2 = 0x3A << 1 | OA2MSK 2 (OA2EN = 0), NOSTRETCH set,
 *   GCEN = 0 (set by listen start).
 * - 10-bit: OAR1 = OA1MODE | 0x2B7, NOSTRETCH cleared.
 */
void Ut_I2c_Init_Slave_OwnAddrRegistersWritten( void )
{
    i2c_DataConfig_t  dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t slaveConfig = UtI2c_Get_SlaveConfig();

    slaveConfig.OwnAddr2State = I2C_FUNCTION_ACTIVE;
    slaveConfig.OwnAddr2      = UT_I2C_OWN_ADDR2;
    slaveConfig.OwnAddr2Mask  = I2C_OWN_ADDR2_MASK_2BIT;
    slaveConfig.GeneralCall   = I2C_FUNCTION_ACTIVE;
    slaveConfig.ClockStretch  = I2C_CLOCK_STRETCH_DISABLED;
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );

    TEST_ASSERT_EQUAL_HEX32( (uint32_t)UT_I2C_OWN_ADDR << 1u, UT_I2C_REG->OAR1 );
    TEST_ASSERT_EQUAL_HEX32( ( (uint32_t)UT_I2C_OWN_ADDR2 << 1u ) | LL_I2C_OWNADDRESS2_MASK02, UT_I2C_REG->OAR2 );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_NOSTRETCH, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_LOW( I2C_CR1_GCEN, UT_I2C_REG->CR1 );

    slaveConfig             = UtI2c_Get_SlaveConfig();
    slaveConfig.OwnAddr     = UT_I2C_OWN_ADDR10;
    slaveConfig.OwnAddrMode = I2C_ADDR_MODE_10BIT;
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );

    TEST_ASSERT_EQUAL_HEX32( I2C_OAR1_OA1MODE | UT_I2C_OWN_ADDR10, UT_I2C_REG->OAR1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->OAR2 & I2C_OAR2_OA2EN );
    TEST_ASSERT_BITS_LOW( I2C_CR1_NOSTRETCH, UT_I2C_REG->CR1 );
}


/**
 * \brief   I2c_Init() rejects invalid slave configurations.
 *
 * \details Slave role with: reserved own address 0x00 / 0x07 / 0x78 (7-bit), 10-bit address
 *          0x400, invalid own address mode, reserved own address 2, invalid mask, clock
 *          stretch and general call state; invalid role.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases; the lowest / highest valid 7-bit address 0x08 / 0x77 and
 *   the highest 10-bit address 0x3FF OK.
 */
void Ut_I2c_Init_Slave_InvalidConfig_ReturnsError( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    UtI2c_Ignore_PeriphMocks();

    config.Role = I2C_ROLE_SLAVE;

    config.SlaveConfig.OwnAddr = 0x00u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
    config.SlaveConfig.OwnAddr = 0x07u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
    config.SlaveConfig.OwnAddr = 0x78u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
    config.SlaveConfig.OwnAddr = 0x08u;
    UtI2c_Emulate_PeriphReset();
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
    config.SlaveConfig.OwnAddr = 0x77u;
    UtI2c_Emulate_PeriphReset();
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    config.SlaveConfig.OwnAddrMode = I2C_ADDR_MODE_10BIT;
    config.SlaveConfig.OwnAddr     = 0x400u;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
    config.SlaveConfig.OwnAddr     = 0x3FFu;
    UtI2c_Emulate_PeriphReset();
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );

    config.SlaveConfig.OwnAddrMode = I2C_ADDR_MODE_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config.SlaveConfig               = UtI2c_Get_SlaveConfig();
    config.SlaveConfig.OwnAddr2State = I2C_FUNCTION_ACTIVE;
    config.SlaveConfig.OwnAddr2      = 0x7Cu;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config.SlaveConfig              = UtI2c_Get_SlaveConfig();
    config.SlaveConfig.OwnAddr2Mask = I2C_OWN_ADDR2_MASK_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config.SlaveConfig              = UtI2c_Get_SlaveConfig();
    config.SlaveConfig.ClockStretch = I2C_CLOCK_STRETCH_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config.SlaveConfig             = UtI2c_Get_SlaveConfig();
    config.SlaveConfig.GeneralCall = (i2c_FunctionState_t)( (uint32_t)I2C_FUNCTION_ACTIVE + 1u );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );

    config.SlaveConfig = UtI2c_Get_SlaveConfig();
    config.Role        = I2C_ROLE_CNT;
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Init( &config ) );
}


/**
 * \brief   Listen start / stop of an ISR slave enables / disables own addresses and interrupts.
 *
 * \details Slave (ISR) with own address 2 and general call; listen start, state read, listen
 *          stop, state read, second listen stop.
 *
 * \par Expected results
 * - Start: OA1EN, OA2EN, GCEN set; ADDRIE, NACKIE, STOPIE, ERRIE, TXIE, RXIE set; ACTIVE.
 * - Stop: OA1EN, OA2EN, GCEN and the interrupt enables cleared; INACTIVE; second stop OK.
 */
void Ut_I2c_Set_ListenStartStop_Isr_OwnAddrAndIrqsSwitched( void )
{
    i2c_DataConfig_t    dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t   slaveConfig = UtI2c_Get_SlaveConfig();
    i2c_FunctionState_t listenState = I2C_FUNCTION_INACTIVE;

    slaveConfig.OwnAddr2State = I2C_FUNCTION_ACTIVE;
    slaveConfig.OwnAddr2      = UT_I2C_OWN_ADDR2;
    slaveConfig.GeneralCall   = I2C_FUNCTION_ACTIVE;
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );

    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    TEST_ASSERT_BITS_HIGH( I2C_OAR1_OA1EN, UT_I2C_REG->OAR1 );
    TEST_ASSERT_BITS_HIGH( I2C_OAR2_OA2EN, UT_I2C_REG->OAR2 );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_GCEN, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_HIGH( UT_I2C_SLAVE_ISR_IRQS, UT_I2C_REG->CR1 );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_ListenState( UT_I2C_PERIPH, &listenState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_ACTIVE, listenState );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_ListenStop( UT_I2C_PERIPH ) );

    TEST_ASSERT_BITS_LOW( I2C_OAR1_OA1EN, UT_I2C_REG->OAR1 );
    TEST_ASSERT_BITS_LOW( I2C_OAR2_OA2EN, UT_I2C_REG->OAR2 );
    TEST_ASSERT_BITS_LOW( I2C_CR1_GCEN, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_LOW( UT_I2C_SLAVE_ISR_IRQS, UT_I2C_REG->CR1 );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_ListenState( UT_I2C_PERIPH, &listenState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE, listenState );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_ListenStop( UT_I2C_PERIPH ) );
}


/**
 * \brief   Listen start and slave services reject invalid requests.
 *
 * \details Master role: listen start, slave buffer, slave result; slave role: mode NONE, I2C_NULL_PTR
 *          buffer, buffer size without buffer, invalid peripheral, I2C_NULL_PTR pointers, master
 *          transfer; while listening: second start, data handling change, invalid buffer.
 *
 * \par Expected results
 * - I2C_REQUEST_ERROR in all cases; the first listen start and a valid buffer change OK.
 */
void Ut_I2c_Set_ListenStart_InvalidRequests_ReturnsError( void )
{
    i2c_DataConfig_t        dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_DataConfig_t        noneConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_NONE );
    i2c_SlaveConfig_t       slaveConfig = UtI2c_Get_SlaveConfig();
    i2c_SlaveResult_t       result;
    const i2c_SlaveBuffer_t buffer      = { utI2c_SlaveRx, UT_I2C_SLAVE_BUF_SIZE, utI2c_SlaveTx, UT_I2C_SLAVE_BUF_SIZE };
    const i2c_SlaveBuffer_t noRxBuf     = { I2C_NULL_PTR, 1u, utI2c_SlaveTx, UT_I2C_SLAVE_BUF_SIZE };
    const i2c_SlaveBuffer_t noTxBuf     = { utI2c_SlaveRx, UT_I2C_SLAVE_BUF_SIZE, I2C_NULL_PTR, 1u };
    const i2c_XferRequest_t request     = { UT_I2C_SLAVE_ADDR, utI2c_TxBuf, 1u, I2C_NULL_PTR, 0u };

    UtI2c_Init( &dataConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStart( UT_I2C_PERIPH, &buffer ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_SlaveBuffer( UT_I2C_PERIPH, &buffer ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_SlaveResult( UT_I2C_PERIPH, &result ) );

    UtI2c_Init_Slave( &noneConfig, &slaveConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStart( UT_I2C_PERIPH, &buffer ) );

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStart( UT_I2C_PERIPH, I2C_NULL_PTR ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStart( UT_I2C_PERIPH, &noRxBuf ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStart( UT_I2C_PERIPH, &noTxBuf ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStart( I2C_PERIPH_CNT, &buffer ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_SlaveResult( UT_I2C_PERIPH, I2C_NULL_PTR ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Get_ListenState( UT_I2C_PERIPH, I2C_NULL_PTR ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStop( I2C_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_XferStart( UT_I2C_PERIPH, &request ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK,    I2c_Set_ListenStart( UT_I2C_PERIPH, &buffer ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_ListenStart( UT_I2C_PERIPH, &buffer ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_DataConfig( UT_I2C_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_ERROR, I2c_Set_SlaveBuffer( UT_I2C_PERIPH, &noRxBuf ) );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK,    I2c_Set_SlaveBuffer( UT_I2C_PERIPH, &buffer ) );
}


/**
 * \brief   ISR slave receives the bytes of a master write.
 *
 * \details Address match (write, 0x2C), 2 received bytes, STOP.
 *
 * \par Expected results
 * - Address callback (write, 0x2C), ADDRCF written; bytes stored in RxData.
 * - Complete callback: RxCnt 2, TxCnt 0, nothing beyond the buffers; transfer state INACTIVE.
 */
void Ut_I2c_Slave_IsrWrite_BytesReceived( void )
{
    i2c_DataConfig_t    dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t   slaveConfig = UtI2c_Get_SlaveConfig();
    i2c_FunctionState_t xferState   = I2C_FUNCTION_ACTIVE;

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    UT_I2C_REG->ICR = 0u;
    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_SlaveAddrCnt );
    TEST_ASSERT_EQUAL( I2C_SLAVE_DIR_WRITE, utI2c_SlaveDir );
    TEST_ASSERT_EQUAL_HEX16( UT_I2C_OWN_ADDR, utI2c_SlaveAddr );
    TEST_ASSERT_BITS_HIGH( I2C_ICR_ADDRCF, UT_I2C_REG->ICR );

    UT_I2C_REG->RXDR = 0xA1u;
    UtI2c_Call_Isr( I2C_ISR_RXNE );
    UT_I2C_REG->RXDR = 0xA2u;
    UtI2c_Call_Isr( I2C_ISR_RXNE );
    UtI2c_Call_Isr( I2C_ISR_STOPF | I2C_ISR_TXE );

    TEST_ASSERT_EQUAL_HEX8( 0xA1u, utI2c_SlaveRx[ 0u ] );
    TEST_ASSERT_EQUAL_HEX8( 0xA2u, utI2c_SlaveRx[ 1u ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_SlaveDoneCnt );
    TEST_ASSERT_EQUAL_UINT16( 2u, utI2c_SlaveResult.RxCnt );
    TEST_ASSERT_EQUAL_UINT16( 0u, utI2c_SlaveResult.TxCnt );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, utI2c_SlaveResult.RxBeyondBuffer );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, utI2c_SlaveResult.TxBeyondBuffer );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_XferState( UT_I2C_PERIPH, &xferState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE, xferState );
}


/**
 * \brief   ISR slave transmits, the byte written in advance and not read is not counted.
 *
 * \details Address match (read) and TXIS in the same call, 3x TXIS, NACK, STOP with TXDR full.
 *
 * \par Expected results
 * - No byte written in the call of the address match.
 * - TXDR gets TxData[ 0 ] .. [ 2 ]; result TxCnt 2 (third byte not read by the master).
 */
void Ut_I2c_Slave_IsrRead_PrefetchedByteNotCounted( void )
{
    i2c_DataConfig_t  dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t slaveConfig = UtI2c_Get_SlaveConfig();

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    UT_I2C_REG->TXDR = 0u;
    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 1u, UT_I2C_OWN_ADDR ) | I2C_ISR_TXIS );
    TEST_ASSERT_EQUAL( I2C_SLAVE_DIR_READ, utI2c_SlaveDir );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_I2C_REG->TXDR );

    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    TEST_ASSERT_EQUAL_HEX32( utI2c_SlaveTx[ 0u ], UT_I2C_REG->TXDR );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    TEST_ASSERT_EQUAL_HEX32( utI2c_SlaveTx[ 2u ], UT_I2C_REG->TXDR );

    UtI2c_Call_Isr( I2C_ISR_NACKF | I2C_ISR_DIR );
    UtI2c_Slave_Event( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_SlaveDoneCnt );
    TEST_ASSERT_EQUAL_UINT16( 2u, utI2c_SlaveResult.TxCnt );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, utI2c_SlaveResult.TxBeyondBuffer );
}


/**
 * \brief   ISR slave answers a read beyond the transmit buffer with the fill byte.
 *
 * \details Transmit buffer of 1 byte, fill byte 0xA5: 3x TXIS, STOP with TXDR full; then the
 *          master reads exactly the buffer (2x TXIS - second is a written fill byte not read).
 *
 * \par Expected results
 * - TXDR: TxData[ 0 ], 0xA5, 0xA5; result TxCnt 1, TxBeyondBuffer ACTIVE.
 * - Exact read: TxCnt 1, TxBeyondBuffer INACTIVE.
 */
void Ut_I2c_Slave_IsrReadBeyondBuffer_FillByteSent( void )
{
    i2c_DataConfig_t  dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t slaveConfig = UtI2c_Get_SlaveConfig();

    slaveConfig.FillByte = UT_I2C_FILL_BYTE;
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, 1u );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 1u, UT_I2C_OWN_ADDR ) );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    TEST_ASSERT_EQUAL_HEX32( utI2c_SlaveTx[ 0u ], UT_I2C_REG->TXDR );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    TEST_ASSERT_EQUAL_HEX32( UT_I2C_FILL_BYTE, UT_I2C_REG->TXDR );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    UtI2c_Slave_Event( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT16( 1u, utI2c_SlaveResult.TxCnt );
    TEST_ASSERT_EQUAL( I2C_FLAG_ACTIVE, utI2c_SlaveResult.TxBeyondBuffer );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 1u, UT_I2C_OWN_ADDR ) );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    UtI2c_Slave_Event( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 2u, utI2c_SlaveDoneCnt );
    TEST_ASSERT_EQUAL_UINT16( 1u, utI2c_SlaveResult.TxCnt );
    TEST_ASSERT_EQUAL( I2C_FLAG_INACTIVE, utI2c_SlaveResult.TxBeyondBuffer );
}


/**
 * \brief   Bytes written beyond the receive buffer are discarded and reported.
 *
 * \details Receive buffer of 1 byte, 3 received bytes, STOP.
 *
 * \par Expected results
 * - RxData[ 0 ] = first byte, RxData[ 1 ] not written; RxCnt 1, RxBeyondBuffer ACTIVE.
 */
void Ut_I2c_Slave_IsrWriteBeyondBuffer_BytesDiscarded( void )
{
    i2c_DataConfig_t  dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t slaveConfig = UtI2c_Get_SlaveConfig();

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( 1u, UT_I2C_SLAVE_BUF_SIZE );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    for( uint32_t byteIdx = 0u; 3u > byteIdx; byteIdx++ )
    {
        UT_I2C_REG->RXDR = 0xB0u + byteIdx;
        UtI2c_Call_Isr( I2C_ISR_RXNE );
    }
    UtI2c_Call_Isr( I2C_ISR_STOPF | I2C_ISR_TXE );

    TEST_ASSERT_EQUAL_HEX8( 0xB0u, utI2c_SlaveRx[ 0u ] );
    TEST_ASSERT_EQUAL_HEX8( 0u, utI2c_SlaveRx[ 1u ] );
    TEST_ASSERT_EQUAL_UINT16( 1u, utI2c_SlaveResult.RxCnt );
    TEST_ASSERT_EQUAL( I2C_FLAG_ACTIVE, utI2c_SlaveResult.RxBeyondBuffer );
}


/**
 * \brief   Register device pattern - the address callback of the read phase selects the
 *          transmit buffer after the register address of the write phase (repeated START).
 *
 * \details Address match write, register address 3 received, address match read (repeated
 *          START, no STOP), 2x TXIS, NACK, STOP with TXDR full.
 *
 * \par Expected results
 * - Two address callbacks, TXDR = Tx[ 3 ] then Tx[ 4 ]; one complete callback with RxCnt 1,
 *   TxCnt 1; I2c_Get_SlaveResult() equals the callback result.
 */
void Ut_I2c_Slave_IsrRegisterRead_BufferSelectedInCallback( void )
{
    i2c_DataConfig_t  dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t slaveConfig = UtI2c_Get_SlaveConfig();
    i2c_SlaveResult_t result;

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );
    utI2c_SlaveRegTx = utI2c_SlaveTx;

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    UT_I2C_REG->RXDR = 3u;
    UtI2c_Call_Isr( I2C_ISR_RXNE );
    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 1u, UT_I2C_OWN_ADDR ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_SlaveDoneCnt );

    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    TEST_ASSERT_EQUAL_HEX32( utI2c_SlaveTx[ 3u ], UT_I2C_REG->TXDR );
    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    TEST_ASSERT_EQUAL_HEX32( utI2c_SlaveTx[ 4u ], UT_I2C_REG->TXDR );
    UtI2c_Call_Isr( I2C_ISR_NACKF | I2C_ISR_DIR );
    UtI2c_Slave_Event( I2C_ISR_STOPF );

    TEST_ASSERT_EQUAL_UINT32( 2u, utI2c_SlaveAddrCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_SlaveDoneCnt );
    TEST_ASSERT_EQUAL_UINT16( 1u, utI2c_SlaveResult.RxCnt );
    TEST_ASSERT_EQUAL_UINT16( 1u, utI2c_SlaveResult.TxCnt );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_SlaveResult( UT_I2C_PERIPH, &result ) );
    TEST_ASSERT_EQUAL_UINT16( 1u, result.RxCnt );
    TEST_ASSERT_EQUAL_UINT16( 1u, result.TxCnt );
    TEST_ASSERT_EQUAL_HEX16( UT_I2C_OWN_ADDR, result.MatchedAddr );
}


/**
 * \brief   Matched address of a 10-bit slave and of the general call.
 *
 * \details 10-bit own address 0x2B7: address code 0x7A (header 11110 + bits 9:8); general call
 *          address code 0x00 of a 7-bit slave.
 *
 * \par Expected results
 * - Matched address 0x2B7, then 0x00.
 */
void Ut_I2c_Slave_AddrMatch_10BitAndGeneralCall_AddressDecoded( void )
{
    i2c_DataConfig_t  dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t slaveConfig = UtI2c_Get_SlaveConfig();

    slaveConfig.OwnAddr     = UT_I2C_OWN_ADDR10;
    slaveConfig.OwnAddrMode = I2C_ADDR_MODE_10BIT;
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, 0x78u | ( UT_I2C_OWN_ADDR10 >> 8u ) ) );
    TEST_ASSERT_EQUAL_HEX16( UT_I2C_OWN_ADDR10, utI2c_SlaveAddr );

    slaveConfig             = UtI2c_Get_SlaveConfig();
    slaveConfig.GeneralCall = I2C_FUNCTION_ACTIVE;
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, I2C_SLAVE_ADDR_GENERAL_CALL ) );
    TEST_ASSERT_EQUAL_HEX16( I2C_SLAVE_ADDR_GENERAL_CALL, utI2c_SlaveAddr );
}


/**
 * \brief   Slave errors end the transfer without result, the slave keeps listening.
 *
 * \details Address match, BERR; address match, ARLO; address match, OVR; STOP after the error.
 *
 * \par Expected results
 * - Error callback with BUS, ARBITRATION_LOST, OVERRUN; no complete callback (STOP after the
 *   error ignored); listen state ACTIVE.
 */
void Ut_I2c_Slave_Errors_TransferEndedListenKept( void )
{
    i2c_DataConfig_t    dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t   slaveConfig = UtI2c_Get_SlaveConfig();
    i2c_FunctionState_t listenState = I2C_FUNCTION_INACTIVE;

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    UtI2c_Call_Isr( I2C_ISR_BERR );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_BUS, utI2c_LastError );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    UtI2c_Call_Isr( I2C_ISR_ARLO );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_ARBITRATION_LOST, utI2c_LastError );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    UtI2c_Call_Isr( I2C_ISR_OVR );
    TEST_ASSERT_EQUAL( I2C_XFER_ERROR_OVERRUN, utI2c_LastError );

    UtI2c_Call_Isr( I2C_ISR_STOPF | I2C_ISR_TXE );

    TEST_ASSERT_EQUAL_UINT32( 3u, utI2c_ErrorCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utI2c_SlaveDoneCnt );
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_ListenState( UT_I2C_PERIPH, &listenState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_ACTIVE, listenState );
}


/**
 * \brief   Polling slave is processed by I2c_Task().
 *
 * \details Slave in POLL mode: listen start (no interrupt enables), address match (write), one
 *          received byte and STOP - every event processed by I2c_Task(); listen stop and one
 *          more address match.
 *
 * \par Expected results
 * - No I2C interrupt enabled; byte received, complete callback with RxCnt 1.
 * - After listen stop I2c_Task() does not process the slave (no further address callback).
 */
void Ut_I2c_Slave_PollWrite_ProcessedByTask( void )
{
    i2c_DataConfig_t  dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_POLL );
    i2c_SlaveConfig_t slaveConfig = UtI2c_Get_SlaveConfig();

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );
    TEST_ASSERT_BITS_LOW( UT_I2C_SLAVE_ISR_IRQS, UT_I2C_REG->CR1 );

    UT_I2C_REG->ISR = UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR );
    I2c_Task();
    UT_I2C_REG->RXDR = 0xC3u;
    UT_I2C_REG->ISR  = I2C_ISR_RXNE;
    I2c_Task();
    UT_I2C_REG->ISR = I2C_ISR_STOPF | I2C_ISR_TXE;
    I2c_Task();

    TEST_ASSERT_EQUAL_HEX8( 0xC3u, utI2c_SlaveRx[ 0u ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_SlaveDoneCnt );
    TEST_ASSERT_EQUAL_UINT16( 1u, utI2c_SlaveResult.RxCnt );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_ListenStop( UT_I2C_PERIPH ) );
    UT_I2C_REG->ISR = UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR );
    I2c_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utI2c_SlaveAddrCnt );
}


/**
 * \brief   DMA slave read: channel armed with the transmit buffer, count from remaining block
 *          size and FIFO level, transfer complete switches to the interrupt (fill byte).
 *
 * \details Slave (DMA): listen start, address match (read) - TX channel armed; STOP with
 *          remaining 3 and FIFO level 2 of 8 bytes; address match (read) again, GPDMA transfer
 *          complete, TXIS, STOP.
 *
 * \par Expected results
 * - Listen: ADDRIE, NACKIE, STOPIE, ERRIE set, TXIE / RXIE not set.
 * - Phase: TX channel block size 8, source TxData, activated, TXDMAEN set.
 * - First result TxCnt 3; TXDMAEN stopped at the end of the phase.
 * - Transfer complete: TXDMAEN cleared, TXIE set; TXIS writes the fill byte; result TxCnt 8,
 *   TxBeyondBuffer ACTIVE; TXIE cleared at the end of the phase.
 */
void Ut_I2c_Slave_DmaRead_CountAndFillByte( void )
{
    i2c_DataConfig_t     dataConfig  = UtI2c_Get_DmaDataConfig();
    i2c_SlaveConfig_t    slaveConfig = UtI2c_Get_SlaveConfig();
    utI2c_DmaChannel_t * txChannel   = I2C_NULL_PTR;
    uint32_t             txIdx       = 0u;

    UtI2c_Setup_DmaMocks();
    Gpdma_Get_FifoLevel_StubWithCallback( UtI2c_DmaFifoStub );
    slaveConfig.FillByte = UT_I2C_FILL_BYTE;
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    TEST_ASSERT_BITS_HIGH( UT_I2C_SLAVE_DMA_IRQS, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXIE | I2C_CR1_RXIE, UT_I2C_REG->CR1 );

    txChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.TxDmaPeriphId,
                                      (gpdma_ChannelId_t)dataConfig.TxDmaChannelId );
    txIdx     = UtI2c_Find_DmaInit( dataConfig.TxDmaChannelId );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 1u, UT_I2C_OWN_ADDR ) );
    TEST_ASSERT_EQUAL_UINT16( UT_I2C_SLAVE_BUF_SIZE, txChannel->BlockSize );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utI2c_SlaveTx, txChannel->SrcAddr );
    TEST_ASSERT_EQUAL_UINT32( 1u, txChannel->ActiveCnt );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_TXDMAEN, UT_I2C_REG->CR1 );

    utI2c_DmaRemaining = 3u;
    utI2c_DmaFifoLevel = 2u;
    UtI2c_Call_Isr( I2C_ISR_STOPF | I2C_ISR_TXE );
    TEST_ASSERT_EQUAL_UINT16( 3u, utI2c_SlaveResult.TxCnt );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXDMAEN, UT_I2C_REG->CR1 );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 1u, UT_I2C_OWN_ADDR ) );
    TEST_ASSERT_NOT_NULL( utI2c_DmaConfig[ txIdx ].TransferCompleteIsr );
    utI2c_DmaConfig[ txIdx ].TransferCompleteIsr();
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXDMAEN, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_TXIE, UT_I2C_REG->CR1 );

    UtI2c_Call_Isr( I2C_ISR_TXIS | I2C_ISR_DIR );
    TEST_ASSERT_EQUAL_HEX32( UT_I2C_FILL_BYTE, UT_I2C_REG->TXDR );
    UtI2c_Call_Isr( I2C_ISR_STOPF | I2C_ISR_TXE );

    TEST_ASSERT_EQUAL_UINT32( 2u, utI2c_SlaveDoneCnt );
    TEST_ASSERT_EQUAL_UINT16( UT_I2C_SLAVE_BUF_SIZE, utI2c_SlaveResult.TxCnt );
    TEST_ASSERT_EQUAL( I2C_FLAG_ACTIVE, utI2c_SlaveResult.TxBeyondBuffer );
    TEST_ASSERT_BITS_LOW( I2C_CR1_TXIE, UT_I2C_REG->CR1 );
}


/**
 * \brief   DMA slave write: RX channel armed, empty buffer handled by the interrupt; a GPDMA
 *          transfer complete without slave transfer is ignored.
 *
 * \details Slave (DMA) write phase with receive buffer 8 (STOP with remaining 5); listen with
 *          empty receive buffer (RXIE enabled at the address match, byte discarded); GPDMA
 *          transfer complete of the RX channel while no transfer runs.
 *
 * \par Expected results
 * - RX channel block size 8, destination RxData, RXDMAEN; result RxCnt 3.
 * - Empty buffer: RXIE set, RxCnt 0, RxBeyondBuffer ACTIVE.
 * - Transfer complete without transfer: RXDMAEN / RXIE stay cleared.
 */
void Ut_I2c_Slave_DmaWrite_CountAndEmptyBuffer( void )
{
    i2c_DataConfig_t     dataConfig  = UtI2c_Get_DmaDataConfig();
    i2c_SlaveConfig_t    slaveConfig = UtI2c_Get_SlaveConfig();
    utI2c_DmaChannel_t * rxChannel   = I2C_NULL_PTR;
    uint32_t             rxIdx       = 0u;

    UtI2c_Setup_DmaMocks();
    Gpdma_Get_FifoLevel_StubWithCallback( UtI2c_DmaFifoStub );
    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    rxChannel = UtI2c_Get_DmaChannel( (gpdma_PeriphId_t)dataConfig.RxDmaPeriphId,
                                      (gpdma_ChannelId_t)dataConfig.RxDmaChannelId );
    rxIdx     = UtI2c_Find_DmaInit( dataConfig.RxDmaChannelId );

    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    TEST_ASSERT_EQUAL_UINT16( UT_I2C_SLAVE_BUF_SIZE, rxChannel->BlockSize );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utI2c_SlaveRx, rxChannel->DstAddr );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );

    utI2c_DmaRemaining = 5u;
    UtI2c_Call_Isr( I2C_ISR_STOPF | I2C_ISR_TXE );
    TEST_ASSERT_EQUAL_UINT16( 3u, utI2c_SlaveResult.RxCnt );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_ListenStop( UT_I2C_PERIPH ) );
    UtI2c_Start_Listen( 0u, UT_I2C_SLAVE_BUF_SIZE );
    UtI2c_Call_Isr( UT_I2C_ADDR_ISR( 0u, UT_I2C_OWN_ADDR ) );
    TEST_ASSERT_BITS_HIGH( I2C_CR1_RXIE, UT_I2C_REG->CR1 );
    TEST_ASSERT_BITS_LOW( I2C_CR1_RXDMAEN, UT_I2C_REG->CR1 );
    UT_I2C_REG->RXDR = 0x5Au;
    UtI2c_Call_Isr( I2C_ISR_RXNE );
    UtI2c_Call_Isr( I2C_ISR_STOPF | I2C_ISR_TXE );
    TEST_ASSERT_EQUAL_UINT16( 0u, utI2c_SlaveResult.RxCnt );
    TEST_ASSERT_EQUAL( I2C_FLAG_ACTIVE, utI2c_SlaveResult.RxBeyondBuffer );

    utI2c_DmaConfig[ rxIdx ].TransferCompleteIsr();
    TEST_ASSERT_BITS_LOW( I2C_CR1_RXDMAEN | I2C_CR1_RXIE, UT_I2C_REG->CR1 );
}


/**
 * \brief   Deinit of a listening slave disables the own addresses.
 *
 * \details Slave (ISR) listens, I2c_Deinit().
 *
 * \par Expected results
 * - I2C_REQUEST_OK, listen state INACTIVE, OA1EN cleared.
 */
void Ut_I2c_Deinit_ListeningSlave_OwnAddrDisabled( void )
{
    i2c_DataConfig_t    dataConfig  = UtI2c_Get_DataConfig( I2C_XFER_MODE_ISR );
    i2c_SlaveConfig_t   slaveConfig = UtI2c_Get_SlaveConfig();
    i2c_FunctionState_t listenState = I2C_FUNCTION_ACTIVE;

    UtI2c_Init_Slave( &dataConfig, &slaveConfig );
    UtI2c_Start_Listen( UT_I2C_SLAVE_BUF_SIZE, UT_I2C_SLAVE_BUF_SIZE );

    UtI2c_Ignore_PeriphMocks();
    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Deinit( UT_I2C_PERIPH ) );

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_ListenState( UT_I2C_PERIPH, &listenState ) );
    TEST_ASSERT_EQUAL( I2C_FUNCTION_INACTIVE, listenState );
    TEST_ASSERT_BITS_LOW( I2C_OAR1_OA1EN, UT_I2C_REG->OAR1 );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief NVIC handler registration stub - stores ISR of the I2C (event and error line).
 */
static nvic_RequestState_t UtI2c_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId, const nvic_IsrCallback_t irqHandler, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_TRUE( ( UT_I2C_NVIC_EV == irqId ) ||
                      ( UT_I2C_NVIC_ER == irqId )    );
    TEST_ASSERT_NOT_NULL( irqHandler );

    utI2c_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief RCC clock source stub - I2C1 kernel clock source is the PCLK1.
 */
static rcc_RequestState_t UtI2c_RccGetClkSrcStub( rcc_PeriphId_t periphId, rcc_PeriphId_t * const periphClkSrc, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( UT_I2C_RCC_PCLK, periphId );

    *periphClkSrc = UT_I2C_RCC_PCLK;

    return ( RCC_REQUEST_OK );
}


/**
 * \brief RCC kernel clock stub - returns \ref UT_I2C_CLK_HZ.
 */
static rcc_RequestState_t UtI2c_RccGetClkStub( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( UT_I2C_RCC_PCLK, periphId );

    *periphClk = UT_I2C_CLK_HZ;

    return ( RCC_REQUEST_OK );
}


/**
 * \brief GPIO initialization stub - stores the pin configuration.
 */
static gpio_RequestState_t UtI2c_GpioInitStub( gpio_Config_t *gpioConfig, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( gpioConfig );

    utI2c_GpioConfig = *gpioConfig;

    return ( GPIO_REQUEST_OK );
}


/**
 * \brief Ignores all calls of RCC / NVIC / GPIO / GPDMA functions used by peripheral
 *        configuration and data handling.
 */
static void UtI2c_Ignore_PeriphMocks( void )
{
    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClkSrc_StubWithCallback( UtI2c_RccGetClkSrcStub );
    Rcc_Get_PeriphClk_StubWithCallback( UtI2c_RccGetClkStub );
    Gpio_Init_IgnoreAndReturn( GPIO_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtI2c_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_IgnoreAndReturn( NVIC_REQUEST_OK );
}


/**
 * \brief Releases data handling of the previous test (static module context) and
 *        re-initializes the mocks.
 */
static void UtI2c_Release( void )
{
    UtI2c_Ignore_PeriphMocks();

    /* Release of a DMA data handling disables the GPDMA channels (not ignored in the tests, which count the calls) */
    Gpdma_Set_ChannelInactive_IgnoreAndReturn( GPDMA_REQUEST_OK );
    Gpdma_Set_InterruptInactive_IgnoreAndReturn( GPDMA_REQUEST_OK );

    (void)I2c_Deinit( UT_I2C_PERIPH );

    UtI2c_Reset_Mocks();
}


/**
 * \brief Removes all expectations and ignores of the mocks.
 */
static void UtI2c_Reset_Mocks( void )
{
    MockRcc_Port_Destroy();
    MockNvic_Port_Destroy();
    MockGpio_Port_Destroy();
    MockGpdma_Port_Destroy();
    MockRcc_Port_Init();
    MockNvic_Port_Init();
    MockGpio_Port_Init();
    MockGpdma_Port_Init();
}


/**
 * \brief Returns default configuration of I2C1 without pins and data handling.
 */
static i2c_Config_t UtI2c_Get_Config( void )
{
    i2c_Config_t config;

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Get_DefaultConfig( &config ) );
    config.PeriphId = UT_I2C_PERIPH;

    return ( config );
}


/**
 * \brief Returns data handling configuration with test callbacks.
 *
 * \param xferMode [in]: Data transfer mode
 */
static i2c_DataConfig_t UtI2c_Get_DataConfig( i2c_XferMode_t xferMode )
{
    i2c_DataConfig_t dataConfig;

    dataConfig.XferMode             = xferMode;
    dataConfig.TxDmaPeriphId        = I2C_DMA_PERIPH_1;
    dataConfig.TxDmaChannelId       = I2C_DMA_CHANNEL_0;
    dataConfig.TxDmaPriority        = I2C_DMA_PRIORITY_LOW;
    dataConfig.RxDmaPeriphId        = I2C_DMA_PERIPH_1;
    dataConfig.RxDmaChannelId       = I2C_DMA_CHANNEL_1;
    dataConfig.RxDmaPriority        = I2C_DMA_PRIORITY_HIGH;
    dataConfig.IrqPriority          = UT_I2C_PRIO;
    dataConfig.XferCompleteCallback = UtI2c_XferCompleteCallback;
    dataConfig.ErrorCallback        = UtI2c_ErrorCallback;

    return ( dataConfig );
}


/**
 * \brief Initializes I2C1 (100 kHz) with ignored RCC / NVIC calls.
 *
 * \param dataConfig [in]: Data handling configuration (I2C_NULL_PTR - not initialized)
 */
static void UtI2c_Init( const i2c_DataConfig_t * const dataConfig )
{
    i2c_Config_t config = UtI2c_Get_Config();

    config.DataConfig = dataConfig;

    UtI2c_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
}


/**
 * \brief Calls the captured I2C ISR with given ISR register flags.
 *
 * \param isrFlags [in]: Value of the ISR register
 */
static void UtI2c_Call_Isr( uint32_t isrFlags )
{
    TEST_ASSERT_NOT_NULL_MESSAGE( utI2c_Isr, "I2C ISR not registered" );

    UT_I2C_REG->ISR = isrFlags;
    utI2c_Isr();
}


/**
 * \brief Emulates hardware clearing of CR2.START after the address phase.
 */
static void UtI2c_Set_StartSent( void )
{
    UT_I2C_REG->CR2 &= ~I2C_CR2_START;
}


/**
 * \brief Returns transfer fields of CR2 (SADD, ADD10, NBYTES, RELOAD, AUTOEND, RD_WRN).
 */
static uint32_t UtI2c_Get_Cr2Xfer( void )
{
    return ( UT_I2C_REG->CR2 & ( I2C_CR2_SADD | I2C_CR2_ADD10 | I2C_CR2_NBYTES | I2C_CR2_RELOAD | I2C_CR2_AUTOEND | I2C_CR2_RD_WRN ) );
}


/** \brief Transfer complete callback */
static void UtI2c_XferCompleteCallback( void )
{
    utI2c_CompleteCnt++;
}


/**
 * \brief Transfer error callback.
 *
 * \param errorId [in]: Error identification
 */
static void UtI2c_ErrorCallback( i2c_XferErrorId_t errorId )
{
    utI2c_LastError = errorId;
    utI2c_ErrorCnt++;
}


/**
 * \brief Installs the GPDMA stubs of a DMA test and clears the records.
 */
static void UtI2c_Setup_DmaMocks( void )
{
    (void)memset( utI2c_DmaConfig, 0, sizeof( utI2c_DmaConfig ) );
    (void)memset( utI2c_DmaXferConfig, 0, sizeof( utI2c_DmaXferConfig ) );
    (void)memset( utI2c_DmaChannel, 0, sizeof( utI2c_DmaChannel ) );

    utI2c_DmaInitCnt     = 0u;
    utI2c_DmaInitState   = GPDMA_REQUEST_OK;
    utI2c_DmaActiveState = GPDMA_REQUEST_OK;
    utI2c_DmaRemaining   = 0u;

    Gpdma_Get_DefaultConfig_IgnoreAndReturn( GPDMA_REQUEST_OK );
    Gpdma_Init_StubWithCallback( UtI2c_DmaInitStub );
    Gpdma_Set_ChannelActive_StubWithCallback( UtI2c_DmaActiveStub );
    Gpdma_Set_ChannelInactive_StubWithCallback( UtI2c_DmaInactiveStub );
    Gpdma_Set_InterruptActive_StubWithCallback( UtI2c_DmaIrqOnStub );
    Gpdma_Set_InterruptInactive_StubWithCallback( UtI2c_DmaIrqOffStub );
    Gpdma_Set_Priority_StubWithCallback( UtI2c_DmaPrioStub );
    Gpdma_Set_BlockSize_StubWithCallback( UtI2c_DmaBlockSizeStub );
    Gpdma_Set_SourceAddr_StubWithCallback( UtI2c_DmaSrcAddrStub );
    Gpdma_Set_DestinationAddr_StubWithCallback( UtI2c_DmaDstAddrStub );
    Gpdma_Get_BlockSize_StubWithCallback( UtI2c_DmaRemainingStub );
}


/**
 * \brief Returns DMA data configuration. Every call selects other GPDMA channels than the previous
 *        call (the module keeps its channel ownership).
 */
static i2c_DataConfig_t UtI2c_Get_DmaDataConfig( void )
{
    i2c_DataConfig_t dataConfig = UtI2c_Get_DataConfig( I2C_XFER_MODE_DMA );

    dataConfig.TxDmaChannelId = (i2c_DmaChannelId_t)( ( 2u * utI2c_DmaChannelSel ) % (uint32_t)I2C_DMA_CHANNEL_CNT );
    dataConfig.RxDmaChannelId = (i2c_DmaChannelId_t)( ( ( 2u * utI2c_DmaChannelSel ) + 1u ) % (uint32_t)I2C_DMA_CHANNEL_CNT );

    utI2c_DmaChannelSel++;

    return ( dataConfig );
}


/**
 * \brief Returns index of the Gpdma_Init() record of the GPDMA channel.
 *
 * \param channelId [in]: GPDMA channel
 */
static uint32_t UtI2c_Find_DmaInit( i2c_DmaChannelId_t channelId )
{
    uint32_t foundIdx = UT_I2C_DMA_CFG_CNT;

    for( uint32_t cfgIdx = 0u;
         ( UT_I2C_DMA_CFG_CNT >  cfgIdx  ) &&
         ( UT_I2C_DMA_CFG_CNT == foundIdx );
         cfgIdx++ )
    {
        if( ( cfgIdx < utI2c_DmaInitCnt ) &&
            ( (gpdma_ChannelId_t)channelId == utI2c_DmaConfig[ cfgIdx ].ChannelId ) )
        {
            foundIdx = cfgIdx;
        }
        else
        {
            /* Other channel */
        }
    }

    TEST_ASSERT_LESS_THAN_UINT32_MESSAGE( UT_I2C_DMA_CFG_CNT, foundIdx, "GPDMA channel was not initialized" );

    return ( foundIdx );
}


/** \brief Returns record of the GPDMA channel calls */
static utI2c_DmaChannel_t * UtI2c_Get_DmaChannel( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel )
{
    TEST_ASSERT_LESS_THAN_UINT32( GPDMA_PERIPH_CNT, (uint32_t)dmaBus );
    TEST_ASSERT_LESS_THAN_UINT32( UT_I2C_DMA_CHANNELS, (uint32_t)dmaChannel );

    return ( &utI2c_DmaChannel[ dmaBus ][ dmaChannel ] );
}


/** \brief Gpdma_Init() stub - stores the configuration */
static gpdma_RequestState_t UtI2c_DmaInitStub( gpdma_ConfigStruct_t * const configStruct, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( configStruct );
    TEST_ASSERT_NOT_NULL( configStruct->TransferConfig );

    if( UT_I2C_DMA_CFG_CNT > utI2c_DmaInitCnt )
    {
        utI2c_DmaConfig[ utI2c_DmaInitCnt ]     = *configStruct;
        utI2c_DmaXferConfig[ utI2c_DmaInitCnt ] = *configStruct->TransferConfig;
    }
    else
    {
        /* Record buffer full */
    }

    utI2c_DmaInitCnt++;

    return ( utI2c_DmaInitState );
}


/** \brief Gpdma_Set_ChannelActive() stub - returns \ref utI2c_DmaActiveState */
static gpdma_RequestState_t UtI2c_DmaActiveStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtI2c_Get_DmaChannel( dmaBus, dmaChannel )->ActiveCnt++;
    return ( utI2c_DmaActiveState );
}


/** \brief Gpdma_Set_ChannelInactive() stub */
static gpdma_RequestState_t UtI2c_DmaInactiveStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtI2c_Get_DmaChannel( dmaBus, dmaChannel )->InactiveCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_InterruptActive() stub */
static gpdma_RequestState_t UtI2c_DmaIrqOnStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtI2c_Get_DmaChannel( dmaBus, dmaChannel )->IrqOnCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_InterruptInactive() stub */
static gpdma_RequestState_t UtI2c_DmaIrqOffStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtI2c_Get_DmaChannel( dmaBus, dmaChannel )->IrqOffCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_Priority() stub */
static gpdma_RequestState_t UtI2c_DmaPrioStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_Priority_t channelPrio, int callCnt )
{
    utI2c_DmaChannel_t * const channel = UtI2c_Get_DmaChannel( dmaBus, dmaChannel );

    (void)callCnt;
    channel->PrioCnt++;
    channel->Prio = channelPrio;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_BlockSize() stub */
static gpdma_RequestState_t UtI2c_DmaBlockSizeStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_BlockSize_t blockSize, int callCnt )
{
    (void)callCnt;
    UtI2c_Get_DmaChannel( dmaBus, dmaChannel )->BlockSize = blockSize;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_SourceAddr() stub */
static gpdma_RequestState_t UtI2c_DmaSrcAddrStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_SrcAddr_t sourceAddr, int callCnt )
{
    (void)callCnt;
    UtI2c_Get_DmaChannel( dmaBus, dmaChannel )->SrcAddr = sourceAddr;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_DestinationAddr() stub */
static gpdma_RequestState_t UtI2c_DmaDstAddrStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_DstAddr_t destAddr, int callCnt )
{
    (void)callCnt;
    UtI2c_Get_DmaChannel( dmaBus, dmaChannel )->DstAddr = destAddr;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Get_BlockSize() stub - returns \ref utI2c_DmaRemaining */
static gpdma_RequestState_t UtI2c_DmaRemainingStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_BlockSize_t * const blockSize, int callCnt )
{
    (void)callCnt;
    (void)dmaBus;
    (void)dmaChannel;
    *blockSize = utI2c_DmaRemaining;
    return ( GPDMA_REQUEST_OK );
}


/**
 * \brief Returns the slave configuration of the tests: own address 1 0x2C (7-bit).
 */
static i2c_SlaveConfig_t UtI2c_Get_SlaveConfig( void )
{
    i2c_Config_t config = UtI2c_Get_Config();

    config.SlaveConfig.OwnAddr = UT_I2C_OWN_ADDR;

    return ( config.SlaveConfig );
}


/**
 * \brief Initializes I2C1 (100 kHz) as slave with ignored RCC / NVIC calls.
 *
 * \param dataConfig  [in]: Data handling configuration (callbacks of the slave are added)
 * \param slaveConfig [in]: Slave configuration
 */
static void UtI2c_Init_Slave( const i2c_DataConfig_t * const dataConfig,
                              const i2c_SlaveConfig_t * const slaveConfig )
{
    i2c_Config_t     config    = UtI2c_Get_Config();
    i2c_DataConfig_t slaveData = *dataConfig;

    slaveData.SlaveAddrCallback         = UtI2c_SlaveAddrCallback;
    slaveData.SlaveXferCompleteCallback = UtI2c_SlaveDoneCallback;

    config.Role        = I2C_ROLE_SLAVE;
    config.SlaveConfig = *slaveConfig;
    config.DataConfig  = &slaveData;

    UtI2c_Ignore_PeriphMocks();
    UtI2c_Emulate_PeriphReset();

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Init( &config ) );
}


/**
 * \brief Fills the slave buffers (receive buffer 0, transmit buffer 0x60 + index) and starts
 *        listening.
 *
 * \param rxSize [in]: Size of the receive buffer
 * \param txSize [in]: Size of the transmit buffer
 */
static void UtI2c_Start_Listen( i2c_DataCnt_t rxSize, i2c_DataCnt_t txSize )
{
    const i2c_SlaveBuffer_t buffer = { utI2c_SlaveRx, rxSize, utI2c_SlaveTx, txSize };

    for( uint32_t byteIdx = 0u; UT_I2C_SLAVE_BUF_SIZE > byteIdx; byteIdx++ )
    {
        utI2c_SlaveRx[ byteIdx ] = 0u;
        utI2c_SlaveTx[ byteIdx ] = (i2c_Data_t)( 0x60u + byteIdx );
    }

    TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_ListenStart( UT_I2C_PERIPH, &buffer ) );
}


/**
 * \brief Calls the I2C ISR with the flags and TXDR not empty (TXE = 0) - a byte written in
 *        advance was not read by the master.
 *
 * \param isrFlags [in]: Value of the ISR register (TXE is cleared)
 */
static void UtI2c_Slave_Event( uint32_t isrFlags )
{
    UtI2c_Call_Isr( isrFlags & ~I2C_ISR_TXE );
}


/** \brief Gpdma_Get_FifoLevel() stub - returns \ref utI2c_DmaFifoLevel */
static gpdma_RequestState_t UtI2c_DmaFifoStub( gpdma_PeriphId_t dmaBus,
                                               gpdma_ChannelId_t dmaChannel,
                                               gpdma_FifoLevel_t * const fifoLevel,
                                               int callCnt )
{
    (void)callCnt;
    (void)dmaBus;
    (void)dmaChannel;
    *fifoLevel = utI2c_DmaFifoLevel;
    return ( GPDMA_REQUEST_OK );
}


/**
 * \brief Slave address callback - stores the match, in the register pattern the transmit buffer
 *        of a read phase starts at the register received in the write phase.
 *
 * \param slaveDir    [in]: Direction of the phase
 * \param matchedAddr [in]: Matched address
 */
static void UtI2c_SlaveAddrCallback( i2c_SlaveDir_t slaveDir, i2c_SlaveAddr_t matchedAddr )
{
    utI2c_SlaveAddrCnt++;
    utI2c_SlaveDir  = slaveDir;
    utI2c_SlaveAddr = matchedAddr;

    if( ( I2C_NULL_PTR       != utI2c_SlaveRegTx ) &&
        ( I2C_SLAVE_DIR_READ == slaveDir         )    )
    {
        const i2c_DataCnt_t     regAddr = utI2c_SlaveRx[ 0u ];
        const i2c_SlaveBuffer_t buffer  = { utI2c_SlaveRx,
                                            UT_I2C_SLAVE_BUF_SIZE,
                                            &utI2c_SlaveRegTx[ regAddr ],
                                            UT_I2C_SLAVE_BUF_SIZE - regAddr };

        TEST_ASSERT_EQUAL( I2C_REQUEST_OK, I2c_Set_SlaveBuffer( UT_I2C_PERIPH, &buffer ) );
    }
    else
    {
        /* Buffers are kept */
    }
}


/**
 * \brief Slave transfer complete callback.
 *
 * \param slaveResult [in]: Result of the slave transfer
 */
static void UtI2c_SlaveDoneCallback( const i2c_SlaveResult_t * const slaveResult )
{
    utI2c_SlaveResult = *slaveResult;
    utI2c_SlaveDoneCnt++;
}


/**
 * \brief Emulates the RCC reset of I2C1 before a further I2c_Init() of the test (the RCC mock does
 *        not reset the emulated registers - PE, own addresses and CR2 stay set).
 */
static void UtI2c_Emulate_PeriphReset( void )
{
    UT_I2C_REG->CR1  = 0u;
    UT_I2C_REG->CR2  = 0u;
    UT_I2C_REG->OAR1 = 0u;
    UT_I2C_REG->OAR2 = 0u;
}
