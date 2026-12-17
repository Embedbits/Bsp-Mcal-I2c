/**
 * \defgroup I2c I2c
 * \brief I2c module
 */

/**
 * \author Mr.Nobody
 * \file I2c_Types.h
 * \ingroup I2c
 * \brief Inter-Integrated Circuit (I2C) MCAL module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through Port file.
 *
 * The interface is shared with STM32H5 family. Differences given by STM32F4 I2C
 * peripheral (I2C v1):
 * - kernel clock is always APB1 clock (PCLK1), \ref i2c_ClkSrc_t has one option,
 * - maximum SCL frequency is 400 kHz (no Fast-mode Plus),
 * - noise filters are configurable only on devices with FLTR register (not on
 *   STM32F405 / 407 / 415 / 417),
 * - DMA uses DMA1 streams, channel selection is given by the request map of the
 *   device (\ref i2c_DmaChannelId_t identifies the stream),
 * - FMPI2C1 (STM32F410 / 412 / 413 / 423 / 446) is a different peripheral and is
 *   not handled by this module,
 * - slave: own address 2 has no mask (I2C_OWN_ADDR2_MASK_NONE only), the matched address
 *   is taken from DUALF / GENCALL (no address code), the end of a transfer whose last phase
 *   is a read is the NACK of the master (STOPF is not set after a NACK).
 *
 */

#ifndef I2C_I2C_TYPES_H
#define I2C_I2C_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Gpio_Types.h"                     /* GPIO types definitions         */
#include "Dma_Types.h"                      /* DMA types definitions          */
#include "Stm32_i2c.h"                      /* I2C RAL functionality          */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define I2C_NULL_PTR                        ( ( void* ) 0u )

/** Maximum bus frequency in Hz (Fast-mode, Fast-mode Plus is not supported by I2C v1) */
#define I2C_BUS_FREQ_MAX_HZ                 ( 400000u )

/** Maximum 7-bit slave address */
#define I2C_SLAVE_ADDR_7BIT_MAX             ( 0x7Fu )

/** Maximum 10-bit slave address */
#define I2C_SLAVE_ADDR_10BIT_MAX            ( 0x3FFu )

/** Highest 7-bit address of the reserved group 0x00 - 0x07 (general call, START byte, CBUS, ...) */
#define I2C_SLAVE_ADDR_7BIT_RESERVED_LOW    ( 0x07u )

/** Lowest 7-bit address of the reserved group 0x78 - 0x7F (10-bit addressing, device ID) */
#define I2C_SLAVE_ADDR_7BIT_RESERVED_HIGH   ( 0x78u )

/** General call address reported as matched address of the slave */
#define I2C_SLAVE_ADDR_GENERAL_CALL         ( 0x00u )

/** Peripheral identification bit offset in encoded pin value */
#define I2C_BIT_MASK_PERIPH_BIT_OFFSET      ( 15u )

/** Port identification bit offset in encoded pin value */
#define I2C_BIT_MASK_PORT_BIT_OFFSET        ( 10u )

/** Pin identification bit offset in encoded pin value */
#define I2C_BIT_MASK_PIN_BIT_OFFSET         ( 5u )

/** Alternate function identification bit offset in encoded pin value */
#define I2C_BIT_MASK_AF_BIT_OFFSET          ( 0u )

/** Mask of one field (5 bits) in encoded pin / DMA stream value */
#define I2C_BIT_MASK_FIELD                  ( 0x1Fu )

/** I2C peripheral identification bit offset in encoded DMA stream value */
#define I2C_DMA_BIT_MASK_PERIPH_BIT_OFFSET  ( 15u )

/** DMA peripheral identification bit offset in encoded DMA stream value */
#define I2C_DMA_BIT_MASK_DMA_BIT_OFFSET     ( 10u )

/** Stream identification bit offset in encoded DMA stream value */
#define I2C_DMA_BIT_MASK_STREAM_BIT_OFFSET  ( 5u )

/** Channel selection (CHSEL) bit offset in encoded DMA stream value */
#define I2C_DMA_BIT_MASK_CHSEL_BIT_OFFSET   ( 0u )

/**
 * DMA request map of the device family (source: embassy stm32-data of all STM32F4 devices).
 * Devices of one group share an identical I2C DMA request map. The pin tables are guarded by
 * the device line (STM32CubeMX GPIO database), not by these groups.
 */
#if defined(STM32F405xx) || defined(STM32F415xx)
#define I2C_AF_MAP_F405_F415
#elif defined(STM32F407xx) || defined(STM32F417xx) || defined(STM32F427xx) || defined(STM32F429xx) || \
      defined(STM32F437xx) || defined(STM32F439xx) || defined(STM32F469xx) || defined(STM32F479xx)
#define I2C_AF_MAP_F407_F479
#elif defined(STM32F401xC) || defined(STM32F401xE)
#define I2C_AF_MAP_F401
#elif defined(STM32F410Cx) || defined(STM32F410Rx) || defined(STM32F410Tx) || defined(STM32F411xE) || \
      defined(STM32F412Cx) || defined(STM32F412Rx) || defined(STM32F412Vx) || defined(STM32F412Zx) || \
      defined(STM32F413xx) || defined(STM32F423xx)
#define I2C_AF_MAP_F410_F423
#elif defined(STM32F446xx)
#define I2C_AF_MAP_F446
#else
#error "I2c: I2C DMA request map of the selected device is not defined"
#endif

/* ========================== EXPORTED MACROS =============================== */

/** Encode pin configuration (peripheral, port, pin, alternate function) into single bit-mask */
#define I2C_PIN_BIT_MASK_ENCODE( PERIPH_ID, PORT_ID, PIN_ID, AF_ID )    ( ( (uint32_t)(PERIPH_ID) << I2C_BIT_MASK_PERIPH_BIT_OFFSET ) | \
                                                                          ( (uint32_t)(PORT_ID)   << I2C_BIT_MASK_PORT_BIT_OFFSET   ) | \
                                                                          ( (uint32_t)(PIN_ID)    << I2C_BIT_MASK_PIN_BIT_OFFSET    ) | \
                                                                          ( (uint32_t)(AF_ID)     << I2C_BIT_MASK_AF_BIT_OFFSET     )   )

/** Extract peripheral ID from encoded pin value */
#define I2C_BIT_MASK_DECODE_PERIPH( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_BIT_MASK_PERIPH_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract port ID from encoded pin value */
#define I2C_BIT_MASK_DECODE_PORT( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_BIT_MASK_PORT_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract pin ID from encoded pin value */
#define I2C_BIT_MASK_DECODE_PIN( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_BIT_MASK_PIN_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract alternate function ID from encoded pin value */
#define I2C_BIT_MASK_DECODE_AF( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_BIT_MASK_AF_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/**
 * \brief Encodes DMA stream (I2C peripheral, DMA peripheral, stream, channel selection) into single
 *        value of \ref i2c_DmaCode_t
 *
 * The macro defines the values of the DMA stream lists \ref i2c_TxDma_t and \ref i2c_RxDma_t, e.g. the
 * I2C1 transmit request on DMA1 stream 6 (channel selection 1) is \ref I2C_TX_DMA_I2C1_DMA1_STREAM6:
 * I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 1u )
 */
#define I2C_DMA_ENCODE( PERIPH_ID, DMA_ID, STREAM_ID, CHSEL )   ( (i2c_DmaCode_t)( ( (uint32_t)(PERIPH_ID) << I2C_DMA_BIT_MASK_PERIPH_BIT_OFFSET ) | \
                                                                                   ( (uint32_t)(DMA_ID)    << I2C_DMA_BIT_MASK_DMA_BIT_OFFSET    ) | \
                                                                                   ( (uint32_t)(STREAM_ID) << I2C_DMA_BIT_MASK_STREAM_BIT_OFFSET ) | \
                                                                                   ( (uint32_t)(CHSEL)     << I2C_DMA_BIT_MASK_CHSEL_BIT_OFFSET  )   ) )

/** Stream is not configured by the module (value of the *_DMA_UNUSED items of the DMA stream lists) */
#define I2C_DMA_CODE_UNUSED                 I2C_DMA_ENCODE( I2C_PERIPH_CNT, I2C_DMA_PERIPH_CNT, I2C_DMA_CHANNEL_CNT, 0u )

/** Extract I2C peripheral ID from encoded DMA stream value */
#define I2C_DMA_BIT_MASK_DECODE_PERIPH( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_PERIPH_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract DMA peripheral ID from encoded DMA stream value */
#define I2C_DMA_BIT_MASK_DECODE_DMA( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_DMA_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract stream ID from encoded DMA stream value */
#define I2C_DMA_BIT_MASK_DECODE_STREAM( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_STREAM_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract channel selection (CHSEL) from encoded DMA stream value */
#define I2C_DMA_BIT_MASK_DECODE_CHSEL( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_CHSEL_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/* ============================== TYPEDEFS ================================== */

/** \brief Type signaling major version of SW module */
typedef uint8_t i2c_MajorVersion_t;


/** \brief Type signaling minor version of SW module */
typedef uint8_t i2c_MinorVersion_t;


/** \brief Type signaling patch version of SW module */
typedef uint8_t i2c_PatchVersion_t;


/** \brief Type signaling actual version of SW module */
typedef struct
{
    i2c_MajorVersion_t Major; /**< Major version */
    i2c_MinorVersion_t Minor; /**< Minor version */
    i2c_PatchVersion_t Patch; /**< Patch version */
}   i2c_ModuleVersion_t;


/** Function status enumeration */
typedef enum
{
    I2C_FUNCTION_INACTIVE = 0u, /**< Function status is inactive */
    I2C_FUNCTION_ACTIVE         /**< Function status is active   */
}   i2c_FunctionState_t;


/** Enumeration used to signal request processing state */
typedef enum
{
    I2C_REQUEST_ERROR = 0u, /**< Processing request failed  */
    I2C_REQUEST_OK          /**< Processing request succeed */
}   i2c_RequestState_t;


/** Flag states enumeration */
typedef enum
{
    I2C_FLAG_INACTIVE = 0u, /**< Inactive flag state */
    I2C_FLAG_ACTIVE         /**< Active flag state   */
}   i2c_FlagState_t;


/** \brief Frequency value represented in Hz */
typedef uint32_t i2c_FreqHz_t;

/** \brief Slave address (7-bit: 0 - 0x7F, 10-bit: 0 - 0x3FF, not shifted, without R/W bit) */
typedef uint16_t i2c_SlaveAddr_t;

/** \brief Type representing transferred data byte */
typedef uint8_t i2c_Data_t;

/** \brief Type representing count of transferred data bytes */
typedef uint16_t i2c_DataCnt_t;

/** \brief Interrupt priority type definition */
typedef uint32_t i2c_IrqPrio_t;

/** \brief Encoded DMA stream (value of \ref i2c_TxDma_t or \ref i2c_RxDma_t) */
typedef uint32_t i2c_DmaCode_t;


/** \brief I2C peripheral identification */
typedef enum
{
#ifdef I2C1
    I2C_PERIPH_1 = 0u, /**< I2C peripheral 1 ID */
#endif
#ifdef I2C2
    I2C_PERIPH_2,      /**< I2C peripheral 2 ID */
#endif
#ifdef I2C3
    I2C_PERIPH_3,      /**< I2C peripheral 3 ID */
#endif
    I2C_PERIPH_CNT     /**< Count of I2C peripherals */
}   i2c_PeriphId_t;


/** \brief I2C peripheral clock source (I2C v1 has no kernel clock multiplexer) */
typedef enum
{
    I2C_CLK_SRC_PCLK = 0u, /**< APB1 clock (PCLK1) - the only clock of STM32F4 I2C peripherals */
    I2C_CLK_SRC_CNT        /**< Count of clock sources                                         */
}   i2c_ClkSrc_t;


/**
 * \brief Analog noise filter state (filter suppresses spikes shorter than 50 ns)
 *
 * \note  Devices without FLTR register (STM32F405 / 407 / 415 / 417) have no configurable filter -
 *        only \ref I2C_ANALOG_FILTER_DISABLED is accepted and reported there.
 */
typedef enum
{
    I2C_ANALOG_FILTER_ENABLED = 0u, /**< Analog noise filter enabled  */
    I2C_ANALOG_FILTER_DISABLED,     /**< Analog noise filter disabled */
    I2C_ANALOG_FILTER_CNT           /**< Count of options             */
}   i2c_AnalogFilter_t;


/**
 * \brief Digital noise filter - spikes shorter than the given count of PCLK1 periods are suppressed
 *
 * \note  Devices without FLTR register (STM32F405 / 407 / 415 / 417) accept only
 *        \ref I2C_DIGITAL_FILTER_OFF.
 */
typedef enum
{
    I2C_DIGITAL_FILTER_OFF = 0u, /**< Digital noise filter disabled        */
    I2C_DIGITAL_FILTER_1,        /**< Filter capability up to 1 tPCLK1     */
    I2C_DIGITAL_FILTER_2,        /**< Filter capability up to 2 tPCLK1     */
    I2C_DIGITAL_FILTER_3,        /**< Filter capability up to 3 tPCLK1     */
    I2C_DIGITAL_FILTER_4,        /**< Filter capability up to 4 tPCLK1     */
    I2C_DIGITAL_FILTER_5,        /**< Filter capability up to 5 tPCLK1     */
    I2C_DIGITAL_FILTER_6,        /**< Filter capability up to 6 tPCLK1     */
    I2C_DIGITAL_FILTER_7,        /**< Filter capability up to 7 tPCLK1     */
    I2C_DIGITAL_FILTER_8,        /**< Filter capability up to 8 tPCLK1     */
    I2C_DIGITAL_FILTER_9,        /**< Filter capability up to 9 tPCLK1     */
    I2C_DIGITAL_FILTER_10,       /**< Filter capability up to 10 tPCLK1    */
    I2C_DIGITAL_FILTER_11,       /**< Filter capability up to 11 tPCLK1    */
    I2C_DIGITAL_FILTER_12,       /**< Filter capability up to 12 tPCLK1    */
    I2C_DIGITAL_FILTER_13,       /**< Filter capability up to 13 tPCLK1    */
    I2C_DIGITAL_FILTER_14,       /**< Filter capability up to 14 tPCLK1    */
    I2C_DIGITAL_FILTER_15,       /**< Filter capability up to 15 tPCLK1    */
    I2C_DIGITAL_FILTER_CNT       /**< Count of options                     */
}   i2c_DigitalFilter_t;


/** \brief Addressing mode (master: applied to every transfer, slave: own address 1) */
typedef enum
{
    I2C_ADDR_MODE_7BIT = 0u, /**< 7-bit slave address  */
    I2C_ADDR_MODE_10BIT,     /**< 10-bit slave address */
    I2C_ADDR_MODE_CNT        /**< Count of options     */
}   i2c_AddrMode_t;


/** \brief Role of the I2C peripheral */
typedef enum
{
    I2C_ROLE_MASTER = 0u, /**< Master - transfers are started by I2c_Set_XferStart()           */
    I2C_ROLE_SLAVE,       /**< Slave - own addresses are answered after I2c_Set_ListenStart() */
    I2C_ROLE_CNT          /**< Count of roles                                                 */
}   i2c_Role_t;


/**
 * \brief Mask of own address 2 - masked bits of the address are not compared
 *
 * \note  I2C v1 of STM32F4 compares all 7 bits of own address 2 - only \ref I2C_OWN_ADDR2_MASK_NONE
 *        is accepted, the other items are refused by I2c_Init(). The items are kept for the
 *        interface shared with the other families.
 */
typedef enum
{
    I2C_OWN_ADDR2_MASK_NONE = 0u, /**< All bits of own address 2 are compared                   */
    I2C_OWN_ADDR2_MASK_1BIT,      /**< Address bit 0 is not compared (not supported on STM32F4) */
    I2C_OWN_ADDR2_MASK_2BIT,      /**< Address bits 1:0 are not compared (not on STM32F4)       */
    I2C_OWN_ADDR2_MASK_3BIT,      /**< Address bits 2:0 are not compared (not on STM32F4)       */
    I2C_OWN_ADDR2_MASK_4BIT,      /**< Address bits 3:0 are not compared (not on STM32F4)       */
    I2C_OWN_ADDR2_MASK_5BIT,      /**< Address bits 4:0 are not compared (not on STM32F4)       */
    I2C_OWN_ADDR2_MASK_6BIT,      /**< Address bits 5:0 are not compared (not on STM32F4)       */
    I2C_OWN_ADDR2_MASK_7BIT,      /**< No bit is compared (not on STM32F4)                      */
    I2C_OWN_ADDR2_MASK_CNT        /**< Count of options                                         */
}   i2c_OwnAddr2Mask_t;


/** \brief Clock stretching of the slave (SCL held low until the data are handled) */
typedef enum
{
    I2C_CLOCK_STRETCH_ENABLED = 0u, /**< Clock stretching enabled (no data loss)                         */
    I2C_CLOCK_STRETCH_DISABLED,     /**< Clock stretching disabled - a late byte gives an overrun error */
    I2C_CLOCK_STRETCH_CNT           /**< Count of options                                                */
}   i2c_ClockStretch_t;


/** \brief Direction of the slave transfer phase (seen from the master) */
typedef enum
{
    I2C_SLAVE_DIR_WRITE = 0u, /**< Master writes - the slave receives into RxData   */
    I2C_SLAVE_DIR_READ,       /**< Master reads - the slave transmits from TxData   */
    I2C_SLAVE_DIR_CNT         /**< Count of directions                              */
}   i2c_SlaveDir_t;


/** \brief Pull resistor of SCL / SDA pins (external pull-up resistors are recommended) */
typedef enum
{
    I2C_PIN_PULL_NONE = 0u, /**< No internal pull resistor (external pull-up used)               */
    I2C_PIN_PULL_UP,        /**< Internal pull-up (~40 kOhm - sufficient only for short / slow bus) */
    I2C_PIN_PULL_CNT        /**< Count of options                                                */
}   i2c_PinPull_t;


/** \brief List of SCL pins available for I2C peripherals (source: embassy stm32-data) */
typedef enum
{
    I2C_SCL_PIN_I2C1_PB6       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1 , GPIO_PORT_B  , GPIO_PIN_ID_6  , GPIO_ALT_FUNC_4   ), /**< I2C1 SCL pin connected to PB6 */
    I2C_SCL_PIN_I2C1_PB8       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1 , GPIO_PORT_B  , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_4   ), /**< I2C1 SCL pin connected to PB8 */

    I2C_SCL_PIN_I2C2_PB10      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_B  , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_4   ), /**< I2C2 SCL pin connected to PB10 */
#if !defined(STM32F410Cx) && \
    !defined(STM32F410Rx) && \
    !defined(STM32F410Tx) && \
    !defined(STM32F412Cx) && \
    !defined(STM32F412Rx) && \
    !defined(STM32F412Vx) && \
    !defined(STM32F401xC) && \
    !defined(STM32F401xE) && \
    !defined(STM32F411xE)
    I2C_SCL_PIN_I2C2_PF1       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_F  , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_4   ), /**< I2C2 SCL pin connected to PF1 */
#endif
#if defined(STM32F407xx) || \
    defined(STM32F417xx) || \
    defined(STM32F427xx) || \
    defined(STM32F429xx) || \
    defined(STM32F437xx) || \
    defined(STM32F439xx) || \
    defined(STM32F469xx) || \
    defined(STM32F479xx)
    I2C_SCL_PIN_I2C2_PH4       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_H  , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_4   ), /**< I2C2 SCL pin connected to PH4 */
#endif

#if defined(I2C3)
    I2C_SCL_PIN_I2C3_PA8       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3 , GPIO_PORT_A  , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_4   ), /**< I2C3 SCL pin connected to PA8 */
#if defined(STM32F407xx) || \
    defined(STM32F417xx) || \
    defined(STM32F427xx) || \
    defined(STM32F429xx) || \
    defined(STM32F437xx) || \
    defined(STM32F439xx) || \
    defined(STM32F469xx) || \
    defined(STM32F479xx)
    I2C_SCL_PIN_I2C3_PH7       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3 , GPIO_PORT_H  , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_4   ), /**< I2C3 SCL pin connected to PH7 */
#endif
#endif /* I2C3 */

    I2C_SCL_PIN_UNUSED         = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_CNT, GPIO_PORT_CNT, GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT )  /**< Pin is not configured by the module */
}   i2c_SclPin_t;


/** \brief List of SDA pins available for I2C peripherals (source: embassy stm32-data) */
typedef enum
{
    I2C_SDA_PIN_I2C1_PB7       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1 , GPIO_PORT_B  , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_4   ), /**< I2C1 SDA pin connected to PB7 */
#if !defined(STM32F410Tx)
    I2C_SDA_PIN_I2C1_PB9       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1 , GPIO_PORT_B  , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_4   ), /**< I2C1 SDA pin connected to PB9 */
#endif

#if defined(STM32F446xx)
    I2C_SDA_PIN_I2C2_PB3       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_B  , GPIO_PIN_ID_3  , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PB3 */
#endif
#if !defined(STM32F405xx) && \
    !defined(STM32F407xx) && \
    !defined(STM32F415xx) && \
    !defined(STM32F417xx) && \
    !defined(STM32F427xx) && \
    !defined(STM32F429xx) && \
    !defined(STM32F437xx) && \
    !defined(STM32F439xx) && \
    !defined(STM32F446xx) && \
    !defined(STM32F469xx) && \
    !defined(STM32F479xx)
    I2C_SDA_PIN_I2C2_PB3       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_B  , GPIO_PIN_ID_3  , GPIO_ALT_FUNC_9   ), /**< I2C2 SDA pin connected to PB3 */
#endif
#if defined(STM32F410Cx) || \
    defined(STM32F410Rx) || \
    defined(STM32F412Cx) || \
    defined(STM32F412Rx) || \
    defined(STM32F412Vx) || \
    defined(STM32F412Zx) || \
    defined(STM32F411xE) || \
    defined(STM32F413xx) || \
    defined(STM32F423xx)
    I2C_SDA_PIN_I2C2_PB9       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_B  , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_9   ), /**< I2C2 SDA pin connected to PB9 */
#endif
#if !defined(STM32F410Cx) && \
    !defined(STM32F410Tx) && \
    !defined(STM32F412Cx) && \
    !defined(STM32F412Rx)
    I2C_SDA_PIN_I2C2_PB11      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_B  , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PB11 */
#endif
#if defined(STM32F446xx)
    I2C_SDA_PIN_I2C2_PC12      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_C  , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PC12 */
#endif
#if !defined(STM32F410Cx) && \
    !defined(STM32F410Rx) && \
    !defined(STM32F410Tx) && \
    !defined(STM32F412Cx) && \
    !defined(STM32F412Rx) && \
    !defined(STM32F412Vx) && \
    !defined(STM32F401xC) && \
    !defined(STM32F401xE) && \
    !defined(STM32F411xE)
    I2C_SDA_PIN_I2C2_PF0       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_F  , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PF0 */
#endif
#if defined(STM32F407xx) || \
    defined(STM32F417xx) || \
    defined(STM32F427xx) || \
    defined(STM32F429xx) || \
    defined(STM32F437xx) || \
    defined(STM32F439xx) || \
    defined(STM32F469xx) || \
    defined(STM32F479xx)
    I2C_SDA_PIN_I2C2_PH5       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2 , GPIO_PORT_H  , GPIO_PIN_ID_5  , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PH5 */
#endif

#if defined(I2C3)
#if defined(STM32F446xx)
    I2C_SDA_PIN_I2C3_PB4       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3 , GPIO_PORT_B  , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_4   ), /**< I2C3 SDA pin connected to PB4 */
#endif
#if defined(STM32F412Cx) || \
    defined(STM32F412Rx) || \
    defined(STM32F412Vx) || \
    defined(STM32F412Zx) || \
    defined(STM32F401xC) || \
    defined(STM32F401xE) || \
    defined(STM32F411xE) || \
    defined(STM32F413xx) || \
    defined(STM32F423xx)
    I2C_SDA_PIN_I2C3_PB4       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3 , GPIO_PORT_B  , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_9   ), /**< I2C3 SDA pin connected to PB4 */
#endif
#if defined(STM32F412Cx) || \
    defined(STM32F412Rx) || \
    defined(STM32F412Vx) || \
    defined(STM32F412Zx) || \
    defined(STM32F411xE) || \
    defined(STM32F413xx) || \
    defined(STM32F423xx)
    I2C_SDA_PIN_I2C3_PB8       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3 , GPIO_PORT_B  , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_9   ), /**< I2C3 SDA pin connected to PB8 */
#endif
#if !defined(STM32F412Cx)
    I2C_SDA_PIN_I2C3_PC9       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3 , GPIO_PORT_C  , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_4   ), /**< I2C3 SDA pin connected to PC9 */
#endif
#if defined(STM32F407xx) || \
    defined(STM32F417xx) || \
    defined(STM32F427xx) || \
    defined(STM32F429xx) || \
    defined(STM32F437xx) || \
    defined(STM32F439xx) || \
    defined(STM32F469xx) || \
    defined(STM32F479xx)
    I2C_SDA_PIN_I2C3_PH8       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3 , GPIO_PORT_H  , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_4   ), /**< I2C3 SDA pin connected to PH8 */
#endif
#endif /* I2C3 */

    I2C_SDA_PIN_UNUSED         = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_CNT, GPIO_PORT_CNT, GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT )  /**< Pin is not configured by the module */
}   i2c_SdaPin_t;


/** DMA peripherals enumeration list (I2C requests are connected to DMA1 only) */
typedef enum
{
    I2C_DMA_PERIPH_1 = DMA_PERIPH_1, /**< DMA peripheral 1 identification */
    I2C_DMA_PERIPH_CNT
}   i2c_DmaPeriphId_t;


/**
 * \brief Enumeration of DMA streams (channel of the interface = stream of STM32F4 DMA)
 *
 * The stream must be connected to the I2C request of the transfer direction (RM, DMA1 request
 * mapping), e.g. STM32F407: I2C1 RX streams 0 / 5, I2C1 TX streams 6 / 7. The streams usable by
 * the I2C peripherals are given by the lists \ref i2c_TxDma_t and \ref i2c_RxDma_t.
 */
typedef enum
{
    I2C_DMA_CHANNEL_0  = DMA_STREAM_0,  /**< DMA stream 0                   */
    I2C_DMA_CHANNEL_1  = DMA_STREAM_1,  /**< DMA stream 1                   */
    I2C_DMA_CHANNEL_2  = DMA_STREAM_2,  /**< DMA stream 2                   */
    I2C_DMA_CHANNEL_3  = DMA_STREAM_3,  /**< DMA stream 3                   */
    I2C_DMA_CHANNEL_4  = DMA_STREAM_4,  /**< DMA stream 4                   */
    I2C_DMA_CHANNEL_5  = DMA_STREAM_5,  /**< DMA stream 5                   */
    I2C_DMA_CHANNEL_6  = DMA_STREAM_6,  /**< DMA stream 6                   */
    I2C_DMA_CHANNEL_7  = DMA_STREAM_7,  /**< DMA stream 7                   */
    I2C_DMA_CHANNEL_CNT                 /**< Count of available DMA streams */
}   i2c_DmaChannelId_t;


/**
 * \brief List of DMA streams able to serve the I2C TX request of the peripherals (STM32CubeMX database / reference
 *        manual DMA request mapping, the channel selection of the stream is part of the value, streams
 *        existing only on some STM32F4 lines are guarded by the CMSIS device line)
 */
typedef enum
{
#if defined(STM32F410Cx) || \
    defined(STM32F410Rx) || \
    defined(STM32F410Tx) || \
    defined(STM32F412Cx) || \
    defined(STM32F412Rx) || \
    defined(STM32F412Vx) || \
    defined(STM32F412Zx) || \
    defined(STM32F411xE) || \
    defined(STM32F413xx) || \
    defined(STM32F423xx)
    I2C_TX_DMA_I2C1_DMA1_STREAM1       = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C1 TX request on DMA1 stream 1 (channel selection 0) */
#endif
    I2C_TX_DMA_I2C1_DMA1_STREAM6       = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 1u ), /**< I2C1 TX request on DMA1 stream 6 (channel selection 1) */
    I2C_TX_DMA_I2C1_DMA1_STREAM7       = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 1u ), /**< I2C1 TX request on DMA1 stream 7 (channel selection 1) */
    I2C_TX_DMA_I2C2_DMA1_STREAM7       = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 7u ), /**< I2C2 TX request on DMA1 stream 7 (channel selection 7) */
#if defined(I2C3)
    I2C_TX_DMA_I2C3_DMA1_STREAM4       = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 3u ), /**< I2C3 TX request on DMA1 stream 4 (channel selection 3) */
#endif
#if defined(STM32F412Cx) || \
    defined(STM32F412Rx) || \
    defined(STM32F412Vx) || \
    defined(STM32F412Zx) || \
    defined(STM32F401xC) || \
    defined(STM32F401xE) || \
    defined(STM32F411xE) || \
    defined(STM32F413xx) || \
    defined(STM32F423xx)
    I2C_TX_DMA_I2C3_DMA1_STREAM5       = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 6u ), /**< I2C3 TX request on DMA1 stream 5 (channel selection 6) */
#endif
    I2C_TX_DMA_UNUSED                  = I2C_DMA_CODE_UNUSED  /**< DMA stream is not selected */
}   i2c_TxDma_t;


/**
 * \brief List of DMA streams able to serve the I2C RX request of the peripherals (STM32CubeMX database / reference
 *        manual DMA request mapping, the channel selection of the stream is part of the value, streams
 *        existing only on some STM32F4 lines are guarded by the CMSIS device line)
 */
typedef enum
{
    I2C_RX_DMA_I2C1_DMA1_STREAM0       = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_0, 1u ), /**< I2C1 RX request on DMA1 stream 0 (channel selection 1) */
    I2C_RX_DMA_I2C1_DMA1_STREAM5       = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 1u ), /**< I2C1 RX request on DMA1 stream 5 (channel selection 1) */
    I2C_RX_DMA_I2C2_DMA1_STREAM2       = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 7u ), /**< I2C2 RX request on DMA1 stream 2 (channel selection 7) */
    I2C_RX_DMA_I2C2_DMA1_STREAM3       = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 7u ), /**< I2C2 RX request on DMA1 stream 3 (channel selection 7) */
#if defined(STM32F412Cx) || \
    defined(STM32F412Rx) || \
    defined(STM32F412Vx) || \
    defined(STM32F412Zx) || \
    defined(STM32F401xC) || \
    defined(STM32F401xE) || \
    defined(STM32F411xE) || \
    defined(STM32F413xx) || \
    defined(STM32F423xx) || \
    defined(STM32F446xx)
    I2C_RX_DMA_I2C3_DMA1_STREAM1       = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 1u ), /**< I2C3 RX request on DMA1 stream 1 (channel selection 1) */
#endif
#if defined(I2C3)
    I2C_RX_DMA_I2C3_DMA1_STREAM2       = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 3u ), /**< I2C3 RX request on DMA1 stream 2 (channel selection 3) */
#endif
    I2C_RX_DMA_UNUSED                  = I2C_DMA_CODE_UNUSED  /**< DMA stream is not selected */
}   i2c_RxDma_t;


/** Channel priority options enumeration */
typedef enum
{
    I2C_DMA_PRIORITY_LOW      = DMA_PRIORITY_LOW     , /**< Priority level : Low       */
    I2C_DMA_PRIORITY_MEDIUM   = DMA_PRIORITY_MEDIUM  , /**< Priority level : Medium    */
    I2C_DMA_PRIORITY_HIGH     = DMA_PRIORITY_HIGH    , /**< Priority level : High      */
    I2C_DMA_PRIORITY_VERYHIGH = DMA_PRIORITY_VERYHIGH, /**< Priority level : Very_High */
}   i2c_DmaPriority_t;


/* -------------------------------------------------------------------------- */
/* ---------------------- Data handling configuration ----------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief List of data transfer modes
 *
 * All modes use the same transfer request and report the same events through the same
 * callbacks - they differ only in the context moving the data:
 * - DMA:  DMA1 streams (addressing, end of transfer and errors from I2C interrupts, single
 *         byte reception by I2C interrupt - DMA requires at least two bytes for NACK generation)
 * - ISR:  I2C interrupt service routines (event + error interrupt)
 * - POLL: I2c_Task() polling I2C flags (callbacks from I2c_Task() context)
 */
typedef enum
{
    I2C_XFER_MODE_NONE = 0u, /**< Data transfers are not used                                 */
    I2C_XFER_MODE_DMA,       /**< Data are transferred by DMA                                 */
    I2C_XFER_MODE_ISR,       /**< Data are transferred by I2C interrupt service routines      */
    I2C_XFER_MODE_POLL,      /**< Data are transferred by I2c_Task() (polling of I2C flags)   */
    I2C_XFER_MODE_CNT        /**< Count of data transfer modes                                */
}   i2c_XferMode_t;


/**
 * \brief List of data transfer errors reported through \ref i2c_XferErrCallback_t
 *
 * \note  DMA configuration, configuration update and trigger overrun errors are GPDMA errors
 *        (interface shared with STM32H5) - they are never reported on STM32F4.
 */
typedef enum
{
    I2C_XFER_ERROR_NONE = 0u,           /**< No error (last transfer finished successfully)         */
    I2C_XFER_ERROR_NACK,                /**< Slave did not acknowledge address or data byte (AF)    */
    I2C_XFER_ERROR_BUS,                 /**< Misplaced START or STOP condition detected (BERR)      */
    I2C_XFER_ERROR_ARBITRATION_LOST,    /**< Arbitration lost to another master (ARLO)              */
    I2C_XFER_ERROR_DMA_TRANSFER,        /**< DMA transfer error (bus error during transfer)         */
    I2C_XFER_ERROR_DMA_CONFIG,          /**< DMA configuration error (not reported on STM32F4)      */
    I2C_XFER_ERROR_DMA_CONFIG_UPDATE,   /**< DMA configuration update error (not reported on F4)    */
    I2C_XFER_ERROR_DMA_TRIGGER_OVERRUN, /**< DMA trigger overrun (not reported on STM32F4)          */
    I2C_XFER_ERROR_OVERRUN,             /**< Slave overrun / underrun - clock stretching disabled
                                             and a byte was not handled in time (OVR)               */
    I2C_XFER_ERROR_CNT                  /**< Count of data transfer errors                          */
}   i2c_XferErrorId_t;


/**
 * \brief Result of a slave transfer (from the first address match to the end of the transfer)
 *
 * The counts belong to the last phase of each direction - a register access (write of the
 * register address, repeated START, read of the register data) reports both.
 *
 * \note  STM32F4: a transfer whose last phase is a read ends by the NACK of the master (STOPF
 *        is not set after a NACK), a transfer whose last phase is a write ends by STOP.
 */
typedef struct
{
    i2c_SlaveAddr_t MatchedAddr;    /**< Own address of the last address match
                                         (\ref I2C_SLAVE_ADDR_GENERAL_CALL for the general call) */
    i2c_DataCnt_t   RxCnt;          /**< Bytes received into RxData (last write phase)          */
    i2c_DataCnt_t   TxCnt;          /**< Bytes transmitted from TxData (last read phase)        */
    i2c_FlagState_t RxBeyondBuffer; /**< Master wrote more than RxSize bytes - extra bytes were
                                         acknowledged and discarded                              */
    i2c_FlagState_t TxBeyondBuffer; /**< Master read more than TxSize bytes - FillByte was sent  */
}   i2c_SlaveResult_t;


/** \brief Transfer complete callback (STOP condition requested after the last byte) */
typedef void ( i2c_XferCallback_t )( void );

/** \brief Data transfer error callback, error identification is given as parameter */
typedef void ( i2c_XferErrCallback_t )( i2c_XferErrorId_t errorId );

/**
 * \brief Slave address match callback - called before the data of the phase are moved. I2C v1
 *        releases SCL on the address match, the clock is stretched by the data phase (transmit:
 *        until the first byte is written, receive: after the second byte). I2c_Set_SlaveBuffer()
 *        called here applies to the starting phase.
 */
typedef void ( i2c_SlaveAddrCallback_t )( i2c_SlaveDir_t slaveDir, i2c_SlaveAddr_t matchedAddr );

/** \brief Slave transfer complete callback (end of the transfer), result is given as parameter */
typedef void ( i2c_SlaveXferCallback_t )( const i2c_SlaveResult_t * const slaveResult );


/**
 * \brief Data handling configuration (common for DMA, ISR and POLL mode)
 *
 * Callback events (equal in all modes):
 * - XferCompleteCallback:      master - all bytes of the request were transferred and STOP
 *                              condition was requested
 * - ErrorCallback:             transfer was terminated by an error (\ref i2c_XferErrorId_t),
 *                              a slave keeps listening
 * - SlaveAddrCallback:         slave - own address matched, direction of the phase is given
 * - SlaveXferCompleteCallback: slave - the transfer ended (STOP condition, or the NACK of the
 *                              master after a read phase), the result is given
 *
 * Unused callback shall be set to I2C_NULL_PTR. DMA streams / priorities are used only in
 * I2C_XFER_MODE_DMA (TxDma / RxDma are items of the lists \ref i2c_TxDma_t / \ref i2c_RxDma_t of the
 * configured I2C peripheral, I2C_TX_DMA_UNUSED / I2C_RX_DMA_UNUSED in other modes), IrqPriority is
 * used in DMA and ISR mode (event and error interrupt).
 */
typedef struct
{
    i2c_XferMode_t           XferMode;                  /**< Data transfer mode (NONE / DMA / ISR / POLL)     */
    i2c_TxDma_t              TxDma;                     /**< DMA stream (transmission in DMA mode)            */
    i2c_DmaPriority_t        TxDmaPriority;             /**< DMA stream priority (transmission in DMA mode)   */
    i2c_RxDma_t              RxDma;                     /**< DMA stream (reception in DMA mode)               */
    i2c_DmaPriority_t        RxDmaPriority;             /**< DMA stream priority (reception in DMA mode)      */
    i2c_IrqPrio_t            IrqPriority;               /**< I2C interrupts priority (DMA / ISR mode)         */
    i2c_XferCallback_t      *XferCompleteCallback;      /**< Transfer complete. I2C_NULL_PTR if not used.     */
    i2c_XferErrCallback_t   *ErrorCallback;             /**< Transfer error. I2C_NULL_PTR if not used.        */
    i2c_SlaveAddrCallback_t *SlaveAddrCallback;         /**< Slave address match. I2C_NULL_PTR if not used.   */
    i2c_SlaveXferCallback_t *SlaveXferCompleteCallback; /**< Slave transfer end. I2C_NULL_PTR if not used.    */
}   i2c_DataConfig_t;


/**
 * \brief Buffers of the slave given by the application
 *
 * - RxData / RxSize: bytes written by the master (every write phase starts at RxData[ 0 ]);
 *                    further bytes are acknowledged and discarded
 * - TxData / TxSize: bytes read by the master (every read phase starts at TxData[ 0 ]);
 *                    further bytes are answered with FillByte of \ref i2c_SlaveConfig_t
 *
 * \note  Buffers are not copied - they must stay valid while the slave listens.
 */
typedef struct
{
    i2c_Data_t       *RxData; /**< Buffer for received bytes. May be I2C_NULL_PTR if RxSize = 0    */
    i2c_DataCnt_t     RxSize; /**< Size of RxData                                                 */
    const i2c_Data_t *TxData; /**< Bytes to be transmitted. May be I2C_NULL_PTR if TxSize = 0     */
    i2c_DataCnt_t     TxSize; /**< Count of bytes in TxData                                       */
}   i2c_SlaveBuffer_t;


/**
 * \brief Slave configuration (used with \ref I2C_ROLE_SLAVE)
 *
 * Own address 1 is mandatory, a 7-bit own address must not be a reserved address
 * (0x00 - 0x07, 0x78 - 0x7F). Own address 2 is a 7-bit address, STM32F4 compares all its bits
 * (OwnAddr2Mask must be \ref I2C_OWN_ADDR2_MASK_NONE).
 */
typedef struct
{
    i2c_SlaveAddr_t      OwnAddr;       /**< Own address 1 (not shifted, without R/W bit)           */
    i2c_AddrMode_t       OwnAddrMode;   /**< Own address 1 is 7-bit or 10-bit                       */
    i2c_FunctionState_t  OwnAddr2State; /**< Own address 2 is answered                              */
    i2c_SlaveAddr_t      OwnAddr2;      /**< Own address 2 (7-bit, not shifted)                     */
    i2c_OwnAddr2Mask_t   OwnAddr2Mask;  /**< Bits of own address 2 which are not compared           */
    i2c_FunctionState_t  GeneralCall;   /**< General call address (0x00) is answered                */
    i2c_ClockStretch_t   ClockStretch;  /**< Clock stretching of the slave                          */
    i2c_Data_t           FillByte;      /**< Byte sent when the master reads beyond TxSize          */
}   i2c_SlaveConfig_t;


/**
 * \brief Master transfer request
 *
 * - TxSize > 0, RxSize = 0: write TxSize bytes
 * - TxSize = 0, RxSize > 0: read RxSize bytes
 * - TxSize > 0, RxSize > 0: write TxSize bytes, repeated START, read RxSize bytes
 *                           (e.g. register address followed by register data)
 * - TxSize = 0, RxSize = 0: address only (slave presence check, NACK error if not present)
 *
 * \note  Buffers are not copied - they must stay valid until the end of the transfer.
 */
typedef struct
{
    i2c_SlaveAddr_t   SlaveAddr; /**< Slave address (not shifted, see \ref i2c_AddrMode_t)     */
    const i2c_Data_t *TxData;    /**< Data to be written. May be I2C_NULL_PTR if TxSize = 0    */
    i2c_DataCnt_t     TxSize;    /**< Count of bytes to be written                             */
    i2c_Data_t       *RxData;    /**< Buffer for read data. May be I2C_NULL_PTR if RxSize = 0  */
    i2c_DataCnt_t     RxSize;    /**< Count of bytes to be read                                */
}   i2c_XferRequest_t;


/** \brief I2C peripheral configuration structure */
typedef struct
{
    i2c_PeriphId_t           PeriphId;      /**< I2C peripheral identification                                  */
    i2c_ClkSrc_t             ClkSrc;        /**< I2C clock source (PCLK1 only)                                  */
    i2c_FreqHz_t             BusFreq;       /**< Required SCL frequency in Hz (1 - 400 kHz). Mode is derived:
                                                 up to 100 kHz Standard, up to 400 kHz Fast.
                                                 Slave: bus speed of the master (data setup / hold timing)     */
    i2c_AnalogFilter_t       AnalogFilter;  /**< Analog noise filter state                                      */
    i2c_DigitalFilter_t      DigitalFilter; /**< Digital noise filter length                                    */
    i2c_AddrMode_t           AddrMode;      /**< Master addressing mode                                         */
    i2c_Role_t               Role;          /**< Master or slave                                                */
    i2c_SlaveConfig_t        SlaveConfig;   /**< Own addresses and behavior of the slave (\ref I2C_ROLE_SLAVE)  */

    const i2c_DataConfig_t  *DataConfig;    /**< Data handling configuration (copied). I2C_NULL_PTR - data
                                                 handling is not initialized                                   */

    i2c_SclPin_t             SclPin;        /**< SCL pin of PeriphId (I2C_SCL_PIN_UNUSED - not configured)      */
    i2c_SdaPin_t             SdaPin;        /**< SDA pin of PeriphId (I2C_SDA_PIN_UNUSED - not configured)      */
    i2c_PinPull_t            PinPull;       /**< Pull resistor of SCL and SDA pins                              */
}   i2c_Config_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */

#ifdef __cplusplus
}
#endif

#endif /* I2C_I2C_TYPES_H */
