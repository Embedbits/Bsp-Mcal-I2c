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
 * \note STM32L4 / STM32L4+ family: configuration structures and type names are common
 *       for all families, enumerations with hardware specific values (peripherals,
 *       clock sources, pins, DMA) follow STM32L4 I2C. Pins are generated from the
 *       STM32CubeMX GPIO modes database, every pin is active on exactly the CMSIS
 *       device lines whose package or die has the pin.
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

/** Maximum bus frequency in Hz (Fast-mode Plus) */
#define I2C_BUS_FREQ_MAX_HZ                 ( 1000000u )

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

/** Mask of one field (5 bits) in encoded pin / DMA channel value */
#define I2C_BIT_MASK_FIELD                  ( 0x1Fu )

/** I2C peripheral identification bit offset in encoded DMA channel value */
#define I2C_DMA_BIT_MASK_PERIPH_BIT_OFFSET  ( 15u )

/** DMA peripheral identification bit offset in encoded DMA channel value */
#define I2C_DMA_BIT_MASK_DMA_BIT_OFFSET     ( 10u )

/** DMA channel identification bit offset in encoded DMA channel value */
#define I2C_DMA_BIT_MASK_CHANNEL_BIT_OFFSET ( 5u )

/** Request selection (DMA_CSELR value, 0 with DMAMUX1) bit offset in encoded DMA channel value */
#define I2C_DMA_BIT_MASK_CSELR_BIT_OFFSET   ( 0u )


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
 * \brief Encodes DMA channel (I2C peripheral, DMA peripheral, channel, request selection) into single
 *        value of \ref i2c_DmaCode_t
 *
 * The macro defines the values of the DMA channel lists \ref i2c_TxDma_t and \ref i2c_RxDma_t, e.g. the
 * I2C1 transmit request on DMA1 channel 6 (request selection 3) is \ref I2C_TX_DMA_I2C1_DMA1_CHANNEL6:
 * I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 3u )
 */
#define I2C_DMA_ENCODE( PERIPH_ID, DMA_ID, CHANNEL_ID, CSELR )   ( (i2c_DmaCode_t)( ( (uint32_t)(PERIPH_ID)  << I2C_DMA_BIT_MASK_PERIPH_BIT_OFFSET  ) | \
                                                                                    ( (uint32_t)(DMA_ID)     << I2C_DMA_BIT_MASK_DMA_BIT_OFFSET     ) | \
                                                                                    ( (uint32_t)(CHANNEL_ID) << I2C_DMA_BIT_MASK_CHANNEL_BIT_OFFSET ) | \
                                                                                    ( (uint32_t)(CSELR)      << I2C_DMA_BIT_MASK_CSELR_BIT_OFFSET   )   ) )

/** DMA channel is not configured by the module (value of the *_DMA_UNUSED items of the DMA channel lists) */
#define I2C_DMA_CODE_UNUSED                 I2C_DMA_ENCODE( I2C_PERIPH_CNT, I2C_DMA_PERIPH_CNT, I2C_DMA_CHANNEL_CNT, 0u )

/** Extract I2C peripheral ID from encoded DMA channel value */
#define I2C_DMA_BIT_MASK_DECODE_PERIPH( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_PERIPH_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract DMA peripheral ID from encoded DMA channel value */
#define I2C_DMA_BIT_MASK_DECODE_DMA( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_DMA_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract DMA channel ID from encoded DMA channel value */
#define I2C_DMA_BIT_MASK_DECODE_CHANNEL( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_CHANNEL_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

/** Extract request selection (DMA_CSELR value, 0 with DMAMUX1) from encoded DMA channel value */
#define I2C_DMA_BIT_MASK_DECODE_CSELR( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> I2C_DMA_BIT_MASK_CSELR_BIT_OFFSET ) & I2C_BIT_MASK_FIELD )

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
#ifdef I2C4
    I2C_PERIPH_4,      /**< I2C peripheral 4 ID */
#endif
    I2C_PERIPH_CNT     /**< Count of I2C peripherals */
}   i2c_PeriphId_t;


/** \brief I2C kernel clock (I2CCLK) source */
typedef enum
{
    I2C_CLK_SRC_PCLK = 0u, /**< APB1 clock (PCLK1)                                               */
    I2C_CLK_SRC_SYSCLK,    /**< System clock (SYSCLK)                                            */
    I2C_CLK_SRC_HSI,       /**< 16 MHz High Speed Internal oscillator (HSI16) - up to Fast-mode
                                (Fast-mode Plus needs I2CCLK >= 20 MHz, device errata)          */
    I2C_CLK_SRC_CNT        /**< Count of clock sources                                            */
}   i2c_ClkSrc_t;


/** \brief Analog noise filter state (filter suppresses spikes shorter than 50 ns) */
typedef enum
{
    I2C_ANALOG_FILTER_ENABLED = 0u, /**< Analog noise filter enabled  */
    I2C_ANALOG_FILTER_DISABLED,     /**< Analog noise filter disabled */
    I2C_ANALOG_FILTER_CNT           /**< Count of options             */
}   i2c_AnalogFilter_t;


/** \brief Digital noise filter - spikes shorter than the given count of I2CCLK periods are suppressed */
typedef enum
{
    I2C_DIGITAL_FILTER_OFF = 0u, /**< Digital noise filter disabled        */
    I2C_DIGITAL_FILTER_1,        /**< Filter capability up to 1 tI2CCLK    */
    I2C_DIGITAL_FILTER_2,        /**< Filter capability up to 2 tI2CCLK    */
    I2C_DIGITAL_FILTER_3,        /**< Filter capability up to 3 tI2CCLK    */
    I2C_DIGITAL_FILTER_4,        /**< Filter capability up to 4 tI2CCLK    */
    I2C_DIGITAL_FILTER_5,        /**< Filter capability up to 5 tI2CCLK    */
    I2C_DIGITAL_FILTER_6,        /**< Filter capability up to 6 tI2CCLK    */
    I2C_DIGITAL_FILTER_7,        /**< Filter capability up to 7 tI2CCLK    */
    I2C_DIGITAL_FILTER_8,        /**< Filter capability up to 8 tI2CCLK    */
    I2C_DIGITAL_FILTER_9,        /**< Filter capability up to 9 tI2CCLK    */
    I2C_DIGITAL_FILTER_10,       /**< Filter capability up to 10 tI2CCLK   */
    I2C_DIGITAL_FILTER_11,       /**< Filter capability up to 11 tI2CCLK   */
    I2C_DIGITAL_FILTER_12,       /**< Filter capability up to 12 tI2CCLK   */
    I2C_DIGITAL_FILTER_13,       /**< Filter capability up to 13 tI2CCLK   */
    I2C_DIGITAL_FILTER_14,       /**< Filter capability up to 14 tI2CCLK   */
    I2C_DIGITAL_FILTER_15,       /**< Filter capability up to 15 tI2CCLK   */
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


/** \brief Mask of own address 2 - masked bits of the address are not compared (OA2MSK) */
typedef enum
{
    I2C_OWN_ADDR2_MASK_NONE = 0u, /**< All bits of own address 2 are compared                   */
    I2C_OWN_ADDR2_MASK_1BIT,      /**< Address bit 0 is not compared                            */
    I2C_OWN_ADDR2_MASK_2BIT,      /**< Address bits 1:0 are not compared                        */
    I2C_OWN_ADDR2_MASK_3BIT,      /**< Address bits 2:0 are not compared                        */
    I2C_OWN_ADDR2_MASK_4BIT,      /**< Address bits 3:0 are not compared                        */
    I2C_OWN_ADDR2_MASK_5BIT,      /**< Address bits 4:0 are not compared                        */
    I2C_OWN_ADDR2_MASK_6BIT,      /**< Address bits 5:0 are not compared                        */
    I2C_OWN_ADDR2_MASK_7BIT,      /**< No bit is compared - every not reserved address matches  */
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


/** \brief List of SCL pins available for I2C peripherals (generated from the STM32CubeMX database) */
typedef enum
{
#if defined(STM32L412xx) || \
    defined(STM32L422xx) || \
    defined(STM32L431xx) || \
    defined(STM32L432xx) || \
    defined(STM32L433xx) || \
    defined(STM32L442xx) || \
    defined(STM32L443xx) || \
    defined(STM32L451xx) || \
    defined(STM32L452xx) || \
    defined(STM32L462xx)
    I2C_SCL_PIN_I2C1_PA9       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_A   , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_4   ), /**< I2C1 SCL pin connected to PA9   */
#endif
    I2C_SCL_PIN_I2C1_PB6       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_B   , GPIO_PIN_ID_6  , GPIO_ALT_FUNC_4   ), /**< I2C1 SCL pin connected to PB6   */
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    I2C_SCL_PIN_I2C1_PB8       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_B   , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_4   ), /**< I2C1 SCL pin connected to PB8   */
#endif
#if defined(STM32L471xx) || \
    defined(STM32L476xx) || \
    defined(STM32L485xx) || \
    defined(STM32L486xx) || \
    defined(STM32L496xx) || \
    defined(STM32L4A6xx) || \
    defined(STM32L4P5xx) || \
    defined(STM32L4Q5xx) || \
    defined(STM32L4R5xx) || \
    defined(STM32L4R7xx) || \
    defined(STM32L4S5xx) || \
    defined(STM32L4S7xx)
    I2C_SCL_PIN_I2C1_PG14      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_G   , GPIO_PIN_ID_14 , GPIO_ALT_FUNC_4   ), /**< I2C1 SCL pin connected to PG14  */
#endif

#if defined(I2C2)
    I2C_SCL_PIN_I2C2_PB10      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_B   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_4   ), /**< I2C2 SCL pin connected to PB10  */
    I2C_SCL_PIN_I2C2_PB13      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_B   , GPIO_PIN_ID_13 , GPIO_ALT_FUNC_4   ), /**< I2C2 SCL pin connected to PB13  */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    I2C_SCL_PIN_I2C2_PF1       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_F   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_4   ), /**< I2C2 SCL pin connected to PF1   */
#endif
#if defined(STM32L496xx) || \
    defined(STM32L4A6xx) || \
    defined(STM32L4P5xx) || \
    defined(STM32L4Q5xx) || \
    defined(STM32L4R5xx) || \
    defined(STM32L4R7xx) || \
    defined(STM32L4R9xx) || \
    defined(STM32L4S5xx) || \
    defined(STM32L4S7xx) || \
    defined(STM32L4S9xx)
    I2C_SCL_PIN_I2C2_PH4       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_H   , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_4   ), /**< I2C2 SCL pin connected to PH4   */
#endif
#endif /* I2C2 */

#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    I2C_SCL_PIN_I2C3_PA7       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_A   , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_4   ), /**< I2C3 SCL pin connected to PA7   */
#endif
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    I2C_SCL_PIN_I2C3_PC0       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_C   , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_4   ), /**< I2C3 SCL pin connected to PC0   */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    I2C_SCL_PIN_I2C3_PG7       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_G   , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_4   ), /**< I2C3 SCL pin connected to PG7   */
#endif
#if defined(STM32L496xx) || \
    defined(STM32L4A6xx) || \
    defined(STM32L4P5xx) || \
    defined(STM32L4Q5xx) || \
    defined(STM32L4R5xx) || \
    defined(STM32L4R7xx) || \
    defined(STM32L4S5xx) || \
    defined(STM32L4S7xx)
    I2C_SCL_PIN_I2C3_PH7       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_H   , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_4   ), /**< I2C3 SCL pin connected to PH7   */
#endif

#if defined(I2C4)
    I2C_SCL_PIN_I2C4_PB6       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_B   , GPIO_PIN_ID_6  , GPIO_ALT_FUNC_5   ), /**< I2C4 SCL pin connected to PB6   */
    I2C_SCL_PIN_I2C4_PB10      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_B   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_3   ), /**< I2C4 SCL pin connected to PB10  */
#if defined(STM32L451xx) || \
    defined(STM32L452xx) || \
    defined(STM32L462xx) || \
    defined(STM32L496xx) || \
    defined(STM32L4A6xx)
    I2C_SCL_PIN_I2C4_PC0       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_C   , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_2   ), /**< I2C4 SCL pin connected to PC0   */
#endif
    I2C_SCL_PIN_I2C4_PD12      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_D   , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_4   ), /**< I2C4 SCL pin connected to PD12  */
#if !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx)
    I2C_SCL_PIN_I2C4_PF14      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_F   , GPIO_PIN_ID_14 , GPIO_ALT_FUNC_4   ), /**< I2C4 SCL pin connected to PF14  */
#endif
#endif /* I2C4 */

    I2C_SCL_PIN_UNUSED         = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_CNT, GPIO_PORT_CNT, GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT )  /**< Pin is not configured by the module */
}   i2c_SclPin_t;


/** \brief List of SDA pins available for I2C peripherals (generated from the STM32CubeMX database) */
typedef enum
{
#if defined(STM32L412xx) || \
    defined(STM32L422xx) || \
    defined(STM32L431xx) || \
    defined(STM32L432xx) || \
    defined(STM32L433xx) || \
    defined(STM32L442xx) || \
    defined(STM32L443xx) || \
    defined(STM32L451xx) || \
    defined(STM32L452xx) || \
    defined(STM32L462xx)
    I2C_SDA_PIN_I2C1_PA10      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_A   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_4   ), /**< I2C1 SDA pin connected to PA10  */
#endif
    I2C_SDA_PIN_I2C1_PB7       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_B   , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_4   ), /**< I2C1 SDA pin connected to PB7   */
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    I2C_SDA_PIN_I2C1_PB9       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_B   , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_4   ), /**< I2C1 SDA pin connected to PB9   */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx)
    I2C_SDA_PIN_I2C1_PG13      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_1  , GPIO_PORT_G   , GPIO_PIN_ID_13 , GPIO_ALT_FUNC_4   ), /**< I2C1 SDA pin connected to PG13  */
#endif

#if defined(I2C2)
    I2C_SDA_PIN_I2C2_PB11      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_B   , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PB11  */
    I2C_SDA_PIN_I2C2_PB14      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_B   , GPIO_PIN_ID_14 , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PB14  */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    I2C_SDA_PIN_I2C2_PF0       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_F   , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PF0   */
#endif
#if defined(STM32L496xx) || \
    defined(STM32L4A6xx) || \
    defined(STM32L4P5xx) || \
    defined(STM32L4Q5xx) || \
    defined(STM32L4R5xx) || \
    defined(STM32L4R7xx) || \
    defined(STM32L4R9xx) || \
    defined(STM32L4S5xx) || \
    defined(STM32L4S7xx) || \
    defined(STM32L4S9xx)
    I2C_SDA_PIN_I2C2_PH5       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_2  , GPIO_PORT_H   , GPIO_PIN_ID_5  , GPIO_ALT_FUNC_4   ), /**< I2C2 SDA pin connected to PH5   */
#endif
#endif /* I2C2 */

#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    I2C_SDA_PIN_I2C3_PB4       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_B   , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_4   ), /**< I2C3 SDA pin connected to PB4   */
#endif
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    I2C_SDA_PIN_I2C3_PC1       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_C   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_4   ), /**< I2C3 SDA pin connected to PC1   */
#endif
#if defined(STM32L496xx) || \
    defined(STM32L4A6xx) || \
    defined(STM32L4P5xx) || \
    defined(STM32L4Q5xx) || \
    defined(STM32L4R5xx) || \
    defined(STM32L4R7xx) || \
    defined(STM32L4R9xx) || \
    defined(STM32L4S5xx) || \
    defined(STM32L4S7xx) || \
    defined(STM32L4S9xx)
    I2C_SDA_PIN_I2C3_PC9       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_C   , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_6   ), /**< I2C3 SDA pin connected to PC9   */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    I2C_SDA_PIN_I2C3_PG8       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_G   , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_4   ), /**< I2C3 SDA pin connected to PG8   */
#endif
#if defined(STM32L496xx) || \
    defined(STM32L4A6xx) || \
    defined(STM32L4P5xx) || \
    defined(STM32L4Q5xx) || \
    defined(STM32L4R5xx) || \
    defined(STM32L4R7xx) || \
    defined(STM32L4R9xx) || \
    defined(STM32L4S5xx) || \
    defined(STM32L4S7xx) || \
    defined(STM32L4S9xx)
    I2C_SDA_PIN_I2C3_PH8       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_3  , GPIO_PORT_H   , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_4   ), /**< I2C3 SDA pin connected to PH8   */
#endif

#if defined(I2C4)
    I2C_SDA_PIN_I2C4_PB7       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_B   , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_5   ), /**< I2C4 SDA pin connected to PB7   */
    I2C_SDA_PIN_I2C4_PB11      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_B   , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_3   ), /**< I2C4 SDA pin connected to PB11  */
#if defined(STM32L451xx) || \
    defined(STM32L452xx) || \
    defined(STM32L462xx) || \
    defined(STM32L496xx) || \
    defined(STM32L4A6xx)
    I2C_SDA_PIN_I2C4_PC1       = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_C   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_2   ), /**< I2C4 SDA pin connected to PC1   */
#endif
    I2C_SDA_PIN_I2C4_PD13      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_D   , GPIO_PIN_ID_13 , GPIO_ALT_FUNC_4   ), /**< I2C4 SDA pin connected to PD13  */
#if !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx)
    I2C_SDA_PIN_I2C4_PF15      = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_4  , GPIO_PORT_F   , GPIO_PIN_ID_15 , GPIO_ALT_FUNC_4   ), /**< I2C4 SDA pin connected to PF15  */
#endif
#endif /* I2C4 */

    I2C_SDA_PIN_UNUSED         = I2C_PIN_BIT_MASK_ENCODE( I2C_PERIPH_CNT, GPIO_PORT_CNT, GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT )  /**< Pin is not configured by the module */
}   i2c_SdaPin_t;


/** \brief Encoded DMA channel (value of \ref i2c_TxDma_t or \ref i2c_RxDma_t) */
typedef uint32_t i2c_DmaCode_t;


/** DMA peripherals enumeration list
 *
 * \note The DMA channels usable by the I2C peripherals are given by the lists \ref i2c_TxDma_t and
 *       \ref i2c_RxDma_t. */
typedef enum
{
    I2C_DMA_PERIPH_1 = DMA_PERIPH_1, /**< DMA peripheral 1 identification */
#if defined(DMA2)
    I2C_DMA_PERIPH_2 = DMA_PERIPH_2, /**< DMA peripheral 2 identification */
#endif
    I2C_DMA_PERIPH_CNT               /**< Count of DMA peripherals        */
}   i2c_DmaPeriphId_t;


/**
 * \brief Enumeration of available channels of DMA peripheral
 *
 * STM32L4 without DMAMUX1: the channel has to be one of the channels connected to the I2C request
 * (DMA request mapping of the reference manual, e.g. I2C1_TX: DMA1 channel 6 or DMA2 channel 7),
 * STM32L4+ routes the request to any channel. The channels usable by the I2C peripherals are given
 * by the lists \ref i2c_TxDma_t and \ref i2c_RxDma_t.
 */
typedef enum
{
    I2C_DMA_CHANNEL_1 = DMA_CHANNEL_1, /**< DMA channel 1 */
    I2C_DMA_CHANNEL_2 = DMA_CHANNEL_2, /**< DMA channel 2 */
    I2C_DMA_CHANNEL_3 = DMA_CHANNEL_3, /**< DMA channel 3 */
    I2C_DMA_CHANNEL_4 = DMA_CHANNEL_4, /**< DMA channel 4 */
    I2C_DMA_CHANNEL_5 = DMA_CHANNEL_5, /**< DMA channel 5 */
    I2C_DMA_CHANNEL_6 = DMA_CHANNEL_6, /**< DMA channel 6 */
#if defined(DMA1_Channel7)
    I2C_DMA_CHANNEL_7 = DMA_CHANNEL_7, /**< DMA channel 7 */
#endif
#if defined(DMA1_Channel8)
    I2C_DMA_CHANNEL_8 = DMA_CHANNEL_8, /**< DMA channel 8 */
#endif
    I2C_DMA_CHANNEL_CNT                /**< Count of DMA channels */
}   i2c_DmaChannelId_t;


/**
 * \brief List of DMA channels able to serve the I2C TX request of the peripherals (STM32CubeMX database / reference
 *        manual DMA request mapping, the request selection (DMA_CSELR) of the channel is part of the value;
 *        STM32L4+ devices with DMAMUX1 route the request to every channel of DMA1 / DMA2)
 */
typedef enum
{
#if !defined(DMAMUX1)
    I2C_TX_DMA_I2C1_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 3u ), /**< I2C1 TX request on DMA1 channel 6 (request selection 3) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 5u ), /**< I2C1 TX request on DMA2 channel 7 (request selection 5) */
#else
    I2C_TX_DMA_I2C1_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C1 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C1 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C1 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C1 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C1 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C1 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C1 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C1 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C1 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C1 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C1 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C1 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C1 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C1_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C1 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if defined(I2C2)
#if !defined(DMAMUX1)
    I2C_TX_DMA_I2C2_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 3u ), /**< I2C2 TX request on DMA1 channel 4 (request selection 3) */
#else
    I2C_TX_DMA_I2C2_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C2 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C2 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C2 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C2 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C2 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C2 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C2 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C2 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C2 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C2 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C2 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C2 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C2 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C2_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C2 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* I2C2 */
#if !defined(DMAMUX1)
    I2C_TX_DMA_I2C3_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 3u ), /**< I2C3 TX request on DMA1 channel 2 (request selection 3) */
#else
    I2C_TX_DMA_I2C3_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C3 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C3 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C3 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C3 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C3 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C3 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C3 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C3 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C3 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C3 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C3 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C3 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C3 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C3_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C3 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if defined(I2C4)
#if !defined(DMAMUX1)
    I2C_TX_DMA_I2C4_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C4 TX request on DMA2 channel 2 (request selection 0) */
#else
    I2C_TX_DMA_I2C4_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C4 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C4 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C4 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C4 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C4 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C4 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C4 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C4 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C4 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C4 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C4 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C4 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C4 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_TX_DMA_I2C4_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C4 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* I2C4 */
    I2C_TX_DMA_UNUSED                  = I2C_DMA_CODE_UNUSED  /**< DMA channel is not selected */
}   i2c_TxDma_t;


/**
 * \brief List of DMA channels able to serve the I2C RX request of the peripherals (STM32CubeMX database / reference
 *        manual DMA request mapping, the request selection (DMA_CSELR) of the channel is part of the value;
 *        STM32L4+ devices with DMAMUX1 route the request to every channel of DMA1 / DMA2)
 */
typedef enum
{
#if !defined(DMAMUX1)
    I2C_RX_DMA_I2C1_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 3u ), /**< I2C1 RX request on DMA1 channel 7 (request selection 3) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 5u ), /**< I2C1 RX request on DMA2 channel 6 (request selection 5) */
#else
    I2C_RX_DMA_I2C1_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C1 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C1 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C1 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C1 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C1 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C1 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C1 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C1 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C1 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C1 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C1 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C1 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C1 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C1_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_1, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C1 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if defined(I2C2)
#if !defined(DMAMUX1)
    I2C_RX_DMA_I2C2_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 3u ), /**< I2C2 RX request on DMA1 channel 5 (request selection 3) */
#else
    I2C_RX_DMA_I2C2_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C2 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C2 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C2 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C2 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C2 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C2 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C2 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C2 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C2 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C2 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C2 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C2 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C2 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C2_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_2, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C2 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* I2C2 */
#if !defined(DMAMUX1)
    I2C_RX_DMA_I2C3_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 3u ), /**< I2C3 RX request on DMA1 channel 3 (request selection 3) */
#else
    I2C_RX_DMA_I2C3_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C3 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C3 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C3 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C3 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C3 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C3 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C3 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C3 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C3 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C3 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C3 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C3 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C3 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C3_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_3, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C3 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if defined(I2C4)
#if !defined(DMAMUX1)
    I2C_RX_DMA_I2C4_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C4 RX request on DMA2 channel 1 (request selection 0) */
#else
    I2C_RX_DMA_I2C4_DMA1_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_1, 0u ), /**< I2C4 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA1_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_2, 0u ), /**< I2C4 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA1_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_3, 0u ), /**< I2C4 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA1_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_4, 0u ), /**< I2C4 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA1_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_5, 0u ), /**< I2C4 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA1_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_6, 0u ), /**< I2C4 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA1_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_1, I2C_DMA_CHANNEL_7, 0u ), /**< I2C4 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA2_CHANNEL1      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_1, 0u ), /**< I2C4 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA2_CHANNEL2      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_2, 0u ), /**< I2C4 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA2_CHANNEL3      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_3, 0u ), /**< I2C4 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA2_CHANNEL4      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_4, 0u ), /**< I2C4 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA2_CHANNEL5      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_5, 0u ), /**< I2C4 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA2_CHANNEL6      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_6, 0u ), /**< I2C4 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    I2C_RX_DMA_I2C4_DMA2_CHANNEL7      = I2C_DMA_ENCODE( I2C_PERIPH_4, I2C_DMA_PERIPH_2, I2C_DMA_CHANNEL_7, 0u ), /**< I2C4 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* I2C4 */
    I2C_RX_DMA_UNUSED                  = I2C_DMA_CODE_UNUSED  /**< DMA channel is not selected */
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
 * - DMA:  DMA channels (bus events and errors from I2C interrupts)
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


/** \brief List of data transfer errors reported through \ref i2c_XferErrCallback_t */
typedef enum
{
    I2C_XFER_ERROR_NONE = 0u,           /**< No error (last transfer finished successfully)         */
    I2C_XFER_ERROR_NACK,                /**< Slave did not acknowledge address or data byte (NACKF) */
    I2C_XFER_ERROR_BUS,                 /**< Transfer sequencing failed, bus error of the slave (BERR is not
                                             reported by the master - spurious, STM32G4 device errata)  */
    I2C_XFER_ERROR_ARBITRATION_LOST,    /**< Arbitration lost to another master (ARLO)              */
    I2C_XFER_ERROR_DMA_TRANSFER,        /**< DMA transfer error (bus error during transfer)         */
    I2C_XFER_ERROR_DMA_CONFIG,          /**< DMA configuration error - not reported by STM32L4      */
    I2C_XFER_ERROR_DMA_CONFIG_UPDATE,   /**< DMA configuration update error - not reported by STM32L4 */
    I2C_XFER_ERROR_DMA_TRIGGER_OVERRUN, /**< DMA trigger overrun - not reported by STM32L4          */
    I2C_XFER_ERROR_OVERRUN,             /**< Slave overrun / underrun - clock stretching disabled
                                             and a byte was not handled in time (OVR)               */
    I2C_XFER_ERROR_CNT                  /**< Count of data transfer errors                          */
}   i2c_XferErrorId_t;


/**
 * \brief Result of a slave transfer (from the first address match to the STOP condition)
 *
 * The counts belong to the last phase of each direction - a register access (write of the
 * register address, repeated START, read of the register data) reports both.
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


/** \brief Transfer complete callback (STOP condition sent after the last byte) */
typedef void ( i2c_XferCallback_t )( void );

/** \brief Data transfer error callback, error identification is given as parameter */
typedef void ( i2c_XferErrCallback_t )( i2c_XferErrorId_t errorId );

/**
 * \brief Slave address match callback - called with SCL stretched before the data of the phase
 *        are moved. I2c_Set_SlaveBuffer() called here applies to the starting phase.
 */
typedef void ( i2c_SlaveAddrCallback_t )( i2c_SlaveDir_t slaveDir, i2c_SlaveAddr_t matchedAddr );

/** \brief Slave transfer complete callback (STOP condition detected), result is given as parameter */
typedef void ( i2c_SlaveXferCallback_t )( const i2c_SlaveResult_t * const slaveResult );


/**
 * \brief Data handling configuration (common for DMA, ISR and POLL mode)
 *
 * Callback events (equal in all modes):
 * - XferCompleteCallback:      master - all bytes of the request were transferred and STOP
 *                              condition was sent
 * - ErrorCallback:             transfer was terminated by an error (\ref i2c_XferErrorId_t),
 *                              a slave keeps listening
 * - SlaveAddrCallback:         slave - own address matched, direction of the phase is given
 * - SlaveXferCompleteCallback: slave - STOP condition ended the transfer, the result is given
 *
 * Unused callback shall be set to I2C_NULL_PTR. DMA channels / priorities are used only in
 * I2C_XFER_MODE_DMA (TxDma / RxDma are items of the lists \ref i2c_TxDma_t / \ref i2c_RxDma_t of the
 * configured I2C peripheral - channels of the STM32L4 request mapping, any DMA1 / DMA2 channel
 * through DMAMUX1 on STM32L4+; I2C_TX_DMA_UNUSED / I2C_RX_DMA_UNUSED in other modes; transmit and
 * receive channel must differ), IrqPriority is used in DMA and ISR mode (event and error interrupt).
 */
typedef struct
{
    i2c_XferMode_t           XferMode;                  /**< Data transfer mode (NONE / DMA / ISR / POLL)     */
    i2c_TxDma_t              TxDma;                     /**< DMA channel (transmission in DMA mode)           */
    i2c_DmaPriority_t        TxDmaPriority;             /**< DMA channel priority (transmission in DMA mode)  */
    i2c_RxDma_t              RxDma;                     /**< DMA channel (reception in DMA mode)              */
    i2c_DmaPriority_t        RxDmaPriority;             /**< DMA channel priority (reception in DMA mode)     */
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
 * (0x00 - 0x07, 0x78 - 0x7F). Own address 2 is a 7-bit address, its mask selects the bits
 * which are not compared.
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
    i2c_ClkSrc_t             ClkSrc;        /**< I2C kernel clock source                                        */
    i2c_FreqHz_t             BusFreq;       /**< Required SCL frequency in Hz (1 - 1 MHz). Mode is derived:
                                                 up to 100 kHz Standard, 400 kHz Fast, 1 MHz Fast-mode Plus.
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
