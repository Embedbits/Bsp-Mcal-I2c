/**
 * \author Mr.Nobody
 * \file I2c_Dma.c
 * \ingroup I2c
 * \brief I2c module DMA data transfer handler
 *
 * I2C_XFER_MODE_DMA - data bytes are moved between the request buffers and I2C data registers
 * by two DMA1 streams (8-bit, normal mode, stream connected to the I2C request by its channel
 * selection):
 * - Transmission: memory -> TXDR, TxSize bytes (requested by TXIS)
 * - Reception:    RXDR -> memory, RxSize bytes (requested by RXNE)
 *
 * Both channels are armed at the transfer start. Transfer sequencing (reload, repeated START,
 * NACK, STOP) and bus errors are processed by the I2C interrupt (I2c_Isr.c -> I2c.c), DMA
 * interrupts report DMA transfer errors and the transfer complete of a slave phase. At the end of
 * a successful transfer all bytes must have been moved by the channels (I2c_Dma_Check_Done).
 *
 * Slave: the address match arms the stream of the direction with the buffer of the slave
 * (I2c_Dma_SlavePhase), the end of the phase takes the count of moved bytes from the stream
 * (I2c_Dma_SlavePhaseEnd). The streams work in direct mode (8-bit peripheral and memory size, no
 * FIFO), so the count is the block size minus the remaining data count. The transfer complete of a
 * full buffer switches the phase to the I2C interrupt (fill bytes / discarded bytes).
 *
 * \note  The DMA channel stays enabled after a normal mode transfer - it is disabled before it
 *        is armed again and by the stop of the transfer.
 *
 * DMA callbacks have no parameter, so every peripheral has its own set of handlers generated
 * by I2C_DMA_DEFINE_HANDLERS().
 *
 */
/* ============================== INCLUDES ================================== */
#include "I2c_Dma.h"                        /* Self include                   */
#include "I2c_Isr.h"                        /* I2C interrupt handler          */
#include "I2c.h"                            /* Module private interface       */
#include "Dma_Port.h"                       /* DMA Mcal layer include         */
#include "Stm32_i2c.h"                      /* I2C RAL functionality          */
/* ============================== TYPEDEFS ================================== */

/** \brief Data transfer direction handled by a DMA channel */
typedef enum
{
    I2C_DMA_DIR_TX = 0u, /**< Transmission (memory to TXDR) */
    I2C_DMA_DIR_RX,      /**< Reception (RXDR to memory)    */
    I2C_DMA_DIR_CNT      /**< Count of directions           */
}   i2c_DmaDir_t;


/** \brief DMA handlers of one peripheral (registered in DMA module) */
typedef struct
{
    dma_IsrCallback_t TxErrorIsr;    /**< Transmission transfer error handler    */
    dma_IsrCallback_t RxErrorIsr;    /**< Reception transfer error handler       */
    dma_IsrCallback_t TxCompleteIsr; /**< Transmission transfer complete handler */
    dma_IsrCallback_t RxCompleteIsr; /**< Reception transfer complete handler    */
}   i2c_DmaIsrConfig_t;


/** \brief DMA request map entry - stream connected to the I2C request through channel selection */
typedef struct
{
    i2c_PeriphId_t      PeriphId;   /**< I2C peripheral                       */
    i2c_DmaDir_t        Dir;        /**< Transfer direction of the request    */
    i2c_DmaPeriphId_t   DmaId;      /**< DMA peripheral                       */
    i2c_DmaChannelId_t  StreamId;   /**< DMA stream                           */
    dma_PeriphReqId_t   ChannelSel; /**< Channel selection (CHSEL) of stream  */
}   i2c_DmaReqMap_t;


/** \brief DMA channel ownership */
typedef struct
{
    i2c_FunctionState_t Initialized; /**< DMA channel was initialized for the direction */
    i2c_DmaPeriphId_t   PeriphId;    /**< Initialized DMA peripheral                    */
    i2c_DmaChannelId_t  ChannelId;   /**< Initialized DMA channel                       */
}   i2c_DmaChannelState_t;

/* =============================== MACROS =================================== */

/**
 * \brief Declares DMA handlers of one I2C peripheral
 *
 * \param name [in]: Peripheral name used in the handler names (e.g. I2c1)
 */
#define I2C_DMA_DECLARE_HANDLERS( name )                                                \
    static void I2c_Dma_##name##_TxError    ( void );                                   \
    static void I2c_Dma_##name##_RxError    ( void );                                   \
    static void I2c_Dma_##name##_TxComplete ( void );                                   \
    static void I2c_Dma_##name##_RxComplete ( void )

/**
 * \brief Defines DMA handlers of one I2C peripheral - every handler forwards the event with the
 *        peripheral identification
 *
 * \param name     [in]: Peripheral name used in the handler names (e.g. I2c1)
 * \param periphId [in]: I2C peripheral identification
 */
#define I2C_DMA_DEFINE_HANDLERS( name, periphId )                                                          \
    static void I2c_Dma_##name##_TxError( void ) { (void)I2c_Dma_XferError( periphId ); }                  \
    static void I2c_Dma_##name##_RxError( void ) { (void)I2c_Dma_XferError( periphId ); }                  \
    static void I2c_Dma_##name##_TxComplete( void ) { (void)I2c_Dma_XferComplete( periphId, I2C_DMA_DIR_TX ); } \
    static void I2c_Dma_##name##_RxComplete( void ) { (void)I2c_Dma_XferComplete( periphId, I2C_DMA_DIR_RX ); }

/**
 * \brief Initializer of \ref i2c_DmaIsrConfig_t of one I2C peripheral
 *
 * \param name [in]: Peripheral name used in the handler names (e.g. I2c1)
 */
#define I2C_DMA_ISR_CONFIG( name )                                                      \
    { .TxErrorIsr    = I2c_Dma_##name##_TxError,    .RxErrorIsr    = I2c_Dma_##name##_RxError,    \
      .TxCompleteIsr = I2c_Dma_##name##_TxComplete, .RxCompleteIsr = I2c_Dma_##name##_RxComplete }

/* ======================== FORWARD DECLARATIONS ============================ */

static i2c_RequestState_t I2c_Dma_Get_ChannelSel  ( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir, i2c_DmaCode_t dmaCode, dma_PeriphReqId_t * const channelSel );
static i2c_RequestState_t I2c_Dma_Set_ChannelInit ( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir );
static i2c_RequestState_t I2c_Dma_Set_ChannelOff  ( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir );
static i2c_RequestState_t I2c_Dma_Set_Transfer    ( i2c_PeriphId_t periphId,
                                                    i2c_DmaDir_t dmaDir,
                                                    const i2c_Data_t * const memData,
                                                    i2c_DataCnt_t dataCnt );
static i2c_RequestState_t I2c_Dma_Set_Request     ( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir, i2c_FunctionState_t reqState );
static i2c_RequestState_t I2c_Dma_Set_Stop        ( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir );
static i2c_RequestState_t I2c_Dma_Get_Remaining   ( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir, dma_DataCount_t * const remaining );
static i2c_RequestState_t I2c_Dma_XferError       ( i2c_PeriphId_t periphId );
static i2c_RequestState_t I2c_Dma_XferComplete    ( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir );

#ifdef I2C1
I2C_DMA_DECLARE_HANDLERS( I2c1 );
#endif /* I2C1 */
#ifdef I2C2
I2C_DMA_DECLARE_HANDLERS( I2c2 );
#endif /* I2C2 */
#ifdef I2C3
I2C_DMA_DECLARE_HANDLERS( I2c3 );
#endif /* I2C3 */
#ifdef I2C4
I2C_DMA_DECLARE_HANDLERS( I2c4 );
#endif /* I2C4 */

/* ========================== SYMBOLIC CONSTANTS ============================ */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/**
 * \brief DMA1 request map of I2C peripherals (STM32CubeMX database, RM DMA1 request mapping)
 *
 * Channel 8 requests exist on STM32F76x / F77x only (4-bit CHSEL), STM32F74x / F75x have 3-bit
 * CHSEL and STM32F72x / F73x no I2C request on channel 8.
 */
static const i2c_DmaReqMap_t i2c_DmaReqMap[ ] =
{
#ifdef I2C1
    { .PeriphId = I2C_PERIPH_1, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_0, .ChannelSel = DMA_REQ_CHANNEL_1 },
    { .PeriphId = I2C_PERIPH_1, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_5, .ChannelSel = DMA_REQ_CHANNEL_1 },
    { .PeriphId = I2C_PERIPH_1, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_6, .ChannelSel = DMA_REQ_CHANNEL_1 },
    { .PeriphId = I2C_PERIPH_1, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_7, .ChannelSel = DMA_REQ_CHANNEL_1 },
#endif /* I2C1 */
#ifdef I2C2
    { .PeriphId = I2C_PERIPH_2, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_2, .ChannelSel = DMA_REQ_CHANNEL_7 },
    { .PeriphId = I2C_PERIPH_2, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_3, .ChannelSel = DMA_REQ_CHANNEL_7 },
    { .PeriphId = I2C_PERIPH_2, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_7, .ChannelSel = DMA_REQ_CHANNEL_7 },
#endif /* I2C2 */
#ifdef I2C3
    { .PeriphId = I2C_PERIPH_3, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_1, .ChannelSel = DMA_REQ_CHANNEL_1 },
    { .PeriphId = I2C_PERIPH_3, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_2, .ChannelSel = DMA_REQ_CHANNEL_3 },
    { .PeriphId = I2C_PERIPH_3, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_4, .ChannelSel = DMA_REQ_CHANNEL_3 },
#endif /* I2C3 */
#ifdef I2C4
    { .PeriphId = I2C_PERIPH_4, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_2, .ChannelSel = DMA_REQ_CHANNEL_2 },
    { .PeriphId = I2C_PERIPH_4, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_5, .ChannelSel = DMA_REQ_CHANNEL_2 },
#endif /* I2C4 */
#if defined(DMA_SxCR_CHSEL_3) && \
    defined(I2C4)
    { .PeriphId = I2C_PERIPH_2, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_4, .ChannelSel = DMA_REQ_CHANNEL_8 },
    { .PeriphId = I2C_PERIPH_3, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_0, .ChannelSel = DMA_REQ_CHANNEL_8 },
    { .PeriphId = I2C_PERIPH_4, .Dir = I2C_DMA_DIR_RX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_1, .ChannelSel = DMA_REQ_CHANNEL_8 },
    { .PeriphId = I2C_PERIPH_4, .Dir = I2C_DMA_DIR_TX, .DmaId = I2C_DMA_PERIPH_1, .StreamId = I2C_DMA_CHANNEL_6, .ChannelSel = DMA_REQ_CHANNEL_8 },
#endif /* DMA_SxCR_CHSEL_3 && I2C4 */
};

/** Count of entries of the DMA request map */
#define I2C_DMA_REQ_MAP_CNT          ( sizeof( i2c_DmaReqMap ) / sizeof( i2c_DmaReqMap_t ) )


/** \brief i2c_PeriphId_t -> DMA handlers */
static const i2c_DmaIsrConfig_t i2c_DmaIsrConfig[ ] =
{
#ifdef I2C1
    I2C_DMA_ISR_CONFIG( I2c1 ),
#endif /* I2C1 */
#ifdef I2C2
    I2C_DMA_ISR_CONFIG( I2c2 ),
#endif /* I2C2 */
#ifdef I2C3
    I2C_DMA_ISR_CONFIG( I2c3 ),
#endif /* I2C3 */
#ifdef I2C4
    I2C_DMA_ISR_CONFIG( I2c4 ),
#endif /* I2C4 */
};

_Static_assert( I2C_PERIPH_CNT == ( sizeof(i2c_DmaIsrConfig) / sizeof(i2c_DmaIsrConfig_t) ), "I2c: i2c_DmaIsrConfig has incorrect size." );


/** \brief DMA channel ownership per peripheral and direction */
static i2c_DmaChannelState_t i2c_DmaChannelState[ I2C_PERIPH_CNT ][ I2C_DMA_DIR_CNT ];

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Checks DMA related part of the data handling configuration
 *
 * \param periphId   [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dataConfig [in]: Pointer to data handling configuration. Must not be I2C_NULL_PTR.
 *
 * \return Returns \ref I2C_REQUEST_OK if priorities are valid and both streams are items of the
 *         lists \ref i2c_TxDma_t / \ref i2c_RxDma_t of the I2C peripheral (the streams of the I2C
 *         requests of their direction, transmission and reception never share a stream).
 *         Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_Check_Config( i2c_PeriphId_t periphId, const i2c_DataConfig_t * const dataConfig )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    if( ( I2C_PERIPH_CNT  > periphId   ) &&
        ( I2C_NULL_PTR   != dataConfig )    )
    {
        dma_PeriphReqId_t txChannelSel = DMA_REQ_CHANNEL_0;
        dma_PeriphReqId_t rxChannelSel = DMA_REQ_CHANNEL_0;

        if( ( (uint32_t)DMA_PRIORITY_CNT > (uint32_t)dataConfig->TxDmaPriority ) &&
            ( (uint32_t)DMA_PRIORITY_CNT > (uint32_t)dataConfig->RxDmaPriority )    )
        {
            retState = I2c_Dma_Get_ChannelSel( periphId, I2C_DMA_DIR_TX, (i2c_DmaCode_t)dataConfig->TxDma, &txChannelSel );
        }
        else
        {
            /* DMA priority is out of range */
            retState = I2C_REQUEST_ERROR;
        }

        if( I2C_REQUEST_OK == retState )
        {
            retState = I2c_Dma_Get_ChannelSel( periphId, I2C_DMA_DIR_RX, (i2c_DmaCode_t)dataConfig->RxDma, &rxChannelSel );
        }
        else
        {
            /* Transmit stream is not connected to the I2C transmit request */
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Initializes DMA data transfer - DMA channels of both directions, DMA requests and I2C
 *        interrupt sources are disabled until the transfer start
 *
 * \pre   Transfer context of the peripheral contains the data handling configuration.
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_XferInit( i2c_PeriphId_t periphId )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    retState = I2c_Dma_Set_ChannelInit( periphId, I2C_DMA_DIR_TX );

    if( I2C_REQUEST_OK == retState )
    {
        retState = I2c_Dma_Set_ChannelInit( periphId, I2C_DMA_DIR_RX );
    }
    else
    {
        /* Transmit channel initialization failed */
    }

    if( I2C_REQUEST_OK == retState )
    {
        retState = I2c_Dma_XferStop( periphId );
    }
    else
    {
        /* Receive channel initialization failed */
    }

    return ( retState );
}


/**
 * \brief Deinitializes DMA data transfer - DMA channels and their interrupts, DMA requests and
 *        I2C interrupt sources are disabled. All steps are executed, any failure is reported.
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_XferDeinit( i2c_PeriphId_t periphId )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    const i2c_RequestState_t stopState = I2c_Dma_XferStop( periphId );
    const i2c_RequestState_t txState   = I2c_Dma_Set_ChannelOff( periphId, I2C_DMA_DIR_TX );
    const i2c_RequestState_t rxState   = I2c_Dma_Set_ChannelOff( periphId, I2C_DMA_DIR_RX );

    if( ( I2C_REQUEST_OK == stopState ) &&
        ( I2C_REQUEST_OK == txState   ) &&
        ( I2C_REQUEST_OK == rxState   )    )
    {
        retState = I2C_REQUEST_OK;
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Starts DMA data transfer - DMA channels of the used directions are armed, I2C DMA
 *        requests and sequencing / error interrupts are enabled
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_XferStart( i2c_PeriphId_t periphId )
{
    i2c_RequestState_t  retState = I2C_REQUEST_ERROR;
    i2c_XferContext_t * xferCtx  = I2C_NULL_PTR;

    retState = I2c_Get_XferContext( periphId, &xferCtx );

    if( ( I2C_REQUEST_OK == retState                ) &&
        ( 0u              < xferCtx->Request.TxSize )    )
    {
        retState = I2c_Dma_Set_Transfer( periphId,
                                         I2C_DMA_DIR_TX,
                                         xferCtx->Request.TxData,
                                         xferCtx->Request.TxSize );

        if( I2C_REQUEST_OK == retState )
        {
            retState = I2c_Dma_Set_Request( periphId, I2C_DMA_DIR_TX, I2C_FUNCTION_ACTIVE );
        }
        else
        {
            /* Transmit channel could not be armed */
        }
    }
    else
    {
        /* Invalid peripheral identification or no write phase */
    }

    if( ( I2C_REQUEST_OK == retState                ) &&
        ( 0u              < xferCtx->Request.RxSize )    )
    {
        retState = I2c_Dma_Set_Transfer( periphId,
                                         I2C_DMA_DIR_RX,
                                         xferCtx->Request.RxData,
                                         xferCtx->Request.RxSize );

        if( I2C_REQUEST_OK == retState )
        {
            retState = I2c_Dma_Set_Request( periphId, I2C_DMA_DIR_RX, I2C_FUNCTION_ACTIVE );
        }
        else
        {
            /* Receive channel could not be armed */
        }
    }
    else
    {
        /* Previous step failed or no read phase */
    }

    if( I2C_REQUEST_OK == retState )
    {
        retState = I2c_Isr_Set_ItActive( periphId, I2C_ISR_IT_EVENTS );
    }
    else
    {
        /* DMA could not be started */
    }

    return ( retState );
}


/**
 * \brief Stops DMA data transfer - DMA channels, I2C DMA requests and I2C interrupt sources
 *        are disabled. All steps are executed, any failure is reported.
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_XferStop( i2c_PeriphId_t periphId )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    const i2c_RequestState_t itState = I2c_Isr_Set_ItInactive( periphId, I2C_ISR_IT_ALL );
    const i2c_RequestState_t txState = I2c_Dma_Set_Stop( periphId, I2C_DMA_DIR_TX );
    const i2c_RequestState_t rxState = I2c_Dma_Set_Stop( periphId, I2C_DMA_DIR_RX );

    if( ( I2C_REQUEST_OK == itState ) &&
        ( I2C_REQUEST_OK == txState ) &&
        ( I2C_REQUEST_OK == rxState )    )
    {
        retState = I2C_REQUEST_OK;
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that DMA channels moved all bytes of the transfer request (remaining data count
 *        of the used directions is zero)
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Returns \ref I2C_REQUEST_OK if all bytes were moved. Otherwise returns
 *         \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_Check_Done( i2c_PeriphId_t periphId )
{
    i2c_RequestState_t  retState    = I2C_REQUEST_ERROR;
    i2c_XferContext_t * xferCtx     = I2C_NULL_PTR;
    dma_DataCount_t     txRemaining = 0u;
    dma_DataCount_t     rxRemaining = 0u;

    retState = I2c_Get_XferContext( periphId, &xferCtx );

    if( ( I2C_REQUEST_OK == retState                ) &&
        ( 0u              < xferCtx->Request.TxSize )    )
    {
        retState = I2c_Dma_Get_Remaining( periphId, I2C_DMA_DIR_TX, &txRemaining );
    }
    else
    {
        /* Invalid peripheral identification or no write phase */
    }

    if( ( I2C_REQUEST_OK == retState                ) &&
        ( 0u              < xferCtx->Request.RxSize )    )
    {
        retState = I2c_Dma_Get_Remaining( periphId, I2C_DMA_DIR_RX, &rxRemaining );
    }
    else
    {
        /* Previous step failed or no read phase */
    }

    if( ( I2C_REQUEST_OK == retState    ) &&
        ( 0u             == txRemaining ) &&
        ( 0u             == rxRemaining )    )
    {
        retState = I2C_REQUEST_OK;
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}

/**
 * \brief Starts / stops listening of the slave in DMA mode - slave sequencing events are enabled /
 *        DMA streams, I2C DMA requests and all I2C interrupt sources are disabled
 *
 * \param periphId    [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param listenState [in]: Listen started / stopped, value from \ref i2c_FunctionState_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_Listen( i2c_PeriphId_t periphId, i2c_FunctionState_t listenState )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    if( I2C_FUNCTION_ACTIVE == listenState )
    {
        retState = I2c_Isr_Set_ItActive( periphId, I2C_ISR_IT_SLAVE );
    }
    else
    {
        retState = I2c_Dma_XferStop( periphId );
    }

    return ( retState );
}


/**
 * \brief Starts the slave phase of the direction of the address match - the DMA stream of the
 *        direction is armed with the buffer of the slave and the I2C DMA request is enabled. An
 *        empty buffer is handled by the I2C interrupt (fill bytes / discarded bytes).
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_SlavePhase( i2c_PeriphId_t periphId )
{
    i2c_RequestState_t  retState = I2C_REQUEST_ERROR;
    i2c_XferContext_t * xferCtx  = I2C_NULL_PTR;

    retState = I2c_Get_XferContext( periphId, &xferCtx );

    if( I2C_REQUEST_OK == retState )
    {
        const i2c_SlaveBuffer_t slaveBuffer = xferCtx->SlaveBuffer;
        i2c_DmaDir_t            dmaDir      = I2C_DMA_DIR_RX;
        const i2c_Data_t *      memData     = slaveBuffer.RxData;
        i2c_DataCnt_t           dataCnt     = slaveBuffer.RxSize;
        i2c_IsrItMask_t         dataIt      = (i2c_IsrItMask_t)I2C_ISR_IT_RX;

        if( I2C_SLAVE_DIR_READ == xferCtx->SlaveDir )
        {
            dmaDir  = I2C_DMA_DIR_TX;
            memData = slaveBuffer.TxData;
            dataCnt = slaveBuffer.TxSize;
            dataIt  = (i2c_IsrItMask_t)I2C_ISR_IT_TX;
        }
        else
        {
            /* Master writes - reception */
        }

        if( 0u < dataCnt )
        {
            retState = I2c_Dma_Set_Transfer( periphId, dmaDir, memData, dataCnt );

            if( I2C_REQUEST_OK == retState )
            {
                retState = I2c_Dma_Set_Request( periphId, dmaDir, I2C_FUNCTION_ACTIVE );
            }
            else
            {
                /* DMA stream could not be armed */
            }
        }
        else
        {
            /* Empty buffer - every byte is beyond the buffer */
            retState = I2c_Isr_Set_ItActive( periphId, dataIt );
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}

/**
 * \brief Ends the slave phase in DMA mode - the count of moved bytes is taken from the DMA stream
 *        (unless the stream finished the buffer), the stream, the I2C DMA request and the data
 *        register interrupts are disabled
 *
 * The streams work in direct mode (8-bit peripheral and memory size, no FIFO), so the count of
 * bytes written to TXDR / read from RXDR is the block size minus the remaining data count.
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
i2c_RequestState_t I2c_Dma_SlavePhaseEnd( i2c_PeriphId_t periphId )
{
    i2c_RequestState_t  retState  = I2C_REQUEST_ERROR;
    I2C_TypeDef *       periphReg = I2C_NULL_PTR;
    i2c_XferContext_t * xferCtx   = I2C_NULL_PTR;

    retState = I2c_Get_PeriphReg( periphId, &periphReg );

    if( I2C_REQUEST_OK == retState )
    {
        retState = I2c_Get_XferContext( periphId, &xferCtx );
    }
    else
    {
        /* Invalid peripheral identification */
    }

    if( I2C_REQUEST_OK == retState )
    {
        dma_DataCount_t remaining = 0u;
        i2c_DmaDir_t    dmaDir    = I2C_DMA_DIR_RX;
        uint32_t        dmaReqEn  = LL_I2C_IsEnabledDMAReq_RX( periphReg );
        dma_DataCount_t blockSize = (dma_DataCount_t)xferCtx->SlaveBuffer.RxSize;

        if( I2C_SLAVE_DIR_READ == xferCtx->SlaveDir )
        {
            dmaDir    = I2C_DMA_DIR_TX;
            dmaReqEn  = LL_I2C_IsEnabledDMAReq_TX( periphReg );
            blockSize = (dma_DataCount_t)xferCtx->SlaveBuffer.TxSize;
        }
        else
        {
            /* Master wrote - reception */
        }

        if( 0u != dmaReqEn )
        {
            /* DMA stream did not finish the buffer - moved bytes are counted */
            retState = I2c_Dma_Get_Remaining( periphId, dmaDir, &remaining );

            if( ( I2C_REQUEST_OK == retState ) &&
                ( I2C_DMA_DIR_TX == dmaDir   ) &&
                ( blockSize      >= remaining )    )
            {
                xferCtx->TxIdx = (i2c_DataCnt_t)( blockSize - remaining );
            }
            else if( ( I2C_REQUEST_OK == retState ) &&
                     ( blockSize      >= remaining )    )
            {
                xferCtx->RxIdx = (i2c_DataCnt_t)( blockSize - remaining );
            }
            else
            {
                /* Remaining size is not available */
                retState = I2C_REQUEST_ERROR;
            }
        }
        else
        {
            /* Buffer finished by DMA (index set by the transfer complete) or empty buffer */
        }

        const i2c_RequestState_t stopState = I2c_Dma_Set_Stop( periphId, dmaDir );
        const i2c_RequestState_t itState   = I2c_Isr_Set_ItInactive( periphId, I2C_ISR_IT_DATA );

        if( ( I2C_REQUEST_OK == retState  ) &&
            ( I2C_REQUEST_OK == stopState ) &&
            ( I2C_REQUEST_OK == itState   )    )
        {
            retState = I2C_REQUEST_OK;
        }
        else
        {
            retState = I2C_REQUEST_ERROR;
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Finds channel selection of the stream connected to the I2C request of the direction
 *
 * The DMA peripheral and the stream are decoded from the item of the DMA stream list, the item has to
 * belong to the I2C peripheral.
 *
 * \param periphId    [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir      [in]: Transfer direction
 * \param dmaCode     [in]: Item of \ref i2c_TxDma_t / \ref i2c_RxDma_t (encoded DMA stream)
 * \param channelSel [out]: Pointer to store the channel selection. Must not be I2C_NULL_PTR.
 *
 * \return Returns \ref I2C_REQUEST_OK if the stream is connected to the request. Otherwise
 *         returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_Get_ChannelSel( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir, i2c_DmaCode_t dmaCode, dma_PeriphReqId_t * const channelSel )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    if( I2C_NULL_PTR != channelSel )
    {
        const uint32_t codePeriph = I2C_DMA_BIT_MASK_DECODE_PERIPH( dmaCode );
        const uint32_t codeDmaId  = I2C_DMA_BIT_MASK_DECODE_DMA( dmaCode );
        const uint32_t codeStream = I2C_DMA_BIT_MASK_DECODE_STREAM( dmaCode );

        for( uint32_t mapIdx = 0u; I2C_DMA_REQ_MAP_CNT > mapIdx; mapIdx ++ )
        {
            const i2c_DmaReqMap_t * const mapEntry = &i2c_DmaReqMap[ mapIdx ];

            if( ( codePeriph == (uint32_t)periphId           ) &&
                ( periphId   == mapEntry->PeriphId           ) &&
                ( dmaDir     == mapEntry->Dir                ) &&
                ( codeDmaId  == (uint32_t)mapEntry->DmaId    ) &&
                ( codeStream == (uint32_t)mapEntry->StreamId )    )
            {
                *channelSel = mapEntry->ChannelSel;
                retState    = I2C_REQUEST_OK;
                break;
            }
            else
            {
                /* Entry does not match, keep searching */
                retState = I2C_REQUEST_ERROR;
            }
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Initializes the DMA channel of one direction and enables its error interrupt (only
 *        the error handler is registered)
 *
 * - Transmission: memory (increment) -> TXDR (static), stream channel selection of I2Cx_TX
 * - Reception:    RXDR (static) -> memory (increment), stream channel selection of I2Cx_RX
 *
 * A channel already initialized for the direction with the same DMA peripheral / channel is
 * reused (priority updated), otherwise it is initialized by Dma_Init().
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir   [in]: Direction, value from \ref i2c_DmaDir_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_Set_ChannelInit( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir )
{
    i2c_RequestState_t  retState  = I2C_REQUEST_ERROR;
    I2C_TypeDef *       periphReg = I2C_NULL_PTR;
    i2c_XferContext_t * xferCtx   = I2C_NULL_PTR;

    retState = I2c_Get_PeriphReg( periphId, &periphReg );

    if( I2C_REQUEST_OK == retState )
    {
        retState = I2c_Get_XferContext( periphId, &xferCtx );
    }
    else
    {
        /* Invalid peripheral identification */
    }

    if( ( I2C_REQUEST_OK  == retState ) &&
        ( I2C_DMA_DIR_CNT  > dmaDir   )    )
    {
        i2c_DmaChannelState_t * const    chState    = &i2c_DmaChannelState[ periphId ][ dmaDir ];
        const i2c_DmaIsrConfig_t * const isrConfig  = &i2c_DmaIsrConfig[ periphId ];
        i2c_DmaCode_t                    dmaCode    = (i2c_DmaCode_t)xferCtx->Config.TxDma;
        i2c_DmaPriority_t                dmaPrio    = xferCtx->Config.TxDmaPriority;
        dma_ConfigStruct_t               dmaConfig;
        dma_PeriphReqId_t                channelSel = DMA_REQ_CHANNEL_0;
        dma_RequestState_t               dmaState   = Dma_Get_DefaultConfig( &dmaConfig );

        if( I2C_DMA_DIR_RX == dmaDir )
        {
            dmaCode = (i2c_DmaCode_t)xferCtx->Config.RxDma;
            dmaPrio = xferCtx->Config.RxDmaPriority;
        }
        else
        {
            /* Transmission channel */
        }

        const i2c_DmaPeriphId_t  dmaPeriph  = (i2c_DmaPeriphId_t)I2C_DMA_BIT_MASK_DECODE_DMA( dmaCode );
        const i2c_DmaChannelId_t dmaChannel = (i2c_DmaChannelId_t)I2C_DMA_BIT_MASK_DECODE_STREAM( dmaCode );
        const i2c_RequestState_t mapState   = I2c_Dma_Get_ChannelSel( periphId, dmaDir, dmaCode, &channelSel );

        /* --- DMA channel initialization or reuse (address and count are set by every start) --- */
        if( I2C_REQUEST_OK != mapState )
        {
            /* Stream is not connected to the I2C request of the direction */
            dmaState = DMA_REQUEST_ERROR;
        }
        else if( ( I2C_FUNCTION_ACTIVE == chState->Initialized ) &&
                 ( dmaPeriph           == chState->PeriphId    ) &&
                 ( dmaChannel          == chState->ChannelId   )    )
        {
            /* Channel is already configured for this direction - priority is updated */
            dmaState = Dma_Set_Priority( (dma_PeriphId_t)dmaPeriph, (dma_ChannelId_t)dmaChannel, (dma_Priority_t)dmaPrio );
        }
        else if( DMA_REQUEST_OK == dmaState )
        {
            dmaConfig.DmaPeriphId          = (dma_PeriphId_t)dmaPeriph;
            dmaConfig.DmaChannel           = (dma_ChannelId_t)dmaChannel;
            dmaConfig.TransferMode         = DMA_TRANSFER_MODE_NORMAL;
            dmaConfig.PeriphAddrIncrement  = DMA_PERIPH_ADDR_STATIC;
            dmaConfig.MemoryAddrIncrement  = DMA_MEMORY_ADDR_INCREMENT;
            dmaConfig.PeriphTransferSize   = DMA_TRANSFER_SIZE_8BIT;
            dmaConfig.MemoryTransferSize   = DMA_TRANSFER_SIZE_8BIT;
            dmaConfig.MemoryAddress        = 0u;
            dmaConfig.DataCount            = 0u;
            dmaConfig.Priority             = (dma_Priority_t)dmaPrio;
            dmaConfig.HalfTransferCallback = DMA_NULL_PTR;

            if( I2C_DMA_DIR_TX == dmaDir )
            {
                dmaConfig.Direction             = DMA_DIR_MEMORY_TO_PERIPH;
                dmaConfig.PeripheralReqId       = channelSel;
                dmaConfig.PeriphAddress         = (dma_PeriphAddr_t)LL_I2C_DMA_GetRegAddr( periphReg, LL_I2C_DMA_REG_DATA_TRANSMIT );
                dmaConfig.TransferErrorCallback = isrConfig->TxErrorIsr;

                dmaConfig.TransferCompleteCallback = isrConfig->TxCompleteIsr;
            }
            else
            {
                dmaConfig.Direction             = DMA_DIR_PERIPH_TO_MEMORY;
                dmaConfig.PeripheralReqId       = channelSel;
                dmaConfig.PeriphAddress         = (dma_PeriphAddr_t)LL_I2C_DMA_GetRegAddr( periphReg, LL_I2C_DMA_REG_DATA_RECEIVE );
                dmaConfig.TransferErrorCallback = isrConfig->RxErrorIsr;

                dmaConfig.TransferCompleteCallback = isrConfig->RxCompleteIsr;
            }

            dmaState = Dma_Init( &dmaConfig );

            if( DMA_REQUEST_OK == dmaState )
            {
                chState->Initialized = I2C_FUNCTION_ACTIVE;
                chState->PeriphId    = dmaPeriph;
                chState->ChannelId   = dmaChannel;
            }
            else
            {
                /* DMA channel initialization failed */
            }
        }
        else
        {
            /* Default configuration is not available */
        }

        /* Transfer error (all modes) and transfer complete (slave phase) are reported by the DMA interrupt */
        if( DMA_REQUEST_OK == dmaState )
        {
            dmaState = Dma_Set_TransferErrorIrqActive( (dma_PeriphId_t)dmaPeriph, (dma_ChannelId_t)dmaChannel );
        }
        else
        {
            /* DMA channel configuration failed */
        }

        if( DMA_REQUEST_OK == dmaState )
        {
            dmaState = Dma_Set_TransferCompleteIrqActive( (dma_PeriphId_t)dmaPeriph, (dma_ChannelId_t)dmaChannel );
        }
        else
        {
            /* Error interrupt could not be enabled */
        }

        if( DMA_REQUEST_OK == dmaState )
        {
            dmaState = Dma_Set_InterruptActive( (dma_PeriphId_t)dmaPeriph, (dma_ChannelId_t)dmaChannel );
        }
        else
        {
            /* Transfer complete interrupt could not be enabled */
        }

        if( DMA_REQUEST_OK == dmaState )
        {
            retState = I2C_REQUEST_OK;
        }
        else
        {
            retState = I2C_REQUEST_ERROR;
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disables the DMA channel of one direction and its interrupts (channel ownership is
 *        released)
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir   [in]: Direction, value from \ref i2c_DmaDir_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems (also if no channel was initialized). Otherwise returns
 *         \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_Set_ChannelOff( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    if( ( I2C_PERIPH_CNT  > periphId ) &&
        ( I2C_DMA_DIR_CNT > dmaDir   )    )
    {
        i2c_DmaChannelState_t * const chState = &i2c_DmaChannelState[ periphId ][ dmaDir ];

        if( I2C_FUNCTION_ACTIVE == chState->Initialized )
        {
            const dma_PeriphId_t  dmaPeriph = (dma_PeriphId_t)chState->PeriphId;
            const dma_ChannelId_t dmaChan   = (dma_ChannelId_t)chState->ChannelId;
            dma_RequestState_t    dmaState  = Dma_Set_TransferInactive( dmaPeriph, dmaChan );

            if( DMA_REQUEST_OK == dmaState )
            {
                dmaState = Dma_Set_TransferErrorIrqInactive( dmaPeriph, dmaChan );
            }
            else
            {
                /* Channel could not be disabled */
            }

            if( DMA_REQUEST_OK == dmaState )
            {
                dmaState = Dma_Set_TransferCompleteIrqInactive( dmaPeriph, dmaChan );
            }
            else
            {
                /* Error interrupt could not be disabled */
            }

            if( DMA_REQUEST_OK == dmaState )
            {
                dmaState = Dma_Set_InterruptInactive( dmaPeriph, dmaChan );
            }
            else
            {
                /* Error interrupt could not be disabled */
            }

            if( DMA_REQUEST_OK == dmaState )
            {
                chState->Initialized = I2C_FUNCTION_INACTIVE;
                retState             = I2C_REQUEST_OK;
            }
            else
            {
                retState = I2C_REQUEST_ERROR;
            }
        }
        else
        {
            /* No DMA channel was initialized for the direction */
            retState = I2C_REQUEST_OK;
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Arms the DMA channel of one direction for a block - the channel is disabled (it stays
 *        enabled after a normal mode transfer), memory address and data count are written and
 *        the channel is enabled
 *
 * - Transmission: dataCnt bytes from memData
 * - Reception:    dataCnt bytes into memData
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir   [in]: Direction, value from \ref i2c_DmaDir_t
 * \param memData  [in]: Memory buffer of the direction (request of the master, buffer of the slave)
 * \param dataCnt  [in]: Count of bytes (not zero)
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_Set_Transfer( i2c_PeriphId_t periphId,
                                                i2c_DmaDir_t dmaDir,
                                                const i2c_Data_t * const memData,
                                                i2c_DataCnt_t dataCnt )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    if( ( I2C_PERIPH_CNT       > periphId                                              ) &&
        ( I2C_DMA_DIR_CNT      > dmaDir                                                ) &&
        ( 0u                   < dataCnt                                               ) &&
        ( I2C_FUNCTION_ACTIVE == i2c_DmaChannelState[ periphId ][ dmaDir ].Initialized )    )
    {
        const i2c_DmaChannelState_t * const chState   = &i2c_DmaChannelState[ periphId ][ dmaDir ];
        const dma_PeriphId_t                dmaPeriph = (dma_PeriphId_t)chState->PeriphId;
        const dma_ChannelId_t               dmaChan   = (dma_ChannelId_t)chState->ChannelId;
        dma_RequestState_t                  dmaState  = Dma_Set_TransferInactive( dmaPeriph, dmaChan );

        if( DMA_REQUEST_OK == dmaState )
        {
            dmaState = Dma_Set_MemoryAddr( dmaPeriph, dmaChan, (dma_MemoryAddr_t)memData );
        }
        else
        {
            /* Channel could not be disabled */
        }

        if( DMA_REQUEST_OK == dmaState )
        {
            dmaState = Dma_Set_DataCount( dmaPeriph, dmaChan, (dma_DataCount_t)dataCnt );
        }
        else
        {
            /* Memory address configuration failed */
        }

        if( DMA_REQUEST_OK == dmaState )
        {
            dmaState = Dma_Set_TransferActive( dmaPeriph, dmaChan );
        }
        else
        {
            /* Data count configuration failed */
        }

        if( DMA_REQUEST_OK == dmaState )
        {
            retState = I2C_REQUEST_OK;
        }
        else
        {
            retState = I2C_REQUEST_ERROR;
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Enables / disables I2C DMA requests of one direction (TXDMAEN / RXDMAEN)
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir   [in]: Direction, value from \ref i2c_DmaDir_t
 * \param reqState [in]: Required state, value from \ref i2c_FunctionState_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_Set_Request( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir, i2c_FunctionState_t reqState )
{
    i2c_RequestState_t retState  = I2C_REQUEST_ERROR;
    I2C_TypeDef *      periphReg = I2C_NULL_PTR;

    retState = I2c_Get_PeriphReg( periphId, &periphReg );

    if( ( I2C_REQUEST_OK  == retState ) &&
        ( I2C_DMA_DIR_CNT  > dmaDir   )    )
    {
        uint32_t expected = 0u;

        if( I2C_DMA_DIR_TX == dmaDir )
        {
            if( I2C_FUNCTION_ACTIVE == reqState )
            {
                LL_I2C_EnableDMAReq_TX( periphReg );
                expected = 1u;
            }
            else
            {
                LL_I2C_DisableDMAReq_TX( periphReg );
                expected = 0u;
            }
        }
        else if( I2C_FUNCTION_ACTIVE == reqState )
        {
            LL_I2C_EnableDMAReq_RX( periphReg );
            expected = 1u;
        }
        else
        {
            LL_I2C_DisableDMAReq_RX( periphReg );
            expected = 0u;
        }

        for( i2c_TimeoutCnt_t iterationCnt = 0u; I2C_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
        {
            uint32_t regValue = 0u;

            if( I2C_DMA_DIR_TX == dmaDir )
            {
                regValue = LL_I2C_IsEnabledDMAReq_TX( periphReg );
            }
            else
            {
                regValue = LL_I2C_IsEnabledDMAReq_RX( periphReg );
            }

            if( expected == regValue )
            {
                retState = I2C_REQUEST_OK;
                break;
            }
            else
            {
                /* DMA request state has not yet been applied, keep return state as error */
                retState = I2C_REQUEST_ERROR;
            }
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Stops one direction - DMA channel and I2C DMA requests are disabled. Both steps are
 *        executed, any failure is reported.
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir   [in]: Direction, value from \ref i2c_DmaDir_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_Set_Stop( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    if( ( I2C_PERIPH_CNT  > periphId ) &&
        ( I2C_DMA_DIR_CNT > dmaDir   )    )
    {
        const i2c_DmaChannelState_t * const chState  = &i2c_DmaChannelState[ periphId ][ dmaDir ];
        dma_RequestState_t                  dmaState = DMA_REQUEST_OK;

        if( I2C_FUNCTION_ACTIVE == chState->Initialized )
        {
            dmaState = Dma_Set_TransferInactive( (dma_PeriphId_t)chState->PeriphId, (dma_ChannelId_t)chState->ChannelId );
        }
        else
        {
            /* No DMA channel was initialized for the direction */
        }

        const i2c_RequestState_t reqState = I2c_Dma_Set_Request( periphId, dmaDir, I2C_FUNCTION_INACTIVE );

        if( ( DMA_REQUEST_OK == dmaState ) &&
            ( I2C_REQUEST_OK == reqState )    )
        {
            retState = I2C_REQUEST_OK;
        }
        else
        {
            retState = I2C_REQUEST_ERROR;
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns remaining data count of the DMA channel of one direction
 *
 * \param periphId   [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir     [in]: Direction, value from \ref i2c_DmaDir_t
 * \param remaining [out]: Pointer to store the remaining count of bytes. Must not be I2C_NULL_PTR.
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_Get_Remaining( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir, dma_DataCount_t * const remaining )
{
    i2c_RequestState_t retState = I2C_REQUEST_ERROR;

    if( ( I2C_PERIPH_CNT       > periphId                                              ) &&
        ( I2C_DMA_DIR_CNT      > dmaDir                                                ) &&
        ( I2C_NULL_PTR        != remaining                                             ) &&
        ( I2C_FUNCTION_ACTIVE == i2c_DmaChannelState[ periphId ][ dmaDir ].Initialized )    )
    {
        const i2c_DmaChannelState_t * const chState  = &i2c_DmaChannelState[ periphId ][ dmaDir ];
        const dma_RequestState_t            dmaState = Dma_Get_DataCount( (dma_PeriphId_t)chState->PeriphId, (dma_ChannelId_t)chState->ChannelId, remaining );

        if( DMA_REQUEST_OK == dmaState )
        {
            retState = I2C_REQUEST_OK;
        }
        else
        {
            retState = I2C_REQUEST_ERROR;
        }
    }
    else
    {
        retState = I2C_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reports DMA transfer error of a peripheral - the transfer is aborted and
 *        \ref I2C_XFER_ERROR_DMA_TRANSFER is reported
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_XferError( i2c_PeriphId_t periphId )
{
    return ( I2c_Set_XferError( periphId, I2C_XFER_ERROR_DMA_TRANSFER ) );
}

/**
 * \brief DMA transfer complete processing - a slave phase whose buffer was moved completely
 *        continues by the I2C interrupt (fill bytes are sent / further bytes are discarded). The
 *        end of a master transfer is processed on STOP.
 *
 * \param periphId [in]: I2C peripheral identification, value from \ref i2c_PeriphId_t
 * \param dmaDir   [in]: Data transfer direction of the stream
 *
 * \return Function processing state. Returns \ref I2C_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref I2C_REQUEST_ERROR.
 */
static i2c_RequestState_t I2c_Dma_XferComplete( i2c_PeriphId_t periphId, i2c_DmaDir_t dmaDir )
{
    i2c_RequestState_t  retState = I2C_REQUEST_ERROR;
    i2c_XferContext_t * xferCtx  = I2C_NULL_PTR;

    retState = I2c_Get_XferContext( periphId, &xferCtx );

    if( ( I2C_REQUEST_OK      == retState           ) &&
        ( I2C_ROLE_SLAVE      == xferCtx->Role      ) &&
        ( I2C_FUNCTION_ACTIVE == xferCtx->XferState )    )
    {
        i2c_IsrItMask_t dataIt = (i2c_IsrItMask_t)I2C_ISR_IT_RX;

        if( I2C_DMA_DIR_TX == dmaDir )
        {
            xferCtx->TxIdx = xferCtx->SlaveBuffer.TxSize;
            dataIt         = (i2c_IsrItMask_t)I2C_ISR_IT_TX;
        }
        else
        {
            xferCtx->RxIdx = xferCtx->SlaveBuffer.RxSize;
        }

        retState = I2c_Dma_Set_Request( periphId, dmaDir, I2C_FUNCTION_INACTIVE );

        if( I2C_REQUEST_OK == retState )
        {
            retState = I2c_Isr_Set_ItActive( periphId, dataIt );
        }
        else
        {
            /* DMA request could not be disabled */
        }
    }
    else
    {
        /* Master transfer or no slave transfer is running */
    }

    return ( retState );
}

/* =========================== INTERRUPT HANDLERS =========================== */

#ifdef I2C1
I2C_DMA_DEFINE_HANDLERS( I2c1, I2C_PERIPH_1 )
#endif /* I2C1 */
#ifdef I2C2
I2C_DMA_DEFINE_HANDLERS( I2c2, I2C_PERIPH_2 )
#endif /* I2C2 */
#ifdef I2C3
I2C_DMA_DEFINE_HANDLERS( I2c3, I2C_PERIPH_3 )
#endif /* I2C3 */
#ifdef I2C4
I2C_DMA_DEFINE_HANDLERS( I2c4, I2C_PERIPH_4 )
#endif /* I2C4 */

/* ================================ TASKS =================================== */
