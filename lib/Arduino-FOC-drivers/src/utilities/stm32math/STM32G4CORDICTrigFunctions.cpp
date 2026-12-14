
#include "./STM32G4CORDICTrigFunctions.h"

#ifdef HAL_CORDIC_MODULE_ENABLED

#include "Arduino.h"
//#include "stm32g4xx_hal_cordic.h"
#include "stm32g4xx_ll_cordic.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_bus.h"
#include "common/foc_utils.h"

CORDIC_HandleTypeDef thisCordic;

bool SimpleFOC_CORDIC_Config(void){
    //__HAL_RCC_CORDIC_CLK_ENABLE();
    // CORDIC_ConfigTypeDef sConfig;
    // thisCordic.Instance = CORDIC;
    // if (HAL_CORDIC_Init(&thisCordic) != HAL_OK) {
    //     Error_Handler();
    //     return false;
    // }

    // sConfig.Function = CORDIC_FUNCTION_COSINE;  
    // sConfig.Precision = CORDIC_PRECISION_6CYCLES;
    // sConfig.Scale = CORDIC_SCALE_0;
    // sConfig.NbWrite = CORDIC_NBWRITE_1;
    // sConfig.NbRead = CORDIC_NBREAD_2;
    // sConfig.InSize = CORDIC_INSIZE_32BITS;
    // sConfig.OutSize = CORDIC_OUTSIZE_32BITS;
    // if (HAL_CORDIC_Configure(&thisCordic, &sConfig) != HAL_OK) {
    //     /* Channel Configuration Error */
    //     Error_Handler();
    //     return false;
    // }

    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_CORDIC);
    LL_CORDIC_Config(CORDIC, LL_CORDIC_FUNCTION_COSINE, /* cosine function */
                   LL_CORDIC_PRECISION_6CYCLES,       /* max precision for q1.31 cosine */
                   LL_CORDIC_SCALE_0,                 /* no scale */
                   LL_CORDIC_NBWRITE_1,               /* One input data: angle. Second input data (modulus) is 1 after cordic reset */
                   LL_CORDIC_NBREAD_2,                /* Two output data: cosine, then sine */
                   LL_CORDIC_INSIZE_32BITS,           /* q1.31 format for input data */
                   LL_CORDIC_OUTSIZE_32BITS);         /* q1.31 format for output data */
    return true;
};



// Wrap to [-PI, PI) and convert to q1.31 for the CORDIC.
// Callers almost always pass [0, 2PI), so the fmodf (single precision; plain
// fmod is double and runs in software on the M4F) is only hit for odd inputs.
// The range is half-open because +PI would overflow q1.31.
static inline int32_t angleToQ31(float a) {
    if (a >= _2PI || a < -_2PI) a = fmodf(a, _2PI);
    if (a >= _PI) a -= _2PI;
    else if (a < -_PI) a += _2PI;
    return (int32_t)(a * (2147483648.0f / _PI));
}

constexpr float Q31_TO_FLOAT = 1.0f / 2147483648.0f;

float _sin(float a) {
    CORDIC->WDATA = angleToQ31(a);
    (void)CORDIC->RDATA;                          // cosine result, discarded
    return (float)(int32_t)CORDIC->RDATA * Q31_TO_FLOAT;
}

float _cos(float a) {
    CORDIC->WDATA = angleToQ31(a);
    float c = (float)(int32_t)CORDIC->RDATA * Q31_TO_FLOAT;
    (void)CORDIC->RDATA;                          // sine result, must still be read
    return c;
}

void _sincos(float a, float* s, float* c) {
    CORDIC->WDATA = angleToQ31(a);
    *c = (float)(int32_t)CORDIC->RDATA * Q31_TO_FLOAT;
    *s = (float)(int32_t)CORDIC->RDATA * Q31_TO_FLOAT;
}

#endif
