#ifndef _PLATFORM_H_
#define _PLATFORM_H_

/*
 * Unified platform identification.
 *
 * Priority:
 * 1) Explicit project defines (recommended): ZF_PLATFORM_TC264 / ZF_PLATFORM_CYT4BB7
 * 2) Fallback auto-detection from common device macros
 */

#if defined(ZF_PLATFORM_TC264) && defined(ZF_PLATFORM_CYT4BB7)
    #error "Both ZF_PLATFORM_TC264 and ZF_PLATFORM_CYT4BB7 are defined."
#endif

#if !defined(ZF_PLATFORM_TC264) && !defined(ZF_PLATFORM_CYT4BB7)
    #if defined(CYT4BB7CES) || defined(CYT4BB7CEE) || defined(CY_IP_M7CPUSS) || defined(CY_IP_M4CPUSS) || defined(CY_DEVICE_SERIES_CYT3DL) || defined(CY_DEVICE_TVIIC2D4M) || defined(tviibh4m) || defined(tviibh8m) || defined(tviibh16m) || defined(tviic2d4m) || defined(tviic2d6m) || defined(tviic2d6mddr) || defined(tviice4m)
        #define ZF_PLATFORM_CYT4BB7 (1)
    #elif defined(IFXGLOBAL_DERIVATIVE_TC26xB) || defined(DERIVATIVE_TC26xB) || defined(DERIVATIVE_TC26x)
        #define ZF_PLATFORM_TC264 (1)
    #else
        /* Keep current project behavior: unknown target falls back to TC264. */
        #define ZF_PLATFORM_TC264 (1)
    #endif
#endif

#endif // _PLATFORM_H_
