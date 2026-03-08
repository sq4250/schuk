#ifndef _PLATFORM_H_
#define _PLATFORM_H_

/*
 * Unified platform identification (manual-only switch).
 *
 * Quick switch usage:
 *   - TC264    : #define ZF_PLATFORM_SELECT ZF_PLATFORM_SELECT_TC264
 *   - CYT4BB7  : #define ZF_PLATFORM_SELECT ZF_PLATFORM_SELECT_CYT4BB7
 */

#define ZF_PLATFORM_SELECT_TC264   (1)
#define ZF_PLATFORM_SELECT_CYT4BB7 (2)

#ifndef ZF_PLATFORM_SELECT
    #define ZF_PLATFORM_SELECT ZF_PLATFORM_SELECT_CYT4BB7
#endif

#if (ZF_PLATFORM_SELECT != ZF_PLATFORM_SELECT_TC264) && \
    (ZF_PLATFORM_SELECT != ZF_PLATFORM_SELECT_CYT4BB7)
    #error "Invalid ZF_PLATFORM_SELECT value."
#endif

#if (ZF_PLATFORM_SELECT == ZF_PLATFORM_SELECT_TC264)
    #define ZF_PLATFORM_TC264 (1)
#else
    #define ZF_PLATFORM_CYT4BB7 (1)
#endif

#if defined(ZF_PLATFORM_TC264) && defined(ZF_PLATFORM_CYT4BB7)
    #error "Both ZF_PLATFORM_TC264 and ZF_PLATFORM_CYT4BB7 are defined after platform selection."
#endif

#endif // _PLATFORM_H_
