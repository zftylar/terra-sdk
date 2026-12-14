
#ifndef TERRA_API_H
#define TERRA_API_H

#ifdef TERRA_STATIC_DEFINE
#define TERRA_API
#define TERRA_NO_EXPORT
#elif defined(_WIN32) || defined(__CYGWIN__)
#ifndef TERRA_API
#ifdef terra_EXPORTS
#define TERRA_API __declspec(dllexport)
#else
#define TERRA_API __declspec(dllimport)
#endif
#endif

#ifndef TERRA_NO_EXPORT
#define TERRA_NO_EXPORT
#endif
#else
#ifndef TERRA_API
#define TERRA_API __attribute__((visibility("default")))
#endif

#ifndef TERRA_NO_EXPORT
#define TERRA_NO_EXPORT __attribute__((visibility("hidden")))
#endif
#endif

#ifndef TERRA_DEPRECATED
#if defined(_WIN32) || defined(__CYGWIN__)
#define TERRA_DEPRECATED __declspec(deprecated)
#else
#define TERRA_DEPRECATED __attribute__((deprecated))
#endif
#endif

#ifndef TERRA_DEPRECATED_EXPORT
#define TERRA_DEPRECATED_EXPORT TERRA_API TERRA_DEPRECATED
#endif

#ifndef TERRA_DEPRECATED_NO_EXPORT
#define TERRA_DEPRECATED_NO_EXPORT TERRA_NO_EXPORT TERRA_DEPRECATED
#endif

/* NOLINTNEXTLINE(readability-avoid-unconditional-preprocessor-if) */
#if 0 /* DEFINE_NO_DEPRECATED */
#ifndef TERRA_NO_DEPRECATED
#define TERRA_NO_DEPRECATED
#endif
#endif

#endif /* TERRA_API_H */
