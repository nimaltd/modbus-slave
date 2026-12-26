/**
 * @file        mbs_version.h
 * @brief       The version of mbs, written by libNIMA from libnima.yml.
 *
 * Change version: in libnima.yml, not this file. libNIMA writes it again on every
 * install, and its editor whenever it saves libnima.yml.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MBS_VERSION_H
#define MBS_VERSION_H

#define MBS_VERSION_MAJOR      1
#define MBS_VERSION_MINOR      0
#define MBS_VERSION_PATCH      0

/** The version as one number, for #if MBS_VERSION >= MBS_VERSION_OF(1, 2, 0). */
#define MBS_VERSION_OF(major, minor, patch)  ((major) * 65536UL + (minor) * 256UL + (patch))
#define MBS_VERSION            MBS_VERSION_OF(MBS_VERSION_MAJOR, MBS_VERSION_MINOR, MBS_VERSION_PATCH)

/** The version as text, such as "1.2.0", made from the three numbers. */
#define MBS_VERSION_STRING     MBS_VERSION_TEXT(MBS_VERSION_MAJOR) "." \
                               MBS_VERSION_TEXT(MBS_VERSION_MINOR) "." \
                               MBS_VERSION_TEXT(MBS_VERSION_PATCH)
#define MBS_VERSION_TEXT(x)    MBS_VERSION_TEXT_(x)
#define MBS_VERSION_TEXT_(x)   #x

#endif /* MBS_VERSION_H */
