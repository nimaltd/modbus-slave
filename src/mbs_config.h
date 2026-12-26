/**
 * @file        mbs_config.h
 * @brief       Settings of mbs. This file is yours: an update keeps it.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 * @linkedin    https://www.linkedin.com/in/nimaltd
 * @youtube     https://www.youtube.com/@nimaltd
 * @instagram   https://instagram.com/github.nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 */

#ifndef MBS_CONFIG_H
#define MBS_CONFIG_H

/*
 * ****************************************************************************************************
 * Configuration
 * ****************************************************************************************************
*/

/* USER CODE BEGIN MBS_CONFIGURATION */

/* What moves the bytes. One of:
     MBS_TRANSFER_INTERRUPT  the UART's interrupt, once for each byte
     MBS_TRANSFER_DMA        the DMA, with nothing for the CPU to do on the way
   The interrupt is all it takes up to 38400 baud. Above that, DMA is for a program
   that keeps interrupts waiting, or a CPU with much to do. It needs two channels of
   the UART in CubeMX, one for TX and one for RX, both in Normal mode. */
#define MBS_TRANSFER            MBS_TRANSFER_INTERRUPT

/* USER CODE END MBS_CONFIGURATION */

#endif /* MBS_CONFIG_H */
