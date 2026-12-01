/* sd2iec - SD/MMC to Commodore serial bus interface/controller
   Copyright (C) 2007-2026  Ingo Korb <ingo@akana.de>
   Final Cartridge III, DreamLoad, ELoad fastloader support:
   Copyright (C) 2008-2011  Thomas Giesel <skoe@directbox.com>
   Nippon Loader support:
   Copyright (C) 2010  Joerg Jungermann <abra@borkum.net>

   Inspired by MMC2IEC by Lars Pontoppidan et al.

   FAT filesystem access based on code from ChaN and Jim Brain, see ff.c|h.

   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation; version 2 of the License only.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program; if not, write to the Free Software
   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA


   fl-ar6.c: High level handling of AR6 fastloader/-saver

*/

#include <string.h>
#include "config.h"
#include "buffers.h"
#include "fastloader-ll.h"
#include "iec-bus.h"
#include "iec.h"
#include "timer.h"
#include "fastloader.h"


/* 1581 loader */
bool load_ar6_1581(UNUSED_PARAMETER) {
  buffer_t *buf;
  uint16_t i;

  buf = find_buffer(0);
  if (!buf) {
    /* The file should've been open? */
    return true;
  }

  set_clock(0);
  set_data(1);
  delay_ms(1);

  while (1) {
    /* Send number of bytes in sector */
    ar6_1581_send_byte(buf->lastused-1);

    /* Send bytes in sector */
    for (i=2; i<=buf->lastused; i++)
      ar6_1581_send_byte(buf->data[i]);

    /* Check for end of file */
    if (buf->sendeoi)
      break;

    /* Read next sector */
    if (buf->refill(buf)) {
      /* Error, end transmission */
      break;
    }
  }

  /* Send end marker */
  ar6_1581_send_byte(0);
  delay_ms(1);
  set_clock(1);
  set_data(1);

  return true;
}

/* 1581 saver */
bool save_ar6_1581(UNUSED_PARAMETER) {
  buffer_t *buf;
  uint8_t i;

  buf = find_buffer(1);

  if (!buf) {
    /* File isn't open */
    return true;
  }

  set_clock(0);
  set_data(1);
  delay_ms(1);

  do {
    mark_buffer_dirty(buf);

    /* Receive sector */
    i = 0;
    do {
      buf->data[i] = ar6_1581p_get_byte();
      i++;
    } while (i != 0);

    /* Set end */
    // FIXME: Although this works, it is not exactly clean:
    //        The code here should update lastused and mustflush.
    if (buf->data[0] == 0) {
      buf->position = buf->data[1];
    } else
      buf->position = 0;

    /* Write data */
    if (buf->refill(buf))
      break;
  } while (buf->data[0] != 0);

  cleanup_and_free_buffer(buf);

  return true;
}


#ifdef CONFIG_LOADER_AR7
/*
 * Action Replay 7 (1541 mode) - stage 1: receive the drive code.
 *
 * The AR uploads a 68 byte bootstrap to $0150 via M-W and starts it with
 * an extended M-E line: "M-E" $50 $01 pages execlo exechi sep name...
 * The bootstrap receives one page to $0300, stage 2 there receives
 * <pages> more pages to $0400+ and jumps to exec ($0331 = track loader,
 * $044F = save). All pages use the same 2-bit C64->drive protocol as the
 * AR6 1581 saver (sync on DATA rising, LOW = 1), with CLK released by the
 * drive for the duration of a page.
 *
 * This first stage does not emulate the loader yet: it stores the
 * received code as AR7CODE.BIN (M-E line in the first 16 bytes, then the
 * pages) in the root directory of the card for analysis and leaves CLK low,
 * so the C64 waits until it is reset.
 */
#include "doscmd.h"
#include "errormsg.h"
#include "ff.h"
#include "parser.h"

#ifndef CONFIG_LOADER_AR6
#  error "CONFIG_LOADER_AR7 needs CONFIG_LOADER_AR6 (shared receive routine)"
#endif

#define AR7_MAX_PAGES 4

bool load_ar7_1541(UNUSED_PARAMETER) {
  buffer_t *pagebuf[AR7_MAX_PAGES];
  uint8_t pages, p, i;

  if (command_length < 8)
    return false;

  pages = command_buffer[5] + 1;
  if (pages > AR7_MAX_PAGES)
    return false;

  for (p = 0; p < pages; p++) {
    pagebuf[p] = alloc_system_buffer();
    if (!pagebuf[p]) {
      while (p--)
        free_buffer(pagebuf[p]);
      return false;
    }
  }

  /* Bootstrap: busy first, as the real drive code does */
  set_data(1);
  set_clock(0);
  delay_ms(1);

  for (p = 0; p < pages; p++) {
    /* Release CLK to signal ready for the page */
    set_clock(1);
    i = 0;
    do {
      pagebuf[p]->data[i] = ar6_1581p_get_byte();
      i++;
    } while (i != 0);
    set_clock(0);
  }

  /* Save the received code */
  FIL datafile;
  UINT written;
  uint8_t header[16];

  memset(header, 0, sizeof(header));
  memcpy(header, command_buffer, command_length < 16 ? command_length : 16);

  partition[0].fatfs.curr_dir = 0;
  if (f_open(&partition[0].fatfs, &datafile, (const UCHAR *)"AR7CODE.BIN",
             FA_WRITE | FA_CREATE_ALWAYS) == FR_OK) {
    f_write(&datafile, header, sizeof(header), &written);
    for (p = 0; p < pages; p++)
      f_write(&datafile, pagebuf[p]->data, 256, &written);
    f_close(&datafile);
  }

  for (p = 0; p < pages; p++)
    free_buffer(pagebuf[p]);

  /* Keep CLK low: the C64 waits for the track loader, which isn't there yet */
  set_error(ERROR_DRIVE_NOT_READY);
  return true;
}
#endif
