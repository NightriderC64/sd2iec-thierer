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
 * Action Replay 7 (1541 mode) track loader
 *
 * Also used for AR 6.0 PAL: its drive code and bus protocol are the same,
 * only the M-W blocks are 35 instead of 34 bytes (other CRCs, see the
 * tables in doscmd.c) and the 1581 saver starts at $05F4 instead of $0641.
 * The same holds for the V6 based "AR 7.0"/"AR 7.5" hacks and Retro
 * Replay 3.8p/q (no @S and WARP code there, but the same CRCs).
 *
 * The AR uploads a 68 byte bootstrap to $0150 via M-W and starts it with
 * an extended M-E line: "M-E" $50 $01 pages execlo exechi sep name...
 * The bootstrap receives one page to $0300, stage 2 there receives
 * <pages> more pages to $0400+ and jumps to exec. All pages use the
 * 2-bit C64->drive protocol of ar7_get_byte.
 *
 * exec $0331 is the track loader: the C64 reads the directory and follows
 * the T/S chains itself and only requests whole tracks, so this only
 * works on D64 images (detection is limited to that case in doscmd.c).
 * Commands (C64 -> drive, 3 bytes each: cmd, track, sector):
 *   $E0 t s   send all sectors of track t: sector count, then for each
 *             sector: sector number, raw 256 byte stream, XOR checksum,
 *             finally $FF
 *   $80 t s   re-send sector t/s: $00, then 256 bytes with handshake
 *   < $80     exit to DOS, value is the error code (hex digits = BCD)
 * Other exec addresses (save $044F etc.) are not supported yet.
 */
#include "d64ops.h"
#include "led.h"
#include "doscmd.h"
#include "errormsg.h"
#include "parser.h"
#include "ff.h"

#ifndef CONFIG_LOADER_AR6
#  error "CONFIG_LOADER_AR7 needs CONFIG_LOADER_AR6"
#endif

#define AR7_MAX_PAGES  4

#ifdef CONFIG_LOADER_AR7_DEBUG
/* Debug log: every event is appended to AR7LOG.TXT in the card root and */
/* the file is rewritten immediately, so it survives a hang + power off. */
#include "ff.h"

/* The log lives in RAM from power-up on (bus commands are logged too) */
#define AR7_LOGSIZE 320
static uint8_t  ar7_logdata[AR7_LOGSIZE];
static uint16_t ar7_logpos;
static uint8_t  ar7_logdirty;

static void ar7_hex(uint8_t v) {
  static const char hex[] = "0123456789ABCDEF";
  ar7_logdata[ar7_logpos++] = hex[v >> 4];
  ar7_logdata[ar7_logpos++] = hex[v & 15];
}

void ar7_log_add(char tag, uint8_t n, uint8_t a, uint8_t b) {
  if (ar7_logpos > AR7_LOGSIZE - 6)
    return;
  ar7_logdata[ar7_logpos++] = tag;
  if (n > 0) ar7_hex(a);
  if (n > 1) ar7_hex(b);
  ar7_logdata[ar7_logpos++] = ' ';
  ar7_logdirty = 1;
}

void ar7_log_flush(void) {
  FIL file;
  UINT written;

  if (!ar7_logdirty)
    return;
  ar7_logdirty = 0;

  partition[0].fatfs.curr_dir = 0;
  if (f_open(&partition[0].fatfs, &file, (const UCHAR *)"AR7LOG.TXT",
             FA_WRITE | FA_CREATE_ALWAYS) == FR_OK) {
    f_write(&file, ar7_logdata, ar7_logpos, &written);
    f_close(&file);
  }
}

static void ar7_log(char tag, uint8_t n, uint8_t a, uint8_t b) {
  ar7_log_add(tag, n, a, b);
  ar7_log_flush();
}
#else
#  define ar7_log(tag, n, a, b) do {} while (0)
#endif
#define AR7_EXEC_TRACK 0x0331
#define AR7_EXEC_SAVE  0x044f
#define AR7_EXEC_FORMAT 0x0438
#define AR7_EXEC_WTRACK 0x0469

/*
 * Reset the error channel after a sector access. set_error(ERROR_OK)
 * recalculates the LEDs from the open buffers, and the AR code only
 * uses system buffers, so it would switch the busy LED off.
 */
static void ar7_clear_error(void) {
  set_error(ERROR_OK);
  set_busy_led(1);
}

static uint8_t ar7_checksum(const uint8_t *data) {
  uint8_t sum = 0, i = 0;

  do {
    sum ^= data[i];
  } while (++i != 0);

  return sum;
}

/* last track of the image: 70 for a D71, else 42 (40-track D64 too) */
static uint8_t ar7_max_track(void) {
  if ((partition[current_part].imagetype & D64_TYPE_MASK) == D64_TYPE_D71)
    return 70;
  return 42;
}

/* send a whole track, returns true on abort */
static bool ar7_send_track(buffer_t *buf, uint8_t track) {
  uint8_t sectors, s;

  if (track < 1 || track > ar7_max_track())
    sectors = 0;
  else
    sectors = d64_sectors_per_track(current_part, track);

  ar7_log('N', 1, sectors, 0);
  if (ar7_send_byte(sectors))
    return true;

  for (s = 0; s < sectors; s++) {
    read_sector(buf, current_part, track, s);
    if (current_error != ERROR_OK) {
      /* skip it, the C64 will ask for it again using $80 */
      ar7_clear_error();
      continue;
    }

    if (ar7_send_byte(s))
      return true;
    ar7_log('s', 1, s, 0);
    if (ar7_send_sector(buf->data))
      return true;
    ar7_log('d', 0, 0, 0);
    if (ar7_send_byte(ar7_checksum(buf->data)))
      return true;
  }

  ar7_log('E', 0, 0, 0);
  return ar7_send_byte(0xff);
}

/* re-send a single sector with handshake, returns true on abort */
static bool ar7_resend_sector(buffer_t *buf, uint8_t track, uint8_t sector) {
  uint8_t i = 0;

  read_sector(buf, current_part, track, sector);
  if (current_error != ERROR_OK)
    memset(buf->data, 0, 256);

  if (ar7_send_byte(0))
    return true;

  do {
    if (ar7_send_byte(buf->data[i]))
      return true;
  } while (++i != 0);

  return false;
}

/*
 * Turbo save (exec $044F). The C64 has opened the file for writing via
 * DOS before. It sends the number of blocks (1 byte, the drive checks the
 * free space), then one 256 byte page per block, all with ar7_get_byte.
 * Byte 0 of a page is non-zero for all but the last block (the drive
 * replaces bytes 0/1 with the link), for the last block byte 0 is 0 and
 * byte 1 is the end position - the same format as the AR6 1581 saver.
 * The drive closes the file itself afterwards, nothing is sent back.
 * Returns true on abort.
 */
static bool ar7_save(bool with_count) {
  buffer_t *buf;
  int16_t b;
  uint8_t i, first, last = 0;
  bool ok;

  /* the drive code uses SA 1 ($83), fall back to any open write file */
  buf = find_buffer(1);
  if (!buf || !buf->write) {
    buf = NULL;
    for (i = 0; i < CONFIG_BUFFER_COUNT; i++)
      if (buffers[i].allocated && buffers[i].write && buffers[i].secondary < 15) {
        buf = &buffers[i];
        break;
      }
  }
  ok = (buf != NULL);
  ar7_log('W', 2, ok, buf ? buf->secondary : 0xff);

  if (with_count) {
    /* 1541 only: number of blocks, not checked */
    b = ar7_get_byte();
    if (b < 0)
      return true;
    ar7_log('c', 1, b, 0);

    /* The real drive releases CLK right after the block count only if   */
    /* the disk is full (STY $1800, JMP $EB4B). Otherwise it copies code */
    /* and seeks first, so keep CLK low for a while - answering at once  */
    /* makes the AR report "FULL".                                       */
    delay_ms(20);
  }

  do {
    if (ok)
      mark_buffer_dirty(buf);

    i = 0;
    first = 0;
    do {
      b = ar7_get_byte();
      if (b < 0)
        return true;
      if (i == 0)
        first = b;
      else if (i == 1)
        last = b;
      if (ok)
        buf->data[i] = b;
    } while (++i != 0);

    /* busy while the block is stored, as the real drive code does */
    set_clock(0);
    if (first == 0) {
      /* Last page: the C64 sends LISTEN + CLOSE right away and waits   */
      /* only 1 ms for DATA low after ATN (a 1541 acks in hardware).    */
      /* Hold DATA low until the ATN handler takes over.                */
      set_data(0);
    }
    ar7_log('p', 2, first, last);

    if (!ok)
      continue;

    if (first != 0) {
      /* full block: write it out, refill links and allocates the next */
      buf->lastused = 255;
      buf->position = 0;
      if (buf->refill(buf)) {
        /* the refill callback has freed the buffer on error */
        ok  = false;
        buf = NULL;
      }
    } else {
      /* last block: byte 1 is the end position, i.e. last index + 1; */
      /* it is written by the cleanup callback when closing the file  */
      buf->lastused = last - 1;
      buf->position = last;
    }
  } while (first != 0);

  if (buf)
    cleanup_and_free_buffer(buf);
  else if (current_error == ERROR_OK)
    set_error(ERROR_WRITE_FILE_OPEN);
  ar7_log('Z', 1, current_error, 0);

  /* The real drive closes the file and returns to DOS with CLK still */
  /* low - it is released only by the ATN of the following CLOSE.     */
  /* A released CLK after the last page means "error" to the AR.      */
  return current_error != ERROR_OK;
}

/*
 * The AR uses its own drive code for the scratch command of its wedge
 * (it also frees the blocks of warp files). It is started with
 * "M-E" $00 $03 "S:name"; for normal files it does what DOS does,
 * so just execute the command embedded in the M-E line.
 */
bool ar7_wedge_1541(UNUSED_PARAMETER) {
  uint8_t len = command_length;

  while (len > 5 && (command_buffer[len - 1] == 0xa0 ||
                     command_buffer[len - 1] == 0x0d))
    len--;

  if (len <= 6 || command_buffer[5] != 'S')
    return false;

  /* the real drive code signals "busy" with CLK low and releases it */
  /* when DOS is idle again                                          */
  set_data(1);
  set_clock(0);

  memmove(command_buffer, command_buffer + 5, len - 5);
  command_length = len - 5;
  parse_doscommand();

  delay_ms(5);
  set_clock(1);
  return true;
}

/*
 * @N fast format ($0438): the M-E line holds "...N:name,id" like a DOS
 * command (the drive code parses it with the DOS routines), so run it
 * as a normal N: command. Called with all transfer buffers freed.
 */
static void ar7_format(void) {
  uint8_t i, len = command_length;

  while (len > 9 && (command_buffer[len - 1] == 0xa0 ||
                     command_buffer[len - 1] == 0x0d))
    len--;

  for (i = 8; i < len; i++)
    if (command_buffer[i] == ':')
      break;
  if (i >= len) {
    set_error(ERROR_SYNTAX_NONAME);
    return;
  }

  /* "N" + ":name,id" */
  command_buffer[0] = 'N';
  memmove(command_buffer + 1, command_buffer + i, len - i);
  command_length = len - i + 1;
  ar7_log('F', 1, command_length, 0);
  parse_doscommand();
}

/*
 * WHOLE DISK COPY write side ($0469). The drive formats the tracks from
 * <first> on and writes the sectors of the tracks the C64 sends data for:
 *   first track, next data track (0: stop after the current track,
 *   >= $80: no more data, format up to track 35, or 70 with the 1571
 *   write patch of the AR 7.3 COPY71 ROM), then for the data
 *   track: (sector number, 256 bytes) for every sector of the track,
 *   followed by the next data track byte again.
 */
static void ar7_write_tracks(buffer_t *buf) {
  int16_t b;
  uint8_t track, next, sectors, n, i;
  /* with the 1571 write patch (AR 7.3 COPY71, D71 in 1571 mode) the */
  /* drive formats up to track 70 instead of 35                       */
  uint8_t end = ar7_d71_patch && ar7_max_track() == 70 ? 71 : 36;
  uint8_t limit = end;

  b = ar7_get_byte();
  if (b < 0)
    return;
  track = b;

  b = ar7_get_byte();
  if (b < 0)
    return;
  if (b == 0)
    limit = 0;
  else if (b & 0x80)
    b = end;
  next = b;
  ar7_log('w', 2, track, next);

  while (track >= 1 && track <= (end == 71 ? 70 : 40)) {
    sectors = d64_sectors_per_track(current_part, track);

    if (track == next) {
      for (n = 0; n < sectors; n++) {
        b = ar7_get_byte();
        if (b < 0)
          return;
        uint8_t sector = b;

        i = 0;
        do {
          b = ar7_get_byte();
          if (b < 0)
            return;
          buf->data[i] = b;
        } while (++i != 0);

        write_sector(buf, current_part, track, sector);
        ar7_clear_error();
      }
      ar7_log('t', 1, track, 0);

      b = ar7_get_byte();
      if (b < 0)
        return;
      if (b == 0) {
        limit = 0;
      } else if (b & 0x80) {
        limit = end;
        b = end;
      }
      next = b;
    } else {
      /* tracks without data are formatted: empty sectors */
      memset(buf->data, 0, 256);
      buf->data[1] = 0xff;
      for (n = 0; n < sectors; n++)
        write_sector(buf, current_part, track, n);
      ar7_clear_error();
    }

    track++;
    if (track >= limit)
      break;
  }
}

bool load_ar7_1541(UNUSED_PARAMETER) {
  buffer_t *buf;
  uint8_t pages, p, i;
  int16_t cmd, track, sector;
  uint16_t exec;
  bool keep_busy = false;
  bool format = false;

  if (command_length < 9)
    return false;

  pages = command_buffer[5] + 1;
  exec  = command_buffer[6] | (command_buffer[7] << 8);
  if (pages > AR7_MAX_PAGES)
    return false;

  buf = alloc_system_buffer();
  if (!buf)
    return false;

  /* stage 2+ pages for the dump of unsupported entry points; the first */
  /* page (stage 2) is the same for all entry points and not stored     */
  uint8_t *dump[3];
  buffer_t *dumpbuf[3] = { NULL, NULL, NULL };
  for (p = 0; p < 3; p++) {
    if (exec == AR7_EXEC_TRACK || exec == AR7_EXEC_SAVE ||
        exec == AR7_EXEC_FORMAT || exec == AR7_EXEC_WTRACK)
      dumpbuf[p] = NULL;
    else
      dumpbuf[p] = alloc_system_buffer();
    dump[p] = dumpbuf[p] ? dumpbuf[p]->data : buf->data;
  }


  /* Bootstrap: busy first, as the real drive code does */
  set_data(1);
  set_clock(0);
  delay_ms(1);
  set_busy_led(1);
  ar7_log('M', 2, command_buffer[5], command_buffer[7]);

  /* Receive the drive code (kept only for unsupported entry points) */
  for (p = 0; p < pages; p++) {
    i = 0;
    do {
      int16_t b = ar7_get_byte();
      if (b < 0)
        goto done;
      if (p > 0 && p < 4)
        dump[p - 1][i] = b;
    } while (++i != 0);
  }

  ar7_log('P', 0, 0, 0);

  if (exec == AR7_EXEC_FORMAT) {
    format = true;
    goto done;
  }

  if (exec == AR7_EXEC_WTRACK) {
    /* the BAM is overwritten too: flush the BAM cache before, drop it after */
    d64_commit();
    ar7_write_tracks(buf);
    d64_bam_invalidate(current_part);
    goto done;
  }

  if (exec == AR7_EXEC_SAVE) {
    if (!ar7_save(true)) {
      /* success: leave CLK low (busy) until the next ATN */
      keep_busy = true;
    }
    goto done;
  }

  if (exec != AR7_EXEC_TRACK) {
    /* not supported yet: save the stage 3 code for analysis as     */
    /* AR7Exxxx.BIN (xxxx = exec address), the C64 has to be reset   */
    FIL file;
    UINT written;
    uint8_t name[] = "AR7E0000.BIN";
    static const char hex[] = "0123456789ABCDEF";

    name[4] = hex[exec >> 12];
    name[5] = hex[(exec >> 8) & 15];
    name[6] = hex[(exec >> 4) & 15];
    name[7] = hex[exec & 15];
    partition[0].fatfs.curr_dir = 0;
    if (f_open(&partition[0].fatfs, &file, name, FA_WRITE | FA_CREATE_ALWAYS) == FR_OK) {
      f_write(&file, command_buffer, 16, &written);
      for (p = 1; p < pages && p < 4; p++)
        f_write(&file, dump[p - 1], 256, &written);
      f_close(&file);
    }
    set_error_ts(ERROR_UNKNOWN_DRIVECODE, exec >> 8, exec & 0xff);
    goto done;
  }

  while (1) {
    cmd = ar7_get_byte();
    if (cmd < 0) {
      ar7_log('A', 0, 0, 0);
      break;
    }
    ar7_log('C', 1, cmd, 0);

    if (cmd < 0x80) {
      /* exit with error code, written in hex like BCD */
      set_error((cmd >> 4) * 10 + (cmd & 0x0f));
      break;
    }

    track  = ar7_get_byte();
    sector = ar7_get_byte();
    if (track < 0 || sector < 0)
      break;
    ar7_log('T', 2, track, sector);

    if (cmd == 0xe0) {
      if (ar7_send_track(buf, track))
        break;
    } else if (cmd == 0x80) {
      if (ar7_resend_sector(buf, track, sector))
        break;
    } else {
      /* warp/seek commands are not supported */
      set_error_ts(ERROR_UNKNOWN_DRIVECODE, cmd, 0);
      break;
    }
  }

 done:
  ar7_d71_patch = 0;    /* set by the M-W of the 1571 write patch, see doscmd.c */
  for (p = 0; p < 3; p++)
    if (dumpbuf[p])
      free_buffer(dumpbuf[p]);
  ar7_log('X', 0, 0, 0);
  free_buffer(buf);

  if (format)
    ar7_format();

  /* The C64 may already have started the next bus command (the CLOSE  */
  /* after a save) while the file was being written. Releasing DATA    */
  /* then makes the C64 send to a deaf drive and fail with a timeout   */
  /* (ST $83, ?FILE NOT OPEN).                                          */
  if (keep_busy || !IEC_ATN) {
    /* after a save, CLK and DATA stay low until the ATN of the CLOSE */
    set_data(0);
  } else {
    set_data(1);
  }
  set_clock(keep_busy ? 0 : 1);
  return true;
}

/*
 * End of a transfer: the C64 sends LISTEN + CLOSE next and waits only
 * 1 ms for DATA low after ATN (a real drive acks in hardware), so keep
 * CLK and DATA low until the ATN handler takes over.
 */
static void ar7_hold_bus(void) {
  set_clock(0);
  set_data(0);
}

/*
 * AR 7.3 in 1581 mode (used for everything but D64 images, so the
 * AR fastload also works for files on the FAT file system).
 * The C64 opens the file via DOS and reads the load address, then
 * starts the loader at $0500: [count, data...] per block, where count
 * is the number of data bytes + 1 and the first block starts with the
 * load address again, 0 ends the file.
 */
bool ar7_1581_load(UNUSED_PARAMETER) {
  buffer_t *buf;
  uint16_t i;

  buf = find_buffer(0);
  if (!buf) {
    for (i = 0; i < CONFIG_BUFFER_COUNT; i++)
      if (buffers[i].allocated && !buffers[i].write &&
          buffers[i].secondary < 15) {
        buf = &buffers[i];
        break;
      }
  }
  if (!buf) {
    set_error(ERROR_FILE_NOT_OPEN);
    return true;
  }

  set_busy_led(1);
  set_clock(0);
  set_data(1);
  delay_ms(1);

  while (1) {
    ar6_1581_send_byte(buf->lastused - 1);
    for (i = 2; i <= buf->lastused; i++)
      ar6_1581_send_byte(buf->data[i]);

    if (buf->sendeoi)
      break;

    if (buf->refill(buf))
      break;
  }

  ar6_1581_send_byte(0);
  ar7_hold_bus();
  return true;
}

/* 1581 turbo save ($0641): like the 1541 one, but without block count */
bool ar7_1581_save(UNUSED_PARAMETER) {
  set_busy_led(1);
  set_data(1);
  set_clock(0);
  delay_ms(1);

  if (ar7_save(false)) {
    set_clock(1);
    set_data(1);
  } else {
    ar7_hold_bus();
  }
  return true;
}

/*
 * WHOLE DISK COPY in 1581 mode. The original AR 7.3 has the drive code
 * for it but never uses it; Marcin's ROM (COPY1581 in the repository
 * NightriderC64/ActionReplay-SD2IEC) does. It uploads the 1581 loader
 * ($0500, track reader at $0546) or saver ($05C6, track writer at $061E)
 * as usual, but first sends a small fix to $075E and starts the code
 * there (see doscmd.c). Both use logical 256 byte sectors, 40 per track:
 *
 * read:  track number from the C64 (0 = end of the pass), then for each
 *        sector 0..39: status ($00 OK, $FF read error) and 256 bytes,
 *        drive -> C64 with the 1581 load protocol
 * write: track number (bit 7 set = end of the pass), then 40 x 256 bytes
 *        in sector order with the 1581 save protocol, nothing sent back
 *
 * After the end byte the drive returns to DOS with CLK still low.
 */
#define AR7_1581_SECTORS 40

/* start of a pass: CLK low (busy) for a while, as the drive code at $0613 */
static void ar7_1581_pass_start(void) {
  set_busy_led(1);
  set_data(1);
  set_clock(0);
  delay_ms(1);
}

/* end of a pass: back to DOS with CLK low, released by the next ATN */
static void ar7_1581_pass_end(void) {
  set_data(1);
  set_clock(0);
}

bool ar7_1581_read_tracks(UNUSED_PARAMETER) {
  buffer_t *buf;
  int16_t b;
  uint8_t track, s, status, i;

  buf = alloc_system_buffer();
  if (!buf)
    return true;

  ar7_1581_pass_start();
  ar7_log('R', 0, 0, 0);

  while (1) {
    b = ar7_get_byte();
    if (b <= 0)
      break;                    /* end of pass or ATN */
    track = b;
    ar7_log('T', 1, track, 0);

    for (s = 0; s < AR7_1581_SECTORS; s++) {
      read_sector(buf, current_part, track, s);
      status = 0;
      if (current_error != ERROR_OK) {
        /* the C64 counts it as an error and reads the track again */
        ar7_log('e', 2, s, current_error);
        memset(buf->data, 0, 256);
        status = 0xff;
        ar7_clear_error();
      }

      if (ar7_1581_send_byte(status))
        goto abort;
      i = 0;
      do {
        if (ar7_1581_send_byte(buf->data[i]))
          goto abort;
      } while (++i != 0);
    }
  }

 abort:
  ar7_log('X', 1, b, 0);
  free_buffer(buf);
  ar7_1581_pass_end();
  return true;
}

bool ar7_1581_write_tracks(UNUSED_PARAMETER) {
  buffer_t *buf;
  int16_t b;
  uint8_t track, s, i, error = ERROR_OK;
  bool image = (partition[current_part].fop == &d64ops);

  buf = alloc_system_buffer();
  if (!buf)
    return true;

  /* the BAM sectors are overwritten: write out pending BAM changes now */
  if (image)
    d64_commit();

  ar7_1581_pass_start();
  ar7_log('V', 0, 0, 0);

  while (1) {
    b = ar7_get_byte();
    if (b < 0 || (b & 0x80))
      break;                    /* ATN or end of pass */
    track = b;
    ar7_log('T', 1, track, 0);

    for (s = 0; s < AR7_1581_SECTORS; s++) {
      i = 0;
      do {
        b = ar7_get_byte();
        if (b < 0)
          goto abort;
        buf->data[i] = b;
      } while (++i != 0);

      /* CLK is low (busy) until the next page is requested */
      write_sector(buf, current_part, track, s);
      if (current_error != ERROR_OK) {
        ar7_log('e', 2, s, current_error);
        if (error == ERROR_OK)
          error = current_error;
        ar7_clear_error();
      }
    }
  }

 abort:
  ar7_log('X', 1, b, error);
  free_buffer(buf);

  /* the BAM cache may hold the old BAM sectors now */
  if (image)
    d64_bam_invalidate(current_part);

  /* the real drive does not report write errors, keep the first one */
  /* in the error channel for the user                               */
  if (error != ERROR_OK)
    set_error(error);

  ar7_1581_pass_end();
  return true;
}
#endif
